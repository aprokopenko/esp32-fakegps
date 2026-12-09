#include "output_task.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/semphr.h>

#include <atomic>

#include "app/event_bus.h"
#include "app/settings.h"
#include "config.h"
#include "nmea.h"
#include "receiver_task.h"
#include "ubx.h"

namespace output {

namespace {

constexpr uint32_t kStack = 8192;
constexpr UBaseType_t kPriority = 6;
constexpr size_t kUartTxBuf = 4096;
constexpr size_t kUartRxBuf = 1024;
constexpr size_t kEpochBuf = 4096;
constexpr uint32_t kPpsWidthUs = 100000;

HardwareSerial &gps_uart = Serial2;

// The emulated u-blox module. Its configuration starts from the settings
// ("power on") and the host can change it with UBX or $PUBX commands.
ubx::Device g_dev;
ubx::Parser g_uart_parser;
ubx::Parser g_usb_parser;
SemaphoreHandle_t g_dev_mutex = nullptr;

OutPort g_port = OutPort::Uart;
uint32_t g_applied_baud = 0;
QueueHandle_t g_queue = nullptr;
esp_timer_handle_t g_pps_timer = nullptr;

std::atomic<uint32_t> g_bytes_out{0};
std::atomic<uint32_t> g_drops{0};
std::atomic<uint32_t> g_host_msgs{0};
std::atomic<uint32_t> g_unknown{0};
std::atomic<bool> g_usb_gps{false};
std::atomic<uint32_t> g_stat_baud{0};
std::atomic<uint8_t> g_stat_proto{0};
std::atomic<uint8_t> g_stat_port{0};

// Bytes of one epoch (or of one host response), written in one call.
char g_buf[kEpochBuf];
size_t g_buf_len = 0;

void buf_append(const char *data, size_t len) {
  if (g_buf_len + len > sizeof g_buf) {
    g_drops.fetch_add(1);
    return;
  }
  memcpy(g_buf + g_buf_len, data, len);
  g_buf_len += len;
}

void nmea_sink(const char *line, size_t len, void *) { buf_append(line, len); }
void ubx_sink(const uint8_t *data, size_t len, void *) { buf_append(reinterpret_cast<const char *>(data), len); }

bool uses_uart() { return g_port == OutPort::Uart || g_port == OutPort::Both; }
bool uses_usb() { return g_port == OutPort::Usb || g_port == OutPort::Both; }

void write_ports(const uint8_t *data, size_t len) {
  if (len == 0) return;
  if (uses_uart()) {
    if (static_cast<size_t>(gps_uart.availableForWrite()) >= len) {
      gps_uart.write(data, len);
    } else {
      g_drops.fetch_add(1);
    }
  }
  if (uses_usb()) {
    if (static_cast<size_t>(Serial.availableForWrite()) >= len) {
      Serial.write(data, len);
    } else {
      g_drops.fetch_add(1);
    }
  }
  g_bytes_out.fetch_add(len);
}

void flush_buf() {
  write_ports(reinterpret_cast<const uint8_t *>(g_buf), g_buf_len);
  g_buf_len = 0;
}

void pps_off(void *) { digitalWrite(PPS_PIN, LOW); }

void publish_stats() {
  g_stat_baud = g_dev.cfg().baud;
  // Protocols that really go out now (app ProtoMask).
  g_stat_proto = static_cast<uint8_t>((g_dev.nmea_active() ? kProtoNmea : 0) | (g_dev.ubx_active() ? kProtoUbx : 0));
  g_stat_port = static_cast<uint8_t>(g_port);
  g_unknown = g_dev.unknown().total();
}

// USB carries GPS data: stop log output on UART0 and use the GPS baud.
void configure_usb(bool gps) {
  g_usb_gps = gps;
  if (gps) {
    Serial.setDebugOutput(false);
    esp_log_level_set("*", ESP_LOG_NONE);
  } else {
    Serial.flush();
    Serial.updateBaudRate(CONSOLE_USB_BAUD);
    esp_log_level_set("*", ESP_LOG_WARN);
  }
}

// Apply the baud of the emulated module to the ports.
void apply_baud() {
  const uint32_t baud = g_dev.cfg().baud;
  if (baud == g_applied_baud) return;
  g_applied_baud = baud;
  gps_uart.flush();
  gps_uart.updateBaudRate(baud);
  if (uses_usb()) {
    Serial.flush();
    Serial.updateBaudRate(baud);
  }
}

void apply_rate() {
  const uint32_t period = static_cast<uint32_t>(g_dev.cfg().meas_rate_ms) * g_dev.cfg().nav_rate;
  receiver::set_nav_period_ms(static_cast<uint16_t>(period > 10000 ? 10000 : period));
}

// Power on the emulated module with the configuration from the settings.
void load_from_settings() {
  const Settings s = settings::get();
  ubx::Device::PowerOn po;
  po.baud = s.baud;
  po.out_nmea = (s.proto_mask & kProtoNmea) != 0;
  po.out_ubx = (s.proto_mask & kProtoUbx) != 0;
  po.meas_rate_ms = static_cast<uint16_t>(1000 / (s.rate_hz ? s.rate_hz : 1));
  po.talker_gp = s.talker_gp;

  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  g_dev.power_on(po);
  xSemaphoreGive(g_dev_mutex);

  g_port = static_cast<OutPort>(s.port);
  if (g_usb_gps.load() != uses_usb()) configure_usb(uses_usb());
  g_applied_baud = 0;  // force
  apply_baud();
  apply_rate();
  publish_stats();
}

void on_nav_tick(uint32_t epoch) {
  ReceiverState st;
  receiver::copy_state(st);

  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  g_buf_len = 0;
  if (st.output_enabled) {
    const ubx::Device::Config &c = g_dev.cfg();
    if (c.out_proto & ubx::kProtoNmea) nmea::build_epoch(st, c.nmea, epoch, nmea_sink, nullptr);
  }
  // Silent mode: the module sends nothing.
  if (st.output_enabled) g_dev.build_epoch(st, epoch, ubx_sink, nullptr);
  flush_buf();
  xSemaphoreGive(g_dev_mutex);

  // PPS: rising edge at the top of each second when the fix is valid.
  if (st.output_enabled && st.has_fix() && (st.utc_ms % 1000) == 0) {
    digitalWrite(PPS_PIN, HIGH);
    esp_timer_start_once(g_pps_timer, kPpsWidthUs);
  }
}

void handle_parsed(ubx::Parser &p, ubx::Parser::Result r) {
  if (r == ubx::Parser::Result::None || r == ubx::Parser::Result::BadChecksum) return;
  // Silent mode: the module is "off" and does not answer.
  if (receiver::mode() == Mode::Silent) return;
  g_host_msgs.fetch_add(1);

  ubx::Device::Actions act;
  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  g_buf_len = 0;
  if (r == ubx::Parser::Result::Ubx) {
    g_dev.on_ubx(p.cls(), p.id(), p.payload(), p.len(), millis(), ubx_sink, nullptr, act);
  } else {
    g_dev.on_nmea(p.nmea_line(), millis(), act);
  }
  flush_buf();  // answers go out with the old baud
  xSemaphoreGive(g_dev_mutex);

  if (act.baud_changed) apply_baud();
  if (act.rate_changed) apply_rate();
  publish_stats();
}

void poll_host_input() {
  while (gps_uart.available()) {
    ubx::Parser &p = g_uart_parser;
    handle_parsed(p, p.feed(static_cast<uint8_t>(gps_uart.read())));
  }
  if (g_usb_gps.load()) {
    while (Serial.available()) {
      ubx::Parser &p = g_usb_parser;
      handle_parsed(p, p.feed(static_cast<uint8_t>(Serial.read())));
    }
  }
}

void task(void *) {
  for (;;) {
    Event ev;
    if (xQueueReceive(g_queue, &ev, pdMS_TO_TICKS(5)) == pdTRUE) {
      switch (ev.type) {
        case EvType::NavTick:
          on_nav_tick(ev.nav.epoch);
          break;
        case EvType::SettingsChanged:
          if (ev.settings.groups & kSetOutput) load_from_settings();
          break;
        default:
          break;
      }
    }
    poll_host_input();
  }
}

}  // namespace

void start() {
  g_dev_mutex = xSemaphoreCreateMutex();
  pinMode(PPS_PIN, OUTPUT);
  digitalWrite(PPS_PIN, LOW);
  esp_timer_create_args_t args{};
  args.callback = pps_off;
  args.name = "pps";
  esp_timer_create(&args, &g_pps_timer);

  const Settings s = settings::get();
  gps_uart.setTxBufferSize(kUartTxBuf);
  gps_uart.setRxBufferSize(kUartRxBuf);
  gps_uart.begin(s.baud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  g_applied_baud = s.baud;
  load_from_settings();

  g_queue = bus::subscribe(ev_bit(EvType::NavTick) | ev_bit(EvType::SettingsChanged), 8);
  xTaskCreatePinnedToCore(task, "output", kStack, nullptr, kPriority, nullptr, 1);
}

Stats stats() {
  Stats s{};
  s.baud = g_stat_baud;
  s.proto_mask = g_stat_proto;
  s.port = g_stat_port;
  s.period_ms = receiver::nav_period_ms();
  s.bytes_out = g_bytes_out;
  s.drops = g_drops;
  s.host_msgs = g_host_msgs;
  s.unknown = g_unknown;
  return s;
}

bool usb_is_gps() { return g_usb_gps.load(); }

void with_unknown(void (*fn)(const ubx::UnknownLog &log, void *ctx), void *ctx) {
  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  fn(g_dev.unknown(), ctx);
  xSemaphoreGive(g_dev_mutex);
}

void clear_unknown() {
  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  g_dev.unknown().clear();
  g_unknown = 0;
  xSemaphoreGive(g_dev_mutex);
}

}  // namespace output
