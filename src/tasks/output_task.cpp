#include "output_task.h"

#include <esp_log.h>
#include <esp_timer.h>

#include <atomic>

#include "app/event_bus.h"
#include "app/settings.h"
#include "config.h"
#include "nmea.h"
#include "receiver_task.h"

namespace output {

namespace {

constexpr uint32_t kStack = 6144;
constexpr UBaseType_t kPriority = 6;
constexpr size_t kUartTxBuf = 4096;
constexpr size_t kUartRxBuf = 1024;
constexpr size_t kEpochBuf = 3072;
constexpr uint32_t kPpsWidthUs = 100000;

HardwareSerial &gps_uart = Serial2;

// Runtime configuration of the emulated module. It starts from the settings
// and the host can change it with UBX commands.
struct Runtime {
  uint32_t baud;
  uint8_t proto_mask;
  OutPort port;
  nmea::Options nmea;
};

Runtime g_rt;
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

// Bytes of one epoch, written to the ports in one call.
char g_epoch[kEpochBuf];
size_t g_epoch_len = 0;

void epoch_append(const char *data, size_t len, void *) {
  if (g_epoch_len + len > sizeof g_epoch) {
    g_drops.fetch_add(1);
    return;
  }
  memcpy(g_epoch + g_epoch_len, data, len);
  g_epoch_len += len;
}

bool uses_uart() { return g_rt.port == OutPort::Uart || g_rt.port == OutPort::Both; }
bool uses_usb() { return g_rt.port == OutPort::Usb || g_rt.port == OutPort::Both; }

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

void pps_off(void *) { digitalWrite(PPS_PIN, LOW); }

void publish_stats() {
  g_stat_baud = g_rt.baud;
  g_stat_proto = g_rt.proto_mask;
  g_stat_port = static_cast<uint8_t>(g_rt.port);
}

// USB carries GPS data: stop log output on UART0, use the GPS baud.
void configure_usb(bool gps) {
  g_usb_gps = gps;
  if (gps) {
    Serial.setDebugOutput(false);
    esp_log_level_set("*", ESP_LOG_NONE);
    Serial.updateBaudRate(g_rt.baud);
  } else {
    Serial.updateBaudRate(CONSOLE_USB_BAUD);
    esp_log_level_set("*", ESP_LOG_WARN);
  }
}

void set_baud(uint32_t baud) {
  g_rt.baud = baud;
  gps_uart.flush();
  gps_uart.updateBaudRate(baud);
  if (uses_usb()) {
    Serial.flush();
    Serial.updateBaudRate(baud);
  }
  publish_stats();
}

// Load the "power on" configuration from the settings.
void load_from_settings() {
  const Settings s = settings::get();
  g_rt.port = static_cast<OutPort>(s.port);
  g_rt.proto_mask = s.proto_mask;
  g_rt.nmea = nmea::Options{};
  g_rt.nmea.talker_gp = s.talker_gp;
  set_baud(s.baud);
  receiver::set_nav_period_ms(static_cast<uint16_t>(1000 / (s.rate_hz ? s.rate_hz : 1)));
  if (g_usb_gps.load() != uses_usb()) configure_usb(uses_usb());
  publish_stats();
}

void on_nav_tick(uint32_t epoch) {
  ReceiverState st;
  receiver::copy_state(st);
  if (!st.output_enabled) return;

  g_epoch_len = 0;
  if (g_rt.proto_mask & kProtoNmea) nmea::build_epoch(st, g_rt.nmea, epoch, epoch_append, nullptr);
  write_ports(reinterpret_cast<const uint8_t *>(g_epoch), g_epoch_len);

  // PPS: rising edge at the top of each second when the fix is valid.
  if (st.has_fix() && (st.utc_ms % 1000) == 0) {
    digitalWrite(PPS_PIN, HIGH);
    esp_timer_start_once(g_pps_timer, kPpsWidthUs);
  }
}

void poll_host_input() {
  // Stage 3 adds the UBX parser. For now drop the input.
  while (gps_uart.available()) gps_uart.read();
}

void task(void *) {
  for (;;) {
    Event ev;
    if (xQueueReceive(g_queue, &ev, pdMS_TO_TICKS(10)) == pdTRUE) {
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
  g_rt.port = OutPort::Uart;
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

}  // namespace output
