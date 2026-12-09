#include "output_task.h"

#include <esp_timer.h>
#include <freertos/ringbuf.h>
#include <freertos/semphr.h>

#include <atomic>

#include "app/event_bus.h"
#include "app/settings.h"
#include "config.h"
#include "nmea.h"
#include "receiver_task.h"
#include "tx_gate.h"
#include "ubx.h"

namespace output {

namespace {

constexpr uint32_t kStack = 8192;
constexpr UBaseType_t kPriority = 6;
constexpr size_t kUartTxBuf = 4096;
constexpr size_t kUartRxBuf = 1024;
constexpr size_t kEpochBuf = 4096;
constexpr size_t kMirrorBuf = 6144;
constexpr uint32_t kPpsWidthUs = 100000;
constexpr uint32_t kDropNoteMs = 5000;  // mirror note about dropped epochs, at most this often

HardwareSerial &gps_uart = Serial2;

// The emulated u-blox module. Its configuration starts from the settings
// ("power on") and the host can change it with UBX or $PUBX commands.
ubx::Device g_dev;
ubx::Parser g_parser;
SemaphoreHandle_t g_dev_mutex = nullptr;

uint32_t g_applied_baud = 0;
size_t g_tx_capacity = 0;  // free TX space when the queue is empty
uint32_t g_drop_note_ms = 0;
uint32_t g_drop_noted = 0;
QueueHandle_t g_queue = nullptr;
esp_timer_handle_t g_pps_timer = nullptr;
RingbufHandle_t g_mirror = nullptr;

std::atomic<bool> g_mirror_on{false};
std::atomic<uint32_t> g_mirror_drops{0};
std::atomic<uint32_t> g_bytes_out{0};
std::atomic<uint32_t> g_drops{0};
std::atomic<uint32_t> g_host_msgs{0};
std::atomic<uint32_t> g_unknown{0};
std::atomic<uint32_t> g_stat_baud{0};
std::atomic<uint8_t> g_stat_proto{0};

// Bytes of one epoch (or of one host response), written in one call.
char g_buf[kEpochBuf];
size_t g_buf_len = 0;

// --- Mirror ----------------------------------------------------------------------

void mirror_text(const char *text) {
  if (!g_mirror_on.load()) return;
  if (xRingbufferSend(g_mirror, text, strlen(text) + 1, 0) != pdTRUE) g_mirror_drops.fetch_add(1);
}

void mirror_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void mirror_printf(const char *fmt, ...) {
  if (!g_mirror_on.load()) return;
  char line[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  mirror_text(line);
}

// "<UBX NAV-PVT 92B>" for a full UBX frame.
void mirror_ubx(const char *prefix, uint8_t cls, uint8_t id, size_t len) {
  if (!g_mirror_on.load()) return;
  const char *name = ubx::msg_name(cls, id);
  if (name) {
    mirror_printf("%s<UBX %s %uB>", prefix, name, static_cast<unsigned>(len));
  } else {
    mirror_printf("%s<UBX %02X-%02X %uB>", prefix, cls, id, static_cast<unsigned>(len));
  }
}

// --- Output buffer ------------------------------------------------------------------

void buf_append(const char *data, size_t len) {
  if (g_buf_len + len > sizeof g_buf) {
    g_drops.fetch_add(1);
    return;
  }
  memcpy(g_buf + g_buf_len, data, len);
  g_buf_len += len;
}

// Show the bytes that went to the host: NMEA lines as text, UBX frames as names.
void mirror_block(const char *data, size_t len) {
  if (!g_mirror_on.load()) return;
  const uint8_t *d = reinterpret_cast<const uint8_t *>(data);
  size_t i = 0;
  while (i < len) {
    if (d[i] == '$') {
      size_t e = i;
      while (e < len && d[e] != '\r' && d[e] != '\n') ++e;
      char text[nmea::kMaxSentence];
      const size_t n = std::min(e - i, sizeof text - 1);
      memcpy(text, data + i, n);
      text[n] = 0;
      mirror_text(text);
      i = e;
    } else if (d[i] == ubx::kSync1 && i + 6 <= len && d[i + 1] == ubx::kSync2) {
      const size_t plen = d[i + 4] | (d[i + 5] << 8);
      mirror_ubx("", d[i + 2], d[i + 3], plen);
      i += ubx::kOverhead + plen;
    } else {
      ++i;
    }
  }
}

void nmea_sink(const char *line, size_t len, void *) { buf_append(line, len); }

void ubx_sink(const uint8_t *data, size_t len, void *) { buf_append(reinterpret_cast<const char *>(data), len); }

// A navigation epoch: drop it if the TX queue is not short (see tx_gate.h).
void flush_epoch() {
  if (g_buf_len == 0) return;
  const size_t space = static_cast<size_t>(gps_uart.availableForWrite());
  const size_t queued = g_tx_capacity > space ? g_tx_capacity - space : 0;
  if (txgate::accept_epoch(queued, g_buf_len, space)) {
    gps_uart.write(reinterpret_cast<const uint8_t *>(g_buf), g_buf_len);
    g_bytes_out.fetch_add(g_buf_len);
    mirror_block(g_buf, g_buf_len);
  } else {
    g_drops.fetch_add(1);
  }
  g_buf_len = 0;
}

// Responses to the host always go out. write() waits for free space.
void flush_response() {
  if (g_buf_len == 0) return;
  gps_uart.write(reinterpret_cast<const uint8_t *>(g_buf), g_buf_len);
  g_bytes_out.fetch_add(g_buf_len);
  mirror_block(g_buf, g_buf_len);
  g_buf_len = 0;
}

// Tell the mirror reader that epochs are dropped (not each one).
void note_drops() {
  const uint32_t drops = g_drops.load();
  if (!g_mirror_on.load()) {
    g_drop_noted = drops;  // report only the drops while the mirror is on
    return;
  }
  if (drops == g_drop_noted) return;
  const uint32_t now = millis();
  if (g_drop_note_ms != 0 && now - g_drop_note_ms < kDropNoteMs) return;
  mirror_printf("-- %lu epochs dropped: the baud rate is too low for this output",
                static_cast<unsigned long>(drops - g_drop_noted));
  g_drop_noted = drops;
  g_drop_note_ms = now;
}

void pps_off(void *) { digitalWrite(PPS_PIN, LOW); }

void publish_stats() {
  g_stat_baud = g_dev.cfg().baud;
  // Protocols that really go out now (app ProtoMask).
  g_stat_proto = static_cast<uint8_t>((g_dev.nmea_active() ? kProtoNmea : 0) | (g_dev.ubx_active() ? kProtoUbx : 0));
  g_unknown = g_dev.unknown().total();
}

// Apply the baud of the emulated module to UART2.
void apply_baud() {
  const uint32_t baud = g_dev.cfg().baud;
  if (baud == g_applied_baud) return;
  g_applied_baud = baud;
  gps_uart.flush();
  gps_uart.updateBaudRate(baud);
  mirror_printf("-- baud %lu", static_cast<unsigned long>(baud));
}

void apply_rate() {
  const uint32_t period = static_cast<uint32_t>(g_dev.cfg().meas_rate_ms) * g_dev.cfg().nav_rate;
  receiver::set_nav_period_ms(static_cast<uint16_t>(period > 10000 ? 10000 : period));
  mirror_printf("-- period %lu ms", static_cast<unsigned long>(period));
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

  mirror_text("-- module power on (settings changed)");
  apply_baud();
  apply_rate();
  publish_stats();
}

void on_nav_tick(uint32_t epoch) {
  ReceiverState st;
  receiver::copy_state(st);
  if (!st.output_enabled) return;  // Silent: the module sends nothing

  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  g_buf_len = 0;
  const ubx::Device::Config &c = g_dev.cfg();
  if (c.out_proto & ubx::kProtoNmea) nmea::build_epoch(st, c.nmea, epoch, nmea_sink, nullptr);
  g_dev.build_epoch(st, epoch, ubx_sink, nullptr);
  flush_epoch();
  xSemaphoreGive(g_dev_mutex);
  note_drops();

  // PPS: rising edge at the top of each second when the fix is valid.
  if (st.has_fix() && (st.utc_ms % 1000) == 0) {
    digitalWrite(PPS_PIN, HIGH);
    esp_timer_start_once(g_pps_timer, kPpsWidthUs);
  }
}

void handle_parsed(ubx::Parser::Result r) {
  switch (r) {
    case ubx::Parser::Result::None:
      return;
    case ubx::Parser::Result::BadChecksum:
      mirror_text("<< UBX frame with a bad checksum");
      return;
    case ubx::Parser::Result::Ubx:
      mirror_ubx("<< ", g_parser.cls(), g_parser.id(), g_parser.len());
      break;
    case ubx::Parser::Result::Nmea:
      mirror_printf("<< %s", g_parser.nmea_line());
      break;
  }
  // Silent mode: the module is "off" and does not answer.
  if (receiver::mode() == Mode::Silent) return;
  g_host_msgs.fetch_add(1);

  ubx::Device::Actions act;
  xSemaphoreTake(g_dev_mutex, portMAX_DELAY);
  g_buf_len = 0;
  if (r == ubx::Parser::Result::Ubx) {
    g_dev.on_ubx(g_parser.cls(), g_parser.id(), g_parser.payload(), g_parser.len(), millis(), ubx_sink, nullptr, act);
  } else {
    g_dev.on_nmea(g_parser.nmea_line(), millis(), act);
  }
  flush_response();  // answers go out with the old baud
  xSemaphoreGive(g_dev_mutex);

  if (act.baud_changed) apply_baud();
  if (act.rate_changed) apply_rate();
  publish_stats();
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
    while (gps_uart.available()) handle_parsed(g_parser.feed(static_cast<uint8_t>(gps_uart.read())));
  }
}

}  // namespace

void start() {
  g_dev_mutex = xSemaphoreCreateMutex();
  g_mirror = xRingbufferCreate(kMirrorBuf, RINGBUF_TYPE_NOSPLIT);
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
  g_tx_capacity = static_cast<size_t>(gps_uart.availableForWrite());
  g_applied_baud = s.baud;
  load_from_settings();

  g_queue = bus::subscribe(ev_bit(EvType::NavTick) | ev_bit(EvType::SettingsChanged), 8);
  xTaskCreatePinnedToCore(task, "output", kStack, nullptr, kPriority, nullptr, 1);
}

Stats stats() {
  Stats s{};
  s.baud = g_stat_baud;
  s.proto_mask = g_stat_proto;
  s.period_ms = receiver::nav_period_ms();
  s.bytes_out = g_bytes_out;
  s.drops = g_drops;
  s.host_msgs = g_host_msgs;
  s.unknown = g_unknown;
  s.mirror_drops = g_mirror_drops;
  return s;
}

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

void set_mirror(bool on) {
  const bool was = g_mirror_on.exchange(on);
  if (was && !on) {
    // Drop the lines that nobody reads now.
    size_t size;
    while (void *item = xRingbufferReceive(g_mirror, &size, 0)) vRingbufferReturnItem(g_mirror, item);
  }
}

bool read_mirror(char *buf, size_t len) {
  size_t size = 0;
  char *item = static_cast<char *>(xRingbufferReceive(g_mirror, &size, 0));
  if (!item) return false;
  const size_t n = std::min(size, len);
  memcpy(buf, item, n);
  buf[n ? n - 1 : 0] = 0;
  vRingbufferReturnItem(g_mirror, item);
  return true;
}

}  // namespace output
