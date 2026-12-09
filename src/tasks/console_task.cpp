// Console task: two transports (USB serial and Bluetooth SPP), each with its
// own interactive console. Both use the same backend.
#include "console_task.h"

#include <Arduino.h>
#include <BluetoothSerial.h>

#include "app/console_backend.h"
#include "app/event_bus.h"
#include "app/settings.h"
#include "app/sysclock.h"
#include "console_ui.h"
#include "output_task.h"
#include "receiver_task.h"

namespace console {

namespace {

constexpr uint32_t kStack = 8192;
constexpr UBaseType_t kPriority = 2;
constexpr size_t kLineMax = 128;

// BluetoothSerial is deprecated in Arduino core 3.3 (removed by default in
// 4.0), but it is the only SPP (classic Bluetooth serial) API. Keep it.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
BluetoothSerial g_bt;
#pragma GCC diagnostic pop
bool g_bt_on = false;
bool g_bt_client = false;

// --- Outputs -------------------------------------------------------------------

class UsbOutput : public ui::Output {
 public:
  void write(const char *text) override { Serial.print(text); }
};

class BtOutput : public ui::Output {
 public:
  void write(const char *text) override {
    if (g_bt_on && g_bt.hasClient()) g_bt.print(text);
  }
};

// --- Line input with optional echo ---------------------------------------------

class LineReader {
 public:
  // Returns true when a full line is ready in line().
  bool feed(char c, ui::Output *echo) {
    if (c == '\n' && last_ == '\r') {  // CR LF counts as one line end
      last_ = c;
      return false;
    }
    last_ = c;
    if (c == '\r' || c == '\n') {
      buf_[len_] = 0;
      len_ = 0;
      if (echo) echo->write("\r\n");
      return true;
    }
    if (c == 0x08 || c == 0x7F) {  // backspace
      if (len_ > 0) {
        --len_;
        if (echo) echo->write("\b \b");
      }
      return false;
    }
    if (static_cast<uint8_t>(c) < 0x20) return false;
    if (len_ + 1 < kLineMax) {
      buf_[len_++] = c;
      if (echo) {
        const char s[2] = {c, 0};
        echo->write(s);
      }
    }
    return false;
  }
  const char *line() const { return buf_; }

 private:
  char buf_[kLineMax] = {};
  size_t len_ = 0;
  char last_ = 0;
};

ConsoleBackend g_backend;
UsbOutput g_usb_out;
BtOutput g_bt_out;
ui::Console g_usb(g_backend, g_usb_out);
ui::Console g_bt_con(g_backend, g_bt_out);
LineReader g_usb_reader;
LineReader g_bt_reader;

void notice_all(const char *text) {
  g_usb.notice(text);
  g_bt_con.notice(text);
}

const char *source_name(EvSource s) {
  switch (s) {
    case EvSource::Touch: return "touch";
    case EvSource::BootButton: return "BOOT button";
    case EvSource::Console: return "console";
    case EvSource::Host: return "host";
    case EvSource::Internal: return "auto";
  }
  return "?";
}

void apply_bt(bool on) {
  if (on == g_bt_on) return;
  if (on) {
    g_bt_on = g_bt.begin(bt_device_name());
    char t[64];
    snprintf(t, sizeof t, g_bt_on ? "Bluetooth on: %s" : "Bluetooth start failed: %s", bt_device_name());
    g_usb.notice(t);
  } else {
    g_bt.end();
    g_bt_on = false;
    g_bt_client = false;
    g_usb.notice("Bluetooth off");
  }
}

void handle_event(const Event &ev) {
  char t[96];
  switch (ev.type) {
    case EvType::ModeChanged: {
      const EvSource src = ev.mode.source;
      if (src == EvSource::Console) break;  // the console printed it already
      snprintf(t, sizeof t, "Mode %u: %s (%s)", ev.mode.mode, ui::console_mode_name(ev.mode.mode),
               source_name(src));
      notice_all(t);
      break;
    }
    case EvType::FixChanged: {
      static uint8_t last_fix = 0xFF;
      if (ev.fix.fix == last_fix) break;  // print only fix type changes
      last_fix = ev.fix.fix;
      snprintf(t, sizeof t, "Fix: %s", ev.fix.fix == 3 ? "3D" : (ev.fix.fix == 2 ? "2D" : "none"));
      notice_all(t);
      break;
    }
    case EvType::ControlLongHold:
      if (ev.control.source == EvSource::BootButton) {
        settings::update(kSetDevice, [](Settings &s) { s.bt_enabled = !s.bt_enabled; });
      }
      break;
    case EvType::SettingsChanged:
      if (ev.settings.groups & kSetDevice) apply_bt(settings::get().bt_enabled);
      break;
    case EvType::TimeSet: {
      char lt[32];
      sysclock::format_local(sysclock::now_utc_ms(), lt, sizeof lt);
      snprintf(t, sizeof t, "Time: %s (%s)", lt, sysclock::quality_name(static_cast<TimeQuality>(ev.time.quality)));
      notice_all(t);
      break;
    }
    default:
      break;
  }
}

void poll_inputs() {
  const bool echo = settings::get().usb_echo;
  while (Serial.available()) {
    if (g_usb_reader.feed(static_cast<char>(Serial.read()), echo ? &g_usb_out : nullptr)) {
      g_usb.on_line(g_usb_reader.line());
    }
  }
  if (g_bt_on) {
    const bool client = g_bt.hasClient();
    if (client && !g_bt_client) g_bt_con.print_banner();
    if (!client && g_bt_client) g_bt_con.set_mirror(false);  // phone left: stop the mirror
    g_bt_client = client;
    while (g_bt.available()) {
      if (g_bt_reader.feed(static_cast<char>(g_bt.read()), nullptr)) g_bt_con.on_line(g_bt_reader.line());
    }
  }
}

// Ask the output task for mirror lines only while a console shows them.
void pump_mirror() {
  const bool want = g_usb.mirror() || (g_bt_on && g_bt_con.mirror());
  output::set_mirror(want);
  if (!want) return;
  char line[128];
  // Limit the work per loop, so the console stays responsive.
  for (int i = 0; i < 64 && output::read_mirror(line, sizeof line); ++i) {
    g_usb.mirror_line(line);
    if (g_bt_on) g_bt_con.mirror_line(line);
  }
}

void task(void *) {
  QueueHandle_t q = bus::subscribe(ev_bit(EvType::ModeChanged) | ev_bit(EvType::FixChanged) |
                                       ev_bit(EvType::ControlLongHold) | ev_bit(EvType::SettingsChanged) |
                                       ev_bit(EvType::TimeSet),
                                   16);
  g_usb.print_banner();
  apply_bt(settings::get().bt_enabled);

  uint32_t last_status = millis();
  for (;;) {
    Event ev;
    while (xQueueReceive(q, &ev, 0) == pdTRUE) handle_event(ev);
    poll_inputs();
    pump_mirror();

    const uint16_t period = settings::get().status_period_s;
    if (period && millis() - last_status >= period * 1000u) {
      last_status = millis();
      g_usb.print_status();
      g_bt_con.print_status();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

}  // namespace

void start() { xTaskCreatePinnedToCore(task, "console", kStack, nullptr, kPriority, nullptr, 0); }

}  // namespace console
