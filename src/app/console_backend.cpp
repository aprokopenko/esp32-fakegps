#include "console_backend.h"

#include <esp_mac.h>

#include "app/event_bus.h"
#include "app/settings.h"
#include "app/status.h"
#include "app/sysclock.h"
#include "config.h"
#include "tasks/controls_task.h"
#include "tasks/output_task.h"
#include "tasks/receiver_task.h"
#include "ubx.h"
#include "value_parse.h"

using ui::Param;

namespace {

bool parse_num(const char *v, double lo, double hi, double &out, char *msg, size_t len) {
  if (vparse::parse_range(v, lo, hi, out)) return true;
  snprintf(msg, len, "enter a number %g..%g", lo, hi);
  return false;
}

// Index of a word in a list, or -1.
int find_word(const char *v, const char *const *list, int n) {
  char w[16];
  vparse::trim_copy(v, w, sizeof w);
  for (int i = 0; i < n; ++i) {
    if (vparse::equals_ci(w, list[i])) return i;
  }
  return -1;
}

const char *on_off(bool b) { return b ? "on" : "off"; }

}  // namespace

const char *bt_device_name() {
  static char name[24] = "";
  if (!name[0]) {
    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(name, sizeof name, "%s%02X%02X", BT_NAME_PREFIX, mac[4], mac[5]);
  }
  return name;
}

void ConsoleBackend::get(Param p, char *buf, size_t len) {
  const Settings s = settings::get();
  switch (p) {
    case Param::Home: snprintf(buf, len, "%.6f, %.6f", s.home_lat, s.home_lon); break;
    case Param::HomeAlt: snprintf(buf, len, "%.1f", s.home_alt_m); break;
    case Param::Bearing: snprintf(buf, len, "%.1f", s.line_bearing_deg); break;
    case Param::Distance: snprintf(buf, len, "%.0f", s.line_distance_m); break;
    case Param::SpeedSlow: snprintf(buf, len, "%g", s.speed_slow_mps); break;
    case Param::SpeedFast: snprintf(buf, len, "%g", s.speed_fast_mps); break;
    case Param::Accel: snprintf(buf, len, "%g", s.accel_mps2); break;
    case Param::Ttff: snprintf(buf, len, "%u", s.ttff_s); break;
    case Param::Noise: snprintf(buf, len, "%g", s.noise_m); break;
    case Param::SpoofKind: snprintf(buf, len, "%s", s.spoof_kind ? "drift" : "jump"); break;
    case Param::SpoofPoint: snprintf(buf, len, "%.6f, %.6f", s.spoof_lat, s.spoof_lon); break;
    case Param::SpoofDrift: snprintf(buf, len, "%g", s.spoof_drift_mps); break;
    case Param::Port: snprintf(buf, len, "%s", settings::port_name(s.port)); break;
    case Param::Baud: snprintf(buf, len, "%lu", static_cast<unsigned long>(s.baud)); break;
    case Param::Rate: snprintf(buf, len, "%u", s.rate_hz); break;
    case Param::Proto: snprintf(buf, len, "%s", settings::proto_name(s.proto_mask)); break;
    case Param::Talker: snprintf(buf, len, "%s", s.talker_gp ? "gp" : "gn"); break;
    case Param::Time: {
      char t[32];
      sysclock::format_local(sysclock::now_utc_ms(), t, sizeof t);
      snprintf(buf, len, "%s (%s)", t, sysclock::quality_name(sysclock::quality()));
      break;
    }
    case Param::Tz: snprintf(buf, len, "%s", s.tz); break;
    case Param::StatusPeriod: snprintf(buf, len, "%u", s.status_period_s); break;
    case Param::UsbEcho: snprintf(buf, len, "%s", on_off(s.usb_echo)); break;
    case Param::Bluetooth: snprintf(buf, len, "%s", on_off(s.bt_enabled)); break;
    case Param::Count: buf[0] = 0; break;
  }
}

bool ConsoleBackend::set(Param p, const char *v, char *msg, size_t len) {
  msg[0] = 0;
  double d = 0;
  double lat = 0, lon = 0;
  bool b = false;

  switch (p) {
    case Param::Home:
      if (!vparse::parse_latlon(v, lat, lon)) {
        snprintf(msg, len, "enter lat, lon (for example 50.4501, 30.5234)");
        return false;
      }
      settings::update(kSetLocation, [&](Settings &s) {
        s.home_lat = lat;
        s.home_lon = lon;
      });
      return true;
    case Param::HomeAlt:
      if (!parse_num(v, -400, 9000, d, msg, len)) return false;
      settings::update(kSetLocation, [&](Settings &s) { s.home_alt_m = static_cast<float>(d); });
      return true;
    case Param::Bearing:
      if (!parse_num(v, 0, 360, d, msg, len)) return false;
      settings::update(kSetMotion, [&](Settings &s) { s.line_bearing_deg = static_cast<float>(d); });
      return true;
    case Param::Distance:
      if (!parse_num(v, 10, 100000, d, msg, len)) return false;
      settings::update(kSetMotion, [&](Settings &s) { s.line_distance_m = static_cast<float>(d); });
      return true;
    case Param::SpeedSlow:
      if (!parse_num(v, 0.1, 100, d, msg, len)) return false;
      settings::update(kSetMotion, [&](Settings &s) { s.speed_slow_mps = static_cast<float>(d); });
      return true;
    case Param::SpeedFast:
      if (!parse_num(v, 0.1, 300, d, msg, len)) return false;
      settings::update(kSetMotion, [&](Settings &s) { s.speed_fast_mps = static_cast<float>(d); });
      return true;
    case Param::Accel:
      if (!parse_num(v, 0.1, 20, d, msg, len)) return false;
      settings::update(kSetMotion, [&](Settings &s) { s.accel_mps2 = static_cast<float>(d); });
      return true;
    case Param::Ttff:
      if (!parse_num(v, 5, 600, d, msg, len)) return false;
      settings::update(kSetReceiver, [&](Settings &s) { s.ttff_s = static_cast<uint16_t>(d); });
      return true;
    case Param::Noise:
      if (!parse_num(v, 0, 50, d, msg, len)) return false;
      settings::update(kSetReceiver, [&](Settings &s) { s.noise_m = static_cast<float>(d); });
      return true;
    case Param::SpoofKind: {
      static const char *const kKinds[] = {"jump", "drift"};
      const int i = find_word(v, kKinds, 2);
      if (i < 0) {
        snprintf(msg, len, "enter jump or drift");
        return false;
      }
      settings::update(kSetReceiver, [&](Settings &s) { s.spoof_kind = static_cast<uint8_t>(i); });
      return true;
    }
    case Param::SpoofPoint:
      if (!vparse::parse_latlon(v, lat, lon)) {
        snprintf(msg, len, "enter lat, lon");
        return false;
      }
      settings::update(kSetReceiver, [&](Settings &s) {
        s.spoof_lat = lat;
        s.spoof_lon = lon;
      });
      return true;
    case Param::SpoofDrift:
      if (!parse_num(v, 0.1, 100, d, msg, len)) return false;
      settings::update(kSetReceiver, [&](Settings &s) { s.spoof_drift_mps = static_cast<float>(d); });
      return true;
    case Param::Port: {
      static const char *const kPorts[] = {"uart", "usb", "both"};
      const int i = find_word(v, kPorts, 3);
      if (i < 0) {
        snprintf(msg, len, "enter uart, usb or both");
        return false;
      }
      settings::update(kSetOutput, [&](Settings &s) { s.port = static_cast<uint8_t>(i); });
      if (i != static_cast<int>(OutPort::Uart)) {
        snprintf(msg, len, "USB now sends GPS data. The USB console stops. Use Bluetooth to change it back.");
      }
      return true;
    }
    case Param::Baud: {
      if (!vparse::parse_double(v, d)) {
        snprintf(msg, len, "enter a baud rate");
        return false;
      }
      const uint32_t baud = static_cast<uint32_t>(d);
      static const uint32_t kOk[] = {4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
      bool ok = false;
      for (uint32_t k : kOk) ok |= k == baud;
      if (!ok) {
        snprintf(msg, len, "use 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800 or 921600");
        return false;
      }
      settings::update(kSetOutput, [&](Settings &s) { s.baud = baud; });
      snprintf(msg, len, "The GPS module restarts now. The host config (UBX) is cleared.");
      return true;
    }
    case Param::Rate: {
      if (!vparse::parse_double(v, d) || !(d == 1 || d == 2 || d == 5 || d == 10)) {
        snprintf(msg, len, "use 1, 2, 5 or 10");
        return false;
      }
      settings::update(kSetOutput, [&](Settings &s) { s.rate_hz = static_cast<uint8_t>(d); });
      snprintf(msg, len, "The GPS module restarts now. The host config (UBX) is cleared.");
      return true;
    }
    case Param::Proto: {
      static const char *const kProtos[] = {"nmea", "ubx", "nmea+ubx"};
      const int i = find_word(v, kProtos, 3);
      if (i < 0) {
        snprintf(msg, len, "enter nmea, ubx or nmea+ubx");
        return false;
      }
      const uint8_t mask = i == 0 ? kProtoNmea : (i == 1 ? kProtoUbx : (kProtoNmea | kProtoUbx));
      settings::update(kSetOutput, [&](Settings &s) { s.proto_mask = mask; });
      snprintf(msg, len, "The GPS module restarts now. The host config (UBX) is cleared.");
      return true;
    }
    case Param::Talker: {
      static const char *const kTalkers[] = {"gn", "gp"};
      const int i = find_word(v, kTalkers, 2);
      if (i < 0) {
        snprintf(msg, len, "enter gn or gp");
        return false;
      }
      settings::update(kSetOutput, [&](Settings &s) { s.talker_gp = i == 1; });
      if (i == 1) snprintf(msg, len, "GP: only GPS satellites are shown and used.");
      return true;
    }
    case Param::Time:
      return sysclock::set_from_text(v, msg, len);
    case Param::Tz: {
      char tz[48];
      vparse::trim_copy(v, tz, sizeof tz);
      if (!tz[0] || strlen(v) >= sizeof tz) {
        snprintf(msg, len, "enter a POSIX TZ string (max 47 characters)");
        return false;
      }
      settings::update(kSetTime, [&](Settings &s) { strncpy(s.tz, tz, sizeof s.tz - 1); });
      sysclock::apply_tz(tz);
      return true;
    }
    case Param::StatusPeriod:
      if (!parse_num(v, 0, 3600, d, msg, len)) return false;
      settings::update(kSetConsole, [&](Settings &s) { s.status_period_s = static_cast<uint16_t>(d); });
      return true;
    case Param::UsbEcho:
      if (!vparse::parse_bool(v, b)) {
        snprintf(msg, len, "enter on or off");
        return false;
      }
      settings::update(kSetConsole, [&](Settings &s) { s.usb_echo = b; });
      return true;
    case Param::Bluetooth:
      if (!vparse::parse_bool(v, b)) {
        snprintf(msg, len, "enter on or off");
        return false;
      }
      settings::update(kSetDevice, [&](Settings &s) { s.bt_enabled = b; });
      if (!b) snprintf(msg, len, "Bluetooth is off. Hold BOOT for 5 s to turn it on again.");
      return true;
    case Param::Count:
      break;
  }
  return false;
}

bool ConsoleBackend::run(ui::Action a, ui::Output &out) {
  switch (a) {
    case ui::Action::Defaults:
      settings::reset_to_defaults();
      sysclock::apply_tz(settings::get().tz);
      out.line("All settings are now defaults.");
      return true;
    case ui::Action::Reboot:
      out.line("Reboot...");
      vTaskDelay(pdMS_TO_TICKS(300));
      ESP.restart();
      return true;
    case ui::Action::About: {
      const output::Stats os = output::stats();
      out.printf("FakeGPS, u-blox M8 emulator. Build %s %s\r\n", __DATE__, __TIME__);
      out.printf("Bluetooth name: %s\r\n", bt_device_name());
      out.printf("Uptime %lu s, free heap %lu bytes\r\n", static_cast<unsigned long>(millis() / 1000),
                 static_cast<unsigned long>(ESP.getFreeHeap()));
      out.printf("Touch: baseline %u, now %u (touched when < 70%% of baseline)\r\n", controls::touch_baseline(),
                 controls::touch_value());
      out.printf("GPS port: %lu bytes out, %lu drops, %lu host messages, %lu unknown\r\n",
                 static_cast<unsigned long>(os.bytes_out), static_cast<unsigned long>(os.drops),
                 static_cast<unsigned long>(os.host_msgs), static_cast<unsigned long>(os.unknown));
      out.printf("Event bus drops: %lu\r\n", static_cast<unsigned long>(bus::dropped_count()));
      return true;
    }
  }
  return false;
}

uint8_t ConsoleBackend::mode() { return static_cast<uint8_t>(receiver::mode()); }

void ConsoleBackend::set_mode(uint8_t m) { bus::publish_mode_set(m, EvSource::Console); }

void ConsoleBackend::step_mode(int delta) {
  // Compute here, so that the caller can print the new mode at once.
  const Mode m = mode_step(receiver::mode(), delta);
  bus::publish_mode_set(static_cast<uint8_t>(m), EvSource::Console);
}

bool ConsoleBackend::time_is_exact() { return sysclock::quality() == TimeQuality::Set; }

void ConsoleBackend::status_line(char *buf, size_t len) { status::format_line(buf, len); }

namespace {

struct UnknownCopy {
  ubx::UnknownEntry e[ubx::UnknownLog::kSize];
  int n;
  uint32_t total;
};

void copy_unknown(const ubx::UnknownLog &log, void *ctx) {
  auto *c = static_cast<UnknownCopy *>(ctx);
  c->n = log.size();
  c->total = log.total();
  for (int i = 0; i < c->n; ++i) c->e[i] = log.at(i);
}

}  // namespace

void ConsoleBackend::dump_unknown(ui::Output &out) {
  // Copy first: do not hold the GPS port lock while the console writes.
  auto *c = new UnknownCopy();
  output::with_unknown(copy_unknown, c);
  const uint32_t now = millis();
  out.printf("--- BEGIN UNKNOWN UBX (%d entries, %lu messages) ---\r\n", c->n, static_cast<unsigned long>(c->total));
  for (int i = 0; i < c->n; ++i) {
    const ubx::UnknownEntry &e = c->e[i];
    const unsigned long ago = (now - e.last_ms) / 1000;
    if (e.nmea) {
      char text[sizeof e.head + 1];
      memcpy(text, e.head, e.head_len);
      text[e.head_len] = 0;
      out.printf("NMEA \"%s%s\" x%lu, %lus ago\r\n", text, e.len > e.head_len ? "..." : "",
                 static_cast<unsigned long>(e.count), ago);
      continue;
    }
    const char *name = ubx::msg_name(e.cls, e.id);
    out.printf("UBX %02X-%02X %s len=%u%s x%lu, %lus ago:", e.cls, e.id, name ? name : "?", e.len,
               e.acked ? " (ACK sent)" : "", static_cast<unsigned long>(e.count), ago);
    for (uint8_t k = 0; k < e.head_len; ++k) out.printf(" %02X", e.head[k]);
    out.printf("%s\r\n", e.len > e.head_len ? " ..." : "");
  }
  out.line("--- END UNKNOWN UBX ---");
  delete c;
}

void ConsoleBackend::clear_unknown() { output::clear_unknown(); }
