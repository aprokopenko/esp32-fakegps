#include "settings.h"

#include <Preferences.h>
#include <freertos/semphr.h>

#include "config.h"
#include "event_bus.h"

namespace settings {

namespace {

// Change this when the Settings layout changes. Old data is then ignored.
constexpr uint32_t kVersion = 1;
constexpr const char *kNs = "fakegps";

struct Stored {
  uint32_t version;
  uint32_t size;
  Settings s;
};

Settings g_settings;
SemaphoreHandle_t g_mutex = nullptr;

void save_locked() {
  Preferences prefs;
  if (!prefs.begin(kNs, false)) return;
  Stored st{kVersion, sizeof(Settings), g_settings};
  prefs.putBytes("cfg", &st, sizeof st);
  prefs.end();
}

}  // namespace

void defaults(Settings &s) {
  memset(&s, 0, sizeof s);
  s.home_lat = DEFAULT_HOME_LAT;
  s.home_lon = DEFAULT_HOME_LON;
  s.home_alt_m = DEFAULT_HOME_ALT_M;
  s.line_bearing_deg = DEFAULT_LINE_BEARING_DEG;
  s.line_distance_m = DEFAULT_LINE_DISTANCE_M;
  s.speed_slow_mps = DEFAULT_SPEED_SLOW_MPS;
  s.speed_fast_mps = DEFAULT_SPEED_FAST_MPS;
  s.accel_mps2 = DEFAULT_ACCEL_MPS2;
  s.ttff_s = DEFAULT_TTFF_S;
  s.noise_m = DEFAULT_NOISE_M;
  s.spoof_kind = static_cast<uint8_t>(SpoofKind::Jump);
  s.spoof_lat = DEFAULT_SPOOF_LAT;
  s.spoof_lon = DEFAULT_SPOOF_LON;
  s.spoof_drift_mps = DEFAULT_SPOOF_DRIFT_MPS;
  s.port = static_cast<uint8_t>(OutPort::Uart);
  s.baud = DEFAULT_GPS_BAUD;
  s.rate_hz = DEFAULT_NAV_RATE_HZ;
  s.proto_mask = kProtoNmea;
  s.talker_gp = false;
  strncpy(s.tz, DEFAULT_TZ, sizeof s.tz - 1);
  s.status_period_s = DEFAULT_STATUS_PERIOD_S;
  s.usb_echo = true;
  s.bt_enabled = true;
  s.last_mode = static_cast<uint8_t>(Mode::NoFix);
}

void init() {
  g_mutex = xSemaphoreCreateMutex();
  defaults(g_settings);

  Preferences prefs;
  if (prefs.begin(kNs, true)) {
    Stored st;
    const size_t n = prefs.getBytes("cfg", &st, sizeof st);
    if (n == sizeof st && st.version == kVersion && st.size == sizeof(Settings)) {
      g_settings = st.s;
      g_settings.tz[sizeof g_settings.tz - 1] = 0;
      if (!mode_is_valid(g_settings.last_mode)) g_settings.last_mode = static_cast<uint8_t>(Mode::NoFix);
    }
    prefs.end();
  }
}

Settings get() {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  Settings s = g_settings;
  xSemaphoreGive(g_mutex);
  return s;
}

void lock() { xSemaphoreTake(g_mutex, portMAX_DELAY); }

Settings &locked_ref() { return g_settings; }

void unlock_save_publish(uint32_t groups) {
  save_locked();
  xSemaphoreGive(g_mutex);
  Event ev{};
  ev.type = EvType::SettingsChanged;
  ev.settings.groups = groups;
  bus::publish(ev);
}

void reset_to_defaults() {
  lock();
  defaults(g_settings);
  unlock_save_publish(kSetAll);
}

ModelParams model_params(const Settings &s) {
  ModelParams p;
  p.home = geo::LatLon{s.home_lat, s.home_lon};
  p.home_alt_m = s.home_alt_m;
  p.line_bearing_deg = s.line_bearing_deg;
  p.line_distance_m = s.line_distance_m;
  p.speed_slow_mps = s.speed_slow_mps;
  p.speed_fast_mps = s.speed_fast_mps;
  p.accel_mps2 = s.accel_mps2;
  p.ttff_s = s.ttff_s;
  p.noise_m = s.noise_m;
  p.spoof_kind = static_cast<SpoofKind>(s.spoof_kind);
  p.spoof_point = geo::LatLon{s.spoof_lat, s.spoof_lon};
  p.spoof_drift_mps = s.spoof_drift_mps;
  p.gps_only = s.talker_gp;
  return p;
}

const char *port_name(uint8_t port) {
  switch (static_cast<OutPort>(port)) {
    case OutPort::Uart: return "uart";
    case OutPort::Usb: return "usb";
    case OutPort::Both: return "both";
  }
  return "?";
}

const char *proto_name(uint8_t mask) {
  switch (mask & (kProtoNmea | kProtoUbx)) {
    case kProtoNmea: return "nmea";
    case kProtoUbx: return "ubx";
    case kProtoNmea | kProtoUbx: return "nmea+ubx";
  }
  return "none";
}

}  // namespace settings
