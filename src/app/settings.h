#pragma once
// User settings. They are kept in NVS and survive a reboot.
#include <Arduino.h>

#include "receiver_model.h"

enum ProtoMask : uint8_t {
  kProtoNmea = 1 << 0,
  kProtoUbx = 1 << 1,
};

// Groups for EvType::SettingsChanged.
enum SettingsGroup : uint32_t {
  kSetLocation = 1 << 0,
  kSetMotion = 1 << 1,
  kSetReceiver = 1 << 2,
  kSetOutput = 1 << 3,
  kSetTime = 1 << 4,
  kSetConsole = 1 << 5,
  kSetDevice = 1 << 6,
  kSetAll = 0xFFFFFFFF,
};

struct Settings {
  // Location
  double home_lat;
  double home_lon;
  float home_alt_m;

  // Motion (line)
  float line_bearing_deg;
  float line_distance_m;
  float speed_slow_mps;
  float speed_fast_mps;
  float accel_mps2;

  // Receiver behavior
  uint16_t ttff_s;
  float noise_m;
  uint8_t spoof_kind;  // SpoofKind
  double spoof_lat;
  double spoof_lon;
  float spoof_drift_mps;

  // GPS output on UART2: the "factory default" of the emulated module.
  uint32_t baud;
  uint8_t rate_hz;
  uint8_t proto_mask;  // ProtoMask
  bool talker_gp;      // true: GPS only and "GP" talker

  // Time
  char tz[48];         // POSIX TZ string for manual time input

  // Console
  uint16_t status_period_s;  // 0 = no periodic status line
  bool usb_echo;

  // Device
  bool bt_enabled;
  uint8_t last_mode;   // Mode
};

namespace settings {

void init();                 // load from NVS or use defaults
Settings get();              // copy
void defaults(Settings &s);  // fill with defaults from config.h

// Change settings under a lock, save them and publish SettingsChanged.
// Example: settings::update(kSetMotion, [](Settings &s) { s.speed_slow_mps = 2; });
template <typename F>
void update(uint32_t groups, F &&fn);

// Low-level helpers used by update().
void lock();
Settings &locked_ref();
void unlock_save_publish(uint32_t groups);

void reset_to_defaults();

// Model parameters from settings.
ModelParams model_params(const Settings &s);

const char *proto_name(uint8_t mask);

}  // namespace settings

template <typename F>
void settings::update(uint32_t groups, F &&fn) {
  lock();
  fn(locked_ref());
  unlock_save_publish(groups);
}
