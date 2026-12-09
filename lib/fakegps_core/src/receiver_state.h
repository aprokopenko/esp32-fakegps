#pragma once
// Snapshot of the fake GPS receiver at one navigation epoch.
// The receiver model writes it. The NMEA and UBX encoders read it.
#include <cstdint>

enum class FixType : uint8_t {
  None = 0,
  Fix2D = 2,
  Fix3D = 3,
};

enum class Gnss : uint8_t {
  Gps = 0,      // UBX gnssId 0
  Galileo = 2,  // UBX gnssId 2
  Glonass = 6,  // UBX gnssId 6
};

struct SatInfo {
  Gnss gnss;
  uint8_t svid;     // number inside its system: GPS 1..32, GLONASS 1..24, Galileo 1..36
  int8_t elev_deg;  // -90..90
  uint16_t azim_deg;
  uint8_t cno;      // dBHz, 0 = not tracked
  bool used;        // used in the navigation solution
};

constexpr int kMaxSats = 24;

struct ReceiverState {
  bool output_enabled = false;  // false: the receiver sends nothing (Silent)

  // Time
  int64_t utc_ms = 0;           // unix milliseconds, UTC
  bool time_valid = false;
  uint32_t uptime_ms = 0;       // time since receiver start (UBX msss)
  uint32_t ttff_ms = 0;         // time to first fix, 0 = no fix yet

  // Solution
  FixType fix = FixType::None;
  double lat = 0;               // degrees
  double lon = 0;               // degrees
  float alt_msl_m = 0;
  float geoid_sep_m = 0;        // ellipsoid height = alt_msl_m + geoid_sep_m
  float speed_mps = 0;          // ground speed
  float course_deg = 0;         // course over ground
  float vel_n_mps = 0;
  float vel_e_mps = 0;
  float vel_d_mps = 0;
  float hdop = 99.99f;
  float vdop = 99.99f;
  float pdop = 99.99f;
  float h_acc_m = 9999.0f;
  float v_acc_m = 9999.0f;
  float s_acc_mps = 99.0f;
  uint8_t num_used = 0;

  // Interference indicators
  uint8_t jam_ind = 0;          // 0..255, UBX MON-HW jamInd
  bool spoofed = false;         // position is fake (for status only)

  // Satellites in view
  uint8_t num_sats = 0;
  SatInfo sats[kMaxSats] = {};

  bool has_fix() const { return fix != FixType::None; }
};
