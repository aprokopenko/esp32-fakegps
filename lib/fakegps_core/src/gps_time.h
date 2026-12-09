#pragma once
// UTC and GPS time conversions.
#include <cstdint>

namespace gpstime {

constexpr int kLeapSeconds = 18;                 // GPS - UTC since 2017-01-01
constexpr int64_t kGpsEpochUnixS = 315964800;    // 1980-01-06 00:00:00 UTC
constexpr int64_t kSecondsPerWeek = 7 * 24 * 3600;

struct Civil {
  int year;
  int month;   // 1..12
  int day;     // 1..31
  int hour;
  int minute;
  int second;
  int ms;
};

// Unix milliseconds -> civil UTC date and time.
Civil civil_from_unix_ms(int64_t unix_ms);

// Civil UTC date and time -> unix milliseconds. No range check.
int64_t unix_ms_from_civil(const Civil &c);

struct GpsWeekTow {
  uint16_t week;
  uint32_t tow_ms;  // time of week
};

GpsWeekTow gps_from_unix_ms(int64_t unix_ms);

}  // namespace gpstime
