#include "gps_time.h"

namespace gpstime {

namespace {

// Algorithms from Howard Hinnant, "chrono-Compatible Low-Level Date Algorithms".
int64_t days_from_civil(int64_t y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

void civil_from_days(int64_t z, int &y, int &m, int &d) {
  z += 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = static_cast<unsigned>(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const int64_t yy = static_cast<int64_t>(yoe) + era * 400;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  d = static_cast<int>(doy - (153 * mp + 2) / 5 + 1);
  m = static_cast<int>(mp < 10 ? mp + 3 : mp - 9);
  y = static_cast<int>(yy + (m <= 2));
}

int64_t floor_div(int64_t a, int64_t b) {
  int64_t q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
  return q;
}

}  // namespace

Civil civil_from_unix_ms(int64_t unix_ms) {
  Civil c{};
  const int64_t days = floor_div(unix_ms, 86400000LL);
  int64_t rem = unix_ms - days * 86400000LL;
  civil_from_days(days, c.year, c.month, c.day);
  c.hour = static_cast<int>(rem / 3600000);
  rem %= 3600000;
  c.minute = static_cast<int>(rem / 60000);
  rem %= 60000;
  c.second = static_cast<int>(rem / 1000);
  c.ms = static_cast<int>(rem % 1000);
  return c;
}

int64_t unix_ms_from_civil(const Civil &c) {
  const int64_t days = days_from_civil(c.year, static_cast<unsigned>(c.month), static_cast<unsigned>(c.day));
  return ((days * 24 + c.hour) * 60 + c.minute) * 60000LL + c.second * 1000LL + c.ms;
}

GpsWeekTow gps_from_unix_ms(int64_t unix_ms) {
  const int64_t gps_ms = unix_ms + kLeapSeconds * 1000LL - kGpsEpochUnixS * 1000LL;
  const int64_t week_ms = kSecondsPerWeek * 1000LL;
  const int64_t week = floor_div(gps_ms, week_ms);
  GpsWeekTow r{};
  r.week = static_cast<uint16_t>(week);
  r.tow_ms = static_cast<uint32_t>(gps_ms - week * week_ms);
  return r;
}

}  // namespace gpstime
