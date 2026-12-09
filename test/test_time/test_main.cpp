// Host tests for gps_time.h (UTC civil time and GPS week/TOW).
#include <unity.h>

#include <cstdint>

#include "gps_time.h"

void setUp() {}
void tearDown() {}

using gpstime::Civil;

static void expect_civil(const Civil &c, int y, int mo, int d, int h, int mi, int s, int ms) {
  TEST_ASSERT_EQUAL_INT_MESSAGE(y, c.year, "year");
  TEST_ASSERT_EQUAL_INT_MESSAGE(mo, c.month, "month");
  TEST_ASSERT_EQUAL_INT_MESSAGE(d, c.day, "day");
  TEST_ASSERT_EQUAL_INT_MESSAGE(h, c.hour, "hour");
  TEST_ASSERT_EQUAL_INT_MESSAGE(mi, c.minute, "minute");
  TEST_ASSERT_EQUAL_INT_MESSAGE(s, c.second, "second");
  TEST_ASSERT_EQUAL_INT_MESSAGE(ms, c.ms, "millisecond");
}

void test_civil_unix_epoch() {
  expect_civil(gpstime::civil_from_unix_ms(0), 1970, 1, 1, 0, 0, 0, 0);
}

void test_civil_known_date() {
  expect_civil(gpstime::civil_from_unix_ms(1765280000000LL), 2025, 12, 9, 11, 33, 20, 0);
}

void test_civil_keeps_ms() {
  expect_civil(gpstime::civil_from_unix_ms(1765280000123LL), 2025, 12, 9, 11, 33, 20, 123);
  expect_civil(gpstime::civil_from_unix_ms(999), 1970, 1, 1, 0, 0, 0, 999);
}

void test_civil_before_epoch() {
  // One millisecond before the unix epoch.
  expect_civil(gpstime::civil_from_unix_ms(-1), 1969, 12, 31, 23, 59, 59, 999);
}

void test_leap_day_round_trip() {
  const Civil c{2024, 2, 29, 12, 0, 0, 0};
  const int64_t ms = gpstime::unix_ms_from_civil(c);
  TEST_ASSERT_TRUE_MESSAGE(ms == 1709208000000LL, "2024-02-29 12:00:00 UTC is 1709208000 s");
  expect_civil(gpstime::civil_from_unix_ms(ms), 2024, 2, 29, 12, 0, 0, 0);
  // One day later is 1 March.
  expect_civil(gpstime::civil_from_unix_ms(ms + 86400000LL), 2024, 3, 1, 12, 0, 0, 0);
}

void test_round_trip_with_ms() {
  const Civil c{2031, 7, 15, 23, 59, 58, 987};
  const Civil r = gpstime::civil_from_unix_ms(gpstime::unix_ms_from_civil(c));
  expect_civil(r, 2031, 7, 15, 23, 59, 58, 987);
}

void test_year_boundary() {
  expect_civil(gpstime::civil_from_unix_ms(gpstime::unix_ms_from_civil(Civil{1999, 12, 31, 23, 59, 59, 999}) + 1),
               2000, 1, 1, 0, 0, 0, 0);
}

void test_gps_epoch() {
  // The GPS epoch (1980-01-06 00:00:00 UTC) is 18 s ahead of UTC today.
  // So 18 s before the epoch in unix time is week 0, TOW 0.
  const gpstime::GpsWeekTow t = gpstime::gps_from_unix_ms(315964800000LL - 18000LL);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, t.week, "week at GPS epoch");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, t.tow_ms, "TOW at GPS epoch");
}

void test_gps_one_ms_after_epoch() {
  const gpstime::GpsWeekTow t = gpstime::gps_from_unix_ms(315964800000LL - 18000LL + 1);
  TEST_ASSERT_EQUAL_UINT16(0, t.week);
  TEST_ASSERT_EQUAL_UINT32(1, t.tow_ms);
}

void test_gps_week_rollover() {
  // Exactly one week after the epoch: week 1, TOW 0.
  const gpstime::GpsWeekTow t = gpstime::gps_from_unix_ms(315964800000LL - 18000LL + 604800000LL);
  TEST_ASSERT_EQUAL_UINT16(1, t.week);
  TEST_ASSERT_EQUAL_UINT32(0, t.tow_ms);
  // One ms earlier is the last ms of week 0.
  const gpstime::GpsWeekTow u = gpstime::gps_from_unix_ms(315964800000LL - 18000LL + 604800000LL - 1);
  TEST_ASSERT_EQUAL_UINT16(0, u.week);
  TEST_ASSERT_EQUAL_UINT32(604799999u, u.tow_ms);
}

void test_gps_known_date() {
  // UTC 2025-12-09 11:33:20 = unix 1765280000 s.
  // GPS time = UTC + 18 s = 1765280018 s.
  // Seconds since GPS epoch = 1765280018 - 315964800 = 1449315218 s.
  // Week = 1449315218 / 604800 = 2396 (rest 214418 s).
  // TOW = 214418 s = 214418000 ms (Tuesday 11:33:38 GPS time).
  const gpstime::GpsWeekTow t = gpstime::gps_from_unix_ms(1765280000000LL);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(2396, t.week, "week for 2025-12-09");
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(214418000u, t.tow_ms, "TOW for 2025-12-09 11:33:20 UTC");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_civil_unix_epoch);
  RUN_TEST(test_civil_known_date);
  RUN_TEST(test_civil_keeps_ms);
  RUN_TEST(test_civil_before_epoch);
  RUN_TEST(test_leap_day_round_trip);
  RUN_TEST(test_round_trip_with_ms);
  RUN_TEST(test_year_boundary);
  RUN_TEST(test_gps_epoch);
  RUN_TEST(test_gps_one_ms_after_epoch);
  RUN_TEST(test_gps_week_rollover);
  RUN_TEST(test_gps_known_date);
  return UNITY_END();
}
