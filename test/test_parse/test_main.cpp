// Host tests for the value parser (vparse) and the time parser (timeparse).
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <cstring>

#include "time_parse.h"
#include "value_parse.h"

void setUp() {}
void tearDown() {}

#define ASSERT_NEAR(exp, act, eps, msg)                                                       \
  do {                                                                                        \
    char m_[200];                                                                             \
    const double e_ = (exp), a_ = (act);                                                      \
    snprintf(m_, sizeof m_, "%s (expected %.9g, got %.9g, eps %.3g)", msg, e_, a_, (double)(eps)); \
    TEST_ASSERT_TRUE_MESSAGE(fabs(e_ - a_) <= (eps), m_);                                     \
  } while (0)

// ---- vparse::parse_double ---------------------------------------------------

static void test_parse_double_ok() {
  double v = 0;
  TEST_ASSERT_TRUE(vparse::parse_double("1.5", v));
  ASSERT_NEAR(1.5, v, 1e-12, "1.5");
  TEST_ASSERT_TRUE(vparse::parse_double(" 2 ", v));
  ASSERT_NEAR(2.0, v, 1e-12, "spaces");
  TEST_ASSERT_TRUE(vparse::parse_double("-3e2", v));
  ASSERT_NEAR(-300.0, v, 1e-9, "exponent");
}

static void test_parse_double_fail() {
  double v = 42;
  TEST_ASSERT_FALSE(vparse::parse_double("", v));
  TEST_ASSERT_FALSE(vparse::parse_double("abc", v));
  TEST_ASSERT_FALSE(vparse::parse_double("1.5x", v));
  TEST_ASSERT_FALSE(vparse::parse_double("1 2", v));
  TEST_ASSERT_FALSE(vparse::parse_double(nullptr, v));
  // The output stays the same after a failure.
  ASSERT_NEAR(42.0, v, 0.0, "out not changed");
}

// ---- vparse::parse_range ----------------------------------------------------

static void test_parse_range() {
  double v = 0;
  TEST_ASSERT_TRUE(vparse::parse_range("5", 0, 10, v));
  ASSERT_NEAR(5.0, v, 1e-12, "inside");
  TEST_ASSERT_TRUE(vparse::parse_range("0", 0, 10, v));
  ASSERT_NEAR(0.0, v, 1e-12, "low edge");
  TEST_ASSERT_TRUE(vparse::parse_range("10", 0, 10, v));
  ASSERT_NEAR(10.0, v, 1e-12, "high edge");
  TEST_ASSERT_FALSE(vparse::parse_range("-0.001", 0, 10, v));
  TEST_ASSERT_FALSE(vparse::parse_range("10.001", 0, 10, v));
  TEST_ASSERT_FALSE(vparse::parse_range("abc", 0, 10, v));
}

// ---- vparse::parse_latlon ---------------------------------------------------

static void test_parse_latlon_ok() {
  double lat = 0, lon = 0;
  TEST_ASSERT_TRUE(vparse::parse_latlon("50.4501, 30.5234", lat, lon));
  ASSERT_NEAR(50.4501, lat, 1e-9, "lat comma+space");
  ASSERT_NEAR(30.5234, lon, 1e-9, "lon comma+space");

  TEST_ASSERT_TRUE(vparse::parse_latlon("50.4501,30.5234", lat, lon));
  ASSERT_NEAR(50.4501, lat, 1e-9, "lat comma");
  ASSERT_NEAR(30.5234, lon, 1e-9, "lon comma");

  TEST_ASSERT_TRUE(vparse::parse_latlon("50.4501 30.5234", lat, lon));
  ASSERT_NEAR(50.4501, lat, 1e-9, "lat space");
  ASSERT_NEAR(30.5234, lon, 1e-9, "lon space");

  TEST_ASSERT_TRUE(vparse::parse_latlon("  -33.9, 151.2 ", lat, lon));
  ASSERT_NEAR(-33.9, lat, 1e-9, "lat south");
  ASSERT_NEAR(151.2, lon, 1e-9, "lon east");
}

static void test_parse_latlon_edges() {
  double lat = 0, lon = 0;
  TEST_ASSERT_TRUE(vparse::parse_latlon("90, 180", lat, lon));
  TEST_ASSERT_TRUE(vparse::parse_latlon("-90, -180", lat, lon));
}

static void test_parse_latlon_fail() {
  double lat = 0, lon = 0;
  TEST_ASSERT_FALSE(vparse::parse_latlon("91,0", lat, lon));
  TEST_ASSERT_FALSE(vparse::parse_latlon("0,181", lat, lon));
  TEST_ASSERT_FALSE(vparse::parse_latlon("50.1", lat, lon));
  TEST_ASSERT_FALSE(vparse::parse_latlon("abc", lat, lon));
  TEST_ASSERT_FALSE(vparse::parse_latlon("", lat, lon));
  TEST_ASSERT_FALSE(vparse::parse_latlon(nullptr, lat, lon));
}

static void test_parse_latlon_rest() {
  double lat = 0, lon = 0;
  const char *rest = nullptr;
  const char *text = "50.1, 30.2 180";
  TEST_ASSERT_TRUE(vparse::parse_latlon(text, lat, lon, &rest));
  ASSERT_NEAR(50.1, lat, 1e-9, "lat");
  ASSERT_NEAR(30.2, lon, 1e-9, "lon");
  TEST_ASSERT_NOT_NULL(rest);
  TEST_ASSERT_EQUAL_STRING("180", rest);

  // No text after the pair: rest is nullptr.
  rest = text;
  TEST_ASSERT_TRUE(vparse::parse_latlon("50.1, 30.2  ", lat, lon, &rest));
  TEST_ASSERT_NULL(rest);

  // Without the rest argument, extra text is an error.
  TEST_ASSERT_FALSE(vparse::parse_latlon(text, lat, lon));
}

// ---- vparse::parse_bool -----------------------------------------------------

static void test_parse_bool_true() {
  const char *words[] = {"on", "yes", "y", "1", "true", "ON", "Yes", "TRUE", " y "};
  for (const char *w : words) {
    bool v = false;
    TEST_ASSERT_TRUE_MESSAGE(vparse::parse_bool(w, v), w);
    TEST_ASSERT_TRUE_MESSAGE(v, w);
  }
}

static void test_parse_bool_false() {
  const char *words[] = {"off", "no", "n", "0", "false", "OFF", "No", "FALSE", " n "};
  for (const char *w : words) {
    bool v = true;
    TEST_ASSERT_TRUE_MESSAGE(vparse::parse_bool(w, v), w);
    TEST_ASSERT_FALSE_MESSAGE(v, w);
  }
}

static void test_parse_bool_invalid() {
  bool v = false;
  TEST_ASSERT_FALSE(vparse::parse_bool("maybe", v));
  TEST_ASSERT_FALSE(vparse::parse_bool("", v));
  TEST_ASSERT_FALSE(vparse::parse_bool("2", v));
}

// ---- vparse::equals_ci, trim_copy -------------------------------------------

static void test_equals_ci() {
  TEST_ASSERT_TRUE(vparse::equals_ci("abc", "ABC"));
  TEST_ASSERT_TRUE(vparse::equals_ci("", ""));
  TEST_ASSERT_TRUE(vparse::equals_ci("NMEA+ubx", "nmea+UBX"));
  TEST_ASSERT_FALSE(vparse::equals_ci("abc", "abd"));
  TEST_ASSERT_FALSE(vparse::equals_ci("abc", "ab"));
  TEST_ASSERT_FALSE(vparse::equals_ci("ab", "abc"));
  TEST_ASSERT_FALSE(vparse::equals_ci(nullptr, "abc"));
}

static void test_trim_copy() {
  char out[32];
  vparse::trim_copy("  hello world \t\r\n", out, sizeof out);
  TEST_ASSERT_EQUAL_STRING("hello world", out);
  vparse::trim_copy("abc", out, sizeof out);
  TEST_ASSERT_EQUAL_STRING("abc", out);
  vparse::trim_copy("   ", out, sizeof out);
  TEST_ASSERT_EQUAL_STRING("", out);
  vparse::trim_copy(nullptr, out, sizeof out);
  TEST_ASSERT_EQUAL_STRING("", out);
}

static void test_trim_copy_truncates() {
  char out[4];
  vparse::trim_copy("  abcdef  ", out, sizeof out);
  TEST_ASSERT_EQUAL_STRING("abc", out);

  // The guard bytes after the buffer must stay unchanged.
  char buf[8];
  memset(buf, 'X', sizeof buf);
  vparse::trim_copy("abcdefghij", buf, 4);
  TEST_ASSERT_EQUAL_STRING("abc", buf);
  TEST_ASSERT_EQUAL_CHAR('X', buf[4]);

  // A buffer of length 1 holds only the end of string.
  char one[1] = {'Z'};
  vparse::trim_copy("abc", one, 1);
  TEST_ASSERT_EQUAL_CHAR(0, one[0]);
}

// ---- timeparse::parse: epoch ------------------------------------------------

static void test_time_epoch_seconds() {
  const timeparse::Result r = timeparse::parse("1765280000");
  TEST_ASSERT_EQUAL(static_cast<int>(timeparse::Kind::Epoch), static_cast<int>(r.kind));
  TEST_ASSERT_EQUAL_INT64(1765280000000LL, r.epoch_ms);
  TEST_ASSERT_TRUE(r.utc);
}

static void test_time_epoch_milliseconds() {
  const timeparse::Result r = timeparse::parse("1765280000123");
  TEST_ASSERT_EQUAL(static_cast<int>(timeparse::Kind::Epoch), static_cast<int>(r.kind));
  TEST_ASSERT_EQUAL_INT64(1765280000123LL, r.epoch_ms);
  TEST_ASSERT_TRUE(r.utc);
}

static void test_time_epoch_spaces() {
  const timeparse::Result r = timeparse::parse("  1765280000  ");
  TEST_ASSERT_EQUAL(static_cast<int>(timeparse::Kind::Epoch), static_cast<int>(r.kind));
  TEST_ASSERT_EQUAL_INT64(1765280000000LL, r.epoch_ms);
}

static void test_time_epoch_too_short() {
  const timeparse::Result r = timeparse::parse("12345678");
  TEST_ASSERT_EQUAL(static_cast<int>(timeparse::Kind::Invalid), static_cast<int>(r.kind));
}

// ---- timeparse::parse: date and time ----------------------------------------

static void check_datetime(const char *text, int y, int mo, int d, int h, int mi, int s, bool utc) {
  const timeparse::Result r = timeparse::parse(text);
  TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(timeparse::Kind::DateTime), static_cast<int>(r.kind), text);
  TEST_ASSERT_EQUAL_MESSAGE(y, r.civil.year, text);
  TEST_ASSERT_EQUAL_MESSAGE(mo, r.civil.month, text);
  TEST_ASSERT_EQUAL_MESSAGE(d, r.civil.day, text);
  TEST_ASSERT_EQUAL_MESSAGE(h, r.civil.hour, text);
  TEST_ASSERT_EQUAL_MESSAGE(mi, r.civil.minute, text);
  TEST_ASSERT_EQUAL_MESSAGE(s, r.civil.second, text);
  TEST_ASSERT_EQUAL_MESSAGE(0, r.civil.ms, text);
  TEST_ASSERT_EQUAL_MESSAGE(utc ? 1 : 0, r.utc ? 1 : 0, text);
}

static void test_time_datetime_minutes() { check_datetime("2025-12-09 14:30", 2025, 12, 9, 14, 30, 0, false); }

static void test_time_datetime_seconds() { check_datetime("2025-12-09 14:30:05", 2025, 12, 9, 14, 30, 5, false); }

static void test_time_datetime_iso_z() { check_datetime("2025-12-09T14:30:05Z", 2025, 12, 9, 14, 30, 5, true); }

static void test_time_datetime_utc_suffix() {
  check_datetime("2025-12-09 14:30 utc", 2025, 12, 9, 14, 30, 0, true);
  check_datetime("2025-12-09 14:30 UTC", 2025, 12, 9, 14, 30, 0, true);
}

static void test_time_datetime_short_fields() { check_datetime("2025-1-9 4:05", 2025, 1, 9, 4, 5, 0, false); }

static void test_time_datetime_leap_day() {
  check_datetime("2024-02-29 10:00", 2024, 2, 29, 10, 0, 0, false);
}

// ---- timeparse::parse: time only --------------------------------------------

static void check_time_only(const char *text, int h, int mi, int s, bool utc) {
  const timeparse::Result r = timeparse::parse(text);
  TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(timeparse::Kind::TimeOnly), static_cast<int>(r.kind), text);
  TEST_ASSERT_EQUAL_MESSAGE(h, r.civil.hour, text);
  TEST_ASSERT_EQUAL_MESSAGE(mi, r.civil.minute, text);
  TEST_ASSERT_EQUAL_MESSAGE(s, r.civil.second, text);
  TEST_ASSERT_EQUAL_MESSAGE(0, r.civil.year, text);
  TEST_ASSERT_EQUAL_MESSAGE(utc ? 1 : 0, r.utc ? 1 : 0, text);
}

static void test_time_only() {
  check_time_only("14:30", 14, 30, 0, false);
  check_time_only("9:05:07", 9, 5, 7, false);
  check_time_only("14:30Z", 14, 30, 0, true);
  check_time_only("14:30 utc", 14, 30, 0, true);
  check_time_only("23:59:59", 23, 59, 59, false);
  check_time_only("0:00", 0, 0, 0, false);
}

// ---- timeparse::parse: invalid ----------------------------------------------

static void check_invalid(const char *text) {
  const timeparse::Result r = timeparse::parse(text);
  TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(timeparse::Kind::Invalid), static_cast<int>(r.kind), text);
}

static void test_time_invalid() {
  check_invalid("2025-13-01 10:00");  // month 13
  check_invalid("2025-02-30 10:00");  // day 30 in February
  check_invalid("2023-02-29 10:00");  // not a leap year
  check_invalid("2025-00-10 10:00");  // month 0
  check_invalid("2025-12-00 10:00");  // day 0
  check_invalid("24:00");
  check_invalid("12:60");
  check_invalid("12:30 xyz");
  check_invalid("1979-01-01 00:00");  // before 1980
  check_invalid("2025-12-09");        // no time
  check_invalid("");
  check_invalid("   ");
  check_invalid("hello");
  check_invalid("12345678");
  check_invalid(nullptr);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_parse_double_ok);
  RUN_TEST(test_parse_double_fail);
  RUN_TEST(test_parse_range);
  RUN_TEST(test_parse_latlon_ok);
  RUN_TEST(test_parse_latlon_edges);
  RUN_TEST(test_parse_latlon_fail);
  RUN_TEST(test_parse_latlon_rest);
  RUN_TEST(test_parse_bool_true);
  RUN_TEST(test_parse_bool_false);
  RUN_TEST(test_parse_bool_invalid);
  RUN_TEST(test_equals_ci);
  RUN_TEST(test_trim_copy);
  RUN_TEST(test_trim_copy_truncates);

  RUN_TEST(test_time_epoch_seconds);
  RUN_TEST(test_time_epoch_milliseconds);
  RUN_TEST(test_time_epoch_spaces);
  RUN_TEST(test_time_epoch_too_short);
  RUN_TEST(test_time_datetime_minutes);
  RUN_TEST(test_time_datetime_seconds);
  RUN_TEST(test_time_datetime_iso_z);
  RUN_TEST(test_time_datetime_utc_suffix);
  RUN_TEST(test_time_datetime_short_fields);
  RUN_TEST(test_time_datetime_leap_day);
  RUN_TEST(test_time_only);
  RUN_TEST(test_time_invalid);
  return UNITY_END();
}
