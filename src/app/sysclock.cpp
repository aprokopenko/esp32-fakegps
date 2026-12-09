#include "sysclock.h"

#include <Preferences.h>
#include <sys/time.h>
#include <time.h>

#include <atomic>

#include "event_bus.h"
#include "gps_time.h"
#include "settings.h"
#include "time_parse.h"

namespace sysclock {

namespace {

constexpr const char *kNs = "fakegps_t";
constexpr uint32_t kSavePeriodMs = 10 * 60 * 1000;

std::atomic<uint8_t> g_quality{static_cast<uint8_t>(TimeQuality::Build)};
uint32_t g_last_save_ms = 0;

// Convert local civil time to UTC with the current TZ.
int64_t local_to_utc_ms(const gpstime::Civil &c) {
  struct tm t {};
  t.tm_year = c.year - 1900;
  t.tm_mon = c.month - 1;
  t.tm_mday = c.day;
  t.tm_hour = c.hour;
  t.tm_min = c.minute;
  t.tm_sec = c.second;
  t.tm_isdst = -1;
  return static_cast<int64_t>(mktime(&t)) * 1000LL + c.ms;
}

int month_from_name(const char *m) {
  static const char *kNames = "JanFebMarAprMayJunJulAugSepOctNovDec";
  for (int i = 0; i < 12; ++i) {
    if (strncmp(kNames + i * 3, m, 3) == 0) return i + 1;
  }
  return 1;
}

// __DATE__ = "Dec  9 2026", __TIME__ = "13:01:02". It is local time of the
// build machine; we use the device TZ, that is close enough.
int64_t build_time_ms() {
  const char *d = __DATE__;
  const char *t = __TIME__;
  gpstime::Civil c{};
  c.month = month_from_name(d);
  c.day = atoi(d + 4);
  c.year = atoi(d + 7);
  c.hour = atoi(t);
  c.minute = atoi(t + 3);
  c.second = atoi(t + 6);
  return local_to_utc_ms(c);
}

void set_system(int64_t ms) {
  struct timeval tv;
  tv.tv_sec = static_cast<time_t>(ms / 1000);
  tv.tv_usec = static_cast<suseconds_t>((ms % 1000) * 1000);
  settimeofday(&tv, nullptr);
}

void save_now() {
  Preferences prefs;
  if (!prefs.begin(kNs, false)) return;
  prefs.putLong64("t", now_utc_ms() / 1000);
  prefs.end();
  g_last_save_ms = millis();
}

}  // namespace

void apply_tz(const char *tz) {
  setenv("TZ", tz, 1);
  tzset();
}

void init() {
  apply_tz(settings::get().tz);
  const int64_t build = build_time_ms();
  int64_t saved_s = 0;
  Preferences prefs;
  if (prefs.begin(kNs, true)) {
    saved_s = prefs.getLong64("t", 0);
    prefs.end();
  }
  if (saved_s * 1000 > build) {
    set_system(saved_s * 1000);
    g_quality = static_cast<uint8_t>(TimeQuality::Approx);
  } else {
    set_system(build);
    g_quality = static_cast<uint8_t>(TimeQuality::Build);
  }
  g_last_save_ms = millis();
}

int64_t now_utc_ms() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return static_cast<int64_t>(tv.tv_sec) * 1000LL + tv.tv_usec / 1000;
}

TimeQuality quality() { return static_cast<TimeQuality>(g_quality.load()); }

const char *quality_name(TimeQuality q) {
  switch (q) {
    case TimeQuality::Build: return "build";
    case TimeQuality::Approx: return "approx";
    case TimeQuality::Set: return "set";
  }
  return "?";
}

void set_utc_ms(int64_t ms, TimeQuality q) {
  set_system(ms);
  g_quality = static_cast<uint8_t>(q);
  if (q == TimeQuality::Set) save_now();
  Event ev{};
  ev.type = EvType::TimeSet;
  ev.time.quality = static_cast<uint8_t>(q);
  bus::publish(ev);
}

bool set_from_text(const char *text, char *err, size_t err_len) {
  const timeparse::Result r = timeparse::parse(text);
  int64_t ms = 0;
  switch (r.kind) {
    case timeparse::Kind::Invalid:
      snprintf(err, err_len, "Bad time. Use: 2025-12-09 14:30[:00], 14:30, unix seconds. Add Z for UTC.");
      return false;
    case timeparse::Kind::Epoch:
      ms = r.epoch_ms;
      break;
    case timeparse::Kind::DateTime:
      ms = r.utc ? gpstime::unix_ms_from_civil(r.civil) : local_to_utc_ms(r.civil);
      break;
    case timeparse::Kind::TimeOnly: {
      // Keep the current date (local or UTC, as the input).
      const int64_t now = now_utc_ms();
      gpstime::Civil c{};
      if (r.utc) {
        c = gpstime::civil_from_unix_ms(now);
      } else {
        const time_t t = static_cast<time_t>(now / 1000);
        struct tm lt {};
        localtime_r(&t, &lt);
        c.year = lt.tm_year + 1900;
        c.month = lt.tm_mon + 1;
        c.day = lt.tm_mday;
      }
      c.hour = r.civil.hour;
      c.minute = r.civil.minute;
      c.second = r.civil.second;
      c.ms = 0;
      ms = r.utc ? gpstime::unix_ms_from_civil(c) : local_to_utc_ms(c);
      break;
    }
  }
  if (ms < 1000LL * 1500000000LL) {  // before 2017
    snprintf(err, err_len, "Time is too old.");
    return false;
  }
  set_utc_ms(ms, TimeQuality::Set);
  return true;
}

void periodic_save() {
  if (quality() == TimeQuality::Build) return;  // nothing useful to keep
  if (millis() - g_last_save_ms >= kSavePeriodMs) save_now();
}

void format_local(int64_t utc_ms, char *buf, size_t len) {
  const time_t t = static_cast<time_t>(utc_ms / 1000);
  struct tm lt {};
  localtime_r(&t, &lt);
  strftime(buf, len, "%Y-%m-%d %H:%M:%S", &lt);
}

void format_utc(int64_t utc_ms, char *buf, size_t len) {
  const gpstime::Civil c = gpstime::civil_from_unix_ms(utc_ms);
  snprintf(buf, len, "%04d-%02d-%02d %02d:%02d:%02dZ", c.year, c.month, c.day, c.hour, c.minute, c.second);
}

}  // namespace sysclock
