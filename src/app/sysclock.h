#pragma once
// System time for the fake receiver. Sources:
//   Set    - a script or a person set the time
//   Approx - last saved time from NVS after a reboot (it is behind)
//   Build  - firmware build time (fallback)
#include <Arduino.h>

enum class TimeQuality : uint8_t { Build = 0, Approx = 1, Set = 2 };

namespace sysclock {

void init();  // after settings::init()

int64_t now_utc_ms();
TimeQuality quality();
const char *quality_name(TimeQuality q);

// Set UTC time. Publishes EvType::TimeSet.
void set_utc_ms(int64_t ms, TimeQuality q = TimeQuality::Set);

// Parse and set time from text (see time_parse.h for formats). Local time
// uses the TZ from settings. On error writes a message to err.
bool set_from_text(const char *text, char *err, size_t err_len);

// Apply a new POSIX TZ string.
void apply_tz(const char *tz);

// Save the time to NVS from time to time. Call it often; it saves at most
// once per 10 minutes.
void periodic_save();

// "2025-12-09 13:33:20" in local time and "11:33:20Z" in UTC.
void format_local(int64_t utc_ms, char *buf, size_t len);
void format_utc(int64_t utc_ms, char *buf, size_t len);

}  // namespace sysclock
