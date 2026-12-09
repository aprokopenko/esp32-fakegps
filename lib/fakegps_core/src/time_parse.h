#pragma once
// Parse a time value that a person or a script types.
//
// Accepted formats:
//   1765280000            unix seconds (UTC)
//   1765280000123         unix milliseconds (UTC), 13 digits
//   2025-12-09 11:33:20   date and time (seconds are optional)
//   2025-12-09T11:33:20Z  ISO 8601
//   11:33  or 11:33:20    time only (the caller keeps the current date)
// A "Z" or " utc" suffix means UTC. Without it the value is local time.
#include <cstdint>

#include "gps_time.h"

namespace timeparse {

enum class Kind : uint8_t { Invalid, Epoch, DateTime, TimeOnly };

struct Result {
  Kind kind = Kind::Invalid;
  int64_t epoch_ms = 0;    // Kind::Epoch
  gpstime::Civil civil{};  // Kind::DateTime and Kind::TimeOnly (date = 0 for TimeOnly)
  bool utc = false;        // a suffix "Z" or "utc" was found (Epoch is always UTC)
};

Result parse(const char *text);

}  // namespace timeparse
