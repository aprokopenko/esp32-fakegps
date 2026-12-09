#pragma once
// Parse values that a person types in the console.
#include <cstddef>

namespace vparse {

// Number with optional spaces around. No other text is allowed.
bool parse_double(const char *text, double &out);

// Number in [lo, hi].
bool parse_range(const char *text, double lo, double hi, double &out);

// "50.4501, 30.5234", "50.4501,30.5234" or "50.4501 30.5234" (as Google Maps
// copies it). Checks the ranges. Text after the second number is returned in
// rest (or nullptr if there is none).
bool parse_latlon(const char *text, double &lat, double &lon, const char **rest = nullptr);

// on/off, yes/no, 1/0, true/false
bool parse_bool(const char *text, bool &out);

// Case-insensitive compare of two words.
bool equals_ci(const char *a, const char *b);

// Copy of text without spaces at the start and the end.
void trim_copy(const char *text, char *out, size_t len);

}  // namespace vparse
