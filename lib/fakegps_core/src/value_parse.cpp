#include "value_parse.h"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace vparse {

namespace {

const char *skip_ws(const char *p) {
  while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
  return p;
}

// Read one number at p. Moves p after it.
bool read_number(const char *&p, double &out) {
  p = skip_ws(p);
  char *end = nullptr;
  const double v = std::strtod(p, &end);
  if (end == p || !std::isfinite(v)) return false;
  p = end;
  out = v;
  return true;
}

}  // namespace

bool parse_double(const char *text, double &out) {
  if (!text) return false;
  const char *p = text;
  double v;
  if (!read_number(p, v)) return false;
  if (*skip_ws(p) != 0) return false;
  out = v;
  return true;
}

bool parse_range(const char *text, double lo, double hi, double &out) {
  double v;
  if (!parse_double(text, v) || v < lo || v > hi) return false;
  out = v;
  return true;
}

bool parse_latlon(const char *text, double &lat, double &lon, const char **rest) {
  if (!text) return false;
  const char *p = text;
  double a, b;
  if (!read_number(p, a)) return false;
  p = skip_ws(p);
  if (*p == ',' || *p == ';') ++p;
  if (!read_number(p, b)) return false;
  if (a < -90 || a > 90 || b < -180 || b > 180) return false;
  p = skip_ws(p);
  if (rest) {
    *rest = *p ? p : nullptr;
  } else if (*p) {
    return false;
  }
  lat = a;
  lon = b;
  return true;
}

bool equals_ci(const char *a, const char *b) {
  if (!a || !b) return false;
  while (*a && *b) {
    if (std::tolower(static_cast<unsigned char>(*a)) != std::tolower(static_cast<unsigned char>(*b))) return false;
    ++a;
    ++b;
  }
  return *a == *b;
}

bool parse_bool(const char *text, bool &out) {
  char w[8];
  trim_copy(text, w, sizeof w);
  if (equals_ci(w, "on") || equals_ci(w, "yes") || equals_ci(w, "y") || equals_ci(w, "1") || equals_ci(w, "true")) {
    out = true;
    return true;
  }
  if (equals_ci(w, "off") || equals_ci(w, "no") || equals_ci(w, "n") || equals_ci(w, "0") ||
      equals_ci(w, "false")) {
    out = false;
    return true;
  }
  return false;
}

void trim_copy(const char *text, char *out, size_t len) {
  if (len == 0) return;
  out[0] = 0;
  if (!text) return;
  const char *s = skip_ws(text);
  size_t n = std::strlen(s);
  while (n > 0 && std::isspace(static_cast<unsigned char>(s[n - 1]))) --n;
  if (n >= len) n = len - 1;
  std::memcpy(out, s, n);
  out[n] = 0;
}

}  // namespace vparse
