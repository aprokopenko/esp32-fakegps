#include "time_parse.h"

#include <cctype>
#include <cstring>

namespace timeparse {

namespace {

const char *skip_ws(const char *p) {
  while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
  return p;
}

// Read exactly n digits.
bool read_n(const char *&p, int n, int &out) {
  int v = 0;
  for (int i = 0; i < n; ++i) {
    if (!std::isdigit(static_cast<unsigned char>(p[i]))) return false;
    v = v * 10 + (p[i] - '0');
  }
  p += n;
  out = v;
  return true;
}

// Read 1 or 2 digits.
bool read_12(const char *&p, int &out) {
  if (!std::isdigit(static_cast<unsigned char>(*p))) return false;
  int v = *p++ - '0';
  if (std::isdigit(static_cast<unsigned char>(*p))) v = v * 10 + (*p++ - '0');
  out = v;
  return true;
}

// Parse "HH:MM[:SS]" into c. Returns false on bad format or range.
bool parse_hms(const char *&p, gpstime::Civil &c) {
  if (!read_12(p, c.hour) || *p != ':') return false;
  ++p;
  if (!read_n(p, 2, c.minute)) return false;
  c.second = 0;
  if (*p == ':') {
    ++p;
    if (!read_n(p, 2, c.second)) return false;
  }
  c.ms = 0;
  return c.hour <= 23 && c.minute <= 59 && c.second <= 60;
}

// Parse the end: "", "Z", "utc", "UTC" (with optional spaces).
bool parse_suffix(const char *p, bool &utc) {
  p = skip_ws(p);
  utc = false;
  if (*p == 0) return true;
  if ((*p == 'Z' || *p == 'z') && *skip_ws(p + 1) == 0) {
    utc = true;
    return true;
  }
  if ((p[0] == 'u' || p[0] == 'U') && (p[1] == 't' || p[1] == 'T') && (p[2] == 'c' || p[2] == 'C') &&
      *skip_ws(p + 3) == 0) {
    utc = true;
    return true;
  }
  return false;
}

int days_in_month(int y, int m) {
  static const int kDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (m == 2) {
    const bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    return leap ? 29 : 28;
  }
  return kDays[m - 1];
}

}  // namespace

Result parse(const char *text) {
  Result r;
  if (!text) return r;
  const char *p = skip_ws(text);

  // All digits: unix time.
  const char *q = p;
  int digits = 0;
  while (std::isdigit(static_cast<unsigned char>(*q))) {
    ++q;
    ++digits;
  }
  if (digits >= 9 && *skip_ws(q) == 0) {
    int64_t v = 0;
    for (const char *d = p; d < q; ++d) v = v * 10 + (*d - '0');
    r.kind = Kind::Epoch;
    r.epoch_ms = digits >= 13 ? v : v * 1000;
    r.utc = true;
    return r;
  }

  // Date and time: YYYY-MM-DD[ T]HH:MM[:SS]
  if (digits == 4 && *q == '-') {
    gpstime::Civil c{};
    const char *s = p;
    if (!read_n(s, 4, c.year) || *s++ != '-') return r;
    if (!read_12(s, c.month) || *s++ != '-') return r;
    if (!read_12(s, c.day)) return r;
    if (*s != ' ' && *s != 'T' && *s != 't') return r;
    s = skip_ws(s + 1);
    if (!parse_hms(s, c)) return r;
    if (c.month < 1 || c.month > 12 || c.day < 1 || c.day > days_in_month(c.year, c.month)) return r;
    if (c.year < 1980 || c.year > 2100) return r;
    if (!parse_suffix(s, r.utc)) return r;
    r.kind = Kind::DateTime;
    r.civil = c;
    return r;
  }

  // Time only: HH:MM[:SS]
  if ((digits == 1 || digits == 2) && *q == ':') {
    gpstime::Civil c{};
    const char *s = p;
    if (!parse_hms(s, c)) return r;
    if (!parse_suffix(s, r.utc)) return r;
    r.kind = Kind::TimeOnly;
    r.civil = c;
    return r;
  }

  return r;
}

}  // namespace timeparse
