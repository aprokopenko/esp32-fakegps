#include "nmea.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "gps_time.h"

namespace nmea {

namespace {

constexpr float kMpsToKnots = 1.943844f;
constexpr float kMpsToKmh = 3.6f;

// Small string builder on a fixed buffer.
class Buf {
 public:
  Buf(char *out, size_t cap) : out_(out), cap_(cap) {
    if (cap_) out_[0] = 0;
  }
  void add(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
    if (len_ >= cap_) {
      ok_ = false;
      return;
    }
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(out_ + len_, cap_ - len_, fmt, ap);
    va_end(ap);
    if (n < 0 || static_cast<size_t>(n) >= cap_ - len_) {
      ok_ = false;
      len_ = cap_;
      return;
    }
    len_ += static_cast<size_t>(n);
  }
  // Add "*hh\r\n". Returns the total length, or 0 on overflow.
  size_t finish() {
    if (!ok_) return 0;
    const uint8_t cs = checksum(out_);
    add("*%02X\r\n", cs);
    return ok_ ? len_ : 0;
  }

 private:
  char *out_;
  size_t cap_;
  size_t len_ = 0;
  bool ok_ = true;
};

const char *talker(const Options &o) { return o.talker_gp ? "GP" : "GN"; }

void add_time(Buf &b, const ReceiverState &s) {
  if (!s.time_valid) {
    b.add(",");
    return;
  }
  const gpstime::Civil c = gpstime::civil_from_unix_ms(s.utc_ms);
  b.add(",%02d%02d%02d.%02d", c.hour, c.minute, c.second, c.ms / 10);
}

void add_date(Buf &b, const ReceiverState &s) {
  if (!s.time_valid) {
    b.add(",");
    return;
  }
  const gpstime::Civil c = gpstime::civil_from_unix_ms(s.utc_ms);
  b.add(",%02d%02d%02d", c.day, c.month, c.year % 100);
}

// ",ddmm.mmmmm,N" or ",dddmm.mmmmm,E". Rounds in integer units, so that
// 59.999995 minutes never prints as "60.00000".
void add_coord(Buf &b, double v, bool is_lat) {
  const double a = std::fabs(v);
  const long long units = std::llround(a * 60.0 * 100000.0);  // 1e-5 minutes
  const long long deg = units / (60LL * 100000LL);
  const long long rem = units % (60LL * 100000LL);
  const long long mm = rem / 100000LL;
  const long long frac = rem % 100000LL;
  const char hemi = is_lat ? (v < 0 ? 'S' : 'N') : (v < 0 ? 'W' : 'E');
  if (is_lat) {
    b.add(",%02lld%02lld.%05lld,%c", deg, mm, frac, hemi);
  } else {
    b.add(",%03lld%02lld.%05lld,%c", deg, mm, frac, hemi);
  }
}

char pos_mode(const ReceiverState &s) { return s.has_fix() ? 'A' : 'N'; }

int nmea_svid(const SatInfo &sat) {
  // NMEA 4.10 numbering: GLONASS 65..96, Galileo 1..36 (with "GA" talker).
  return sat.gnss == Gnss::Glonass ? 64 + sat.svid : sat.svid;
}

const char *gsv_talker(Gnss g) {
  switch (g) {
    case Gnss::Gps: return "GP";
    case Gnss::Glonass: return "GL";
    case Gnss::Galileo: return "GA";
  }
  return "GP";
}

int system_id(Gnss g) {
  switch (g) {
    case Gnss::Gps: return 1;
    case Gnss::Glonass: return 2;
    case Gnss::Galileo: return 3;
  }
  return 1;
}

int signal_id(Gnss g) {
  // u-blox M8 main signals: GPS L1C/A = 1, GLONASS L1OF = 1, Galileo E1 = 7.
  return g == Gnss::Galileo ? 7 : 1;
}

bool system_present(const ReceiverState &s, Gnss g) {
  for (uint8_t i = 0; i < s.num_sats; ++i) {
    if (s.sats[i].gnss == g) return true;
  }
  return false;
}

}  // namespace

uint8_t checksum(const char *sentence) {
  const char *p = sentence;
  if (*p == '$') ++p;
  uint8_t cs = 0;
  while (*p && *p != '*') cs ^= static_cast<uint8_t>(*p++);
  return cs;
}

size_t build_gga(const ReceiverState &s, const Options &o, char *out, size_t cap) {
  Buf b(out, cap);
  b.add("$%sGGA", talker(o));
  add_time(b, s);
  if (s.has_fix()) {
    add_coord(b, s.lat, true);
    add_coord(b, s.lon, false);
    b.add(",1,%02u,%.2f,%.1f,M,%.1f,M,,", s.num_used, s.hdop, s.alt_msl_m, s.geoid_sep_m);
  } else {
    b.add(",,,,,0,00,99.99,,,,,,");
  }
  return b.finish();
}

size_t build_gll(const ReceiverState &s, const Options &o, char *out, size_t cap) {
  Buf b(out, cap);
  b.add("$%sGLL", talker(o));
  if (s.has_fix()) {
    add_coord(b, s.lat, true);
    add_coord(b, s.lon, false);
  } else {
    b.add(",,,,");
  }
  add_time(b, s);
  b.add(",%c,%c", s.has_fix() ? 'A' : 'V', pos_mode(s));
  return b.finish();
}

size_t build_rmc(const ReceiverState &s, const Options &o, char *out, size_t cap) {
  Buf b(out, cap);
  b.add("$%sRMC", talker(o));
  add_time(b, s);
  if (s.has_fix()) {
    b.add(",A");
    add_coord(b, s.lat, true);
    add_coord(b, s.lon, false);
    b.add(",%.3f,%.2f", s.speed_mps * kMpsToKnots, s.course_deg);
  } else {
    b.add(",V,,,,,,");
  }
  add_date(b, s);
  b.add(",,,%c,V", pos_mode(s));
  return b.finish();
}

size_t build_vtg(const ReceiverState &s, const Options &o, char *out, size_t cap) {
  Buf b(out, cap);
  b.add("$%sVTG", talker(o));
  if (s.has_fix()) {
    b.add(",%.2f,T,,M,%.3f,N,%.3f,K,A", s.course_deg, s.speed_mps * kMpsToKnots, s.speed_mps * kMpsToKmh);
  } else {
    b.add(",,,,,,,,,N");
  }
  return b.finish();
}

void build_gsa(const ReceiverState &s, const Options &o, Sink sink, void *ctx) {
  static const Gnss kOrder[] = {Gnss::Gps, Gnss::Glonass, Gnss::Galileo};
  const int nav_mode = s.fix == FixType::Fix3D ? 3 : s.fix == FixType::Fix2D ? 2 : 1;
  char line[kMaxSentence];

  for (Gnss g : kOrder) {
    // GPS is always present. Other systems only when they are in view.
    if (g != Gnss::Gps && (o.talker_gp || !system_present(s, g))) continue;
    Buf b(line, sizeof line);
    b.add("$%sGSA,A,%d", talker(o), nav_mode);
    int n = 0;
    if (s.has_fix()) {
      for (uint8_t i = 0; i < s.num_sats && n < 12; ++i) {
        const SatInfo &sat = s.sats[i];
        if (sat.gnss != g || !sat.used) continue;
        b.add(",%02d", nmea_svid(sat));
        ++n;
      }
    }
    for (; n < 12; ++n) b.add(",");
    b.add(",%.2f,%.2f,%.2f,%d", s.pdop, s.hdop, s.vdop, system_id(g));
    const size_t len = b.finish();
    if (len) sink(line, len, ctx);
  }
}

void build_gsv(const ReceiverState &s, const Options &o, Sink sink, void *ctx) {
  static const Gnss kOrder[] = {Gnss::Gps, Gnss::Glonass, Gnss::Galileo};
  char line[kMaxSentence];

  for (Gnss g : kOrder) {
    if (g != Gnss::Gps && (o.talker_gp || !system_present(s, g))) continue;
    // Collect the satellites of this system.
    const SatInfo *list[kMaxSats];
    int count = 0;
    for (uint8_t i = 0; i < s.num_sats; ++i) {
      if (s.sats[i].gnss == g) list[count++] = &s.sats[i];
    }
    const int msgs = count == 0 ? 1 : (count + 3) / 4;
    for (int m = 0; m < msgs; ++m) {
      Buf b(line, sizeof line);
      b.add("$%sGSV,%d,%d,%02d", gsv_talker(g), msgs, m + 1, count);
      for (int k = m * 4; k < count && k < m * 4 + 4; ++k) {
        const SatInfo &sat = *list[k];
        b.add(",%02d,%02d,%03u,", nmea_svid(sat), sat.elev_deg < 0 ? 0 : sat.elev_deg, sat.azim_deg);
        if (sat.cno) b.add("%02u", sat.cno);
      }
      b.add(",%d", signal_id(g));
      const size_t len = b.finish();
      if (len) sink(line, len, ctx);
    }
  }
}

void build_epoch(const ReceiverState &s, const Options &o, uint32_t epoch, Sink sink, void *ctx) {
  auto due = [&](Msg m) { return o.rate[m] != 0 && (epoch % o.rate[m]) == 0; };
  char line[kMaxSentence];
  size_t len;
  // u-blox order: RMC, VTG, GGA, GSA, GSV, GLL.
  if (due(kRMC) && (len = build_rmc(s, o, line, sizeof line))) sink(line, len, ctx);
  if (due(kVTG) && (len = build_vtg(s, o, line, sizeof line))) sink(line, len, ctx);
  if (due(kGGA) && (len = build_gga(s, o, line, sizeof line))) sink(line, len, ctx);
  if (due(kGSA)) build_gsa(s, o, sink, ctx);
  if (due(kGSV)) build_gsv(s, o, sink, ctx);
  if (due(kGLL) && (len = build_gll(s, o, line, sizeof line))) sink(line, len, ctx);
}

}  // namespace nmea
