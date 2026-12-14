#include "ubx.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "gps_time.h"

namespace ubx {

namespace {

// --- Little-endian writers --------------------------------------------------
inline void put_u8(uint8_t *p, size_t off, uint8_t v) { p[off] = v; }
inline void put_u16(uint8_t *p, size_t off, uint16_t v) {
  p[off] = static_cast<uint8_t>(v);
  p[off + 1] = static_cast<uint8_t>(v >> 8);
}
inline void put_u32(uint8_t *p, size_t off, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[off + i] = static_cast<uint8_t>(v >> (8 * i));
}
inline void put_i16(uint8_t *p, size_t off, int16_t v) { put_u16(p, off, static_cast<uint16_t>(v)); }
inline void put_i32(uint8_t *p, size_t off, int32_t v) { put_u32(p, off, static_cast<uint32_t>(v)); }
inline uint16_t get_u16(const uint8_t *p, size_t off) { return static_cast<uint16_t>(p[off] | (p[off + 1] << 8)); }
inline uint32_t get_u32(const uint8_t *p, size_t off) {
  return static_cast<uint32_t>(p[off]) | (static_cast<uint32_t>(p[off + 1]) << 8) |
         (static_cast<uint32_t>(p[off + 2]) << 16) | (static_cast<uint32_t>(p[off + 3]) << 24);
}

inline int32_t round_i32(double v) { return static_cast<int32_t>(std::lround(v)); }
inline uint32_t round_u32(double v) { return v <= 0 ? 0u : static_cast<uint32_t>(std::lround(v)); }
inline uint16_t dop_u16(float d) { return static_cast<uint16_t>(std::lround(std::fmin(d, 99.99f) * 100.0f)); }

uint32_t itow(const ReceiverState &s) { return gpstime::gps_from_unix_ms(s.utc_ms).tow_ms; }

uint8_t fix_u8(const ReceiverState &s) { return static_cast<uint8_t>(s.fix); }

// WGS84 geodetic -> ECEF.
void to_ecef(double lat_deg, double lon_deg, double h, double &x, double &y, double &z) {
  constexpr double a = 6378137.0;
  constexpr double f = 1.0 / 298.257223563;
  constexpr double e2 = f * (2.0 - f);
  const double lat = lat_deg * 3.14159265358979323846 / 180.0;
  const double lon = lon_deg * 3.14159265358979323846 / 180.0;
  const double n = a / std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));
  x = (n + h) * std::cos(lat) * std::cos(lon);
  y = (n + h) * std::cos(lat) * std::sin(lon);
  z = (n * (1.0 - e2) + h) * std::sin(lat);
}

// NED velocity -> ECEF velocity.
void ned_to_ecef(double lat_deg, double lon_deg, double vn, double ve, double vd, double &vx, double &vy,
                 double &vz) {
  const double lat = lat_deg * 3.14159265358979323846 / 180.0;
  const double lon = lon_deg * 3.14159265358979323846 / 180.0;
  const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
  vx = -sl * co * vn - so * ve - cl * co * vd;
  vy = -sl * so * vn + co * ve - cl * so * vd;
  vz = cl * vn - sl * vd;
}

bool is_supported_output(uint8_t cls, uint8_t id) {
  if (cls == kNmeaCls) return id < nmea::kMsgCount;
  if (cls == kMon) return id == kMonHw || id == kMonHw2;
  if (cls != kNav) return false;
  switch (id) {
    case kNavPosllh:
    case kNavStatus:
    case kNavDop:
    case kNavSol:
    case kNavPvt:
    case kNavVelned:
    case kNavTimegps:
    case kNavTimeutc:
    case kNavSvinfo:
    case kNavSat:
      return true;
    default:
      return false;
  }
}

// CFG messages that the emulator stores and echoes on poll without notes.
bool is_known_cfg(uint8_t id) {
  switch (id) {
    case 0x02:  // INF
    case 0x11:  // RXM
    case 0x13:  // ANT
    case 0x16:  // SBAS
    case 0x1E:  // ODO
    case 0x23:  // NAVX5
    case 0x24:  // NAV5
    case 0x31:  // TP5
    case 0x39:  // ITFM
    case 0x3B:  // PM2
    case 0x3E:  // GNSS
    case 0x86:  // PMS
      return true;
    default:
      return false;
  }
}

// Usual payload length of a CFG message (used for poll answers with zeros).
uint16_t cfg_len(uint8_t id) {
  switch (id) {
    case 0x02: return 10;  // INF (one block)
    case 0x11: return 2;   // RXM
    case 0x13: return 4;   // ANT
    case 0x16: return 8;   // SBAS
    case 0x1E: return 20;  // ODO
    case 0x23: return 40;  // NAVX5
    case 0x24: return 36;  // NAV5
    case 0x31: return 32;  // TP5
    case 0x39: return 8;   // ITFM
    case 0x3B: return 44;  // PM2
    case 0x3E: return 60;  // GNSS
    case 0x71: return 40;  // TMODE3
    case 0x86: return 8;   // PMS
    default: return 0;
  }
}

bool valid_baud(uint32_t b) {
  switch (b) {
    case 4800:
    case 9600:
    case 19200:
    case 38400:
    case 57600:
    case 115200:
    case 230400:
    case 460800:
    case 921600:
      return true;
    default:
      return false;
  }
}

}  // namespace

// --- Frame -------------------------------------------------------------------

void checksum(const uint8_t *data, size_t len, uint8_t &ck_a, uint8_t &ck_b) {
  ck_a = 0;
  ck_b = 0;
  for (size_t i = 0; i < len; ++i) {
    ck_a = static_cast<uint8_t>(ck_a + data[i]);
    ck_b = static_cast<uint8_t>(ck_b + ck_a);
  }
}

size_t frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint8_t *out, size_t cap) {
  const size_t total = kOverhead + len;
  if (cap < total) return 0;
  out[0] = kSync1;
  out[1] = kSync2;
  out[2] = cls;
  out[3] = id;
  put_u16(out, 4, len);
  if (len) memcpy(out + 6, payload, len);
  checksum(out + 2, 4 + len, out[6 + len], out[7 + len]);
  return total;
}

const char *msg_name(uint8_t cls, uint8_t id) {
  struct N {
    uint8_t cls, id;
    const char *name;
  };
  static const N kNames[] = {
      {kNav, 0x01, "NAV-POSECEF"}, {kNav, 0x02, "NAV-POSLLH"},  {kNav, 0x03, "NAV-STATUS"},
      {kNav, 0x04, "NAV-DOP"},     {kNav, 0x06, "NAV-SOL"},     {kNav, 0x07, "NAV-PVT"},
      {kNav, 0x11, "NAV-VELECEF"}, {kNav, 0x12, "NAV-VELNED"},  {kNav, 0x13, "NAV-HPPOSECEF"},
      {kNav, 0x14, "NAV-HPPOSLLH"}, {kNav, 0x20, "NAV-TIMEGPS"}, {kNav, 0x21, "NAV-TIMEUTC"},
      {kNav, 0x22, "NAV-CLOCK"},   {kNav, 0x26, "NAV-TIMELS"},  {kNav, 0x30, "NAV-SVINFO"},
      {kNav, 0x32, "NAV-SBAS"},    {kNav, 0x35, "NAV-SAT"},     {kNav, 0x3B, "NAV-SVIN"},
      {kNav, 0x3C, "NAV-RELPOSNED"}, {kNav, 0x43, "NAV-SIG"},   {kNav, 0x61, "NAV-EOE"},
      {0x02, 0x13, "RXM-SFRBX"},   {0x02, 0x15, "RXM-RAWX"},    {0x02, 0x41, "RXM-PMREQ"},
      {kAck, 0x00, "ACK-NAK"},     {kAck, 0x01, "ACK-ACK"},
      {kCfg, 0x00, "CFG-PRT"},     {kCfg, 0x01, "CFG-MSG"},     {kCfg, 0x02, "CFG-INF"},
      {kCfg, 0x04, "CFG-RST"},     {kCfg, 0x08, "CFG-RATE"},    {kCfg, 0x09, "CFG-CFG"},
      {kCfg, 0x11, "CFG-RXM"},     {kCfg, 0x13, "CFG-ANT"},     {kCfg, 0x16, "CFG-SBAS"},
      {kCfg, 0x1E, "CFG-ODO"},     {kCfg, 0x23, "CFG-NAVX5"},   {kCfg, 0x24, "CFG-NAV5"},
      {kCfg, 0x31, "CFG-TP5"},     {kCfg, 0x39, "CFG-ITFM"},    {kCfg, 0x3B, "CFG-PM2"},
      {kCfg, 0x3E, "CFG-GNSS"},    {kCfg, 0x71, "CFG-TMODE3"},  {kCfg, 0x86, "CFG-PMS"},
      {kCfg, 0x8A, "CFG-VALSET"},  {kCfg, 0x8B, "CFG-VALGET"},  {kCfg, 0x8C, "CFG-VALDEL"},
      {kMon, 0x02, "MON-IO"},      {kMon, 0x04, "MON-VER"},     {kMon, 0x06, "MON-MSGPP"},
      {kMon, 0x07, "MON-RXBUF"},   {kMon, 0x08, "MON-TXBUF"},   {kMon, 0x09, "MON-HW"},
      {kMon, 0x0B, "MON-HW2"},     {kMon, 0x28, "MON-GNSS"},    {kMon, 0x36, "MON-COMMS"},
      {kMon, 0x38, "MON-RF"},      {0x0D, 0x01, "TIM-TP"},      {0x0D, 0x03, "TIM-TM2"},
      {0x13, 0x40, "MGA-INI"},     {0x0B, 0x00, "AID-INI"},     {0x27, 0x03, "SEC-UNIQID"},
      {kNmeaCls, 0x00, "NMEA-GGA"}, {kNmeaCls, 0x01, "NMEA-GLL"}, {kNmeaCls, 0x02, "NMEA-GSA"},
      {kNmeaCls, 0x03, "NMEA-GSV"}, {kNmeaCls, 0x04, "NMEA-RMC"}, {kNmeaCls, 0x05, "NMEA-VTG"},
      {kNmeaCls, 0x08, "NMEA-ZDA"},
  };
  for (const N &n : kNames) {
    if (n.cls == cls && n.id == id) return n.name;
  }
  return nullptr;
}

// --- Parser ------------------------------------------------------------------

Parser::Result Parser::feed(uint8_t b) {
  switch (st_) {
    case St::Idle:
      if (b == kSync1) {
        st_ = St::Sync2;
      } else if (b == '$') {
        st_ = St::Nmea;
        line_[0] = '$';
        line_len_ = 1;
      }
      return Result::None;

    case St::Sync2:
      st_ = (b == kSync2) ? St::Cls : (b == kSync1 ? St::Sync2 : St::Idle);
      return Result::None;

    case St::Cls:
      cls_ = b;
      ck_a_ = b;
      ck_b_ = b;
      st_ = St::Id;
      return Result::None;

    case St::Id:
      id_ = b;
      ck_a_ += b;
      ck_b_ += ck_a_;
      st_ = St::Len1;
      return Result::None;

    case St::Len1:
      len_ = b;
      ck_a_ += b;
      ck_b_ += ck_a_;
      st_ = St::Len2;
      return Result::None;

    case St::Len2:
      len_ |= static_cast<uint16_t>(b << 8);
      ck_a_ += b;
      ck_b_ += ck_a_;
      pos_ = 0;
      overflow_ = len_ > kMaxPayload;
      st_ = len_ ? St::Payload : St::CkA;
      return Result::None;

    case St::Payload:
      if (pos_ < kMaxPayload) buf_[pos_] = b;
      ++pos_;
      ck_a_ += b;
      ck_b_ += ck_a_;
      if (pos_ >= len_) st_ = St::CkA;
      return Result::None;

    case St::CkA:
      rx_a_ = b;
      st_ = St::CkB;
      return Result::None;

    case St::CkB:
      st_ = St::Idle;
      if (rx_a_ != ck_a_ || b != ck_b_ || overflow_) return Result::BadChecksum;
      return Result::Ubx;

    case St::Nmea:
      if (b == kSync1) {
        st_ = St::Sync2;  // binary data starts: drop the line
        return Result::None;
      }
      if (b == '\r' || b == '\n') {
        st_ = St::Idle;
        if (line_len_ < 2) return Result::None;
        line_[line_len_] = 0;
        return Result::Nmea;
      }
      if (line_len_ < kMaxLine) {
        line_[line_len_++] = static_cast<char>(b);
      } else {
        st_ = St::Idle;  // too long: not a valid NMEA line
      }
      return Result::None;
  }
  st_ = St::Idle;
  return Result::None;
}

// --- Encoders ------------------------------------------------------------------

size_t enc_nav_pvt(const ReceiverState &s, uint8_t *p) {
  memset(p, 0, 92);
  const gpstime::Civil c = gpstime::civil_from_unix_ms(s.utc_ms);
  const bool fix = s.has_fix();
  put_u32(p, 0, itow(s));
  put_u16(p, 4, static_cast<uint16_t>(c.year));
  put_u8(p, 6, static_cast<uint8_t>(c.month));
  put_u8(p, 7, static_cast<uint8_t>(c.day));
  put_u8(p, 8, static_cast<uint8_t>(c.hour));
  put_u8(p, 9, static_cast<uint8_t>(c.minute));
  put_u8(p, 10, static_cast<uint8_t>(c.second));
  put_u8(p, 11, s.time_valid ? 0x07 : 0x00);  // validDate, validTime, fullyResolved
  put_u32(p, 12, fix ? 25 : 0xFFFFFFFF);       // tAcc ns
  put_i32(p, 16, c.ms * 1000000);              // nano
  put_u8(p, 20, fix_u8(s));
  put_u8(p, 21, fix ? 0x01 : 0x00);            // gnssFixOK
  put_u8(p, 22, s.time_valid ? 0xE0 : 0x00);   // confirmedAvai, confirmedDate, confirmedTime
  put_u8(p, 23, s.num_used);
  put_i32(p, 24, round_i32(s.lon * 1e7));
  put_i32(p, 28, round_i32(s.lat * 1e7));
  put_i32(p, 32, round_i32((s.alt_msl_m + s.geoid_sep_m) * 1000.0));
  put_i32(p, 36, round_i32(s.alt_msl_m * 1000.0));
  put_u32(p, 40, round_u32(s.h_acc_m * 1000.0));
  put_u32(p, 44, round_u32(s.v_acc_m * 1000.0));
  put_i32(p, 48, round_i32(s.vel_n_mps * 1000.0));
  put_i32(p, 52, round_i32(s.vel_e_mps * 1000.0));
  put_i32(p, 56, round_i32(s.vel_d_mps * 1000.0));
  put_i32(p, 60, round_i32(s.speed_mps * 1000.0));
  put_i32(p, 64, round_i32(s.course_deg * 1e5));
  put_u32(p, 68, round_u32(s.s_acc_mps * 1000.0));
  put_u32(p, 72, round_u32((s.speed_mps > 0.5f ? 2.0 : 180.0) * 1e5));  // headAcc
  put_u16(p, 76, dop_u16(s.pdop));
  return 92;
}

size_t enc_nav_posllh(const ReceiverState &s, uint8_t *p) {
  put_u32(p, 0, itow(s));
  put_i32(p, 4, round_i32(s.lon * 1e7));
  put_i32(p, 8, round_i32(s.lat * 1e7));
  put_i32(p, 12, round_i32((s.alt_msl_m + s.geoid_sep_m) * 1000.0));
  put_i32(p, 16, round_i32(s.alt_msl_m * 1000.0));
  put_u32(p, 20, round_u32(s.h_acc_m * 1000.0));
  put_u32(p, 24, round_u32(s.v_acc_m * 1000.0));
  return 28;
}

size_t enc_nav_velned(const ReceiverState &s, uint8_t *p) {
  const double v3 = std::sqrt(s.vel_n_mps * s.vel_n_mps + s.vel_e_mps * s.vel_e_mps + s.vel_d_mps * s.vel_d_mps);
  put_u32(p, 0, itow(s));
  put_i32(p, 4, round_i32(s.vel_n_mps * 100.0));
  put_i32(p, 8, round_i32(s.vel_e_mps * 100.0));
  put_i32(p, 12, round_i32(s.vel_d_mps * 100.0));
  put_u32(p, 16, round_u32(v3 * 100.0));
  put_u32(p, 20, round_u32(s.speed_mps * 100.0));
  put_i32(p, 24, round_i32(s.course_deg * 1e5));
  put_u32(p, 28, round_u32(s.s_acc_mps * 100.0));
  put_u32(p, 32, round_u32((s.speed_mps > 0.5f ? 2.0 : 180.0) * 1e5));
  return 36;
}

size_t enc_nav_status(const ReceiverState &s, uint8_t *p) {
  memset(p, 0, 16);
  const bool fix = s.has_fix();
  put_u32(p, 0, itow(s));
  put_u8(p, 4, fix_u8(s));
  uint8_t flags = 0;
  if (fix) flags |= 0x01;               // gpsFixOk
  if (s.time_valid) flags |= 0x04 | 0x08;  // wknSet, towSet
  put_u8(p, 5, flags);
  put_u8(p, 6, 0);                      // fixStat
  put_u8(p, 7, fix ? (1 << 3) : 0);     // spoofDetState = 1: no spoofing indicated
  put_u32(p, 8, s.ttff_ms);
  put_u32(p, 12, s.uptime_ms);
  return 16;
}

size_t enc_nav_sol(const ReceiverState &s, uint8_t *p) {
  memset(p, 0, 52);
  const gpstime::GpsWeekTow wt = gpstime::gps_from_unix_ms(s.utc_ms);
  const bool fix = s.has_fix();
  put_u32(p, 0, wt.tow_ms);
  put_i32(p, 4, 0);  // fTOW
  put_i16(p, 8, static_cast<int16_t>(wt.week));
  put_u8(p, 10, fix_u8(s));
  uint8_t flags = 0;
  if (fix) flags |= 0x01;
  if (s.time_valid) flags |= 0x04 | 0x08;
  put_u8(p, 11, flags);
  double x, y, z, vx, vy, vz;
  to_ecef(s.lat, s.lon, s.alt_msl_m + s.geoid_sep_m, x, y, z);
  ned_to_ecef(s.lat, s.lon, s.vel_n_mps, s.vel_e_mps, s.vel_d_mps, vx, vy, vz);
  put_i32(p, 12, round_i32(x * 100.0));
  put_i32(p, 16, round_i32(y * 100.0));
  put_i32(p, 20, round_i32(z * 100.0));
  put_u32(p, 24, round_u32(std::sqrt(s.h_acc_m * s.h_acc_m + s.v_acc_m * s.v_acc_m) * 100.0));
  put_i32(p, 28, round_i32(vx * 100.0));
  put_i32(p, 32, round_i32(vy * 100.0));
  put_i32(p, 36, round_i32(vz * 100.0));
  put_u32(p, 40, round_u32(s.s_acc_mps * 100.0));
  put_u16(p, 44, dop_u16(s.pdop));
  put_u8(p, 47, s.num_used);
  return 52;
}

size_t enc_nav_dop(const ReceiverState &s, uint8_t *p) {
  const float tdop = s.has_fix() ? s.hdop * 0.8f : 99.99f;
  const float gdop = s.has_fix() ? std::sqrt(s.pdop * s.pdop + tdop * tdop) : 99.99f;
  put_u32(p, 0, itow(s));
  put_u16(p, 4, dop_u16(gdop));
  put_u16(p, 6, dop_u16(s.pdop));
  put_u16(p, 8, dop_u16(tdop));
  put_u16(p, 10, dop_u16(s.vdop));
  put_u16(p, 12, dop_u16(s.hdop));
  put_u16(p, 14, dop_u16(s.hdop * 0.7071f));  // nDOP
  put_u16(p, 16, dop_u16(s.hdop * 0.7071f));  // eDOP
  return 18;
}

size_t enc_nav_timegps(const ReceiverState &s, uint8_t *p) {
  const gpstime::GpsWeekTow wt = gpstime::gps_from_unix_ms(s.utc_ms);
  put_u32(p, 0, wt.tow_ms);
  put_i32(p, 4, 0);
  put_i16(p, 8, static_cast<int16_t>(wt.week));
  p[10] = static_cast<uint8_t>(gpstime::kLeapSeconds);
  put_u8(p, 11, s.time_valid ? 0x07 : 0x00);  // towValid, weekValid, leapSValid
  put_u32(p, 12, s.has_fix() ? 25 : 0xFFFFFFFF);
  return 16;
}

size_t enc_nav_timeutc(const ReceiverState &s, uint8_t *p) {
  const gpstime::Civil c = gpstime::civil_from_unix_ms(s.utc_ms);
  put_u32(p, 0, itow(s));
  put_u32(p, 4, s.has_fix() ? 25 : 0xFFFFFFFF);
  put_i32(p, 8, c.ms * 1000000);
  put_u16(p, 12, static_cast<uint16_t>(c.year));
  put_u8(p, 14, static_cast<uint8_t>(c.month));
  put_u8(p, 15, static_cast<uint8_t>(c.day));
  put_u8(p, 16, static_cast<uint8_t>(c.hour));
  put_u8(p, 17, static_cast<uint8_t>(c.minute));
  put_u8(p, 18, static_cast<uint8_t>(c.second));
  put_u8(p, 19, s.time_valid ? 0x07 : 0x00);  // validTOW, validWKN, validUTC
  return 20;
}

size_t enc_nav_sat(const ReceiverState &s, uint8_t *p) {
  put_u32(p, 0, itow(s));
  put_u8(p, 4, 1);  // version
  put_u8(p, 5, s.num_sats);
  put_u8(p, 6, 0);
  put_u8(p, 7, 0);
  size_t off = 8;
  for (uint8_t i = 0; i < s.num_sats; ++i) {
    const SatInfo &sat = s.sats[i];
    put_u8(p, off + 0, static_cast<uint8_t>(sat.gnss));
    put_u8(p, off + 1, sat.svid);
    put_u8(p, off + 2, sat.cno);
    p[off + 3] = static_cast<uint8_t>(sat.elev_deg);
    put_i16(p, off + 4, static_cast<int16_t>(sat.azim_deg));
    put_i16(p, off + 6, 0);  // prRes
    uint32_t flags = 0;
    if (sat.cno == 0) {
      flags = 1;  // searching
    } else {
      flags = sat.used ? 7 : 4;  // code and carrier locked / code locked
      flags |= 1u << 4;          // health: healthy
      flags |= 1u << 8;          // orbitSource: ephemeris
      flags |= 1u << 11;         // ephAvail
    }
    if (sat.used) flags |= 1u << 3;  // svUsed
    put_u32(p, off + 8, flags);
    off += 12;
  }
  return off;
}

// Old satellite message (u-blox 5 to 8). ArduPilot polls it to find the chip
// generation (globalFlags) and repeats the poll until it gets an answer.
size_t enc_nav_svinfo(const ReceiverState &s, uint8_t *p) {
  put_u32(p, 0, itow(s));
  put_u8(p, 4, s.num_sats);
  put_u8(p, 5, kChipGenM8);  // globalFlags
  put_u16(p, 6, 0);
  size_t off = 8;
  for (uint8_t i = 0; i < s.num_sats; ++i) {
    const SatInfo &sat = s.sats[i];
    uint8_t svid = sat.svid;  // NAV-SVINFO numbers: GLONASS 65..96, Galileo 211..246
    if (sat.gnss == Gnss::Glonass) svid = static_cast<uint8_t>(svid + 64);
    if (sat.gnss == Gnss::Galileo) svid = static_cast<uint8_t>(svid + 210);
    uint8_t flags = 0;
    uint8_t quality = 1;  // searching
    if (sat.cno > 0) {
      flags = 0x04 | 0x08;          // orbitAvail, orbitEph
      quality = sat.used ? 7 : 4;   // code and carrier locked / code locked
    }
    if (sat.used) flags |= 0x01;    // svUsed
    put_u8(p, off + 0, i);          // chn
    put_u8(p, off + 1, svid);
    put_u8(p, off + 2, flags);
    put_u8(p, off + 3, quality);
    put_u8(p, off + 4, sat.cno);
    p[off + 5] = static_cast<uint8_t>(sat.elev_deg);
    put_i16(p, off + 6, static_cast<int16_t>(sat.azim_deg));
    put_i32(p, off + 8, 0);         // prRes
    off += 12;
  }
  return off;
}

size_t enc_mon_hw(const ReceiverState &s, uint8_t *p) {
  memset(p, 0, 60);
  const uint8_t jam = s.jam_ind;
  const uint8_t jam_state = jam < 80 ? 1 : (jam < 180 ? 2 : 3);  // ok / warning / critical
  put_u16(p, 16, static_cast<uint16_t>(80 + jam / 2));        // noisePerMS
  put_u16(p, 18, static_cast<uint16_t>(6000 - jam * 16));     // agcCnt (0..8191)
  put_u8(p, 20, 2);                                           // aStatus: OK
  put_u8(p, 21, 1);                                           // aPower: ON
  put_u8(p, 22, static_cast<uint8_t>(0x01 | (jam_state << 2)));  // rtcCalib, jammingState
  put_u32(p, 24, 0x0001EFFF);                                 // usedMask
  put_u8(p, 45, jam);                                         // jamInd
  return 60;
}

// Extended hardware status. ArduPilot enables it (rate 5) and logs it (UBX2).
size_t enc_mon_hw2(const ReceiverState &s, uint8_t *p) {
  memset(p, 0, 28);
  const uint8_t mag = static_cast<uint8_t>(150 - s.jam_ind / 4);  // I/Q signal magnitude
  p[0] = static_cast<uint8_t>(static_cast<int8_t>(-2));  // ofsI
  put_u8(p, 1, mag);                                     // magI
  p[2] = static_cast<uint8_t>(static_cast<int8_t>(1));   // ofsQ
  put_u8(p, 3, mag);                                     // magQ
  put_u8(p, 4, 114);                                     // cfgSource: ROM
  return 28;
}

size_t enc_mon_ver(uint8_t *p) {
  static const char *kExt[] = {"FWVER=SPG 3.01", "PROTVER=18.00", "MOD=NEO-M8N-0", "GPS;GLO;GAL;BDS",
                               "SBAS;IMES;QZSS"};
  memset(p, 0, 40 + 30 * (sizeof kExt / sizeof kExt[0]));
  strncpy(reinterpret_cast<char *>(p), "ROM CORE 3.01 (107888)", 29);
  strncpy(reinterpret_cast<char *>(p + 30), "00080000", 9);
  size_t off = 40;
  for (const char *e : kExt) {
    strncpy(reinterpret_cast<char *>(p + off), e, 29);
    off += 30;
  }
  return off;
}

// --- Unknown log ---------------------------------------------------------------

void UnknownLog::add_ubx(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len, bool acked, uint32_t now_ms) {
  ++total_;
  const uint8_t hl = static_cast<uint8_t>(len < sizeof(e_[0].head) ? len : sizeof(e_[0].head));
  // Same message again: update the existing entry.
  for (int i = 0; i < n_; ++i) {
    UnknownEntry &e = e_[i];
    if (!e.nmea && e.cls == cls && e.id == id && e.len == len && e.head_len == hl && memcmp(e.head, p, hl) == 0) {
      ++e.count;
      e.last_ms = now_ms;
      return;
    }
  }
  UnknownEntry &e = e_[head_];
  e = UnknownEntry{};
  e.nmea = false;
  e.cls = cls;
  e.id = id;
  e.len = len;
  e.head_len = hl;
  if (hl) memcpy(e.head, p, hl);
  e.acked = acked;
  e.count = 1;
  e.last_ms = now_ms;
  head_ = (head_ + 1) % kSize;
  if (n_ < kSize) ++n_;
}

void UnknownLog::add_nmea(const char *line, uint32_t now_ms) {
  ++total_;
  const size_t len = strlen(line);
  const uint8_t hl = static_cast<uint8_t>(len < sizeof(e_[0].head) ? len : sizeof(e_[0].head));
  for (int i = 0; i < n_; ++i) {
    UnknownEntry &e = e_[i];
    if (e.nmea && e.len == len && e.head_len == hl && memcmp(e.head, line, hl) == 0) {
      ++e.count;
      e.last_ms = now_ms;
      return;
    }
  }
  UnknownEntry &e = e_[head_];
  e = UnknownEntry{};
  e.nmea = true;
  e.len = static_cast<uint16_t>(len);
  e.head_len = hl;
  memcpy(e.head, line, hl);
  e.count = 1;
  e.last_ms = now_ms;
  head_ = (head_ + 1) % kSize;
  if (n_ < kSize) ++n_;
}

void UnknownLog::clear() {
  n_ = 0;
  head_ = 0;
  total_ = 0;
}

const UnknownEntry &UnknownLog::at(int i) const {
  const int oldest = n_ < kSize ? 0 : head_;
  return e_[(oldest + i) % kSize];
}

// --- Device ----------------------------------------------------------------------

Device::Device() { power_on(PowerOn{}); }

void Device::power_on(const PowerOn &po) {
  cfg_.baud = po.baud;
  cfg_.in_proto = kProtoUbx | kProtoNmea;
  // Like a real M8: UBX output is on for the port (but no UBX message is
  // enabled), so a host can enable messages with CFG-MSG only.
  cfg_.out_proto = static_cast<uint8_t>(kProtoUbx | (po.out_nmea ? kProtoNmea : 0));
  cfg_.meas_rate_ms = po.meas_rate_ms;
  cfg_.nav_rate = 1;
  cfg_.nmea = nmea::Options{};
  cfg_.nmea.talker_gp = po.talker_gp;
  n_rates_ = 0;
  n_stored_ = 0;
  if (po.out_ubx) {
    // Useful default set when the host does not configure the module.
    set_rate(kNav, kNavPvt, 1);
    set_rate(kNav, kNavStatus, 1);
    set_rate(kNav, kNavDop, 1);
    set_rate(kNav, kNavSat, 5);
  }
}

void Device::set_rate(uint8_t cls, uint8_t id, uint8_t r) {
  if (cls == kNmeaCls && id < nmea::kMsgCount) {
    cfg_.nmea.rate[id] = r;
    return;
  }
  for (int i = 0; i < n_rates_; ++i) {
    if (rates_[i].cls == cls && rates_[i].id == id) {
      rates_[i].rate = r;
      return;
    }
  }
  if (n_rates_ < kMaxRates) rates_[n_rates_++] = Rate{cls, id, r};
}

bool Device::ubx_active() const {
  if (!(cfg_.out_proto & kProtoUbx)) return false;
  for (int i = 0; i < n_rates_; ++i) {
    if (rates_[i].rate && is_supported_output(rates_[i].cls, rates_[i].id)) return true;
  }
  return false;
}

bool Device::nmea_active() const {
  if (!(cfg_.out_proto & kProtoNmea)) return false;
  for (uint8_t r : cfg_.nmea.rate) {
    if (r) return true;
  }
  return false;
}

uint8_t Device::rate(uint8_t cls, uint8_t id) const {
  if (cls == kNmeaCls && id < nmea::kMsgCount) return cfg_.nmea.rate[id];
  for (int i = 0; i < n_rates_; ++i) {
    if (rates_[i].cls == cls && rates_[i].id == id) return rates_[i].rate;
  }
  return 0;
}

void Device::send(uint8_t cls, uint8_t id, const uint8_t *p, size_t len, Writer w, void *ctx) {
  uint8_t buf[kOverhead + 320];
  const size_t n = frame(cls, id, p, static_cast<uint16_t>(len), buf, sizeof buf);
  if (n) w(buf, n, ctx);
}

void Device::ack(bool ok, uint8_t cls, uint8_t id, Writer w, void *ctx) {
  const uint8_t p[2] = {cls, id};
  send(kAck, ok ? 0x01 : 0x00, p, 2, w, ctx);
}

bool Device::poll_nav(uint8_t id, Writer w, void *ctx) {
  uint8_t p[320];
  size_t n = 0;
  const ReceiverState &s = last_;
  switch (id) {
    case kNavPvt: n = enc_nav_pvt(s, p); break;
    case kNavPosllh: n = enc_nav_posllh(s, p); break;
    case kNavVelned: n = enc_nav_velned(s, p); break;
    case kNavStatus: n = enc_nav_status(s, p); break;
    case kNavSol: n = enc_nav_sol(s, p); break;
    case kNavDop: n = enc_nav_dop(s, p); break;
    case kNavTimegps: n = enc_nav_timegps(s, p); break;
    case kNavTimeutc: n = enc_nav_timeutc(s, p); break;
    case kNavSat: n = enc_nav_sat(s, p); break;
    case kNavSvinfo: n = enc_nav_svinfo(s, p); break;
    default: return false;
  }
  send(kNav, id, p, n, w, ctx);
  return true;
}

const Device::Stored *Device::find_stored(uint8_t cls, uint8_t id, int key) const {
  for (int i = 0; i < n_stored_; ++i) {
    const Stored &s = stored_[i];
    if (s.cls == cls && s.id == id && (key < 0 || (s.len > 0 && s.data[0] == key))) return &s;
  }
  return nullptr;
}

void Device::store(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len, int key_off) {
  if (len > sizeof(stored_[0].data)) return;
  const int key = key_off >= 0 && len > key_off ? p[key_off] : -1;
  Stored *slot = const_cast<Stored *>(find_stored(cls, id, key));
  if (!slot) {
    if (n_stored_ >= kMaxStored) return;
    slot = &stored_[n_stored_++];
  }
  slot->cls = cls;
  slot->id = id;
  slot->len = len;
  memcpy(slot->data, p, len);
}

size_t Device::default_cfg(uint8_t id, const uint8_t *req, uint16_t req_len, uint8_t *out) const {
  const uint16_t len = cfg_len(id);
  memset(out, 0, len);
  switch (id) {
    case 0x24:  // NAV5
      put_u16(out, 0, 0xFFFF);  // mask
      put_u8(out, 2, 0);        // dynModel: portable
      put_u8(out, 3, 3);        // fixMode: auto 2D/3D
      put_u32(out, 8, 10000);   // fixedAltVar
      put_u8(out, 12, 5);       // minElev
      put_u16(out, 14, 250);    // pDop
      put_u16(out, 16, 250);    // tDop
      put_u16(out, 18, 100);    // pAcc
      put_u16(out, 20, 300);    // tAcc
      put_u8(out, 23, 60);      // dgnssTimeout
      break;
    case 0x3E: {  // GNSS
      put_u8(out, 0, 0);   // msgVer
      put_u8(out, 1, 32);  // numTrkChHw
      put_u8(out, 2, 32);  // numTrkChUse
      put_u8(out, 3, 7);   // numConfigBlocks
      struct B {
        uint8_t id, res, max;
        uint32_t flags;
      };
      static const B kBlocks[] = {{0, 8, 16, 0x01010001}, {1, 1, 3, 0x01010001}, {2, 4, 8, 0x01010001},
                                  {3, 8, 16, 0x01010000}, {4, 0, 8, 0x03010000}, {5, 0, 3, 0x05010001},
                                  {6, 8, 14, 0x01010001}};
      size_t off = 4;
      for (const B &b : kBlocks) {
        put_u8(out, off, b.id);
        put_u8(out, off + 1, b.res);
        put_u8(out, off + 2, b.max);
        put_u32(out, off + 4, b.flags);
        off += 8;
      }
      break;
    }
    case 0x16:  // SBAS
      put_u8(out, 0, 1);  // mode: enabled
      put_u8(out, 1, 3);  // usage
      put_u8(out, 2, 3);  // maxSBAS
      break;
    case 0x31:  // TP5
      put_u8(out, 0, req_len >= 1 ? req[0] : 0);  // tpIdx
      put_u8(out, 1, 1);                          // version
      put_i16(out, 4, 50);                        // antCableDelay
      put_u32(out, 8, 1000000);                   // freqPeriod
      put_u32(out, 12, 1000000);                  // freqPeriodLock
      put_u32(out, 16, 0);                        // pulseLenRatio
      put_u32(out, 20, 100000);                   // pulseLenRatioLock
      put_u32(out, 28, 0x77);                     // flags
      break;
    case 0x02:  // INF: answer for the requested protocol
      put_u8(out, 0, req_len >= 1 ? req[0] : 0);
      break;
    default:
      break;
  }
  return len;
}

void Device::handle_cfg(uint8_t id, const uint8_t *p, uint16_t len, uint32_t now_ms, Writer w, void *ctx,
                        Actions &act) {
  uint8_t out[128];
  switch (id) {
    case 0x00: {  // CFG-PRT
      if (len <= 1) {
        const uint8_t port = len == 1 ? p[0] : 1;
        memset(out, 0, 20);
        put_u8(out, 0, port);
        put_u32(out, 4, 0x000008D0);  // 8N1
        put_u32(out, 8, cfg_.baud);
        put_u16(out, 12, cfg_.in_proto);
        put_u16(out, 14, cfg_.out_proto);
        send(kCfg, 0x00, out, 20, w, ctx);
        ack(true, kCfg, id, w, ctx);
        return;
      }
      if (len >= 20) {
        const uint8_t port = p[0];
        if (port == 1 || port == 3) {
          cfg_.in_proto = static_cast<uint8_t>(get_u16(p, 12) & 0x03);
          cfg_.out_proto = static_cast<uint8_t>(get_u16(p, 14) & 0x03);
          const uint32_t baud = get_u32(p, 8);
          if (valid_baud(baud) && baud != cfg_.baud) {
            cfg_.baud = baud;
            act.baud_changed = true;
          }
        }
        ack(true, kCfg, id, w, ctx);
        return;
      }
      ack(false, kCfg, id, w, ctx);
      unknown_.add_ubx(kCfg, id, p, len, false, now_ms);
      return;
    }

    case 0x01: {  // CFG-MSG
      if (len == 2) {
        const uint8_t r = rate(p[0], p[1]);
        const uint8_t resp[8] = {p[0], p[1], 0, r, 0, r, 0, 0};
        send(kCfg, 0x01, resp, 8, w, ctx);
        ack(true, kCfg, id, w, ctx);
        if (!is_supported_output(p[0], p[1])) unknown_.add_ubx(kCfg, id, p, len, true, now_ms);
        return;
      }
      if (len == 3 || len == 8) {
        const uint8_t r = len == 3 ? p[2] : (p[3] ? p[3] : p[5]);  // UART1, else USB
        set_rate(p[0], p[1], r);
        ack(true, kCfg, id, w, ctx);
        if (!is_supported_output(p[0], p[1]) && r != 0) unknown_.add_ubx(kCfg, id, p, len, true, now_ms);
        return;
      }
      ack(false, kCfg, id, w, ctx);
      unknown_.add_ubx(kCfg, id, p, len, false, now_ms);
      return;
    }

    case 0x08: {  // CFG-RATE
      if (len == 0) {
        put_u16(out, 0, cfg_.meas_rate_ms);
        put_u16(out, 2, cfg_.nav_rate);
        put_u16(out, 4, 1);  // timeRef: GPS
        send(kCfg, 0x08, out, 6, w, ctx);
        ack(true, kCfg, id, w, ctx);
        return;
      }
      if (len >= 6) {
        uint16_t meas = get_u16(p, 0);
        uint16_t nav = get_u16(p, 2);
        if (meas < 100) meas = 100;  // 10 Hz max
        if (nav < 1) nav = 1;
        if (meas != cfg_.meas_rate_ms || nav != cfg_.nav_rate) {
          cfg_.meas_rate_ms = meas;
          cfg_.nav_rate = nav;
          act.rate_changed = true;
        }
        ack(true, kCfg, id, w, ctx);
        return;
      }
      ack(false, kCfg, id, w, ctx);
      return;
    }

    case 0x09:  // CFG-CFG (save / load / clear): nothing to do
      ack(true, kCfg, id, w, ctx);
      return;

    case 0x04:  // CFG-RST: no ACK on a real module. Keep the config.
      act.reset = true;
      unknown_.add_ubx(kCfg, id, p, len, false, now_ms);
      return;

    case 0x8A:  // CFG-VALSET: not on M8 (protocol 18)
    case 0x8B:  // CFG-VALGET
    case 0x8C:  // CFG-VALDEL
      ack(false, kCfg, id, w, ctx);
      unknown_.add_ubx(kCfg, id, p, len, false, now_ms);
      return;

    default:
      break;
  }

  // Generic CFG: store on set, echo on poll.
  const int key_off = (id == 0x31 || id == 0x02) ? 0 : -1;  // TP5: tpIdx, INF: protocolID
  const bool is_poll = len == 0 || (key_off == 0 && len == 1);
  if (is_poll) {
    const Stored *st = find_stored(kCfg, id, len == 1 ? p[0] : -1);
    if (st) {
      send(kCfg, id, st->data, st->len, w, ctx);
    } else {
      const size_t n = default_cfg(id, p, len, out);
      if (n == 0) {
        ack(false, kCfg, id, w, ctx);
        unknown_.add_ubx(kCfg, id, p, len, false, now_ms);
        return;
      }
      send(kCfg, id, out, n, w, ctx);
    }
    ack(true, kCfg, id, w, ctx);
    if (!is_known_cfg(id)) unknown_.add_ubx(kCfg, id, p, len, true, now_ms);
    return;
  }
  store(kCfg, id, p, len, key_off);
  ack(true, kCfg, id, w, ctx);
  if (!is_known_cfg(id) || len > sizeof(stored_[0].data)) unknown_.add_ubx(kCfg, id, p, len, true, now_ms);
}

void Device::on_ubx(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len, uint32_t now_ms, Writer w, void *ctx,
                    Actions &act) {
  if (cls == kCfg) {
    handle_cfg(id, p, len, now_ms, w, ctx, act);
    return;
  }
  if (cls == kMon && len == 0) {
    uint8_t out[320];
    if (id == kMonVer) {
      send(kMon, id, out, enc_mon_ver(out), w, ctx);
      return;
    }
    if (id == kMonHw) {
      send(kMon, id, out, enc_mon_hw(last_, out), w, ctx);
      return;
    }
    if (id == kMonHw2) {
      send(kMon, id, out, enc_mon_hw2(last_, out), w, ctx);
      return;
    }
  }
  if (cls == kNav && len == 0 && have_last_ && poll_nav(id, w, ctx)) return;
  unknown_.add_ubx(cls, id, p, len, false, now_ms);
}

void Device::on_nmea(const char *line, uint32_t now_ms, Actions &act) {
  // Check the checksum when there is one.
  const char *star = strchr(line, '*');
  if (star && strlen(star) >= 3) {
    const unsigned cs = static_cast<unsigned>(strtoul(star + 1, nullptr, 16));
    if (cs != nmea::checksum(line)) {
      unknown_.add_nmea(line, now_ms);
      return;
    }
  }

  // Split the fields (copy without the checksum).
  char buf[Parser::kMaxLine + 1];
  strncpy(buf, line, sizeof buf - 1);
  buf[sizeof buf - 1] = 0;
  if (char *s = strchr(buf, '*')) *s = 0;
  const char *f[12] = {};
  int nf = 0;
  for (char *tok = buf; tok && nf < 12;) {
    f[nf++] = tok;
    char *c = strchr(tok, ',');
    if (c) *c = 0;
    tok = c ? c + 1 : nullptr;
  }

  if (nf >= 7 && strcmp(f[0], "$PUBX") == 0 && strcmp(f[1], "41") == 0) {
    // $PUBX,41,portId,inProto,outProto,baudrate,autobauding
    const int port = atoi(f[2]);
    if (port == 1 || port == 3) {
      cfg_.in_proto = static_cast<uint8_t>(strtoul(f[3], nullptr, 16) & 0x03);
      cfg_.out_proto = static_cast<uint8_t>(strtoul(f[4], nullptr, 16) & 0x03);
      const uint32_t baud = static_cast<uint32_t>(strtoul(f[5], nullptr, 10));
      if (valid_baud(baud) && baud != cfg_.baud) {
        cfg_.baud = baud;
        act.baud_changed = true;
      }
    }
    return;
  }
  if (nf >= 7 && strcmp(f[0], "$PUBX") == 0 && strcmp(f[1], "40") == 0) {
    // $PUBX,40,msgId,rddc,rus1,rus2,rusb,rspi
    static const char *kIds[] = {"GGA", "GLL", "GSA", "GSV", "RMC", "VTG"};
    for (int i = 0; i < nmea::kMsgCount; ++i) {
      if (strcmp(f[2], kIds[i]) == 0) {
        cfg_.nmea.rate[i] = static_cast<uint8_t>(atoi(f[4]));
        return;
      }
    }
  }
  unknown_.add_nmea(line, now_ms);
}

void Device::build_epoch(const ReceiverState &s, uint32_t epoch, Writer w, void *ctx) {
  last_ = s;
  have_last_ = true;
  if (!(cfg_.out_proto & kProtoUbx)) return;

  struct Out {
    uint8_t cls, id;
    size_t (*enc)(const ReceiverState &, uint8_t *);
  };
  static const Out kOut[] = {
      {kNav, kNavPosllh, enc_nav_posllh}, {kNav, kNavStatus, enc_nav_status},   {kNav, kNavDop, enc_nav_dop},
      {kNav, kNavSol, enc_nav_sol},       {kNav, kNavPvt, enc_nav_pvt},         {kNav, kNavVelned, enc_nav_velned},
      {kNav, kNavTimegps, enc_nav_timegps}, {kNav, kNavTimeutc, enc_nav_timeutc}, {kNav, kNavSat, enc_nav_sat},
      {kNav, kNavSvinfo, enc_nav_svinfo}, {kMon, kMonHw, enc_mon_hw},       {kMon, kMonHw2, enc_mon_hw2},
  };
  uint8_t p[320];
  for (const Out &o : kOut) {
    const uint8_t r = rate(o.cls, o.id);
    if (r == 0 || epoch % r != 0) continue;
    const size_t n = o.enc(s, p);
    send(o.cls, o.id, p, n, w, ctx);
  }
}

}  // namespace ubx
