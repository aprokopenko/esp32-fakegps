// Host tests for the UBX codec, the parser, the encoders and the emulated device.
#include <unity.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "gps_time.h"
#include "nmea.h"
#include "receiver_state.h"
#include "ubx.h"

void setUp() {}
void tearDown() {}

#define ASSERT_NEAR(exp, act, eps, msg)                                                       \
  do {                                                                                        \
    char m_[200];                                                                             \
    const double e_ = (exp), a_ = (act);                                                      \
    snprintf(m_, sizeof m_, "%s (expected %.9g, got %.9g, eps %.3g)", msg, e_, a_, (double)(eps)); \
    TEST_ASSERT_TRUE_MESSAGE(fabs(e_ - a_) <= (eps), m_);                                     \
  } while (0)

// ---- Helpers ----------------------------------------------------------------

typedef std::vector<uint8_t> Bytes;

// Writer that keeps all bytes in a vector.
static void capture(const uint8_t *data, size_t len, void *ctx) {
  Bytes *b = static_cast<Bytes *>(ctx);
  b->insert(b->end(), data, data + len);
}

struct Frame {
  uint8_t cls, id;
  Bytes payload;
};

// Split a byte stream into UBX frames. Bad frames are counted.
static std::vector<Frame> split(const Bytes &bytes, int *bad = nullptr) {
  ubx::Parser p;
  std::vector<Frame> out;
  if (bad) *bad = 0;
  for (uint8_t b : bytes) {
    const ubx::Parser::Result r = p.feed(b);
    if (r == ubx::Parser::Result::Ubx) {
      out.push_back(Frame{p.cls(), p.id(), Bytes(p.payload(), p.payload() + p.len())});
    } else if (r == ubx::Parser::Result::BadChecksum && bad) {
      ++*bad;
    }
  }
  return out;
}

static Bytes make_frame(uint8_t cls, uint8_t id, const Bytes &payload) {
  Bytes out(ubx::kOverhead + payload.size());
  const size_t n = ubx::frame(cls, id, payload.data(), static_cast<uint16_t>(payload.size()), out.data(), out.size());
  TEST_ASSERT_EQUAL_UINT(out.size(), n);
  return out;
}

static uint16_t u16(const Bytes &p, size_t off) { return static_cast<uint16_t>(p[off] | (p[off + 1] << 8)); }
static uint32_t u32(const Bytes &p, size_t off) {
  return static_cast<uint32_t>(u16(p, off)) | (static_cast<uint32_t>(u16(p, off + 2)) << 16);
}
static int32_t i32(const Bytes &p, size_t off) { return static_cast<int32_t>(u32(p, off)); }

// State used by the encoder tests. UTC 2025-12-09 11:33:20.000.
static ReceiverState make_state() {
  ReceiverState s;
  s.output_enabled = true;
  s.time_valid = true;
  s.utc_ms = 1765280000000LL;
  s.uptime_ms = 123456;
  s.ttff_ms = 45000;
  s.fix = FixType::Fix3D;
  s.lat = 50.4501;
  s.lon = 30.5234;
  s.alt_msl_m = 180.0f;
  s.geoid_sep_m = 25.0f;
  s.vel_n_mps = 1.0f;
  s.vel_e_mps = 2.0f;
  s.vel_d_mps = 0.0f;
  s.speed_mps = std::sqrt(5.0f);
  s.course_deg = 63.43f;
  s.hdop = 0.8f;
  s.vdop = 1.2f;
  s.pdop = 1.44f;
  s.h_acc_m = 2.0f;
  s.v_acc_m = 3.0f;
  s.s_acc_mps = 0.2f;
  s.num_used = 9;
  s.num_sats = 3;
  s.sats[0] = SatInfo{Gnss::Gps, 5, 45, 120, 40, true};
  s.sats[1] = SatInfo{Gnss::Glonass, 3, 20, 250, 30, false};
  s.sats[2] = SatInfo{Gnss::Galileo, 7, -5, 10, 25, true};
  return s;
}

static ReceiverState make_nofix_state() {
  ReceiverState s;
  s.output_enabled = true;
  s.time_valid = true;
  s.utc_ms = 1765280000000LL;
  return s;
}

// Build a $PUBX line with the right checksum. Body is the text between '$' and '*'.
static std::string nmea_line(const std::string &body) {
  const std::string head = "$" + body;
  char tail[8];
  snprintf(tail, sizeof tail, "*%02X", nmea::checksum(head.c_str()));
  return head + tail;
}

// Send one UBX message to the device. Returns the frames that the device wrote.
struct Dev {
  ubx::Device d;
  ubx::Device::Actions act;
  uint32_t now = 1000;

  std::vector<Frame> send(uint8_t cls, uint8_t id, const Bytes &payload) {
    Bytes out;
    act = ubx::Device::Actions{};
    d.on_ubx(cls, id, payload.data(), static_cast<uint16_t>(payload.size()), now, capture, &out, act);
    now += 10;
    return split(out);
  }

  Bytes send_raw(uint8_t cls, uint8_t id, const Bytes &payload) {
    Bytes out;
    act = ubx::Device::Actions{};
    d.on_ubx(cls, id, payload.data(), static_cast<uint16_t>(payload.size()), now, capture, &out, act);
    now += 10;
    return out;
  }

  std::vector<Frame> epoch(const ReceiverState &s, uint32_t n) {
    Bytes out;
    d.build_epoch(s, n, capture, &out);
    return split(out);
  }

  // Let the device send UBX on UART1 (CFG-PRT, same baud).
  void enable_ubx_out() {
    Bytes p(20, 0);
    p[0] = 1;
    p[8] = 0x80;  // 9600 = 0x2580
    p[9] = 0x25;
    p[12] = 3;
    p[14] = 3;
    send(ubx::kCfg, 0x00, p);
  }
};

static void expect_ack(const Frame &f, bool ok, uint8_t cls, uint8_t id) {
  TEST_ASSERT_EQUAL_HEX8(ubx::kAck, f.cls);
  TEST_ASSERT_EQUAL_HEX8(ok ? 0x01 : 0x00, f.id);
  TEST_ASSERT_EQUAL_UINT(2, f.payload.size());
  TEST_ASSERT_EQUAL_HEX8(cls, f.payload[0]);
  TEST_ASSERT_EQUAL_HEX8(id, f.payload[1]);
}

static Bytes msg_payload(uint8_t cls, uint8_t id, uint8_t rate) { return Bytes{cls, id, rate}; }

// ---- frame() and checksum() ---------------------------------------------------

void test_frame_ack_ack() {
  const uint8_t payload[2] = {0x06, 0x00};
  uint8_t out[16];
  const size_t n = ubx::frame(0x05, 0x01, payload, 2, out, sizeof out);
  const uint8_t expect[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x00, 0x0E, 0x37};
  TEST_ASSERT_EQUAL_UINT(sizeof expect, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, out, sizeof expect);
}

void test_frame_empty_payload() {
  uint8_t out[8];
  const size_t n = ubx::frame(0x0A, 0x04, nullptr, 0, out, sizeof out);
  TEST_ASSERT_EQUAL_UINT(8, n);
  TEST_ASSERT_EQUAL_HEX8(0xB5, out[0]);
  TEST_ASSERT_EQUAL_HEX8(0x62, out[1]);
  TEST_ASSERT_EQUAL_HEX8(0x0A, out[2]);
  TEST_ASSERT_EQUAL_HEX8(0x04, out[3]);
  TEST_ASSERT_EQUAL_HEX8(0x00, out[4]);
  TEST_ASSERT_EQUAL_HEX8(0x00, out[5]);
  // Bytes 0A 04 00 00. a: 0A, 0E, 0E, 0E. b: 0A, 18, 26, 34.
  TEST_ASSERT_EQUAL_HEX8(0x0E, out[6]);
  TEST_ASSERT_EQUAL_HEX8(0x34, out[7]);
}

void test_frame_cap_too_small() {
  const uint8_t payload[2] = {0x06, 0x00};
  uint8_t out[16];
  TEST_ASSERT_EQUAL_UINT(0, ubx::frame(0x05, 0x01, payload, 2, out, 9));
  TEST_ASSERT_EQUAL_UINT(0, ubx::frame(0x05, 0x01, payload, 2, out, 0));
  TEST_ASSERT_EQUAL_UINT(10, ubx::frame(0x05, 0x01, payload, 2, out, 10));
}

void test_checksum_hand_computed() {
  uint8_t a = 0xAA, b = 0xAA;
  const uint8_t d1[] = {0x01, 0x02, 0x03};
  // a: 1, 3, 6. b: 1, 4, 10.
  ubx::checksum(d1, sizeof d1, a, b);
  TEST_ASSERT_EQUAL_HEX8(0x06, a);
  TEST_ASSERT_EQUAL_HEX8(0x0A, b);

  // Wrap around: a: 0xFF, 0x101 -> 0x01. b: 0xFF, 0x1FF + 0x01 = 0x200 -> 0x00.
  const uint8_t d2[] = {0xFF, 0x02};
  ubx::checksum(d2, sizeof d2, a, b);
  TEST_ASSERT_EQUAL_HEX8(0x01, a);
  TEST_ASSERT_EQUAL_HEX8(0x00, b);

  ubx::checksum(d2, 0, a, b);
  TEST_ASSERT_EQUAL_HEX8(0x00, a);
  TEST_ASSERT_EQUAL_HEX8(0x00, b);
}

// ---- Parser -------------------------------------------------------------------

static void round_trip(size_t len) {
  Bytes payload(len);
  for (size_t i = 0; i < len; ++i) payload[i] = static_cast<uint8_t>(i * 7 + 3);
  const std::vector<Frame> f = split(make_frame(0x01, 0x07, payload));
  TEST_ASSERT_EQUAL_UINT(1, f.size());
  TEST_ASSERT_EQUAL_HEX8(0x01, f[0].cls);
  TEST_ASSERT_EQUAL_HEX8(0x07, f[0].id);
  TEST_ASSERT_EQUAL_UINT(len, f[0].payload.size());
  if (len) TEST_ASSERT_EQUAL_UINT8_ARRAY(payload.data(), f[0].payload.data(), len);
}

void test_parser_round_trip_len0() { round_trip(0); }
void test_parser_round_trip_len1() { round_trip(1); }
void test_parser_round_trip_len100() { round_trip(100); }

void test_parser_max_payload_ok() { round_trip(ubx::Parser::kMaxPayload); }

void test_parser_skips_garbage() {
  Bytes in = {0x00, 0xFF, 0x12, 0xB5, 0x00, 0x62, 0xB5, 0xB5};
  const Bytes f = make_frame(0x05, 0x01, Bytes{0x06, 0x00});
  in.insert(in.end(), f.begin(), f.end());
  int bad = 0;
  const std::vector<Frame> out = split(in, &bad);
  TEST_ASSERT_EQUAL_INT(0, bad);
  TEST_ASSERT_EQUAL_UINT(1, out.size());
  TEST_ASSERT_EQUAL_HEX8(0x05, out[0].cls);
  TEST_ASSERT_EQUAL_HEX8(0x01, out[0].id);
}

void test_parser_bad_checksum() {
  Bytes f = make_frame(0x05, 0x01, Bytes{0x06, 0x00});
  f.back() ^= 0x01;
  int bad = 0;
  const std::vector<Frame> out = split(f, &bad);
  TEST_ASSERT_EQUAL_INT(1, bad);
  TEST_ASSERT_EQUAL_UINT(0, out.size());
}

void test_parser_bad_checksum_result_value() {
  Bytes f = make_frame(0x05, 0x01, Bytes{0x06, 0x00});
  f[f.size() - 2] ^= 0x40;
  ubx::Parser p;
  ubx::Parser::Result last = ubx::Parser::Result::None;
  for (uint8_t b : f) last = p.feed(b);
  TEST_ASSERT_TRUE(last == ubx::Parser::Result::BadChecksum);
}

void test_parser_too_long_payload_recovers() {
  // The length is valid for the checksum, but longer than kMaxPayload.
  Bytes big(ubx::Parser::kMaxPayload + 88, 0x55);
  Bytes in = make_frame(0x01, 0x35, big);
  const Bytes good = make_frame(0x05, 0x01, Bytes{0x06, 0x01});
  in.insert(in.end(), good.begin(), good.end());
  int bad = 0;
  const std::vector<Frame> out = split(in, &bad);
  TEST_ASSERT_EQUAL_INT(1, bad);
  TEST_ASSERT_EQUAL_UINT(1, out.size());
  TEST_ASSERT_EQUAL_HEX8(0x05, out[0].cls);
  TEST_ASSERT_EQUAL_UINT(2, out[0].payload.size());
  TEST_ASSERT_EQUAL_HEX8(0x01, out[0].payload[1]);
}

void test_parser_nmea_line() {
  const char *text = "$PUBX,41,1,0003,0001,115200,0*1E";
  const std::string in = std::string(text) + "\r\n";
  ubx::Parser p;
  int n = 0;
  for (char c : in) {
    if (p.feed(static_cast<uint8_t>(c)) == ubx::Parser::Result::Nmea) {
      ++n;
      TEST_ASSERT_EQUAL_STRING(text, p.nmea_line());
    }
  }
  TEST_ASSERT_EQUAL_INT(1, n);
}

void test_parser_nmea_checksum_literal() {
  TEST_ASSERT_EQUAL_HEX8(0x1E, nmea::checksum("$PUBX,41,1,0003,0001,115200,0*1E"));
}

void test_parser_nmea_then_frame() {
  const std::string line = "$PUBX,41,1,0003,0001,115200,0*1E\r\n";
  Bytes in(line.begin(), line.end());
  const Bytes f = make_frame(0x0A, 0x04, Bytes{});
  in.insert(in.end(), f.begin(), f.end());
  ubx::Parser p;
  int nmea_n = 0, ubx_n = 0;
  for (uint8_t b : in) {
    const ubx::Parser::Result r = p.feed(b);
    if (r == ubx::Parser::Result::Nmea) ++nmea_n;
    if (r == ubx::Parser::Result::Ubx) ++ubx_n;
  }
  TEST_ASSERT_EQUAL_INT(1, nmea_n);
  TEST_ASSERT_EQUAL_INT(1, ubx_n);
}

void test_parser_nmea_interrupted_by_frame() {
  const std::string part = "$PUBX,41,1,00";
  Bytes in(part.begin(), part.end());
  const Bytes f = make_frame(0x05, 0x01, Bytes{0x06, 0x00});
  in.insert(in.end(), f.begin(), f.end());
  int nmea_n = 0;
  ubx::Parser p;
  std::vector<Frame> out;
  for (uint8_t b : in) {
    const ubx::Parser::Result r = p.feed(b);
    if (r == ubx::Parser::Result::Nmea) ++nmea_n;
    if (r == ubx::Parser::Result::Ubx) out.push_back(Frame{p.cls(), p.id(), Bytes(p.payload(), p.payload() + p.len())});
  }
  TEST_ASSERT_EQUAL_INT(0, nmea_n);
  TEST_ASSERT_EQUAL_UINT(1, out.size());
  TEST_ASSERT_EQUAL_HEX8(0x05, out[0].cls);
}

void test_parser_nmea_too_long_is_dropped() {
  std::string in = "$";
  in.append(ubx::Parser::kMaxLine + 10, 'A');
  in += "\r\n";
  ubx::Parser p;
  for (char c : in) TEST_ASSERT_FALSE(p.feed(static_cast<uint8_t>(c)) == ubx::Parser::Result::Nmea);
}

// ---- NAV-PVT --------------------------------------------------------------------

void test_nav_pvt_fix() {
  uint8_t buf[128];
  const ReceiverState s = make_state();
  TEST_ASSERT_EQUAL_UINT(92, ubx::enc_nav_pvt(s, buf));
  const Bytes p(buf, buf + 92);
  TEST_ASSERT_EQUAL_UINT32(214418000u, u32(p, 0));
  TEST_ASSERT_EQUAL_UINT16(2025, u16(p, 4));
  TEST_ASSERT_EQUAL_UINT8(12, p[6]);
  TEST_ASSERT_EQUAL_UINT8(9, p[7]);
  TEST_ASSERT_EQUAL_UINT8(11, p[8]);
  TEST_ASSERT_EQUAL_UINT8(33, p[9]);
  TEST_ASSERT_EQUAL_UINT8(20, p[10]);
  TEST_ASSERT_EQUAL_HEX8(0x07, p[11]);
  TEST_ASSERT_EQUAL_INT32(0, i32(p, 16));  // nano
  TEST_ASSERT_EQUAL_UINT8(3, p[20]);
  TEST_ASSERT_EQUAL_UINT8(1, p[21] & 0x01);
  TEST_ASSERT_EQUAL_UINT8(9, p[23]);
  TEST_ASSERT_EQUAL_INT32(305234000, i32(p, 24));
  TEST_ASSERT_EQUAL_INT32(504501000, i32(p, 28));
  TEST_ASSERT_EQUAL_INT32(205000, i32(p, 32));
  TEST_ASSERT_EQUAL_INT32(180000, i32(p, 36));
  TEST_ASSERT_EQUAL_UINT32(2000, u32(p, 40));
  TEST_ASSERT_EQUAL_UINT32(3000, u32(p, 44));
  TEST_ASSERT_EQUAL_INT32(1000, i32(p, 48));
  TEST_ASSERT_EQUAL_INT32(2000, i32(p, 52));
  TEST_ASSERT_EQUAL_INT32(0, i32(p, 56));
  ASSERT_NEAR(2236, i32(p, 60), 1, "gSpeed");
  ASSERT_NEAR(6343000, i32(p, 64), 1, "headMot");
  TEST_ASSERT_EQUAL_UINT32(200, u32(p, 68));  // sAcc
  TEST_ASSERT_EQUAL_UINT16(144, u16(p, 76));
}

void test_nav_pvt_milliseconds() {
  ReceiverState s = make_state();
  s.utc_ms += 250;
  uint8_t buf[128];
  ubx::enc_nav_pvt(s, buf);
  const Bytes p(buf, buf + 92);
  TEST_ASSERT_EQUAL_UINT32(214418250u, u32(p, 0));
  TEST_ASSERT_EQUAL_INT32(250000000, i32(p, 16));
}

void test_nav_pvt_no_fix() {
  uint8_t buf[128];
  const ReceiverState s = make_nofix_state();
  TEST_ASSERT_EQUAL_UINT(92, ubx::enc_nav_pvt(s, buf));
  TEST_ASSERT_EQUAL_UINT8(0, buf[20]);
  TEST_ASSERT_EQUAL_UINT8(0, buf[21] & 0x01);
  TEST_ASSERT_EQUAL_UINT8(0, buf[23]);
}

void test_nav_pvt_time_invalid() {
  ReceiverState s = make_state();
  s.time_valid = false;
  uint8_t buf[128];
  ubx::enc_nav_pvt(s, buf);
  TEST_ASSERT_EQUAL_HEX8(0x00, buf[11]);
}

// ---- NAV-STATUS, NAV-SOL, NAV-DOP ---------------------------------------------

void test_nav_status() {
  uint8_t buf[32];
  const ReceiverState s = make_state();
  TEST_ASSERT_EQUAL_UINT(16, ubx::enc_nav_status(s, buf));
  const Bytes p(buf, buf + 16);
  TEST_ASSERT_EQUAL_UINT32(214418000u, u32(p, 0));
  TEST_ASSERT_EQUAL_UINT8(3, p[4]);
  TEST_ASSERT_EQUAL_HEX8(0x0D, p[5]);
  TEST_ASSERT_EQUAL_UINT32(45000, u32(p, 8));
  TEST_ASSERT_EQUAL_UINT32(123456, u32(p, 12));
}

void test_nav_status_no_fix() {
  uint8_t buf[32];
  const ReceiverState s = make_nofix_state();
  ubx::enc_nav_status(s, buf);
  TEST_ASSERT_EQUAL_UINT8(0, buf[4]);
  TEST_ASSERT_EQUAL_HEX8(0x0C, buf[5]);  // time flags only
}

// WGS84 geodetic -> ECEF, written again here on purpose.
static void ecef(double lat_deg, double lon_deg, double h, double &x, double &y, double &z) {
  const double a = 6378137.0;
  const double f = 1.0 / 298.257223563;
  const double e2 = f * (2.0 - f);
  const double pi = 3.14159265358979323846;
  const double lat = lat_deg * pi / 180.0, lon = lon_deg * pi / 180.0;
  const double n = a / sqrt(1.0 - e2 * sin(lat) * sin(lat));
  x = (n + h) * cos(lat) * cos(lon);
  y = (n + h) * cos(lat) * sin(lon);
  z = (n * (1.0 - e2) + h) * sin(lat);
}

void test_nav_sol() {
  uint8_t buf[64];
  const ReceiverState s = make_state();
  TEST_ASSERT_EQUAL_UINT(52, ubx::enc_nav_sol(s, buf));
  const Bytes p(buf, buf + 52);
  TEST_ASSERT_EQUAL_UINT32(214418000u, u32(p, 0));
  TEST_ASSERT_EQUAL_UINT16(2396, u16(p, 8));
  TEST_ASSERT_EQUAL_UINT8(3, p[10]);
  TEST_ASSERT_EQUAL_UINT8(1, p[11] & 0x01);
  double x, y, z;
  ecef(50.4501, 30.5234, 205.0, x, y, z);
  ASSERT_NEAR(x, i32(p, 12) / 100.0, 1.0, "ecefX");
  ASSERT_NEAR(y, i32(p, 16) / 100.0, 1.0, "ecefY");
  ASSERT_NEAR(z, i32(p, 20) / 100.0, 1.0, "ecefZ");
  TEST_ASSERT_EQUAL_UINT16(144, u16(p, 44));
  TEST_ASSERT_EQUAL_UINT8(9, p[47]);
}

void test_nav_dop() {
  uint8_t buf[32];
  const ReceiverState s = make_state();
  TEST_ASSERT_EQUAL_UINT(18, ubx::enc_nav_dop(s, buf));
  const Bytes p(buf, buf + 18);
  TEST_ASSERT_EQUAL_UINT32(214418000u, u32(p, 0));
  TEST_ASSERT_EQUAL_UINT16(144, u16(p, 6));   // pDOP
  TEST_ASSERT_EQUAL_UINT16(120, u16(p, 10));  // vDOP
  TEST_ASSERT_EQUAL_UINT16(80, u16(p, 12));   // hDOP
}

// ---- NAV-SAT --------------------------------------------------------------------

void test_nav_sat() {
  uint8_t buf[320];
  const ReceiverState s = make_state();
  const size_t n = ubx::enc_nav_sat(s, buf);
  TEST_ASSERT_EQUAL_UINT(8 + 12 * 3, n);
  const Bytes p(buf, buf + n);
  TEST_ASSERT_EQUAL_UINT8(3, p[5]);  // numSvs
  // GPS 5: used
  TEST_ASSERT_EQUAL_UINT8(0, p[8]);
  TEST_ASSERT_EQUAL_UINT8(5, p[9]);
  TEST_ASSERT_EQUAL_UINT8(40, p[10]);
  TEST_ASSERT_EQUAL_UINT8(45, p[11]);
  TEST_ASSERT_EQUAL_UINT16(120, u16(p, 12));
  TEST_ASSERT_TRUE((u32(p, 16) & (1u << 3)) != 0);
  // GLONASS 3: tracked, not used
  TEST_ASSERT_EQUAL_UINT8(6, p[20]);
  TEST_ASSERT_EQUAL_UINT8(3, p[21]);
  TEST_ASSERT_EQUAL_UINT8(30, p[22]);
  TEST_ASSERT_TRUE((u32(p, 28) & (1u << 3)) == 0);
  // Galileo 7: used
  TEST_ASSERT_EQUAL_UINT8(2, p[32]);
  TEST_ASSERT_EQUAL_UINT8(7, p[33]);
  TEST_ASSERT_EQUAL_UINT8(25, p[34]);
  TEST_ASSERT_EQUAL_INT8(-5, static_cast<int8_t>(p[35]));
  TEST_ASSERT_TRUE((u32(p, 40) & (1u << 3)) != 0);
}

void test_nav_svinfo() {
  uint8_t buf[320];
  const ReceiverState s = make_state();
  const size_t n = ubx::enc_nav_svinfo(s, buf);
  TEST_ASSERT_EQUAL_UINT(8 + 12 * 3, n);
  const Bytes p(buf, buf + n);
  TEST_ASSERT_EQUAL_UINT8(3, p[4]);                    // numCh
  TEST_ASSERT_EQUAL_UINT8(ubx::kChipGenM8, p[5] & 0x07);  // chipGen: u-blox 8
  // GPS 5: used
  TEST_ASSERT_EQUAL_UINT8(5, p[9]);
  TEST_ASSERT_EQUAL_HEX8(0x0D, p[10]);  // svUsed, orbitAvail, orbitEph
  TEST_ASSERT_EQUAL_UINT8(7, p[11]);
  TEST_ASSERT_EQUAL_UINT8(40, p[12]);
  TEST_ASSERT_EQUAL_UINT8(45, p[13]);
  TEST_ASSERT_EQUAL_UINT16(120, u16(p, 14));
  // GLONASS 3: tracked, not used
  TEST_ASSERT_EQUAL_UINT8(67, p[21]);
  TEST_ASSERT_EQUAL_HEX8(0x0C, p[22]);
  TEST_ASSERT_EQUAL_UINT8(4, p[23]);
  // Galileo 7
  TEST_ASSERT_EQUAL_UINT8(217, p[33]);
  TEST_ASSERT_EQUAL_INT8(-5, static_cast<int8_t>(p[37]));
}

void test_nav_sat_empty() {
  uint8_t buf[32];
  ReceiverState s = make_nofix_state();
  TEST_ASSERT_EQUAL_UINT(8, ubx::enc_nav_sat(s, buf));
  TEST_ASSERT_EQUAL_UINT8(0, buf[5]);
}

// ---- MON-HW, MON-VER ---------------------------------------------------------

static uint8_t jam_state(uint8_t jam) {
  uint8_t buf[64];
  ReceiverState s = make_state();
  s.jam_ind = jam;
  TEST_ASSERT_EQUAL_UINT(60, ubx::enc_mon_hw(s, buf));
  TEST_ASSERT_EQUAL_UINT8(jam, buf[45]);
  return static_cast<uint8_t>((buf[22] >> 2) & 0x03);
}

void test_mon_hw_jamming_state() {
  TEST_ASSERT_EQUAL_UINT8(1, jam_state(50));
  TEST_ASSERT_EQUAL_UINT8(2, jam_state(150));
  TEST_ASSERT_EQUAL_UINT8(3, jam_state(230));
  TEST_ASSERT_EQUAL_UINT8(1, jam_state(0));
}

void test_mon_ver() {
  uint8_t buf[320];
  TEST_ASSERT_EQUAL_UINT(190, ubx::enc_mon_ver(buf));
  TEST_ASSERT_EQUAL_INT(0, strncmp(reinterpret_cast<char *>(buf), "ROM CORE 3.01", 13));
  bool found = false;
  for (size_t off = 40; off + 30 <= 190; off += 30) {
    if (strncmp(reinterpret_cast<char *>(buf + off), "PROTVER=18.00", 30) == 0) found = true;
  }
  TEST_ASSERT_TRUE_MESSAGE(found, "PROTVER=18.00 not in the extensions");
}

// ---- Other NAV encoders ---------------------------------------------------------

void test_nav_posllh_velned_time() {
  uint8_t buf[64];
  const ReceiverState s = make_state();
  TEST_ASSERT_EQUAL_UINT(28, ubx::enc_nav_posllh(s, buf));
  Bytes p(buf, buf + 28);
  TEST_ASSERT_EQUAL_INT32(305234000, i32(p, 4));
  TEST_ASSERT_EQUAL_INT32(504501000, i32(p, 8));
  TEST_ASSERT_EQUAL_INT32(205000, i32(p, 12));
  TEST_ASSERT_EQUAL_INT32(180000, i32(p, 16));

  TEST_ASSERT_EQUAL_UINT(36, ubx::enc_nav_velned(s, buf));
  p = Bytes(buf, buf + 36);
  TEST_ASSERT_EQUAL_INT32(100, i32(p, 4));
  TEST_ASSERT_EQUAL_INT32(200, i32(p, 8));
  ASSERT_NEAR(224, u32(p, 20), 1, "gSpeed cm/s");

  TEST_ASSERT_EQUAL_UINT(16, ubx::enc_nav_timegps(s, buf));
  p = Bytes(buf, buf + 16);
  TEST_ASSERT_EQUAL_UINT16(2396, u16(p, 8));
  TEST_ASSERT_EQUAL_UINT8(18, p[10]);

  TEST_ASSERT_EQUAL_UINT(20, ubx::enc_nav_timeutc(s, buf));
  p = Bytes(buf, buf + 20);
  TEST_ASSERT_EQUAL_UINT16(2025, u16(p, 12));
  TEST_ASSERT_EQUAL_UINT8(12, p[14]);
  TEST_ASSERT_EQUAL_UINT8(9, p[15]);
  TEST_ASSERT_EQUAL_UINT8(11, p[16]);
  TEST_ASSERT_EQUAL_UINT8(33, p[17]);
  TEST_ASSERT_EQUAL_UINT8(20, p[18]);
}

// ---- Device: power on and NMEA ---------------------------------------------------

void test_device_power_on_defaults() {
  Dev t;
  TEST_ASSERT_EQUAL_UINT32(9600, t.d.cfg().baud);
  TEST_ASSERT_EQUAL_HEX8(ubx::kProtoNmea | ubx::kProtoUbx, t.d.cfg().out_proto);
  TEST_ASSERT_EQUAL_UINT8(0, t.d.rate(ubx::kNav, ubx::kNavPvt));
  TEST_ASSERT_EQUAL_UINT8(0, t.d.rate(ubx::kNav, ubx::kNavSat));
  TEST_ASSERT_EQUAL_UINT(0, t.epoch(make_state(), 0).size());
}

void test_device_power_on_ubx_defaults() {
  Dev t;
  ubx::Device::PowerOn po;
  po.out_ubx = true;
  po.baud = 115200;
  t.d.power_on(po);
  TEST_ASSERT_EQUAL_UINT32(115200, t.d.cfg().baud);
  TEST_ASSERT_EQUAL_HEX8(ubx::kProtoNmea | ubx::kProtoUbx, t.d.cfg().out_proto);
  TEST_ASSERT_EQUAL_UINT8(1, t.d.rate(ubx::kNav, ubx::kNavPvt));
  const std::vector<Frame> f = t.epoch(make_state(), 0);
  TEST_ASSERT_TRUE(f.size() >= 3);  // PVT, STATUS, DOP, SAT
}

void test_device_pubx41() {
  Dev t;
  ubx::Device::Actions act;
  t.d.on_nmea("$PUBX,41,1,0003,0001,115200,0*1E", 1000, act);
  TEST_ASSERT_TRUE(act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(115200, t.d.cfg().baud);
  TEST_ASSERT_EQUAL_HEX8(ubx::kProtoUbx, t.d.cfg().out_proto);
  TEST_ASSERT_EQUAL_HEX8(0x03, t.d.cfg().in_proto);
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());
}

void test_device_pubx41_bad_checksum() {
  Dev t;
  ubx::Device::Actions act;
  t.d.on_nmea("$PUBX,41,1,0003,0001,115200,0*1F", 1000, act);
  TEST_ASSERT_FALSE(act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(9600, t.d.cfg().baud);
  TEST_ASSERT_EQUAL_HEX8(ubx::kProtoNmea | ubx::kProtoUbx, t.d.cfg().out_proto);
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_TRUE(t.d.unknown().at(0).nmea);
}

void test_device_pubx41_without_checksum() {
  Dev t;
  ubx::Device::Actions act;
  t.d.on_nmea("$PUBX,41,1,0003,0001,38400,0", 1000, act);
  TEST_ASSERT_TRUE(act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(38400, t.d.cfg().baud);
}

void test_device_pubx41_invalid_baud() {
  Dev t;
  ubx::Device::Actions act;
  const std::string line = nmea_line("PUBX,41,1,0003,0001,12345,0");
  t.d.on_nmea(line.c_str(), 1000, act);
  TEST_ASSERT_FALSE(act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(9600, t.d.cfg().baud);
}

void test_device_pubx40_gsv_off() {
  Dev t;
  TEST_ASSERT_EQUAL_UINT8(1, t.d.cfg().nmea.rate[nmea::kGSV]);
  ubx::Device::Actions act;
  const std::string line = nmea_line("PUBX,40,GSV,0,0,0,0,0,0");
  t.d.on_nmea(line.c_str(), 1000, act);
  TEST_ASSERT_EQUAL_UINT8(0, t.d.cfg().nmea.rate[nmea::kGSV]);
  TEST_ASSERT_EQUAL_UINT8(1, t.d.cfg().nmea.rate[nmea::kRMC]);
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());
}

void test_device_pubx40_rate_two() {
  Dev t;
  ubx::Device::Actions act;
  const std::string line = nmea_line("PUBX,40,RMC,0,2,0,0,0,0");
  t.d.on_nmea(line.c_str(), 1000, act);
  TEST_ASSERT_EQUAL_UINT8(2, t.d.cfg().nmea.rate[nmea::kRMC]);
}

void test_device_unknown_nmea() {
  Dev t;
  ubx::Device::Actions act;
  const std::string line = nmea_line("PUBX,99,1,2,3,4,5,6");
  t.d.on_nmea(line.c_str(), 1000, act);
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_TRUE(t.d.unknown().at(0).nmea);
}

// ---- Device: CFG-MSG -----------------------------------------------------------

void test_device_cfg_msg_set_and_epoch() {
  Dev t;
  t.enable_ubx_out();
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNav, ubx::kNavPvt, 1));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x01);
  TEST_ASSERT_EQUAL_UINT8(1, t.d.rate(ubx::kNav, ubx::kNavPvt));

  const std::vector<Frame> e = t.epoch(make_state(), 0);
  TEST_ASSERT_EQUAL_UINT(1, e.size());
  TEST_ASSERT_EQUAL_HEX8(ubx::kNav, e[0].cls);
  TEST_ASSERT_EQUAL_HEX8(ubx::kNavPvt, e[0].id);
  TEST_ASSERT_EQUAL_UINT(92, e[0].payload.size());
  TEST_ASSERT_EQUAL_UINT(1, t.epoch(make_state(), 1).size());
}

void test_device_cfg_msg_without_cfg_prt() {
  // Like a real M8, UBX output is on by default: CFG-MSG alone is enough.
  Dev t;
  t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNav, ubx::kNavPvt, 1));
  TEST_ASSERT_EQUAL_UINT(1, t.epoch(make_state(), 0).size());
}

void test_device_cfg_msg_rate_two() {
  Dev t;
  t.enable_ubx_out();
  t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNav, ubx::kNavPvt, 2));
  TEST_ASSERT_EQUAL_UINT(1, t.epoch(make_state(), 0).size());
  TEST_ASSERT_EQUAL_UINT(0, t.epoch(make_state(), 1).size());
  TEST_ASSERT_EQUAL_UINT(1, t.epoch(make_state(), 2).size());
  TEST_ASSERT_EQUAL_UINT(0, t.epoch(make_state(), 3).size());
}

void test_device_cfg_msg_rate_zero_turns_off() {
  Dev t;
  t.enable_ubx_out();
  t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNav, ubx::kNavPvt, 1));
  t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNav, ubx::kNavPvt, 0));
  TEST_ASSERT_EQUAL_UINT(0, t.epoch(make_state(), 0).size());
}

void test_device_cfg_msg_len8_uses_uart1() {
  Dev t;
  t.enable_ubx_out();
  // I2C 7, UART1 2, UART2 0, USB 5, SPI 0
  const Bytes p = {ubx::kNav, ubx::kNavPvt, 7, 2, 0, 5, 0, 0};
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x01, p);
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x01);
  TEST_ASSERT_EQUAL_UINT8(2, t.d.rate(ubx::kNav, ubx::kNavPvt));
}

void test_device_cfg_msg_len8_ignores_i2c() {
  Dev t;
  const Bytes p = {ubx::kNav, ubx::kNavPvt, 9, 0, 0, 0, 0, 0};
  t.send(ubx::kCfg, 0x01, p);
  TEST_ASSERT_EQUAL_UINT8(0, t.d.rate(ubx::kNav, ubx::kNavPvt));
}

void test_device_cfg_msg_poll() {
  Dev t;
  t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNav, ubx::kNavDop, 3));
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x01, Bytes{ubx::kNav, ubx::kNavDop});
  TEST_ASSERT_EQUAL_UINT(2, r.size());
  TEST_ASSERT_EQUAL_HEX8(0x06, r[0].cls);
  TEST_ASSERT_EQUAL_HEX8(0x01, r[0].id);
  TEST_ASSERT_EQUAL_UINT(8, r[0].payload.size());
  TEST_ASSERT_EQUAL_HEX8(ubx::kNav, r[0].payload[0]);
  TEST_ASSERT_EQUAL_HEX8(ubx::kNavDop, r[0].payload[1]);
  TEST_ASSERT_EQUAL_UINT8(3, r[0].payload[3]);
  expect_ack(r[1], true, 0x06, 0x01);
}

void test_device_cfg_msg_nmea_class() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x01, msg_payload(ubx::kNmeaCls, 0x03, 0));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x01);
  TEST_ASSERT_EQUAL_UINT8(0, t.d.cfg().nmea.rate[nmea::kGSV]);
  TEST_ASSERT_EQUAL_UINT8(1, t.d.cfg().nmea.rate[nmea::kGGA]);
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());
}

void test_device_cfg_msg_unsupported_is_acked_and_logged() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x01, msg_payload(0x02, 0x15, 1));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x01);
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_TRUE(t.d.unknown().at(0).acked);
  TEST_ASSERT_EQUAL_HEX8(0x06, t.d.unknown().at(0).cls);
  TEST_ASSERT_EQUAL_HEX8(0x01, t.d.unknown().at(0).id);
}

void test_device_cfg_msg_bad_length_nak() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x01, Bytes{1, 2, 3, 4, 5});
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], false, 0x06, 0x01);
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_FALSE(t.d.unknown().at(0).acked);
}

// ---- Device: CFG-PRT -----------------------------------------------------------

static Bytes prt_set(uint8_t port, uint32_t baud, uint16_t in_mask, uint16_t out_mask) {
  Bytes p(20, 0);
  p[0] = port;
  p[4] = 0xD0;  // 8N1
  p[5] = 0x08;
  for (int i = 0; i < 4; ++i) p[8 + i] = static_cast<uint8_t>(baud >> (8 * i));
  p[12] = static_cast<uint8_t>(in_mask);
  p[14] = static_cast<uint8_t>(out_mask);
  return p;
}

void test_device_cfg_prt_set() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x00, prt_set(1, 230400, 3, 1));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x00);
  TEST_ASSERT_TRUE(t.act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(230400, t.d.cfg().baud);
  TEST_ASSERT_EQUAL_HEX8(ubx::kProtoUbx, t.d.cfg().out_proto);
  TEST_ASSERT_EQUAL_HEX8(0x03, t.d.cfg().in_proto);
}

void test_device_cfg_prt_other_port_ignored() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x00, prt_set(0, 230400, 3, 1));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x00);
  TEST_ASSERT_FALSE(t.act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(9600, t.d.cfg().baud);
  TEST_ASSERT_EQUAL_HEX8(ubx::kProtoNmea | ubx::kProtoUbx, t.d.cfg().out_proto);
}

void test_device_cfg_prt_same_baud_no_action() {
  Dev t;
  t.send(ubx::kCfg, 0x00, prt_set(1, 9600, 3, 3));
  TEST_ASSERT_FALSE(t.act.baud_changed);
  TEST_ASSERT_EQUAL_HEX8(0x03, t.d.cfg().out_proto);
}

void test_device_cfg_prt_poll() {
  Dev t;
  t.send(ubx::kCfg, 0x00, prt_set(1, 57600, 3, 3));
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x00, Bytes{1});
  TEST_ASSERT_EQUAL_UINT(2, r.size());
  TEST_ASSERT_EQUAL_HEX8(0x06, r[0].cls);
  TEST_ASSERT_EQUAL_HEX8(0x00, r[0].id);
  TEST_ASSERT_EQUAL_UINT(20, r[0].payload.size());
  TEST_ASSERT_EQUAL_UINT8(1, r[0].payload[0]);
  TEST_ASSERT_EQUAL_UINT32(57600, u32(r[0].payload, 8));
  TEST_ASSERT_EQUAL_UINT16(3, u16(r[0].payload, 14));
  expect_ack(r[1], true, 0x06, 0x00);
}

// ---- Device: CFG-RATE ----------------------------------------------------------

static Bytes rate_set(uint16_t meas, uint16_t nav) {
  return Bytes{static_cast<uint8_t>(meas), static_cast<uint8_t>(meas >> 8), static_cast<uint8_t>(nav),
               static_cast<uint8_t>(nav >> 8), 1, 0};
}

void test_device_cfg_rate_set() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x08, rate_set(200, 1));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x08);
  TEST_ASSERT_TRUE(t.act.rate_changed);
  TEST_ASSERT_EQUAL_UINT16(200, t.d.cfg().meas_rate_ms);
}

void test_device_cfg_rate_clamped() {
  Dev t;
  t.send(ubx::kCfg, 0x08, rate_set(50, 1));
  TEST_ASSERT_TRUE(t.act.rate_changed);
  TEST_ASSERT_EQUAL_UINT16(100, t.d.cfg().meas_rate_ms);
}

void test_device_cfg_rate_same_no_action() {
  Dev t;
  t.send(ubx::kCfg, 0x08, rate_set(1000, 1));
  TEST_ASSERT_FALSE(t.act.rate_changed);
}

void test_device_cfg_rate_poll() {
  Dev t;
  t.send(ubx::kCfg, 0x08, rate_set(250, 2));
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x08, Bytes{});
  TEST_ASSERT_EQUAL_UINT(2, r.size());
  TEST_ASSERT_EQUAL_UINT(6, r[0].payload.size());
  TEST_ASSERT_EQUAL_UINT16(250, u16(r[0].payload, 0));
  TEST_ASSERT_EQUAL_UINT16(2, u16(r[0].payload, 2));
  expect_ack(r[1], true, 0x06, 0x08);
}

// ---- Device: other CFG ---------------------------------------------------------

void test_device_cfg_nav5_default_and_set() {
  Dev t;
  const std::vector<Frame> r1 = t.send(ubx::kCfg, 0x24, Bytes{});
  TEST_ASSERT_EQUAL_UINT(2, r1.size());
  TEST_ASSERT_EQUAL_UINT(36, r1[0].payload.size());
  TEST_ASSERT_EQUAL_UINT8(0, r1[0].payload[2]);
  expect_ack(r1[1], true, 0x06, 0x24);

  Bytes set(36, 0);
  set[0] = 0xFF;
  set[1] = 0xFF;
  set[2] = 8;  // dynModel: airborne < 4g
  set[3] = 2;
  const std::vector<Frame> r2 = t.send(ubx::kCfg, 0x24, set);
  TEST_ASSERT_EQUAL_UINT(1, r2.size());
  expect_ack(r2[0], true, 0x06, 0x24);

  const std::vector<Frame> r3 = t.send(ubx::kCfg, 0x24, Bytes{});
  TEST_ASSERT_EQUAL_UINT(2, r3.size());
  TEST_ASSERT_EQUAL_UINT(36, r3[0].payload.size());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(set.data(), r3[0].payload.data(), 36);
  TEST_ASSERT_EQUAL_UINT8(8, r3[0].payload[2]);
}

void test_device_cfg_gnss_poll() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x3E, Bytes{});
  TEST_ASSERT_EQUAL_UINT(2, r.size());
  TEST_ASSERT_EQUAL_UINT(60, r[0].payload.size());
  TEST_ASSERT_EQUAL_UINT8(7, r[0].payload[3]);  // numConfigBlocks
  expect_ack(r[1], true, 0x06, 0x3E);
}

void test_device_cfg_tp5_poll() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x31, Bytes{1});
  TEST_ASSERT_EQUAL_UINT(2, r.size());
  TEST_ASSERT_EQUAL_UINT(32, r[0].payload.size());
  TEST_ASSERT_EQUAL_UINT8(1, r[0].payload[0]);
  expect_ack(r[1], true, 0x06, 0x31);
}

void test_device_cfg_cfg_acked() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x09, Bytes(12, 0));
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], true, 0x06, 0x09);
}

void test_device_cfg_valset_nak() {
  Dev t;
  const Bytes p = {0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xE8, 0x03};
  const std::vector<Frame> r = t.send(ubx::kCfg, 0x8A, p);
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  expect_ack(r[0], false, 0x06, 0x8A);
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_EQUAL_HEX8(0x8A, t.d.unknown().at(0).id);
  TEST_ASSERT_FALSE(t.d.unknown().at(0).acked);
}

void test_device_cfg_rst_no_output() {
  Dev t;
  const Bytes out = t.send_raw(ubx::kCfg, 0x04, Bytes{0x00, 0x00, 0x01, 0x00});
  TEST_ASSERT_EQUAL_UINT(0, out.size());
  TEST_ASSERT_TRUE(t.act.reset);
}

// ---- Device: polls -------------------------------------------------------------

void test_device_mon_ver_poll() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kMon, ubx::kMonVer, Bytes{});
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  TEST_ASSERT_EQUAL_HEX8(ubx::kMon, r[0].cls);
  TEST_ASSERT_EQUAL_HEX8(ubx::kMonVer, r[0].id);
  TEST_ASSERT_EQUAL_UINT(190, r[0].payload.size());
}

void test_device_mon_hw_poll() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kMon, ubx::kMonHw, Bytes{});
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  TEST_ASSERT_EQUAL_UINT(60, r[0].payload.size());
}

void test_device_nav_pvt_poll() {
  Dev t;
  t.epoch(make_state(), 0);
  const std::vector<Frame> r = t.send(ubx::kNav, ubx::kNavPvt, Bytes{});
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  TEST_ASSERT_EQUAL_HEX8(ubx::kNav, r[0].cls);
  TEST_ASSERT_EQUAL_HEX8(ubx::kNavPvt, r[0].id);
  TEST_ASSERT_EQUAL_UINT(92, r[0].payload.size());
  TEST_ASSERT_EQUAL_INT32(504501000, i32(r[0].payload, 28));
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());
}

void test_device_mon_hw2_poll() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kMon, ubx::kMonHw2, Bytes{});
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  TEST_ASSERT_EQUAL_HEX8(ubx::kMonHw2, r[0].id);
  TEST_ASSERT_EQUAL_UINT(28, r[0].payload.size());
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());
}

// ArduPilot: poll NAV-SVINFO, then CFG-MSG MON-HW2 poll, set to 5, poll again.
void test_device_ardupilot_svinfo_and_hw2() {
  Dev t;
  t.epoch(make_state(), 0);
  std::vector<Frame> r = t.send(ubx::kNav, ubx::kNavSvinfo, Bytes{});
  TEST_ASSERT_EQUAL_UINT(1, r.size());
  TEST_ASSERT_EQUAL_HEX8(ubx::kNavSvinfo, r[0].id);
  TEST_ASSERT_EQUAL_UINT8(ubx::kChipGenM8, r[0].payload[5] & 0x07);

  r = t.send(ubx::kCfg, 0x01, Bytes{ubx::kMon, ubx::kMonHw2});
  TEST_ASSERT_EQUAL_UINT(2, r.size());
  TEST_ASSERT_EQUAL_UINT8(0, r[0].payload[3]);
  r = t.send(ubx::kCfg, 0x01, msg_payload(ubx::kMon, ubx::kMonHw2, 5));
  expect_ack(r[0], true, 0x06, 0x01);
  r = t.send(ubx::kCfg, 0x01, Bytes{ubx::kMon, ubx::kMonHw2});
  TEST_ASSERT_EQUAL_UINT8(5, r[0].payload[3]);
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());

  bool hw2 = false;
  for (const Frame &f : t.epoch(make_state(), 5)) hw2 = hw2 || (f.cls == ubx::kMon && f.id == ubx::kMonHw2);
  TEST_ASSERT_TRUE(hw2);
}

void test_device_nav_pvt_poll_before_epoch() {
  Dev t;
  const std::vector<Frame> r = t.send(ubx::kNav, ubx::kNavPvt, Bytes{});
  TEST_ASSERT_EQUAL_UINT(0, r.size());
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
}

// ---- Device: unknown log ---------------------------------------------------------

void test_unknown_class_logged() {
  Dev t;
  const std::vector<Frame> r = t.send(0x02, 0x15, Bytes{1, 2, 3});
  TEST_ASSERT_EQUAL_UINT(0, r.size());
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  const ubx::UnknownEntry &e = t.d.unknown().at(0);
  TEST_ASSERT_FALSE(e.nmea);
  TEST_ASSERT_FALSE(e.acked);
  TEST_ASSERT_EQUAL_HEX8(0x02, e.cls);
  TEST_ASSERT_EQUAL_HEX8(0x15, e.id);
  TEST_ASSERT_EQUAL_UINT16(3, e.len);
  TEST_ASSERT_EQUAL_UINT8(3, e.head_len);
  TEST_ASSERT_EQUAL_UINT8(2, e.head[1]);
  TEST_ASSERT_EQUAL_UINT32(1, e.count);
}

void test_unknown_same_message_counts() {
  Dev t;
  for (int i = 0; i < 3; ++i) t.send(0x02, 0x15, Bytes{1, 2, 3});
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_EQUAL_UINT32(3, t.d.unknown().at(0).count);
  TEST_ASSERT_EQUAL_UINT32(3, t.d.unknown().total());
}

void test_unknown_ring_buffer() {
  Dev t;
  for (int i = 0; i < 40; ++i) t.send(0x02, 0x15, Bytes{static_cast<uint8_t>(i)});
  TEST_ASSERT_EQUAL_INT(32, t.d.unknown().size());
  TEST_ASSERT_EQUAL_UINT32(40, t.d.unknown().total());
  TEST_ASSERT_EQUAL_UINT8(8, t.d.unknown().at(0).head[0]);   // the 9th message
  TEST_ASSERT_EQUAL_UINT8(39, t.d.unknown().at(31).head[0]);  // the newest
}

void test_unknown_clear() {
  Dev t;
  for (int i = 0; i < 5; ++i) t.send(0x02, 0x15, Bytes{static_cast<uint8_t>(i)});
  t.d.unknown().clear();
  TEST_ASSERT_EQUAL_INT(0, t.d.unknown().size());
  TEST_ASSERT_EQUAL_UINT32(0, t.d.unknown().total());
  t.send(0x02, 0x15, Bytes{9});
  TEST_ASSERT_EQUAL_INT(1, t.d.unknown().size());
  TEST_ASSERT_EQUAL_UINT8(9, t.d.unknown().at(0).head[0]);
}

void test_unknown_head_is_cut() {
  Dev t;
  t.send(0x02, 0x15, Bytes(100, 0xAB));
  const ubx::UnknownEntry &e = t.d.unknown().at(0);
  TEST_ASSERT_EQUAL_UINT16(100, e.len);
  TEST_ASSERT_EQUAL_UINT8(sizeof e.head, e.head_len);
}

// ---- msg_name -------------------------------------------------------------------

void test_msg_name() {
  TEST_ASSERT_EQUAL_STRING("CFG-PRT", ubx::msg_name(0x06, 0x00));
  TEST_ASSERT_EQUAL_STRING("NAV-PVT", ubx::msg_name(0x01, 0x07));
  TEST_ASSERT_EQUAL_STRING("ACK-ACK", ubx::msg_name(0x05, 0x01));
  TEST_ASSERT_EQUAL_STRING("RXM-RAWX", ubx::msg_name(0x02, 0x15));
  TEST_ASSERT_NULL(ubx::msg_name(0x77, 0x77));
  TEST_ASSERT_NULL(ubx::msg_name(0x06, 0xEE));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_frame_ack_ack);
  RUN_TEST(test_frame_empty_payload);
  RUN_TEST(test_frame_cap_too_small);
  RUN_TEST(test_checksum_hand_computed);

  RUN_TEST(test_parser_round_trip_len0);
  RUN_TEST(test_parser_round_trip_len1);
  RUN_TEST(test_parser_round_trip_len100);
  RUN_TEST(test_parser_max_payload_ok);
  RUN_TEST(test_parser_skips_garbage);
  RUN_TEST(test_parser_bad_checksum);
  RUN_TEST(test_parser_bad_checksum_result_value);
  RUN_TEST(test_parser_too_long_payload_recovers);
  RUN_TEST(test_parser_nmea_line);
  RUN_TEST(test_parser_nmea_checksum_literal);
  RUN_TEST(test_parser_nmea_then_frame);
  RUN_TEST(test_parser_nmea_interrupted_by_frame);
  RUN_TEST(test_parser_nmea_too_long_is_dropped);

  RUN_TEST(test_nav_pvt_fix);
  RUN_TEST(test_nav_pvt_milliseconds);
  RUN_TEST(test_nav_pvt_no_fix);
  RUN_TEST(test_nav_pvt_time_invalid);
  RUN_TEST(test_nav_status);
  RUN_TEST(test_nav_status_no_fix);
  RUN_TEST(test_nav_sol);
  RUN_TEST(test_nav_dop);
  RUN_TEST(test_nav_sat);
  RUN_TEST(test_nav_svinfo);
  RUN_TEST(test_nav_sat_empty);
  RUN_TEST(test_mon_hw_jamming_state);
  RUN_TEST(test_mon_ver);
  RUN_TEST(test_nav_posllh_velned_time);

  RUN_TEST(test_device_power_on_defaults);
  RUN_TEST(test_device_power_on_ubx_defaults);
  RUN_TEST(test_device_pubx41);
  RUN_TEST(test_device_pubx41_bad_checksum);
  RUN_TEST(test_device_pubx41_without_checksum);
  RUN_TEST(test_device_pubx41_invalid_baud);
  RUN_TEST(test_device_pubx40_gsv_off);
  RUN_TEST(test_device_pubx40_rate_two);
  RUN_TEST(test_device_unknown_nmea);

  RUN_TEST(test_device_cfg_msg_set_and_epoch);
  RUN_TEST(test_device_cfg_msg_without_cfg_prt);
  RUN_TEST(test_device_cfg_msg_rate_two);
  RUN_TEST(test_device_cfg_msg_rate_zero_turns_off);
  RUN_TEST(test_device_cfg_msg_len8_uses_uart1);
  RUN_TEST(test_device_cfg_msg_len8_ignores_i2c);
  RUN_TEST(test_device_cfg_msg_poll);
  RUN_TEST(test_device_cfg_msg_nmea_class);
  RUN_TEST(test_device_cfg_msg_unsupported_is_acked_and_logged);
  RUN_TEST(test_device_cfg_msg_bad_length_nak);

  RUN_TEST(test_device_cfg_prt_set);
  RUN_TEST(test_device_cfg_prt_other_port_ignored);
  RUN_TEST(test_device_cfg_prt_same_baud_no_action);
  RUN_TEST(test_device_cfg_prt_poll);

  RUN_TEST(test_device_cfg_rate_set);
  RUN_TEST(test_device_cfg_rate_clamped);
  RUN_TEST(test_device_cfg_rate_same_no_action);
  RUN_TEST(test_device_cfg_rate_poll);

  RUN_TEST(test_device_cfg_nav5_default_and_set);
  RUN_TEST(test_device_cfg_gnss_poll);
  RUN_TEST(test_device_cfg_tp5_poll);
  RUN_TEST(test_device_cfg_cfg_acked);
  RUN_TEST(test_device_cfg_valset_nak);
  RUN_TEST(test_device_cfg_rst_no_output);

  RUN_TEST(test_device_mon_ver_poll);
  RUN_TEST(test_device_mon_hw_poll);
  RUN_TEST(test_device_nav_pvt_poll);
  RUN_TEST(test_device_nav_pvt_poll_before_epoch);
  RUN_TEST(test_device_mon_hw2_poll);
  RUN_TEST(test_device_ardupilot_svinfo_and_hw2);

  RUN_TEST(test_unknown_class_logged);
  RUN_TEST(test_unknown_same_message_counts);
  RUN_TEST(test_unknown_ring_buffer);
  RUN_TEST(test_unknown_clear);
  RUN_TEST(test_unknown_head_is_cut);

  RUN_TEST(test_msg_name);
  return UNITY_END();
}
