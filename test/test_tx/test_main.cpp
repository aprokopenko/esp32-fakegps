// Tests for the TX queue rules (tx_gate.h): an overloaded module must keep
// the queue short, so host responses and baud changes are not late.
#include <unity.h>

#include <algorithm>
#include <cstdint>
#include <vector>

#include "nmea.h"
#include "receiver_state.h"
#include "tx_gate.h"
#include "ubx.h"

void setUp() {}
void tearDown() {}

typedef std::vector<uint8_t> Bytes;

static void capture(const uint8_t *data, size_t len, void *ctx) {
  Bytes *b = static_cast<Bytes *>(ctx);
  b->insert(b->end(), data, data + len);
}

static void put_u16(Bytes &p, size_t off, uint16_t v) {
  p[off] = static_cast<uint8_t>(v);
  p[off + 1] = static_cast<uint8_t>(v >> 8);
}

static void put_u32(Bytes &p, size_t off, uint32_t v) {
  put_u16(p, off, static_cast<uint16_t>(v));
  put_u16(p, off + 2, static_cast<uint16_t>(v >> 16));
}

// Find UBX ACK-ACK for (cls, id) in a byte stream.
static bool has_ack(const Bytes &bytes, uint8_t cls, uint8_t id) {
  ubx::Parser p;
  for (uint8_t b : bytes) {
    if (p.feed(b) == ubx::Parser::Result::Ubx && p.cls() == ubx::kAck && p.id() == 0x01 && p.len() == 2 &&
        p.payload()[0] == cls && p.payload()[1] == id) {
      return true;
    }
  }
  return false;
}

// A fix with 24 satellites: NAV-SAT is at its full size.
static ReceiverState make_state() {
  ReceiverState s;
  s.output_enabled = true;
  s.time_valid = true;
  s.utc_ms = 1765280000000LL;
  s.fix = FixType::Fix3D;
  s.lat = 50.4501;
  s.lon = 30.5234;
  s.alt_msl_m = 180.0f;
  s.hdop = 0.8f;
  s.vdop = 1.2f;
  s.pdop = 1.44f;
  s.num_used = 14;
  s.num_sats = 24;
  for (uint8_t i = 0; i < s.num_sats; ++i) {
    s.sats[i] = SatInfo{Gnss::Gps, static_cast<uint8_t>(i + 1), 40, static_cast<uint16_t>(i * 15), 35, true};
  }
  return s;
}

// UART TX queue: bytes go out at baud / 10 per second (8N1).
struct UartSim {
  uint32_t baud = 9600;
  size_t capacity = 4096;
  double queued = 0;

  void advance_ms(double ms) { queued = std::max(0.0, queued - baud / 10.0 * ms / 1000.0); }
  size_t queued_bytes() const { return static_cast<size_t>(queued + 0.999); }
  size_t space() const { return capacity - queued_bytes(); }
  void write(size_t len) { queued += static_cast<double>(len); }
  // Time until the last byte in the queue is sent.
  double drain_ms() const { return queued * 10000.0 / baud; }
};

// Firmware side: epochs go through the gate (or only need free space, as
// before the fix); responses always go out.
struct Link {
  UartSim uart;
  bool gate = true;
  uint32_t drops = 0;
  uint32_t sent = 0;
  size_t max_epoch = 0;
  size_t max_queued = 0;

  void epoch(size_t len) {
    if (len == 0) return;
    max_epoch = std::max(max_epoch, len);
    const bool ok =
        gate ? txgate::accept_epoch(uart.queued_bytes(), len, uart.space()) : len <= uart.space();
    if (ok) {
      uart.write(len);
      ++sent;
    } else {
      ++drops;
    }
    max_queued = std::max(max_queued, uart.queued_bytes());
  }
  void response(size_t len) { uart.write(len); }
};

static void host(ubx::Device &dev, Link &link, uint8_t cls, uint8_t id, const Bytes &p, Bytes *out = nullptr,
                 ubx::Device::Actions *act_out = nullptr) {
  Bytes resp;
  ubx::Device::Actions act;
  dev.on_ubx(cls, id, p.data(), static_cast<uint16_t>(p.size()), 0, capture, &resp, act);
  link.response(resp.size());
  if (out) *out = resp;
  if (act_out) *act_out = act;
}

static Bytes cfg_prt(uint32_t baud) {
  Bytes p(20, 0);
  p[0] = 1;  // UART1
  put_u32(p, 4, 0x000008D0);
  put_u32(p, 8, baud);
  put_u16(p, 12, ubx::kProtoUbx | ubx::kProtoNmea);
  put_u16(p, 14, ubx::kProtoUbx);
  return p;
}

// The host (like a flight controller with its GPS port at 9600) turns on UBX
// at 10 Hz and does not change the baud rate.
static void configure_10hz_ubx(ubx::Device &dev, Link &link) {
  host(dev, link, ubx::kCfg, 0x00, cfg_prt(9600));
  const uint8_t msgs[][2] = {{ubx::kNav, ubx::kNavPvt}, {ubx::kNav, ubx::kNavSat}, {ubx::kNav, 0x04}, {ubx::kNav, 0x03}};
  for (const auto &m : msgs) host(dev, link, ubx::kCfg, 0x01, Bytes{m[0], m[1], 1});
  Bytes rate(6, 0);
  put_u16(rate, 0, 100);  // 100 ms
  put_u16(rate, 2, 1);
  put_u16(rate, 4, 1);
  host(dev, link, ubx::kCfg, 0x08, rate);
}

// Run 10 Hz epochs for a time.
static void run_epochs(ubx::Device &dev, Link &link, uint32_t &epoch, uint32_t ms) {
  const ReceiverState st = make_state();
  for (uint32_t t = 0; t < ms; t += 100) {
    Bytes out;
    dev.build_epoch(st, epoch++, capture, &out);
    link.epoch(out.size());
    link.uart.advance_ms(100);
  }
}

// ---- Gate rules ---------------------------------------------------------------

void test_empty_queue_accepts() { TEST_ASSERT_TRUE(txgate::accept_epoch(0, 500, 4096)); }

void test_one_older_epoch_accepts() { TEST_ASSERT_TRUE(txgate::accept_epoch(500, 500, 3596)); }

void test_more_than_one_epoch_drops() { TEST_ASSERT_FALSE(txgate::accept_epoch(501, 500, 3595)); }

void test_no_space_drops() { TEST_ASSERT_FALSE(txgate::accept_epoch(0, 5000, 4096)); }

// ---- Overloaded module ------------------------------------------------------------

void test_overload_keeps_queue_short() {
  ubx::Device dev;
  dev.power_on(ubx::Device::PowerOn{});
  Link link;
  uint32_t epoch = 0;
  configure_10hz_ubx(dev, link);
  run_epochs(dev, link, epoch, 10000);

  TEST_ASSERT_TRUE_MESSAGE(link.drops > 0, "10 Hz UBX must not fit into 9600 baud");
  TEST_ASSERT_TRUE(link.sent > 0);
  // At most two epochs in the queue.
  TEST_ASSERT_TRUE(link.max_queued <= 2 * link.max_epoch);
}

// The host asks for a new baud rate while the module is overloaded. The ACK
// always goes out and leaves the UART after about two epochs, not after the
// full 4 KB queue.
void test_baud_change_while_overloaded() {
  ubx::Device dev;
  dev.power_on(ubx::Device::PowerOn{});
  Link link;
  uint32_t epoch = 0;
  configure_10hz_ubx(dev, link);
  run_epochs(dev, link, epoch, 10000);

  Bytes resp;
  ubx::Device::Actions act;
  host(dev, link, ubx::kCfg, 0x00, cfg_prt(115200), &resp, &act);
  TEST_ASSERT_TRUE(has_ack(resp, ubx::kCfg, 0x00));
  TEST_ASSERT_TRUE(act.baud_changed);
  TEST_ASSERT_EQUAL_UINT32(115200, dev.cfg().baud);

  const double limit_ms = (2.0 * link.max_epoch + resp.size()) * 10000.0 / 9600;
  TEST_ASSERT_TRUE(link.uart.drain_ms() <= limit_ms);
  TEST_ASSERT_TRUE(link.uart.drain_ms() < 1200);
}

// Control: without the gate the queue fills up and the ACK is seconds late.
void test_without_gate_ack_is_late() {
  ubx::Device dev;
  dev.power_on(ubx::Device::PowerOn{});
  Link link;
  link.gate = false;
  uint32_t epoch = 0;
  configure_10hz_ubx(dev, link);
  run_epochs(dev, link, epoch, 10000);

  host(dev, link, ubx::kCfg, 0x00, cfg_prt(115200));
  TEST_ASSERT_TRUE(link.uart.drain_ms() > 3000);
}

// Normal load (power on: NMEA, 1 Hz, 9600) drops nothing.
void test_normal_load_drops_nothing() {
  ubx::Device dev;
  dev.power_on(ubx::Device::PowerOn{});
  Link link;
  const ReceiverState st = make_state();
  for (uint32_t e = 0; e < 60; ++e) {
    Bytes out;
    nmea::build_epoch(st, dev.cfg().nmea, e, [](const char *l, size_t n, void *c) {
      static_cast<Bytes *>(c)->insert(static_cast<Bytes *>(c)->end(), l, l + n);
    }, &out);
    dev.build_epoch(st, e, capture, &out);
    link.epoch(out.size());
    link.uart.advance_ms(1000);
  }
  TEST_ASSERT_EQUAL_UINT32(0, link.drops);
  TEST_ASSERT_EQUAL_UINT32(60, link.sent);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_empty_queue_accepts);
  RUN_TEST(test_one_older_epoch_accepts);
  RUN_TEST(test_more_than_one_epoch_drops);
  RUN_TEST(test_no_space_drops);
  RUN_TEST(test_overload_keeps_queue_short);
  RUN_TEST(test_baud_change_while_overloaded);
  RUN_TEST(test_without_gate_ack_is_late);
  RUN_TEST(test_normal_load_drops_nothing);
  return UNITY_END();
}
