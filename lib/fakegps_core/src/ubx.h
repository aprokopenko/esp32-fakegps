#pragma once
// u-blox UBX protocol: frame codec, input parser and an emulated u-blox M8
// configuration interface (CFG / MON / NAV polls, ACK, $PUBX,41).
#include <cstddef>
#include <cstdint>

#include "nmea.h"
#include "receiver_state.h"

namespace ubx {

constexpr uint8_t kSync1 = 0xB5;
constexpr uint8_t kSync2 = 0x62;
constexpr size_t kOverhead = 8;  // sync(2) + class + id + len(2) + checksum(2)

// Classes
constexpr uint8_t kNav = 0x01;
constexpr uint8_t kAck = 0x05;
constexpr uint8_t kCfg = 0x06;
constexpr uint8_t kMon = 0x0A;
constexpr uint8_t kNmeaCls = 0xF0;  // NMEA message IDs in CFG-MSG

// NAV message IDs
constexpr uint8_t kNavPosllh = 0x02;
constexpr uint8_t kNavStatus = 0x03;
constexpr uint8_t kNavDop = 0x04;
constexpr uint8_t kNavSol = 0x06;
constexpr uint8_t kNavPvt = 0x07;
constexpr uint8_t kNavVelned = 0x12;
constexpr uint8_t kNavTimegps = 0x20;
constexpr uint8_t kNavTimeutc = 0x21;
constexpr uint8_t kNavSvinfo = 0x30;
constexpr uint8_t kNavSat = 0x35;
// MON message IDs
constexpr uint8_t kMonVer = 0x04;
constexpr uint8_t kMonHw = 0x09;
constexpr uint8_t kMonHw2 = 0x0B;

// NAV-SVINFO globalFlags.chipGen of a u-blox 8 / M8 module.
constexpr uint8_t kChipGenM8 = 4;

// u-blox protocol masks (CFG-PRT, $PUBX,41)
constexpr uint8_t kProtoUbx = 0x01;
constexpr uint8_t kProtoNmea = 0x02;

// Write a full frame. Returns the frame size or 0 if cap is too small.
size_t frame(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint8_t *out, size_t cap);

// 8-bit Fletcher checksum over class, id, length and payload.
void checksum(const uint8_t *data, size_t len, uint8_t &ck_a, uint8_t &ck_b);

// Name of a message, for logs. "CFG-PRT", or nullptr if not known.
const char *msg_name(uint8_t cls, uint8_t id);

// Byte stream parser for host input. It finds UBX frames and NMEA lines.
class Parser {
 public:
  enum class Result : uint8_t { None, Ubx, Nmea, BadChecksum };

  Result feed(uint8_t b);

  uint8_t cls() const { return cls_; }
  uint8_t id() const { return id_; }
  uint16_t len() const { return len_; }
  const uint8_t *payload() const { return buf_; }
  const char *nmea_line() const { return line_; }

  static constexpr size_t kMaxPayload = 512;
  static constexpr size_t kMaxLine = 96;

 private:
  enum class St : uint8_t { Idle, Sync2, Cls, Id, Len1, Len2, Payload, CkA, CkB, Nmea };
  St st_ = St::Idle;
  uint8_t cls_ = 0, id_ = 0;
  uint16_t len_ = 0, pos_ = 0;
  uint8_t ck_a_ = 0, ck_b_ = 0, rx_a_ = 0;
  bool overflow_ = false;
  uint8_t buf_[kMaxPayload];
  char line_[kMaxLine + 1];
  size_t line_len_ = 0;
};

// Payload encoders. Each returns the payload length.
size_t enc_nav_pvt(const ReceiverState &s, uint8_t *p);      // 92
size_t enc_nav_posllh(const ReceiverState &s, uint8_t *p);   // 28
size_t enc_nav_velned(const ReceiverState &s, uint8_t *p);   // 36
size_t enc_nav_status(const ReceiverState &s, uint8_t *p);   // 16
size_t enc_nav_sol(const ReceiverState &s, uint8_t *p);      // 52
size_t enc_nav_dop(const ReceiverState &s, uint8_t *p);      // 18
size_t enc_nav_timegps(const ReceiverState &s, uint8_t *p);  // 16
size_t enc_nav_timeutc(const ReceiverState &s, uint8_t *p);  // 20
size_t enc_nav_sat(const ReceiverState &s, uint8_t *p);      // 8 + 12 * n
size_t enc_nav_svinfo(const ReceiverState &s, uint8_t *p);   // 8 + 12 * n
size_t enc_mon_hw(const ReceiverState &s, uint8_t *p);       // 60
size_t enc_mon_hw2(const ReceiverState &s, uint8_t *p);      // 28
size_t enc_mon_ver(uint8_t *p);                              // 40 + 30 * n

// Record of a host message that the emulator does not fully understand.
struct UnknownEntry {
  bool nmea;            // true: NMEA text command
  uint8_t cls, id;      // UBX class and id
  uint16_t len;         // UBX payload length or NMEA line length
  uint8_t head[24];     // first bytes of the payload or the line
  uint8_t head_len;
  bool acked;           // the emulator sent ACK-ACK
  uint32_t count;
  uint32_t last_ms;
};

class UnknownLog {
 public:
  static constexpr int kSize = 32;
  void add_ubx(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len, bool acked, uint32_t now_ms);
  void add_nmea(const char *line, uint32_t now_ms);
  void clear();
  int size() const { return n_; }
  uint32_t total() const { return total_; }
  // Entries from the oldest to the newest.
  const UnknownEntry &at(int i) const;

 private:
  UnknownEntry e_[kSize] = {};
  int n_ = 0;
  int head_ = 0;  // next write position
  uint32_t total_ = 0;
};

// Emulated u-blox M8 receiver interface.
class Device {
 public:
  // Writes bytes to the host.
  using Writer = void (*)(const uint8_t *data, size_t len, void *ctx);

  struct PowerOn {
    uint32_t baud = 9600;
    bool out_nmea = true;
    bool out_ubx = false;  // true: default UBX messages on without host config
    uint16_t meas_rate_ms = 1000;
    bool talker_gp = false;
  };

  struct Actions {
    bool baud_changed = false;  // apply cfg().baud after the responses are sent
    bool rate_changed = false;  // apply cfg().meas_rate_ms
    bool reset = false;         // host asked for a reset (CFG-RST)
  };

  struct Config {
    uint32_t baud;
    uint8_t out_proto;  // kProtoUbx | kProtoNmea
    uint8_t in_proto;
    uint16_t meas_rate_ms;
    uint16_t nav_rate;
    nmea::Options nmea;
  };

  Device();
  void power_on(const PowerOn &p);
  const Config &cfg() const { return cfg_; }
  UnknownLog &unknown() { return unknown_; }

  // Handle one parsed host message.
  void on_ubx(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len, uint32_t now_ms, Writer w, void *ctx,
              Actions &act);
  void on_nmea(const char *line, uint32_t now_ms, Actions &act);

  // Write the UBX messages that are due in this epoch.
  void build_epoch(const ReceiverState &s, uint32_t epoch, Writer w, void *ctx);

  // Output rate of a UBX message (0 = off).
  uint8_t rate(uint8_t cls, uint8_t id) const;

  // True if the module sends at least one UBX / NMEA message now.
  bool ubx_active() const;
  bool nmea_active() const;

 private:
  struct Rate {
    uint8_t cls, id, rate;
  };
  struct Stored {
    uint8_t cls, id;
    uint16_t len;
    uint8_t data[64];
  };
  static constexpr int kMaxRates = 24;
  static constexpr int kMaxStored = 12;

  void set_rate(uint8_t cls, uint8_t id, uint8_t rate);
  void send(uint8_t cls, uint8_t id, const uint8_t *p, size_t len, Writer w, void *ctx);
  void ack(bool ok, uint8_t cls, uint8_t id, Writer w, void *ctx);
  bool poll_nav(uint8_t id, Writer w, void *ctx);
  void handle_cfg(uint8_t id, const uint8_t *p, uint16_t len, uint32_t now_ms, Writer w, void *ctx, Actions &act);
  const Stored *find_stored(uint8_t cls, uint8_t id, int key) const;
  void store(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len, int key_off);
  size_t default_cfg(uint8_t id, const uint8_t *req, uint16_t req_len, uint8_t *out) const;

  Config cfg_{};
  Rate rates_[kMaxRates] = {};
  int n_rates_ = 0;
  Stored stored_[kMaxStored] = {};
  int n_stored_ = 0;
  UnknownLog unknown_;
  ReceiverState last_{};  // for NAV polls
  bool have_last_ = false;
};

}  // namespace ubx
