#pragma once
// NMEA 0183 v4.10 sentence builders, in the style of u-blox M8.
#include <cstddef>
#include <cstdint>

#include "receiver_state.h"

namespace nmea {

// Message index = u-blox NMEA message ID (UBX CFG-MSG class 0xF0).
enum Msg : uint8_t {
  kGGA = 0,
  kGLL = 1,
  kGSA = 2,
  kGSV = 3,
  kRMC = 4,
  kVTG = 5,
  kMsgCount = 6,
};

struct Options {
  bool talker_gp = false;  // true: "GP" for all messages, false: "GN" (multi-GNSS)
  // Output rate per message: 0 = off, N = once every N navigation epochs.
  uint8_t rate[kMsgCount] = {1, 1, 1, 1, 1, 1};
};

constexpr size_t kMaxSentence = 96;  // 82 by the standard, plus margin

// Line sink: called once per finished sentence (with "\r\n").
using Sink = void (*)(const char *line, size_t len, void *ctx);

// XOR of all characters between '$' and '*' (or end of string).
uint8_t checksum(const char *sentence);

// Each builder writes one full sentence with "*hh\r\n" and returns its length
// (0 if the buffer is too small).
size_t build_gga(const ReceiverState &s, const Options &o, char *out, size_t cap);
size_t build_gll(const ReceiverState &s, const Options &o, char *out, size_t cap);
size_t build_rmc(const ReceiverState &s, const Options &o, char *out, size_t cap);
size_t build_vtg(const ReceiverState &s, const Options &o, char *out, size_t cap);

// GSA and GSV can produce more than one sentence.
void build_gsa(const ReceiverState &s, const Options &o, Sink sink, void *ctx);
void build_gsv(const ReceiverState &s, const Options &o, Sink sink, void *ctx);

// All messages that are due in this epoch, in u-blox order.
void build_epoch(const ReceiverState &s, const Options &o, uint32_t epoch, Sink sink, void *ctx);

}  // namespace nmea
