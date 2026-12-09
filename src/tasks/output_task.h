#pragma once
// GPS output task. On each NavTick it encodes the receiver state to NMEA
// and UBX and writes it to UART2. It also reads the commands that the host
// sends (UBX configuration, $PUBX) and drives the PPS pin.
//
// Mirror: when a console asks for it, the task also writes a readable copy
// of the traffic as text lines (NMEA as is, UBX as "<UBX NAV-PVT 92B>",
// host messages with "<< ").
#include <Arduino.h>

namespace ubx {
class UnknownLog;
}

namespace output {

void start();

struct Stats {
  uint32_t baud;        // current GPS baud (the host can change it)
  uint8_t proto_mask;   // protocols that go out now (ProtoMask)
  uint16_t period_ms;   // navigation period
  uint32_t bytes_out;
  uint32_t drops;       // epochs dropped: the TX queue was not short (tx_gate.h)
  uint32_t host_msgs;   // messages from the host
  uint32_t unknown;     // unknown messages from the host
  uint32_t mirror_drops;  // mirror lines lost: the console was too slow
};

Stats stats();

// Read the log of unknown host messages under the device lock.
void with_unknown(void (*fn)(const ubx::UnknownLog &log, void *ctx), void *ctx);
void clear_unknown();

// Turn the mirror line output on or off.
void set_mirror(bool on);
// Get the next mirror line. Does not block. Returns false if there is none.
bool read_mirror(char *buf, size_t len);

}  // namespace output
