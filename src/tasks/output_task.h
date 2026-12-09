#pragma once
// GPS output task. On each NavTick it encodes the receiver state to NMEA
// and UBX and writes it to the GPS port(s). It also reads the commands that
// the host sends (UBX configuration) and drives the PPS pin.
#include <Arduino.h>

namespace ubx {
class UnknownLog;
}

namespace output {

void start();

struct Stats {
  uint32_t baud;        // current GPS baud (the host can change it)
  uint8_t proto_mask;   // current output protocols (ProtoMask)
  uint8_t port;         // OutPort
  uint16_t period_ms;   // navigation period
  uint32_t bytes_out;
  uint32_t drops;       // epochs or messages dropped: no space in the TX buffer
  uint32_t host_msgs;   // UBX messages from the host
  uint32_t unknown;     // unknown UBX messages from the host
};

Stats stats();

// True when the USB serial port carries GPS data (no console on USB).
bool usb_is_gps();

// Read the log of unknown host messages under the device lock.
void with_unknown(void (*fn)(const ubx::UnknownLog &log, void *ctx), void *ctx);
void clear_unknown();

}  // namespace output
