#pragma once
// Rules for the TX queue of the GPS UART.
//
// The host can ask for more data than the baud rate can carry (for example
// 10 Hz UBX at 9600 baud). Then:
//  - A navigation epoch goes into the queue only if the queue holds at most
//    one older epoch. Else the epoch is dropped. Thus the queue stays short:
//    a response or a baud change waits for two epochs at most.
//  - A host response (ACK, NAK, poll answer) always goes into the queue.
//    The caller waits for free space if necessary.
#include <cstddef>

namespace txgate {

// queued: bytes in the TX queue now; len: length of the new epoch;
// space: free bytes in the TX queue.
inline bool accept_epoch(size_t queued, size_t len, size_t space) {
  return len <= space && queued <= len;
}

}  // namespace txgate
