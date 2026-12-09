#pragma once
// One-line device status for the console.
#include <Arduino.h>

namespace status {

// Example:
// 14:33:20 set | 5 Slow fix | 3D 14sv HDOP 0.63 | 50.45012,30.52344 1.5m/s 90deg | uart 9600 nmea
size_t format_line(char *buf, size_t len);

}  // namespace status
