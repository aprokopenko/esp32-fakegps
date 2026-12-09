#pragma once
// Touch wire and BOOT button. Sends ControlTap, ControlHold and
// ControlLongHold events.
//   tap  (< 1.5 s)       -> ControlTap
//   hold (1.5 .. 5 s)    -> ControlHold      (sent on release)
//   long hold (>= 5 s)   -> ControlLongHold  (BOOT only, sent while held)
#include <Arduino.h>

namespace controls {

void start();

// Touch calibration data for the status output.
uint16_t touch_baseline();
uint16_t touch_value();

}  // namespace controls
