#pragma once
// Touch wire and BOOT button. Sends ControlTap, ControlHold and
// ControlLongHold events.
//   tap  (< 1.5 s)       -> ControlTap       (on release)
//   touch hold (1.5 s)   -> ControlHold      (at 1.5 s, while the finger is on)
//   BOOT hold (1.5..5 s) -> ControlHold      (on release)
//   BOOT long (>= 5 s)   -> ControlLongHold  (at 5 s, while held)
#include <Arduino.h>

namespace controls {

void start();

// Touch calibration data for the status output.
uint16_t touch_baseline();
uint16_t touch_value();

}  // namespace controls
