#pragma once
// Turns a raw "pressed" signal (touch or button) into tap / hold events.
// A short gap in the signal (shorter than release_ms) does not end the press:
// a finger on a touch pin gives such gaps.
#include <cstdint>

enum class PressEvent : uint8_t { None, Tap, Hold, LongHold };

struct PressConfig {
  uint32_t min_press_ms = 50;    // shorter presses are noise
  uint32_t release_ms = 150;     // the signal must be off this long to end a press
  uint32_t hold_ms = 1500;       // press at least this long = Hold
  uint32_t long_hold_ms = 5000;  // press at least this long = LongHold
  bool hold_while_pressed = true;  // true: Hold comes at hold_ms; false: on release
  bool long_hold = false;          // true: LongHold comes at long_hold_ms (no Hold then)
};

class PressDetector {
 public:
  explicit PressDetector(const PressConfig &c = PressConfig{}) : c_(c) {}

  // Call it often (every 10..20 ms). Returns at most one event per call.
  PressEvent update(bool pressed, uint32_t now_ms) {
    if (!down_) {
      if (pressed) {
        down_ = true;
        t0_ = now_ms;
        releasing_ = false;
        hold_sent_ = false;
        long_sent_ = false;
      }
      return PressEvent::None;
    }

    if (pressed) {
      releasing_ = false;
      const uint32_t held = now_ms - t0_;
      if (c_.long_hold && !long_sent_ && held >= c_.long_hold_ms) {
        long_sent_ = true;
        return PressEvent::LongHold;
      }
      if (c_.hold_while_pressed && !hold_sent_ && held >= c_.hold_ms) {
        hold_sent_ = true;
        return PressEvent::Hold;
      }
      return PressEvent::None;
    }

    // Signal is off: wait release_ms before the press ends.
    if (!releasing_) {
      releasing_ = true;
      release_t_ = now_ms;
    }
    if (now_ms - release_t_ < c_.release_ms) return PressEvent::None;

    down_ = false;
    const uint32_t d = release_t_ - t0_;  // press length without the release wait
    if (hold_sent_ || long_sent_ || d < c_.min_press_ms) return PressEvent::None;
    if (d < c_.hold_ms) return PressEvent::Tap;
    return c_.hold_while_pressed ? PressEvent::None : PressEvent::Hold;
  }

  bool down() const { return down_; }

 private:
  PressConfig c_;
  bool down_ = false;
  bool releasing_ = false;
  bool hold_sent_ = false;
  bool long_sent_ = false;
  uint32_t t0_ = 0;
  uint32_t release_t_ = 0;
};
