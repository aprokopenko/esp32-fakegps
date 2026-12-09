#pragma once
// LED brightness patterns. The pattern depends on the receiver phase and mode.
// This module is pure C++. It has no hardware code, so it also runs on the host.
#include <cstdint>

#include "receiver_model.h"
#include "rng.h"

// Inputs for the LED pattern at one moment.
struct LedInput {
  Mode mode;
  Phase phase;
  float acquire_progress;  // 0..1, used in ColdStart while Acquiring
};

class LedPattern {
 public:
  explicit LedPattern(uint32_t seed = 7);

  // Show N quick flashes (N = mode number 1..8), then a 500 ms pause,
  // then the normal pattern.
  void announce_mode(Mode m, uint32_t now_ms);

  // Brightness 0..1 at time now_ms. The value is linear. The caller applies gamma.
  // Call it every ~20 ms with increasing now_ms.
  float brightness(const LedInput &in, uint32_t now_ms);

  // True while the mode announcement is on.
  bool announcing(uint32_t now_ms) const;

 private:
  float announce_brightness(uint32_t now_ms) const;
  // Cycle phase 0..1. It grows by dt / period, so a change of the period
  // does not make a jump.
  double advance_phase(float period_ms, uint32_t now_ms);
  float charging(float progress, uint32_t now_ms);
  float flicker(uint32_t now_ms);

  Rng rng_;

  // Mode announcement.
  bool announce_active_ = false;
  uint32_t announce_start_ms_ = 0;
  uint32_t announce_count_ = 0;

  // Cycle phase of the cold start pattern (0..1).
  double breath_phase_ = 0;
  uint32_t breath_last_ms_ = 0;
  bool breath_have_last_ = false;

  // Chaotic flicker.
  uint32_t flicker_next_ms_ = 0;
  float flicker_level_ = 0;
  bool flicker_started_ = false;
};
