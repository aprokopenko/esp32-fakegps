#pragma once
// Fake satellite constellation. Satellites move slowly over the sky. Signal
// strength depends on elevation and on the signal conditions that the
// receiver model sets.
#include <cstdint>

#include "receiver_state.h"
#include "rng.h"

struct SignalConditions {
  float cno_offset = 0;  // dB added to the nominal C/N0 (negative = weaker)
  float cno_spread = 2;  // random jitter, dB
  uint8_t max_used = 12; // max satellites in the solution
  bool flat_cno = false; // all signals near the same strength (spoofer sign)
  bool gps_only = false; // show and use GPS satellites only
};

class Sky {
 public:
  explicit Sky(uint32_t seed = 42);

  // Update positions and signals for time t (seconds since start).
  // Writes satellites to the state and returns the number of used satellites.
  uint8_t update(double t_s, const SignalConditions &cond, ReceiverState &out);

  static constexpr uint8_t kMinCnoTracked = 18;  // below this: not tracked
  static constexpr uint8_t kMinCnoUsed = 26;     // below this: not used

 private:
  struct Orbit {
    Gnss gnss;
    uint8_t svid;
    float az0;       // azimuth at t = 0, degrees
    float az_rate;   // degrees per second
    float el_max;    // max elevation, degrees
    float phase0;    // radians
    float el_rate;   // radians per second
  };
  Orbit orbits_[kMaxSats];
  Rng rng_;
};
