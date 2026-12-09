#pragma once
// Small deterministic random generator (xorshift32). Same seed = same output,
// so tests are repeatable.
#include <cmath>
#include <cstdint>

class Rng {
 public:
  explicit Rng(uint32_t seed = 0x1234567u) : s_(seed ? seed : 1u) {}

  void seed(uint32_t s) { s_ = s ? s : 1u; }

  uint32_t next() {
    uint32_t x = s_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_ = x;
    return x;
  }

  // Uniform in [0, 1).
  float uniform() { return static_cast<float>(next() >> 8) * (1.0f / 16777216.0f); }

  // Uniform in [lo, hi).
  float range(float lo, float hi) { return lo + (hi - lo) * uniform(); }

  // Uniform integer in [lo, hi].
  int irange(int lo, int hi) { return lo + static_cast<int>(next() % static_cast<uint32_t>(hi - lo + 1)); }

  // Approximate standard normal (sum of 4 uniforms, scaled).
  float gauss() {
    const float s = uniform() + uniform() + uniform() + uniform();
    return (s - 2.0f) * 1.7320508f;  // variance of the sum is 4/12 -> scale to 1
  }

 private:
  uint32_t s_;
};
