#include "motion.h"

#include <algorithm>
#include <cmath>

void LineMotion::set_params(const Params &p) {
  p_ = p;
  if (p_.distance_m < 1.0f) p_.distance_m = 1.0f;
  if (p_.accel_mps2 < 0.01f) p_.accel_mps2 = 0.01f;
  s_ = std::min(s_, p_.distance_m);
}

void LineMotion::reset() {
  s_ = 0;
  v_ = 0;
  forward_ = true;
}

MotionSample LineMotion::sample() const {
  MotionSample m{};
  m.pos = geo::destination(p_.start, p_.bearing_deg, s_);
  m.speed_mps = v_;
  m.course_deg = static_cast<float>(geo::wrap360(forward_ ? p_.bearing_deg : p_.bearing_deg + 180.0f));
  return m;
}

MotionSample LineMotion::step(float dt_s, float target) {
  if (dt_s <= 0) return sample();
  target = std::max(0.0f, target);
  const float a = p_.accel_mps2;

  // Integrate in small sub-steps, so the stop at each end is exact enough
  // also for long ticks and high speeds.
  float left = dt_s;
  while (left > 0) {
    const float h = std::min(left, 0.05f);
    left -= h;

    const float remaining = forward_ ? (p_.distance_m - s_) : s_;
    const float brake_dist = v_ * v_ / (2.0f * a);

    float new_v;
    if (remaining <= brake_dist || v_ > target) {
      new_v = std::max(0.0f, v_ - a * h);
    } else {
      new_v = std::min(target, v_ + a * h);
    }
    const float ds = 0.5f * (v_ + new_v) * h;
    v_ = new_v;
    s_ += forward_ ? ds : -ds;

    // Turn around at the ends.
    if (forward_ && s_ >= p_.distance_m) {
      s_ = p_.distance_m;
      v_ = 0;
      forward_ = false;
    } else if (!forward_ && s_ <= 0) {
      s_ = 0;
      v_ = 0;
      forward_ = true;
    } else if (v_ == 0 && target > 0 && remaining < 0.01f) {
      // Stopped at the end with float error: turn around.
      forward_ = !forward_;
    }
  }
  return sample();
}
