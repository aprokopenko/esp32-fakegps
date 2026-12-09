#pragma once
// True (noise-free) motion of the simulated object.
#include "geo.h"

struct MotionSample {
  geo::LatLon pos;
  float speed_mps;   // >= 0
  float course_deg;  // direction of motion, [0, 360)
};

// Moves from the start point along a bearing for a distance, then back.
// Speed ramps up and down with a constant acceleration, so the object stops
// at each end before it turns.
class LineMotion {
 public:
  struct Params {
    geo::LatLon start{0, 0};
    float bearing_deg = 0;
    float distance_m = 1000;
    float accel_mps2 = 1.0f;
  };

  void set_params(const Params &p);
  const Params &params() const { return p_; }

  // Go back to the start point, stopped.
  void reset();

  // Advance by dt seconds with a target cruise speed. A target of 0 makes
  // the object stop where it is.
  MotionSample step(float dt_s, float target_speed_mps);

  // Current sample without a time step.
  MotionSample sample() const;

  float along_m() const { return s_; }
  bool forward() const { return forward_; }

 private:
  Params p_;
  float s_ = 0;         // distance from start along the line, 0..distance
  float v_ = 0;         // current speed, >= 0
  bool forward_ = true;  // true: away from start
};
