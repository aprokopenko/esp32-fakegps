// Host tests for LineMotion (back-and-forth motion on a line).
#include <unity.h>

#include <cmath>
#include <cstdio>

#include "motion.h"

void setUp() {}
void tearDown() {}

#define ASSERT_NEAR(exp, act, eps, msg)                                                       \
  do {                                                                                        \
    char m_[200];                                                                             \
    const double e_ = (exp), a_ = (act);                                                      \
    snprintf(m_, sizeof m_, "%s (expected %.9g, got %.9g, eps %.3g)", msg, e_, a_, (double)(eps)); \
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(e_ - a_) <= (eps), m_);                                \
  } while (0)

static LineMotion make_line(float distance, float accel, float bearing = 90.0f) {
  LineMotion::Params p;
  p.start = geo::LatLon{50.4501, 30.5234};
  p.bearing_deg = bearing;
  p.distance_m = distance;
  p.accel_mps2 = accel;
  LineMotion m;
  m.set_params(p);
  m.reset();
  return m;
}

void test_initial_state() {
  LineMotion m = make_line(100.0f, 1.0f);
  TEST_ASSERT_TRUE_MESSAGE(m.forward(), "starts forward");
  ASSERT_NEAR(0.0, m.along_m(), 1e-9, "starts at 0");
  const MotionSample s = m.sample();
  ASSERT_NEAR(0.0, s.speed_mps, 1e-9, "starts stopped");
  ASSERT_NEAR(50.4501, s.pos.lat, 1e-9, "start latitude");
  ASSERT_NEAR(30.5234, s.pos.lon, 1e-9, "start longitude");
}

void test_round_trip_100m() {
  LineMotion m = make_line(100.0f, 1.0f, 90.0f);
  const float target = 5.0f;
  bool reached_far = false;
  bool turned_back = false;
  bool returned = false;
  bool turned_again = false;

  for (int i = 0; i < 6000 && !turned_again; ++i) {  // up to 600 s
    const MotionSample s = m.step(0.1f, target);
    TEST_ASSERT_TRUE_MESSAGE(s.speed_mps <= target + 1e-3f, "speed must not exceed the target");
    TEST_ASSERT_TRUE_MESSAGE(s.speed_mps >= 0.0f, "speed must not be negative");
    TEST_ASSERT_TRUE_MESSAGE(m.along_m() >= 0.0f && m.along_m() <= 100.0f, "along_m must stay in [0, 100]");

    // Course follows the direction of travel.
    const double want = m.forward() ? 90.0 : 270.0;
    ASSERT_NEAR(want, s.course_deg, 1e-3, "course must match the direction of travel");

    if (!reached_far) {
      if (m.along_m() > 99.9f) reached_far = true;
    } else if (!turned_back) {
      if (!m.forward()) turned_back = true;
    } else if (!returned) {
      if (m.along_m() < 0.1f) returned = true;
    } else if (m.forward()) {
      turned_again = true;
    }
  }
  TEST_ASSERT_TRUE_MESSAGE(reached_far, "must reach the far end (> 99.9 m)");
  TEST_ASSERT_TRUE_MESSAGE(turned_back, "must turn at the far end");
  TEST_ASSERT_TRUE_MESSAGE(returned, "must come back to the start (< 0.1 m)");
  TEST_ASSERT_TRUE_MESSAGE(turned_again, "must turn forward again at the start");
}

void test_reaches_target_speed() {
  LineMotion m = make_line(1000.0f, 1.0f);
  MotionSample s{};
  for (int i = 0; i < 100; ++i) s = m.step(0.1f, 5.0f);  // 10 s
  ASSERT_NEAR(5.0, s.speed_mps, 0.01, "speed should reach 5 m/s after 10 s");
}

void test_course_with_bearing() {
  LineMotion m = make_line(10.0f, 2.0f, 200.0f);
  MotionSample s = m.sample();
  ASSERT_NEAR(200.0, s.course_deg, 1e-3, "forward course is the bearing");
  // Drive to the far end and a bit back.
  for (int i = 0; i < 400 && m.forward(); ++i) s = m.step(0.1f, 3.0f);
  TEST_ASSERT_FALSE_MESSAGE(m.forward(), "must turn within 40 s");
  ASSERT_NEAR(20.0, s.course_deg, 1e-3, "backward course is bearing + 180, wrapped");
}

void test_target_zero_stops() {
  LineMotion m = make_line(1000.0f, 1.0f);
  for (int i = 0; i < 100; ++i) m.step(0.1f, 5.0f);  // reach speed
  float prev_speed = m.sample().speed_mps;
  TEST_ASSERT_TRUE_MESSAGE(prev_speed > 4.0f, "object should be moving");
  for (int i = 0; i < 100; ++i) {  // 10 s with target 0
    const MotionSample s = m.step(0.1f, 0.0f);
    TEST_ASSERT_TRUE_MESSAGE(s.speed_mps <= prev_speed + 1e-4f, "speed must not rise while stopping");
    prev_speed = s.speed_mps;
  }
  ASSERT_NEAR(0.0, prev_speed, 1e-6, "speed must be 0 after 10 s of braking");
  const float stop_pos = m.along_m();
  for (int i = 0; i < 100; ++i) m.step(0.1f, 0.0f);
  ASSERT_NEAR(stop_pos, m.along_m(), 1e-6, "object must stay at the stop point");
  ASSERT_NEAR(0.0, m.sample().speed_mps, 1e-6, "object must stay stopped");
}

void test_target_zero_from_rest_stays() {
  LineMotion m = make_line(100.0f, 1.0f);
  for (int i = 0; i < 100; ++i) m.step(0.1f, 0.0f);
  ASSERT_NEAR(0.0, m.along_m(), 1e-9, "no motion with target 0");
}

void test_large_dt_stays_on_line() {
  LineMotion m = make_line(30.0f, 1.0f);
  bool turned = false;
  for (int i = 0; i < 2000; ++i) {
    const MotionSample s = m.step(2.0f, 50.0f);
    TEST_ASSERT_TRUE_MESSAGE(m.along_m() >= 0.0f, "along_m must not go below 0");
    TEST_ASSERT_TRUE_MESSAGE(m.along_m() <= 30.0f, "along_m must not pass the line end");
    TEST_ASSERT_TRUE_MESSAGE(s.speed_mps >= 0.0f, "speed must not be negative");
    if (!m.forward()) turned = true;
  }
  TEST_ASSERT_TRUE_MESSAGE(turned, "object should turn at least once");
}

void test_non_positive_dt() {
  LineMotion m = make_line(100.0f, 1.0f);
  m.step(0.1f, 5.0f);
  const float before = m.along_m();
  m.step(0.0f, 5.0f);
  m.step(-1.0f, 5.0f);
  ASSERT_NEAR(before, m.along_m(), 1e-9, "dt <= 0 must not move the object");
}

void test_reset() {
  LineMotion m = make_line(100.0f, 1.0f);
  for (int i = 0; i < 300; ++i) m.step(0.1f, 5.0f);
  TEST_ASSERT_TRUE_MESSAGE(m.along_m() > 0.0f, "object should have moved");
  m.reset();
  ASSERT_NEAR(0.0, m.along_m(), 1e-9, "reset puts the object at the start");
  ASSERT_NEAR(0.0, m.sample().speed_mps, 1e-9, "reset stops the object");
  TEST_ASSERT_TRUE_MESSAGE(m.forward(), "reset points forward");
}

void test_params_clamped() {
  LineMotion::Params p;
  p.distance_m = 0.0f;
  p.accel_mps2 = 0.0f;
  LineMotion m;
  m.set_params(p);
  TEST_ASSERT_TRUE_MESSAGE(m.params().distance_m >= 1.0f, "distance is at least 1 m");
  TEST_ASSERT_TRUE_MESSAGE(m.params().accel_mps2 >= 0.01f, "acceleration is at least 0.01");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_initial_state);
  RUN_TEST(test_round_trip_100m);
  RUN_TEST(test_reaches_target_speed);
  RUN_TEST(test_course_with_bearing);
  RUN_TEST(test_target_zero_stops);
  RUN_TEST(test_target_zero_from_rest_stays);
  RUN_TEST(test_large_dt_stays_on_line);
  RUN_TEST(test_non_positive_dt);
  RUN_TEST(test_reset);
  RUN_TEST(test_params_clamped);
  return UNITY_END();
}
