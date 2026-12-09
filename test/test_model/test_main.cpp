// Host tests for ReceiverModel (modes, phases, fix logic).
#include <unity.h>

#include <cmath>
#include <cstdio>

#include "geo.h"
#include "receiver_model.h"

void setUp() {}
void tearDown() {}

#define ASSERT_NEAR(exp, act, eps, msg)                                                       \
  do {                                                                                        \
    char m_[200];                                                                             \
    const double e_ = (exp), a_ = (act);                                                      \
    snprintf(m_, sizeof m_, "%s (expected %.9g, got %.9g, eps %.3g)", msg, e_, a_, (double)(eps)); \
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(e_ - a_) <= (eps), m_);                                \
  } while (0)

static const int64_t kUtc0 = 1765280000000LL;  // 2025-12-09 11:33:20 UTC
static const uint32_t kStartMs = 100000;       // model clock at the first epoch

static geo::LatLon pos_of(const ReceiverState &s) { return geo::LatLon{s.lat, s.lon}; }

// Runs the model at 1 Hz. Epoch t happens at kStartMs + t * 1000.
struct Runner {
  ReceiverModel model;
  ReceiverState state;
  int t = 0;  // seconds of the next epoch

  explicit Runner(Mode m, const ModelParams &p = ModelParams(), uint32_t seed = 1) : model(seed) {
    model.set_params(p);
    model.set_mode(m, kStartMs);
  }

  // Compute the next epoch. Returns its time in seconds since the mode start.
  int step() {
    const int now_s = t++;
    model.step(kStartMs + now_s * 1000u, kUtc0 + now_s * 1000LL, true, state);
    return now_s;
  }
};

// ---- Mode helpers ---------------------------------------------------------------

void test_mode_step_wraps() {
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::Silent, -1) == Mode::Spoofing, "Silent -1 is Spoofing");
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::Spoofing, 1) == Mode::Silent, "Spoofing +1 is Silent");
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::NoFix, 1) == Mode::ColdStart, "NoFix +1 is ColdStart");
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::Static, -1) == Mode::ColdStart, "Static -1 is ColdStart");
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::Static, 0) == Mode::Static, "delta 0 keeps the mode");
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::Silent, 8) == Mode::Silent, "a full turn keeps the mode");
  TEST_ASSERT_TRUE_MESSAGE(mode_step(Mode::Silent, -9) == Mode::Spoofing, "big negative delta wraps");
}

void test_mode_is_valid() {
  TEST_ASSERT_FALSE_MESSAGE(mode_is_valid(0), "0 is not a mode");
  TEST_ASSERT_TRUE_MESSAGE(mode_is_valid(1), "1 is a mode");
  TEST_ASSERT_TRUE_MESSAGE(mode_is_valid(8), "8 is a mode");
  TEST_ASSERT_FALSE_MESSAGE(mode_is_valid(9), "9 is not a mode");
  TEST_ASSERT_FALSE_MESSAGE(mode_is_valid(255), "255 is not a mode");
}

void test_names_not_empty() {
  for (uint8_t n = kModeFirst; n <= kModeLast; ++n) {
    const Mode m = static_cast<Mode>(n);
    TEST_ASSERT_TRUE_MESSAGE(mode_name(m)[0] != '\0' && mode_name(m)[0] != '?', "mode name");
    TEST_ASSERT_TRUE_MESSAGE(mode_short_name(m)[0] != '\0' && mode_short_name(m)[0] != '?', "short name");
  }
  TEST_ASSERT_EQUAL_STRING("jam-lost", phase_name(Phase::JamLost));
}

// ---- Silent and NoFix -------------------------------------------------------------

void test_silent() {
  Runner r(Mode::Silent);
  for (int i = 0; i < 30; ++i) {
    r.step();
    TEST_ASSERT_FALSE_MESSAGE(r.state.output_enabled, "Silent must not enable output");
    TEST_ASSERT_FALSE_MESSAGE(r.state.has_fix(), "Silent has no fix");
    TEST_ASSERT_TRUE_MESSAGE(r.model.phase() == Phase::Off, "phase is Off");
  }
}

void test_output_resumes_after_silent() {
  Runner r(Mode::Silent);
  for (int i = 0; i < 5; ++i) r.step();
  r.model.set_mode(Mode::Static, kStartMs + 5000);
  r.step();
  TEST_ASSERT_TRUE_MESSAGE(r.state.output_enabled, "output is on again after Silent");
}

void test_nofix() {
  Runner r(Mode::NoFix);
  for (int i = 0; i < 60; ++i) {
    r.step();
    TEST_ASSERT_TRUE_MESSAGE(r.state.output_enabled, "NoFix sends sentences");
    TEST_ASSERT_FALSE_MESSAGE(r.state.has_fix(), "NoFix must never have a fix");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, r.state.num_used, "no used satellites");
    TEST_ASSERT_TRUE_MESSAGE(r.model.phase() == Phase::Searching, "phase is Searching");
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, r.state.ttff_ms, "no TTFF without a fix");
  }
}

// ---- ColdStart ---------------------------------------------------------------------

void test_cold_start() {
  ModelParams p;
  p.ttff_s = 20;
  Runner r(Mode::ColdStart, p);

  int first_fix = -1;
  int mode_changes = 0;
  Mode new_mode = Mode::Silent;
  for (int i = 0; i < 120; ++i) {
    const int t = r.step();
    if (t < 0.25 * p.ttff_s) {
      TEST_ASSERT_FALSE_MESSAGE(r.state.has_fix(), "no fix in the first 25% of TTFF");
    }
    if (first_fix < 0 && r.state.has_fix()) {
      first_fix = t;
      TEST_ASSERT_TRUE_MESSAGE(r.state.fix == FixType::Fix2D || r.state.fix == FixType::Fix3D, "fix type");
    }
    if (first_fix < 0) {
      TEST_ASSERT_TRUE_MESSAGE(r.model.phase() == Phase::Acquiring, "phase is Acquiring before the fix");
      TEST_ASSERT_EQUAL_UINT_MESSAGE(0, r.state.ttff_ms, "no TTFF before the fix");
    }
    if (r.model.take_auto_mode_change(new_mode)) {
      ++mode_changes;
      TEST_ASSERT_TRUE_MESSAGE(new_mode == Mode::Static, "auto change goes to Static");
    }
  }
  TEST_ASSERT_TRUE_MESSAGE(first_fix >= 0, "a fix must appear");
  char msg[100];
  snprintf(msg, sizeof msg, "first fix at %d s, expected in [%.0f, %d]", first_fix, 0.75 * p.ttff_s, p.ttff_s + 1);
  TEST_ASSERT_TRUE_MESSAGE(first_fix >= 0.75 * p.ttff_s && first_fix <= p.ttff_s + 1, msg);
  TEST_ASSERT_EQUAL_INT_MESSAGE(1, mode_changes, "auto mode change must be reported exactly once");
  TEST_ASSERT_TRUE_MESSAGE(r.model.mode() == Mode::Static, "mode is Static after the cold start");
  TEST_ASSERT_TRUE_MESSAGE(r.state.ttff_ms > 0, "ttff_ms is set after the fix");
  // TTFF is about the time of the first fix.
  ASSERT_NEAR(first_fix * 1000.0, r.state.ttff_ms, 1.0, "ttff_ms matches the first fix time");
  TEST_ASSERT_TRUE_MESSAGE(r.state.fix == FixType::Fix3D, "3D fix at the end");
  ASSERT_NEAR(0.0, geo::distance_m(p.home, pos_of(r.state)), 20.0, "position near home at the end");
}

void test_cold_start_progress() {
  ModelParams p;
  p.ttff_s = 40;
  Runner r(Mode::ColdStart, p);
  float prev = -1;
  for (int i = 0; i < 40; ++i) {
    r.step();
    TEST_ASSERT_TRUE_MESSAGE(r.model.acquire_progress() >= prev, "progress never goes down");
    TEST_ASSERT_TRUE_MESSAGE(r.model.acquire_progress() <= 1.0f, "progress at most 1");
    prev = r.model.acquire_progress();
  }
  TEST_ASSERT_TRUE_MESSAGE(prev > 0.9f, "progress near 1 at TTFF");
}

void test_no_auto_change_outside_cold_start() {
  Runner r(Mode::Static);
  Mode m = Mode::Silent;
  for (int i = 0; i < 60; ++i) {
    r.step();
    TEST_ASSERT_FALSE_MESSAGE(r.model.take_auto_mode_change(m), "Static never changes mode itself");
  }
}

// ---- Static ---------------------------------------------------------------------------

void test_static() {
  ModelParams p;
  Runner r(Mode::Static, p);
  for (int i = 0; i < 300; ++i) {
    const int t = r.step();
    char msg[80];
    snprintf(msg, sizeof msg, "Static t=%d: 3D fix", t);
    TEST_ASSERT_TRUE_MESSAGE(r.state.fix == FixType::Fix3D, msg);
    snprintf(msg, sizeof msg, "Static t=%d: used >= 4", t);
    TEST_ASSERT_TRUE_MESSAGE(r.state.num_used >= 4, msg);
    snprintf(msg, sizeof msg, "Static t=%d: within 20 m of home", t);
    TEST_ASSERT_TRUE_MESSAGE(geo::distance_m(p.home, pos_of(r.state)) < 20.0, msg);
    snprintf(msg, sizeof msg, "Static t=%d: speed < 0.5 m/s", t);
    TEST_ASSERT_TRUE_MESSAGE(r.state.speed_mps < 0.5f, msg);
    snprintf(msg, sizeof msg, "Static t=%d: phase is Fix", t);
    TEST_ASSERT_TRUE_MESSAGE(r.model.phase() == Phase::Fix, msg);
    TEST_ASSERT_FALSE_MESSAGE(r.state.spoofed, "not spoofed");
    TEST_ASSERT_TRUE_MESSAGE(r.state.hdop < 5.0f, "HDOP is good");
  }
  ASSERT_NEAR(p.home_alt_m, r.state.alt_msl_m, 30.0, "altitude near home altitude");
  ASSERT_NEAR(p.geoid_sep_m, r.state.geoid_sep_m, 1e-6, "geoid separation from params");
  TEST_ASSERT_TRUE_MESSAGE(r.state.ttff_ms > 0, "ttff_ms is set");
  TEST_ASSERT_TRUE_MESSAGE(r.state.time_valid, "time_valid is passed through");
  TEST_ASSERT_TRUE_MESSAGE(r.state.utc_ms == kUtc0 + 299000LL, "utc_ms is passed through");
}

void test_static_no_noise() {
  ModelParams p;
  p.noise_m = 0.0f;
  Runner r(Mode::Static, p);
  for (int i = 0; i < 120; ++i) {
    const int t = r.step();
    char msg[60];
    snprintf(msg, sizeof msg, "noise 0, t=%d: position equals home", t);
    ASSERT_NEAR(0.0, geo::distance_m(p.home, pos_of(r.state)), 0.01, msg);
  }
}

void test_static_deterministic() {
  Runner a(Mode::Static, ModelParams(), 5), b(Mode::Static, ModelParams(), 5);
  for (int i = 0; i < 30; ++i) {
    a.step();
    b.step();
    TEST_ASSERT_TRUE_MESSAGE(a.state.lat == b.state.lat && a.state.lon == b.state.lon, "same seed, same position");
    TEST_ASSERT_EQUAL_INT_MESSAGE(a.state.num_used, b.state.num_used, "same seed, same used count");
  }
}

void test_gps_only_param() {
  ModelParams p;
  p.gps_only = true;
  Runner r(Mode::Static, p);
  r.step();
  TEST_ASSERT_TRUE_MESSAGE(r.state.num_sats > 0, "satellites in view");
  for (int i = 0; i < r.state.num_sats; ++i) {
    TEST_ASSERT_TRUE_MESSAGE(r.state.sats[i].gnss == Gnss::Gps, "gps_only lists GPS satellites only");
  }
}

// ---- Moving -----------------------------------------------------------------------------

void test_move_slow() {
  ModelParams p;
  Runner r(Mode::MoveSlow, p);
  bool near_speed = false;
  double max_dist = 0;
  for (int i = 0; i <= 60; ++i) {
    r.step();
    const double d = geo::distance_m(p.home, pos_of(r.state));
    if (d > max_dist) max_dist = d;
    TEST_ASSERT_TRUE_MESSAGE(d <= p.line_distance_m + 20.0, "stays within the line (+20 m)");
    if (std::fabs(r.state.speed_mps - p.speed_slow_mps) < 0.5f) near_speed = true;
  }
  const double d = geo::distance_m(p.home, pos_of(r.state));
  TEST_ASSERT_TRUE_MESSAGE(d > 0.0, "object has left home after 60 s");
  TEST_ASSERT_TRUE_MESSAGE(max_dist > 30.0, "object moved tens of meters in 60 s");
  TEST_ASSERT_TRUE_MESSAGE(near_speed, "speed gets close to speed_slow");
  TEST_ASSERT_TRUE_MESSAGE(r.state.fix == FixType::Fix3D, "3D fix while moving");
}

void test_move_slow_course() {
  ModelParams p;  // line bearing 90
  Runner r(Mode::MoveSlow, p);
  for (int i = 0; i < 30; ++i) r.step();
  ASSERT_NEAR(90.0, r.state.course_deg, 5.0, "course follows the line bearing");
}

void test_move_fast_stays_on_line() {
  ModelParams p;
  p.line_distance_m = 1000;
  Runner r(Mode::MoveFast, p);
  double max_dist = 0;
  float max_speed = 0;
  bool turned = false;
  for (int i = 0; i < 600; ++i) {
    r.step();
    const double d = geo::distance_m(p.home, pos_of(r.state));
    if (d > max_dist) max_dist = d;
    if (r.state.speed_mps > max_speed) max_speed = r.state.speed_mps;
    if (std::fabs(r.state.course_deg - 270.0f) < 5.0f) turned = true;
    char msg[80];
    snprintf(msg, sizeof msg, "MoveFast t=%d: distance %.1f m within 1000 + 30", i, d);
    TEST_ASSERT_TRUE_MESSAGE(d <= p.line_distance_m + 30.0, msg);
  }
  TEST_ASSERT_TRUE_MESSAGE(max_dist > 900.0, "object reaches the far end of the line");
  TEST_ASSERT_TRUE_MESSAGE(max_speed > p.speed_fast_mps - 1.0f, "speed gets close to speed_fast");
  TEST_ASSERT_TRUE_MESSAGE(max_speed < p.speed_fast_mps + 2.0f, "speed does not exceed speed_fast much");
  TEST_ASSERT_TRUE_MESSAGE(turned, "object turns around (course near 270)");
}

// ---- Jamming -----------------------------------------------------------------------------

void test_jamming() {
  Runner r(Mode::Jamming);
  bool saw3d = false, saw2d = false, saw_none = false;
  bool saw_degraded = false, saw_lost = false;
  for (int i = 0; i < 300; ++i) {
    r.step();
    const Phase ph = r.model.phase();
    saw3d = saw3d || r.state.fix == FixType::Fix3D;
    saw2d = saw2d || r.state.fix == FixType::Fix2D;
    saw_none = saw_none || r.state.fix == FixType::None;
    saw_degraded = saw_degraded || ph == Phase::JamDegraded;
    if (ph == Phase::JamLost) {
      saw_lost = true;
      TEST_ASSERT_TRUE_MESSAGE(r.state.jam_ind > 200, "jam_ind > 200 when the signal is lost");
      TEST_ASSERT_FALSE_MESSAGE(r.state.has_fix(), "no fix when the signal is lost");
    }
    if (ph == Phase::JamDegraded) {
      TEST_ASSERT_TRUE_MESSAGE(r.state.fix != FixType::Fix3D, "no 3D fix while degraded");
    }
  }
  TEST_ASSERT_TRUE_MESSAGE(saw3d, "Fix3D observed");
  TEST_ASSERT_TRUE_MESSAGE(saw2d, "Fix2D observed");
  TEST_ASSERT_TRUE_MESSAGE(saw_none, "no fix observed");
  TEST_ASSERT_TRUE_MESSAGE(saw_degraded, "phase JamDegraded observed");
  TEST_ASSERT_TRUE_MESSAGE(saw_lost, "phase JamLost observed");
}

// ---- Spoofing -----------------------------------------------------------------------------

void test_spoofing_jump() {
  ModelParams p;
  p.spoof_kind = SpoofKind::Jump;
  Runner r(Mode::Spoofing, p);
  for (int i = 0; i < 120; ++i) {
    const int t = r.step();
    const int in_cycle = t % 50;
    char msg[80];
    if (in_cycle < 20) {
      snprintf(msg, sizeof msg, "t=%d: normal phase is not spoofed", t);
      TEST_ASSERT_FALSE_MESSAGE(r.state.spoofed, msg);
      snprintf(msg, sizeof msg, "t=%d: normal phase is near home", t);
      TEST_ASSERT_TRUE_MESSAGE(geo::distance_m(p.home, pos_of(r.state)) < 30.0, msg);
      TEST_ASSERT_TRUE_MESSAGE(r.model.phase() == Phase::Fix, "phase is Fix when not spoofed");
    } else {
      snprintf(msg, sizeof msg, "t=%d: spoofed phase has spoofed=true", t);
      TEST_ASSERT_TRUE_MESSAGE(r.state.spoofed, msg);
      snprintf(msg, sizeof msg, "t=%d: spoofed position is near spoof_point", t);
      TEST_ASSERT_TRUE_MESSAGE(geo::distance_m(p.spoof_point, pos_of(r.state)) < 1000.0, msg);
      TEST_ASSERT_TRUE_MESSAGE(r.model.phase() == Phase::Spoofed, "phase is Spoofed");
      TEST_ASSERT_TRUE_MESSAGE(r.state.has_fix(), "spoofed position still has a fix");
    }
  }
}

void test_spoofing_drift() {
  ModelParams p;
  p.spoof_kind = SpoofKind::Drift;
  Runner r(Mode::Spoofing, p);
  double d_prev = 0;
  double d_first = -1, d_last = 0;
  for (int i = 0; i < 70; ++i) {
    const int t = r.step();
    const double d = geo::distance_m(p.home, pos_of(r.state));
    char msg[80];
    if (t < 20) {
      snprintf(msg, sizeof msg, "t=%d: not spoofed, near home", t);
      TEST_ASSERT_FALSE_MESSAGE(r.state.spoofed, msg);
      TEST_ASSERT_TRUE_MESSAGE(d < 30.0, msg);
    } else if (t < 50) {
      snprintf(msg, sizeof msg, "t=%d: spoofed", t);
      TEST_ASSERT_TRUE_MESSAGE(r.state.spoofed, msg);
      if (d_first < 0) d_first = d;
      d_last = d;
      // Drift is 3 m/s, noise is a few meters: allow a small step back.
      if (t >= 22) {
        snprintf(msg, sizeof msg, "t=%d: distance %.1f m does not shrink (prev %.1f)", t, d, d_prev);
        TEST_ASSERT_TRUE_MESSAGE(d > d_prev - 6.0, msg);
      }
      d_prev = d;
    } else {
      snprintf(msg, sizeof msg, "t=%d: back to normal", t);
      TEST_ASSERT_FALSE_MESSAGE(r.state.spoofed, msg);
      TEST_ASSERT_TRUE_MESSAGE(d < 30.0, msg);
    }
  }
  TEST_ASSERT_TRUE_MESSAGE(d_last > d_first + 50.0, "drift distance grows over the spoofed phase");
  ASSERT_NEAR(3.0 * 29.0, d_last, 25.0, "after 30 s the drift is about 3 m/s * 29 s");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_mode_step_wraps);
  RUN_TEST(test_mode_is_valid);
  RUN_TEST(test_names_not_empty);
  RUN_TEST(test_silent);
  RUN_TEST(test_output_resumes_after_silent);
  RUN_TEST(test_nofix);
  RUN_TEST(test_cold_start);
  RUN_TEST(test_cold_start_progress);
  RUN_TEST(test_no_auto_change_outside_cold_start);
  RUN_TEST(test_static);
  RUN_TEST(test_static_no_noise);
  RUN_TEST(test_static_deterministic);
  RUN_TEST(test_gps_only_param);
  RUN_TEST(test_move_slow);
  RUN_TEST(test_move_slow_course);
  RUN_TEST(test_move_fast_stays_on_line);
  RUN_TEST(test_jamming);
  RUN_TEST(test_spoofing_jump);
  RUN_TEST(test_spoofing_drift);
  return UNITY_END();
}
