// Host tests for LedPattern (LED brightness patterns).
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <vector>

#include "led_pattern.h"

void setUp() {}
void tearDown() {}

#define ASSERT_NEAR(exp, act, eps, msg)                                                       \
  do {                                                                                        \
    char m_[200];                                                                             \
    const double e_ = (exp), a_ = (act);                                                      \
    snprintf(m_, sizeof m_, "%s (expected %.9g, got %.9g, eps %.3g)", msg, e_, a_, (double)(eps)); \
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(e_ - a_) <= (eps), m_);                                \
  } while (0)

static LedInput input(Mode m, Phase p, float progress = 0.0f) { return LedInput{m, p, progress}; }

// Counts rising edges (off -> on) of the pattern. Samples every step_ms from 0 to end_ms (excluded).
// The level before the first sample is "off".
static int count_flashes(LedPattern &led, const LedInput &in, uint32_t end_ms, uint32_t step_ms = 10) {
  int n = 0;
  bool prev = false;
  for (uint32_t t = 0; t < end_ms; t += step_ms) {
    const bool on = led.brightness(in, t) > 0.5f;
    if (on && !prev) n++;
    prev = on;
  }
  return n;
}

// ---- Silent ---------------------------------------------------------------------

void test_off_blip_only_at_start_of_cycle() {
  LedPattern led;
  const LedInput in = input(Mode::Silent, Phase::Off);
  for (uint32_t t = 0; t < 12000; t += 10) {
    const float b = led.brightness(in, t);
    if (t % 4000 < 30) {
      ASSERT_NEAR(0.5, b, 1e-6, "blip level");
    } else {
      ASSERT_NEAR(0.0, b, 1e-6, "off outside the blip");
    }
  }
  ASSERT_NEAR(0.5, led.brightness(in, 4029), 1e-6, "blip at 4029");
  ASSERT_NEAR(0.0, led.brightness(in, 4030), 1e-6, "no blip at 4030");
  ASSERT_NEAR(0.0, led.brightness(in, 3999), 1e-6, "no blip at 3999");
  ASSERT_NEAR(0.0, led.brightness(in, 1000), 1e-6, "no blip at 1000");
  ASSERT_NEAR(0.0, led.brightness(in, 2000), 1e-6, "no blip at 2000");
}

// ---- NoFix ----------------------------------------------------------------------

void test_searching_breathing() {
  LedPattern led;
  const LedInput in = input(Mode::NoFix, Phase::Searching);
  ASSERT_NEAR(0.0, led.brightness(in, 0), 1e-6, "dark at t=0");
  ASSERT_NEAR(0.6, led.brightness(in, 1500), 1e-4, "peak at t=1500");
  ASSERT_NEAR(0.0, led.brightness(in, 3000), 1e-4, "dark at t=3000");
  for (uint32_t t = 20; t < 9000; t += 20) {
    const float b = led.brightness(in, t);
    TEST_ASSERT_TRUE_MESSAGE(b >= 0.0f && b <= 0.6f + 1e-5f, "searching value in 0..0.6");
  }
}

// ---- ColdStart ------------------------------------------------------------------

// Times of sharp drops (the end of each "charging" cycle).
static std::vector<uint32_t> find_drops(LedPattern &led, const LedInput &in, uint32_t duration) {
  std::vector<uint32_t> drops;
  float prev = led.brightness(in, 0);
  for (uint32_t t = 10; t <= duration; t += 10) {
    const float b = led.brightness(in, t);
    if (prev - b > 0.15f) drops.push_back(t);
    prev = b;
  }
  return drops;
}

static float max_level(LedPattern &led, const LedInput &in, uint32_t duration) {
  float m = 0;
  for (uint32_t t = 0; t <= duration; t += 10) m = std::fmax(m, led.brightness(in, t));
  return m;
}

void test_acquiring_fast_cycle_at_full_progress() {
  LedPattern led;
  const std::vector<uint32_t> d = find_drops(led, input(Mode::ColdStart, Phase::Acquiring, 1.0f), 3000);
  TEST_ASSERT_TRUE_MESSAGE(d.size() >= 3, "at least three drops");
  ASSERT_NEAR(700, static_cast<int>(d[2]) - static_cast<int>(d[1]), 20, "cycle at progress 1");
}

void test_acquiring_slow_cycle_at_zero_progress() {
  LedPattern led;
  const std::vector<uint32_t> d = find_drops(led, input(Mode::ColdStart, Phase::Acquiring, 0.0f), 7000);
  TEST_ASSERT_TRUE_MESSAGE(d.size() >= 2, "at least two drops");
  ASSERT_NEAR(2000, static_cast<int>(d[1]) - static_cast<int>(d[0]), 20, "cycle at progress 0");
}

void test_acquiring_peak_grows_with_progress() {
  LedPattern a, b;
  const float low = max_level(a, input(Mode::ColdStart, Phase::Acquiring, 0.0f), 4000);
  const float high = max_level(b, input(Mode::ColdStart, Phase::Acquiring, 1.0f), 4000);
  ASSERT_NEAR(0.3, low, 0.03, "peak at progress 0");
  ASSERT_NEAR(1.0, high, 0.05, "peak at progress 1");
}

void test_acquiring_rises_slowly_and_drops_fast() {
  // Inside a cycle the light only goes up (small steps); the only big change is the drop.
  LedPattern led;
  const LedInput in = input(Mode::ColdStart, Phase::Acquiring, 0.5f);
  float prev = led.brightness(in, 0);
  int drops = 0;
  for (uint32_t t = 20; t <= 6000; t += 20) {
    const float b = led.brightness(in, t);
    TEST_ASSERT_TRUE_MESSAGE(b >= 0.0f && b <= 1.0f, "value in 0..1");
    if (b < prev) {
      TEST_ASSERT_TRUE_MESSAGE(prev - b > 0.15f, "light goes down only in a sharp drop");
      ++drops;
    } else {
      TEST_ASSERT_TRUE_MESSAGE(b - prev < 0.1f, "rise is smooth");
    }
    prev = b;
  }
  TEST_ASSERT_TRUE_MESSAGE(drops >= 3, "drops happen");
}

void test_acquiring_differs_from_searching() {
  // Searching (no fix) never drops sharply; acquiring does.
  LedPattern s, a;
  TEST_ASSERT_EQUAL_UINT(0, find_drops(s, input(Mode::NoFix, Phase::Searching), 6000).size());
  TEST_ASSERT_TRUE(find_drops(a, input(Mode::ColdStart, Phase::Acquiring, 0.0f), 6000).size() >= 2);
}

// ---- Fix ------------------------------------------------------------------------

void test_fix_static_one_flash_per_second() {
  LedPattern led;
  TEST_ASSERT_EQUAL_INT(10, count_flashes(led, input(Mode::Static, Phase::Fix), 10000));
}

void test_fix_static_flash_length() {
  LedPattern led;
  const LedInput in = input(Mode::Static, Phase::Fix);
  ASSERT_NEAR(1.0, led.brightness(in, 79), 1e-6, "on at 79");
  ASSERT_NEAR(0.0, led.brightness(in, 80), 1e-6, "off at 80");
  ASSERT_NEAR(1.0, led.brightness(in, 1000), 1e-6, "on at 1000");
}

void test_fix_move_slow_two_flashes_per_second() {
  LedPattern led;
  TEST_ASSERT_EQUAL_INT(20, count_flashes(led, input(Mode::MoveSlow, Phase::Fix), 10000));
}

void test_fix_move_fast_three_flashes_per_second() {
  LedPattern led;
  TEST_ASSERT_EQUAL_INT(30, count_flashes(led, input(Mode::MoveFast, Phase::Fix), 10000));
}

void test_fix_cold_start_settling_and_spoofing_look_normal() {
  LedPattern a, b, c;
  TEST_ASSERT_EQUAL_INT(10, count_flashes(a, input(Mode::ColdStart, Phase::Fix), 10000));
  TEST_ASSERT_EQUAL_INT(10, count_flashes(b, input(Mode::Spoofing, Phase::Fix), 10000));
  // Mode Silent and NoFix in phase Fix also use the one-flash pattern.
  TEST_ASSERT_EQUAL_INT(10, count_flashes(c, input(Mode::NoFix, Phase::Fix), 10000));
}

// ---- Spoofed --------------------------------------------------------------------

void test_spoofed_alarm_cycle() {
  LedPattern led;
  const LedInput in = input(Mode::Spoofing, Phase::Spoofed);
  ASSERT_NEAR(1.0, led.brightness(in, 20), 1e-6, "strobe 1 on at 20");
  ASSERT_NEAR(0.0, led.brightness(in, 70), 1e-6, "off at 70");
  ASSERT_NEAR(1.0, led.brightness(in, 120), 1e-6, "strobe 2 on at 120");
  ASSERT_NEAR(1.0, led.brightness(in, 220), 1e-6, "strobe 3 on at 220");
  ASSERT_NEAR(0.0, led.brightness(in, 300), 1e-6, "off at 300");
  ASSERT_NEAR(1.0, led.brightness(in, 600), 1e-6, "long on at 600");
  ASSERT_NEAR(0.0, led.brightness(in, 1200), 1e-6, "off at 1200");
  // The next cycle starts at 1500.
  ASSERT_NEAR(1.0, led.brightness(in, 1500 + 20), 1e-6, "on at 1520");
  ASSERT_NEAR(0.0, led.brightness(in, 1500 + 70), 1e-6, "off at 1570");
  ASSERT_NEAR(1.0, led.brightness(in, 1500 + 600), 1e-6, "on at 2100");
  ASSERT_NEAR(0.0, led.brightness(in, 1500 + 1200), 1e-6, "off at 2700");
}

// ---- Jamming --------------------------------------------------------------------

static int count_changes(LedPattern &led, const LedInput &in, uint32_t end_ms, float &max_v, float &min_v) {
  int changes = 0;
  float prev = led.brightness(in, 0);
  max_v = prev;
  min_v = prev;
  for (uint32_t t = 20; t < end_ms; t += 20) {
    const float b = led.brightness(in, t);
    TEST_ASSERT_TRUE_MESSAGE(b >= 0.0f && b <= 1.0f, "flicker value in 0..1");
    if (b != prev) changes++;
    max_v = std::fmax(max_v, b);
    min_v = std::fmin(min_v, b);
    prev = b;
  }
  return changes;
}

void test_jamming_flicker_changes() {
  LedPattern led;
  float mx, mn;
  const int changes = count_changes(led, input(Mode::Jamming, Phase::Fix), 3000, mx, mn);
  TEST_ASSERT_TRUE_MESSAGE(changes >= 10, "flicker changes at least 10 times in 3 s");
  TEST_ASSERT_TRUE_MESSAGE(mx > 0.3f, "flicker reaches a bright level");
}

void test_jam_degraded_flicker_changes() {
  LedPattern led;
  float mx, mn;
  const int changes = count_changes(led, input(Mode::Jamming, Phase::JamDegraded), 3000, mx, mn);
  TEST_ASSERT_TRUE_MESSAGE(changes >= 10, "degraded flicker changes at least 10 times");
}

void test_jam_lost_is_dim() {
  LedPattern led;
  float mx, mn;
  const int changes = count_changes(led, input(Mode::Jamming, Phase::JamLost), 3000, mx, mn);
  TEST_ASSERT_TRUE_MESSAGE(changes >= 10, "lost flicker changes at least 10 times");
  TEST_ASSERT_TRUE_MESSAGE(mx <= 0.4f + 1e-6f, "JamLost max is 0.4 or less");
  TEST_ASSERT_TRUE_MESSAGE(mx > 0.1f, "JamLost is not always dark");
}

void test_flicker_is_repeatable_for_same_seed() {
  LedPattern a(42), b(42);
  const LedInput in = input(Mode::Jamming, Phase::JamDegraded);
  for (uint32_t t = 0; t < 2000; t += 20) {
    ASSERT_NEAR(a.brightness(in, t), b.brightness(in, t), 0.0, "same seed, same flicker");
  }
}

// ---- Announce -------------------------------------------------------------------

void test_announce_mode_5_flashes_five_times() {
  LedPattern led;
  const LedInput in = input(Mode::MoveSlow, Phase::Fix);
  led.announce_mode(Mode::MoveSlow, 1000);
  TEST_ASSERT_TRUE_MESSAGE(led.announcing(1000), "announcing at the start");
  int flashes = 0;
  bool prev = false;
  uint32_t t = 1000;
  for (; led.announcing(t); t += 10) {
    const bool on = led.brightness(in, t) > 0.5f;
    if (on && !prev) flashes++;
    prev = on;
    TEST_ASSERT_TRUE_MESSAGE(t < 10000, "announcement must end");
  }
  TEST_ASSERT_EQUAL_INT(5, flashes);
  TEST_ASSERT_FALSE_MESSAGE(led.announcing(1000 + 5 * 250 + 500 + 1), "not announcing after the end");
  TEST_ASSERT_TRUE_MESSAGE(led.announcing(1000 + 5 * 250 + 500 - 1), "announcing just before the end");
}

void test_announce_timing_and_pause() {
  LedPattern led;
  const LedInput in = input(Mode::Static, Phase::Off);  // input is ignored
  led.announce_mode(Mode::Silent, 500);                 // mode 1: one flash
  ASSERT_NEAR(1.0, led.brightness(in, 500), 1e-6, "flash on at start");
  ASSERT_NEAR(1.0, led.brightness(in, 599), 1e-6, "flash on at 99 ms");
  ASSERT_NEAR(0.0, led.brightness(in, 600), 1e-6, "flash off at 100 ms");
  ASSERT_NEAR(0.0, led.brightness(in, 750), 1e-6, "pause");
  TEST_ASSERT_TRUE_MESSAGE(led.announcing(500 + 250 + 499), "pause is part of the announcement");
  TEST_ASSERT_FALSE_MESSAGE(led.announcing(500 + 250 + 500), "announcement ended");
}

void test_announce_ignores_input_then_normal_pattern() {
  LedPattern led;
  led.announce_mode(Mode::Static, 0);  // mode 4: ends at 4 * 250 + 500 = 1500
  const LedInput spoof = input(Mode::Spoofing, Phase::Spoofed);
  // In the pause (t = 700) the alarm would be on at t=600 of the cycle, but the announcement wins.
  ASSERT_NEAR(0.0, led.brightness(spoof, 700), 1e-6, "pause ignores the input");
  // After the end the normal pattern shows. Spoofed cycle at 1500 + 20 is on.
  ASSERT_NEAR(1.0, led.brightness(spoof, 1520), 1e-6, "normal pattern after the announcement");
  TEST_ASSERT_FALSE_MESSAGE(led.announcing(1520), "announcement is over");
  // Time 1000 would now not be announced again.
  TEST_ASSERT_FALSE_MESSAGE(led.announcing(2000), "still not announcing");
}

void test_announce_can_restart() {
  LedPattern led;
  led.announce_mode(Mode::Silent, 0);
  (void)led.brightness(input(Mode::Silent, Phase::Off), 2000);  // announcement ends
  TEST_ASSERT_FALSE(led.announcing(2000));
  led.announce_mode(Mode::NoFix, 5000);
  TEST_ASSERT_TRUE(led.announcing(5000));
  ASSERT_NEAR(1.0, led.brightness(input(Mode::NoFix, Phase::Searching), 5000), 1e-6, "flash on");
  ASSERT_NEAR(1.0, led.brightness(input(Mode::NoFix, Phase::Searching), 5250), 1e-6, "second flash on");
  ASSERT_NEAR(0.0, led.brightness(input(Mode::NoFix, Phase::Searching), 5400), 1e-6, "off between flashes");
}

int main(int, char **) {
  UNITY_BEGIN();
  RUN_TEST(test_off_blip_only_at_start_of_cycle);
  RUN_TEST(test_searching_breathing);
  RUN_TEST(test_acquiring_fast_cycle_at_full_progress);
  RUN_TEST(test_acquiring_slow_cycle_at_zero_progress);
  RUN_TEST(test_acquiring_peak_grows_with_progress);
  RUN_TEST(test_acquiring_rises_slowly_and_drops_fast);
  RUN_TEST(test_acquiring_differs_from_searching);
  RUN_TEST(test_fix_static_one_flash_per_second);
  RUN_TEST(test_fix_static_flash_length);
  RUN_TEST(test_fix_move_slow_two_flashes_per_second);
  RUN_TEST(test_fix_move_fast_three_flashes_per_second);
  RUN_TEST(test_fix_cold_start_settling_and_spoofing_look_normal);
  RUN_TEST(test_spoofed_alarm_cycle);
  RUN_TEST(test_jamming_flicker_changes);
  RUN_TEST(test_jam_degraded_flicker_changes);
  RUN_TEST(test_jam_lost_is_dim);
  RUN_TEST(test_flicker_is_repeatable_for_same_seed);
  RUN_TEST(test_announce_mode_5_flashes_five_times);
  RUN_TEST(test_announce_timing_and_pause);
  RUN_TEST(test_announce_ignores_input_then_normal_pattern);
  RUN_TEST(test_announce_can_restart);
  return UNITY_END();
}
