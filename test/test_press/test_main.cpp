// Tests for PressDetector: taps, holds and gaps in the touch signal.
#include <unity.h>

#include <vector>

#include "press_detector.h"

void setUp() {}
void tearDown() {}

// One segment of the raw signal: pressed or not, for a time.
struct Seg {
  bool pressed;
  uint32_t ms;
};

// Feed the segments with a 20 ms poll and collect the events.
static std::vector<PressEvent> run(PressDetector &d, std::initializer_list<Seg> segs) {
  std::vector<PressEvent> ev;
  uint32_t t = 1000;
  for (const Seg &s : segs) {
    for (uint32_t k = 0; k < s.ms; k += 20, t += 20) {
      const PressEvent e = d.update(s.pressed, t);
      if (e != PressEvent::None) ev.push_back(e);
    }
  }
  return ev;
}

static PressConfig touch_cfg() {
  PressConfig c;
  c.hold_while_pressed = true;
  c.long_hold = false;
  return c;
}

static PressConfig boot_cfg() {
  PressConfig c;
  c.hold_while_pressed = false;
  c.long_hold = true;
  c.release_ms = 60;
  return c;
}

void test_tap() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 300}, {false, 400}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Tap);
}

void test_noise_is_ignored() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 20}, {false, 400}});
  TEST_ASSERT_EQUAL(0, ev.size());
}

void test_touch_hold_comes_while_pressed() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 1600}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Hold);
}

void test_touch_long_hold_gives_one_hold_only() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 6000}, {false, 400}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Hold);
}

// The bug from the device: a finger on the pin gives short gaps. Before the
// fix: Hold, Hold, Tap (-1, -1, +1). Now: one Hold.
void test_touch_gaps_do_not_split_a_hold() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 900},
                          {false, 60},
                          {true, 800},
                          {false, 100},
                          {true, 1200},
                          {false, 40},
                          {true, 500},
                          {false, 400}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Hold);
}

void test_gap_inside_a_tap() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 200}, {false, 60}, {true, 200}, {false, 400}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Tap);
}

void test_two_taps() {
  PressDetector d(touch_cfg());
  const auto ev = run(d, {{true, 200}, {false, 400}, {true, 200}, {false, 400}});
  TEST_ASSERT_EQUAL(2, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Tap);
  TEST_ASSERT_TRUE(ev[1] == PressEvent::Tap);
}

void test_boot_hold_on_release() {
  PressDetector held(boot_cfg());
  TEST_ASSERT_EQUAL(0, run(held, {{true, 2500}}).size());  // nothing while pressed
  PressDetector d(boot_cfg());
  const auto ev = run(d, {{true, 2500}, {false, 200}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Hold);
}

void test_boot_long_hold_without_hold() {
  PressDetector d(boot_cfg());
  const auto ev = run(d, {{true, 5200}, {false, 200}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::LongHold);
}

void test_boot_tap() {
  PressDetector d(boot_cfg());
  const auto ev = run(d, {{true, 200}, {false, 200}});
  TEST_ASSERT_EQUAL(1, ev.size());
  TEST_ASSERT_TRUE(ev[0] == PressEvent::Tap);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_tap);
  RUN_TEST(test_noise_is_ignored);
  RUN_TEST(test_touch_hold_comes_while_pressed);
  RUN_TEST(test_touch_long_hold_gives_one_hold_only);
  RUN_TEST(test_touch_gaps_do_not_split_a_hold);
  RUN_TEST(test_gap_inside_a_tap);
  RUN_TEST(test_two_taps);
  RUN_TEST(test_boot_hold_on_release);
  RUN_TEST(test_boot_long_hold_without_hold);
  RUN_TEST(test_boot_tap);
  return UNITY_END();
}
