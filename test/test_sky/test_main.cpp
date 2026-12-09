// Host tests for Sky (fake satellite constellation).
#include <unity.h>

#include <cstdio>
#include <cstring>
#include <set>
#include <utility>

#include "sky.h"

void setUp() {}
void tearDown() {}

static int count_used(const ReceiverState &s) {
  int n = 0;
  for (int i = 0; i < s.num_sats; ++i) n += s.sats[i].used ? 1 : 0;
  return n;
}

static bool svid_valid(const SatInfo &s) {
  switch (s.gnss) {
    case Gnss::Gps: return s.svid >= 1 && s.svid <= 32;
    case Gnss::Glonass: return s.svid >= 1 && s.svid <= 24;
    case Gnss::Galileo: return s.svid >= 1 && s.svid <= 36;
  }
  return false;
}

// Check all rules that hold for any output of Sky::update.
static void check_invariants(const ReceiverState &s, uint8_t used_ret, const SignalConditions &c, double t) {
  char msg[120];
  snprintf(msg, sizeof msg, "t=%.0f: num_sats in range", t);
  TEST_ASSERT_TRUE_MESSAGE(s.num_sats <= kMaxSats, msg);
  snprintf(msg, sizeof msg, "t=%.0f: used count matches returned value", t);
  TEST_ASSERT_EQUAL_INT_MESSAGE(used_ret, count_used(s), msg);
  snprintf(msg, sizeof msg, "t=%.0f: used <= max_used", t);
  TEST_ASSERT_TRUE_MESSAGE(used_ret <= c.max_used, msg);

  std::set<std::pair<int, int>> seen;
  for (int i = 0; i < s.num_sats; ++i) {
    const SatInfo &sat = s.sats[i];
    if (sat.used) {
      snprintf(msg, sizeof msg, "t=%.0f: used sat %d has cno >= kMinCnoUsed", t, i);
      TEST_ASSERT_TRUE_MESSAGE(sat.cno >= Sky::kMinCnoUsed, msg);
    }
    snprintf(msg, sizeof msg, "t=%.0f: sat %d cno is 0 or tracked", t, i);
    TEST_ASSERT_TRUE_MESSAGE(sat.cno == 0 || sat.cno >= Sky::kMinCnoTracked, msg);
    snprintf(msg, sizeof msg, "t=%.0f: sat %d svid valid", t, i);
    TEST_ASSERT_TRUE_MESSAGE(svid_valid(sat), msg);
    snprintf(msg, sizeof msg, "t=%.0f: sat %d elevation in range", t, i);
    TEST_ASSERT_TRUE_MESSAGE(sat.elev_deg >= -90 && sat.elev_deg <= 90, msg);
    snprintf(msg, sizeof msg, "t=%.0f: sat %d azimuth in range", t, i);
    TEST_ASSERT_TRUE_MESSAGE(sat.azim_deg < 360, msg);

    if (i > 0) {
      const SatInfo &p = s.sats[i - 1];
      const bool sorted = static_cast<int>(p.gnss) < static_cast<int>(sat.gnss) ||
                          (p.gnss == sat.gnss && p.svid < sat.svid);
      snprintf(msg, sizeof msg, "t=%.0f: sat %d sorted by gnss, then svid", t, i);
      TEST_ASSERT_TRUE_MESSAGE(sorted, msg);
    }
    const bool fresh = seen.insert({static_cast<int>(sat.gnss), sat.svid}).second;
    snprintf(msg, sizeof msg, "t=%.0f: sat %d is not a duplicate", t, i);
    TEST_ASSERT_TRUE_MESSAGE(fresh, msg);
  }
}

void test_default_conditions() {
  Sky sky(42);
  SignalConditions cond;
  for (double t = 0; t <= 3600; t += 60) {
    ReceiverState s;
    const uint8_t used = sky.update(t, cond, s);
    TEST_ASSERT_TRUE_MESSAGE(s.num_sats > 0, "some satellites must be in view");
    check_invariants(s, used, cond, t);
  }
}

void test_many_seeds() {
  SignalConditions cond;
  for (uint32_t seed = 1; seed <= 20; ++seed) {
    Sky sky(seed);
    ReceiverState s;
    const uint8_t used = sky.update(0, cond, s);
    TEST_ASSERT_TRUE_MESSAGE(s.num_sats > 0, "some satellites must be in view for every seed");
    check_invariants(s, used, cond, 0);
  }
}

void test_has_enough_used_sats_by_default() {
  Sky sky(42);
  SignalConditions cond;
  ReceiverState s;
  const uint8_t used = sky.update(0, cond, s);
  TEST_ASSERT_TRUE_MESSAGE(used >= 4, "default sky should allow a 3D fix (>= 4 used)");
}

void test_max_used_zero() {
  Sky sky(42);
  SignalConditions cond;
  cond.max_used = 0;
  ReceiverState s;
  const uint8_t used = sky.update(0, cond, s);
  TEST_ASSERT_EQUAL_INT_MESSAGE(0, used, "max_used = 0 returns 0");
  TEST_ASSERT_EQUAL_INT_MESSAGE(0, count_used(s), "no sat is marked used");
  TEST_ASSERT_TRUE_MESSAGE(s.num_sats > 0, "satellites are still listed");
}

void test_max_used_limit() {
  Sky sky(42);
  SignalConditions cond;
  cond.max_used = 5;
  ReceiverState s;
  const uint8_t used = sky.update(0, cond, s);
  TEST_ASSERT_TRUE_MESSAGE(used <= 5, "used must not exceed max_used = 5");
  check_invariants(s, used, cond, 0);
}

void test_weak_signal_no_tracking() {
  Sky sky(42);
  SignalConditions cond;
  cond.cno_offset = -40;
  ReceiverState s;
  const uint8_t used = sky.update(0, cond, s);
  TEST_ASSERT_EQUAL_INT_MESSAGE(0, used, "no used sats with -40 dB");
  for (int i = 0; i < s.num_sats; ++i) {
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, s.sats[i].cno, "all cno must be 0 with -40 dB");
    TEST_ASSERT_FALSE_MESSAGE(s.sats[i].used, "no sat used with -40 dB");
  }
}

void test_gps_only() {
  Sky sky(42);
  SignalConditions cond;
  cond.gps_only = true;
  ReceiverState s;
  const uint8_t used = sky.update(0, cond, s);
  TEST_ASSERT_TRUE_MESSAGE(s.num_sats > 0, "GPS satellites must be in view");
  for (int i = 0; i < s.num_sats; ++i) {
    TEST_ASSERT_TRUE_MESSAGE(s.sats[i].gnss == Gnss::Gps, "gps_only must list only GPS");
  }
  check_invariants(s, used, cond, 0);
}

void test_flat_cno() {
  Sky sky(42);
  SignalConditions cond;
  cond.flat_cno = true;
  ReceiverState s;
  const uint8_t used = sky.update(0, cond, s);
  check_invariants(s, used, cond, 0);
  for (int i = 0; i < s.num_sats; ++i) {
    // 44 dB +- 1 dB, rounded.
    TEST_ASSERT_TRUE_MESSAGE(s.sats[i].cno >= 42 && s.sats[i].cno <= 46, "flat cno should stay near 44 dB");
  }
}

void test_deterministic() {
  Sky a(777), b(777);
  SignalConditions cond;
  for (int step = 0; step < 20; ++step) {
    const double t = step * 30.0;
    ReceiverState sa, sb;
    const uint8_t ua = a.update(t, cond, sa);
    const uint8_t ub = b.update(t, cond, sb);
    TEST_ASSERT_EQUAL_INT_MESSAGE(ua, ub, "same used count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(sa.num_sats, sb.num_sats, "same sat count");
    for (int i = 0; i < sa.num_sats; ++i) {
      TEST_ASSERT_TRUE_MESSAGE(sa.sats[i].gnss == sb.sats[i].gnss, "same gnss");
      TEST_ASSERT_EQUAL_INT_MESSAGE(sa.sats[i].svid, sb.sats[i].svid, "same svid");
      TEST_ASSERT_EQUAL_INT_MESSAGE(sa.sats[i].elev_deg, sb.sats[i].elev_deg, "same elevation");
      TEST_ASSERT_EQUAL_INT_MESSAGE(sa.sats[i].azim_deg, sb.sats[i].azim_deg, "same azimuth");
      TEST_ASSERT_EQUAL_INT_MESSAGE(sa.sats[i].cno, sb.sats[i].cno, "same cno");
      TEST_ASSERT_TRUE_MESSAGE(sa.sats[i].used == sb.sats[i].used, "same used flag");
    }
  }
}

void test_different_seeds_differ() {
  Sky a(1), b(2);
  SignalConditions cond;
  ReceiverState sa, sb;
  a.update(0, cond, sa);
  b.update(0, cond, sb);
  bool differ = sa.num_sats != sb.num_sats;
  for (int i = 0; !differ && i < sa.num_sats; ++i) {
    differ = sa.sats[i].svid != sb.sats[i].svid || sa.sats[i].azim_deg != sb.sats[i].azim_deg;
  }
  TEST_ASSERT_TRUE_MESSAGE(differ, "different seeds should give different skies");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_default_conditions);
  RUN_TEST(test_many_seeds);
  RUN_TEST(test_has_enough_used_sats_by_default);
  RUN_TEST(test_max_used_zero);
  RUN_TEST(test_max_used_limit);
  RUN_TEST(test_weak_signal_no_tracking);
  RUN_TEST(test_gps_only);
  RUN_TEST(test_flat_cno);
  RUN_TEST(test_deterministic);
  RUN_TEST(test_different_seeds_differ);
  return UNITY_END();
}
