// Host tests for geo.h (distance, bearing, destination, offsets).
#include <unity.h>

#include <cmath>
#include <cstdio>

#include "geo.h"

void setUp() {}
void tearDown() {}

// Check |exp - act| <= eps. The message shows both values.
#define ASSERT_NEAR(exp, act, eps, msg)                                                       \
  do {                                                                                        \
    char m_[200];                                                                             \
    const double e_ = (exp), a_ = (act);                                                      \
    snprintf(m_, sizeof m_, "%s (expected %.9g, got %.9g, eps %.3g)", msg, e_, a_, (double)(eps)); \
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(e_ - a_) <= (eps), m_);                                \
  } while (0)

static const geo::LatLon kKyiv{50.4501, 30.5234};
static const geo::LatLon kLviv{49.8397, 24.0297};

void test_distance_kyiv_lviv() {
  const double d = geo::distance_m(kKyiv, kLviv);
  ASSERT_NEAR(467000.0, d, 2000.0, "Kyiv-Lviv distance should be about 467 km");
}

void test_distance_symmetric() {
  ASSERT_NEAR(geo::distance_m(kKyiv, kLviv), geo::distance_m(kLviv, kKyiv), 1e-6,
              "distance must be the same in both directions");
}

void test_distance_zero_for_same_point() {
  ASSERT_NEAR(0.0, geo::distance_m(kKyiv, kKyiv), 1e-9, "same point gives zero distance");
}

void test_bearing_cardinal() {
  const geo::LatLon o{0.0, 0.0};
  ASSERT_NEAR(90.0, geo::bearing_deg(o, {0.0, 1.0}), 1e-6, "east");
  ASSERT_NEAR(0.0, geo::bearing_deg(o, {1.0, 0.0}), 1e-6, "north");
  ASSERT_NEAR(180.0, geo::bearing_deg(o, {-1.0, 0.0}), 1e-6, "south");
  ASSERT_NEAR(270.0, geo::bearing_deg(o, {0.0, -1.0}), 1e-6, "west");
}

void test_bearing_range() {
  const double b = geo::bearing_deg(kLviv, kKyiv);
  TEST_ASSERT_TRUE_MESSAGE(b >= 0.0 && b < 360.0, "bearing must be in [0, 360)");
  // Kyiv is east of Lviv.
  TEST_ASSERT_TRUE_MESSAGE(b > 45.0 && b < 135.0, "Lviv to Kyiv should point roughly east");
}

void test_wrap360() {
  ASSERT_NEAR(350.0, geo::wrap360(-10.0), 1e-9, "wrap -10");
  ASSERT_NEAR(10.0, geo::wrap360(370.0), 1e-9, "wrap 370");
  ASSERT_NEAR(0.0, geo::wrap360(360.0), 1e-9, "wrap 360");
  ASSERT_NEAR(0.0, geo::wrap360(0.0), 1e-9, "wrap 0");
  ASSERT_NEAR(359.0, geo::wrap360(-721.0), 1e-9, "wrap -721");
}

void test_destination_east_1km() {
  const geo::LatLon p = geo::destination(kKyiv, 90.0, 1000.0);
  ASSERT_NEAR(1000.0, geo::distance_m(kKyiv, p), 0.5, "distance back to start should be 1000 m");
  ASSERT_NEAR(90.0, geo::bearing_deg(kKyiv, p), 0.1, "bearing to the new point should be 90");
  TEST_ASSERT_TRUE_MESSAGE(p.lon > kKyiv.lon, "going east must raise longitude");
}

void test_destination_round_trip() {
  // The reverse bearing is only b + 180 for short legs, so keep the leg short.
  const double bearings[] = {0.0, 37.0, 90.0, 133.0, 200.0, 271.0};
  for (double b : bearings) {
    const geo::LatLon far_pt = geo::destination(kKyiv, b, 300.0);
    const geo::LatLon back = geo::destination(far_pt, b + 180.0, 300.0);
    char msg[80];
    snprintf(msg, sizeof msg, "round trip latitude, bearing %.0f", b);
    ASSERT_NEAR(kKyiv.lat, back.lat, 1e-6, msg);
    snprintf(msg, sizeof msg, "round trip longitude, bearing %.0f", b);
    ASSERT_NEAR(kKyiv.lon, back.lon, 1e-6, msg);
  }
}

void test_destination_zero_distance() {
  const geo::LatLon p = geo::destination(kKyiv, 123.0, 0.0);
  ASSERT_NEAR(kKyiv.lat, p.lat, 1e-9, "zero distance keeps latitude");
  ASSERT_NEAR(kKyiv.lon, p.lon, 1e-9, "zero distance keeps longitude");
}

void test_destination_longitude_wrap() {
  const geo::LatLon p = geo::destination({0.0, 179.9}, 90.0, 50000.0);
  TEST_ASSERT_TRUE_MESSAGE(p.lon >= -180.0 && p.lon < 180.0, "longitude must stay in [-180, 180)");
  TEST_ASSERT_TRUE_MESSAGE(p.lon < 0.0, "crossing the date line should give a negative longitude");
}

void test_offset_north() {
  const geo::LatLon p = geo::offset_ne(kKyiv, 100.0, 0.0);
  ASSERT_NEAR(100.0, geo::distance_m(kKyiv, p), 0.5, "100 m north should be 100 m away");
  TEST_ASSERT_TRUE_MESSAGE(p.lat > kKyiv.lat, "north offset must raise latitude");
  ASSERT_NEAR(kKyiv.lon, p.lon, 1e-12, "north offset keeps longitude");
}

void test_offset_east_and_diagonal() {
  const geo::LatLon e = geo::offset_ne(kKyiv, 0.0, 100.0);
  ASSERT_NEAR(100.0, geo::distance_m(kKyiv, e), 0.5, "100 m east should be 100 m away");
  const geo::LatLon d = geo::offset_ne(kKyiv, 30.0, 40.0);
  ASSERT_NEAR(50.0, geo::distance_m(kKyiv, d), 0.5, "30 m N and 40 m E should be 50 m away");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_distance_kyiv_lviv);
  RUN_TEST(test_distance_symmetric);
  RUN_TEST(test_distance_zero_for_same_point);
  RUN_TEST(test_bearing_cardinal);
  RUN_TEST(test_bearing_range);
  RUN_TEST(test_wrap360);
  RUN_TEST(test_destination_east_1km);
  RUN_TEST(test_destination_round_trip);
  RUN_TEST(test_destination_zero_distance);
  RUN_TEST(test_destination_longitude_wrap);
  RUN_TEST(test_offset_north);
  RUN_TEST(test_offset_east_and_diagonal);
  return UNITY_END();
}
