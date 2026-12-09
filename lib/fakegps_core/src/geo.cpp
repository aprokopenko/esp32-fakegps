#include "geo.h"

#include <cmath>

namespace geo {

double wrap360(double deg) {
  double r = std::fmod(deg, 360.0);
  if (r < 0) r += 360.0;
  return r;
}

double distance_m(LatLon a, LatLon b) {
  const double p1 = a.lat * kDegToRad;
  const double p2 = b.lat * kDegToRad;
  const double dp = (b.lat - a.lat) * kDegToRad;
  const double dl = (b.lon - a.lon) * kDegToRad;
  const double h = std::sin(dp / 2) * std::sin(dp / 2) +
                   std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
  return 2.0 * kEarthRadiusM * std::atan2(std::sqrt(h), std::sqrt(1.0 - h));
}

double bearing_deg(LatLon a, LatLon b) {
  const double p1 = a.lat * kDegToRad;
  const double p2 = b.lat * kDegToRad;
  const double dl = (b.lon - a.lon) * kDegToRad;
  const double y = std::sin(dl) * std::cos(p2);
  const double x = std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl);
  return wrap360(std::atan2(y, x) * kRadToDeg);
}

LatLon destination(LatLon start, double bearing, double dist) {
  const double d = dist / kEarthRadiusM;
  const double th = bearing * kDegToRad;
  const double p1 = start.lat * kDegToRad;
  const double l1 = start.lon * kDegToRad;
  const double p2 = std::asin(std::sin(p1) * std::cos(d) + std::cos(p1) * std::sin(d) * std::cos(th));
  const double l2 =
      l1 + std::atan2(std::sin(th) * std::sin(d) * std::cos(p1), std::cos(d) - std::sin(p1) * std::sin(p2));
  LatLon r{p2 * kRadToDeg, l2 * kRadToDeg};
  // Normalize longitude to [-180, 180).
  r.lon = std::fmod(r.lon + 540.0, 360.0) - 180.0;
  return r;
}

LatLon offset_ne(LatLon p, double north_m, double east_m) {
  const double dlat = north_m / kEarthRadiusM * kRadToDeg;
  const double dlon = east_m / (kEarthRadiusM * std::cos(p.lat * kDegToRad)) * kRadToDeg;
  return LatLon{p.lat + dlat, p.lon + dlon};
}

}  // namespace geo
