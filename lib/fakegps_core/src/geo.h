#pragma once
// Geodesy helpers on a spherical Earth. Accuracy is good for distances up to
// some hundreds of kilometers, which is enough for a GPS simulator.

namespace geo {

constexpr double kEarthRadiusM = 6371008.8;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

struct LatLon {
  double lat;  // degrees, + north
  double lon;  // degrees, + east
};

// Great-circle distance in meters (haversine).
double distance_m(LatLon a, LatLon b);

// Initial bearing from a to b, degrees in [0, 360).
double bearing_deg(LatLon a, LatLon b);

// Point at a distance and bearing from start.
LatLon destination(LatLon start, double bearing_deg, double distance_m);

// Point moved by small north/east offsets in meters (flat-Earth approximation).
LatLon offset_ne(LatLon p, double north_m, double east_m);

// Normalize an angle to [0, 360).
double wrap360(double deg);

}  // namespace geo
