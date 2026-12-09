#include "sky.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr int kNumGps = 12;
constexpr int kNumGlonass = 6;
// Rest is Galileo.
}  // namespace

Sky::Sky(uint32_t seed) : rng_(seed) {
  // Unique PRNs per system, picked from a shuffled list.
  uint8_t gps_ids[32];
  for (int i = 0; i < 32; ++i) gps_ids[i] = static_cast<uint8_t>(i + 1);
  for (int i = 31; i > 0; --i) std::swap(gps_ids[i], gps_ids[rng_.irange(0, i)]);

  for (int i = 0; i < kMaxSats; ++i) {
    Orbit &o = orbits_[i];
    if (i < kNumGps) {
      o.gnss = Gnss::Gps;
      o.svid = gps_ids[i];
    } else if (i < kNumGps + kNumGlonass) {
      o.gnss = Gnss::Glonass;
      o.svid = static_cast<uint8_t>(1 + (i - kNumGps) * 3 + rng_.irange(0, 2));  // 1..18
    } else {
      o.gnss = Gnss::Galileo;
      o.svid = static_cast<uint8_t>(1 + (i - kNumGps - kNumGlonass) * 5 + rng_.irange(0, 4));  // 1..30
    }
    o.az0 = rng_.range(0, 360);
    o.az_rate = rng_.range(-0.008f, 0.008f);  // about 0.5 degree per minute
    o.el_max = rng_.range(35, 88);
    o.phase0 = rng_.range(0.15f, 2.99f);      // most satellites start above the horizon
    o.el_rate = rng_.range(0.00004f, 0.00012f);
  }
}

uint8_t Sky::update(double t_s, const SignalConditions &cond, ReceiverState &out) {
  out.num_sats = 0;

  // Candidate list: visible satellites with their C/N0.
  struct Cand {
    int idx;
    int8_t el;
    uint16_t az;
    uint8_t cno;
  };
  Cand cands[kMaxSats];
  int n = 0;

  for (int i = 0; i < kMaxSats; ++i) {
    const Orbit &o = orbits_[i];
    if (cond.gps_only && o.gnss != Gnss::Gps) continue;
    const double ph = o.phase0 + o.el_rate * t_s;
    const double el = o.el_max * std::sin(ph);
    if (el < 3.0) continue;
    double az = std::fmod(o.az0 + o.az_rate * t_s, 360.0);
    if (az < 0) az += 360.0;

    float cno;
    if (cond.flat_cno) {
      cno = 44.0f + cond.cno_offset + rng_.range(-1.0f, 1.0f);
    } else {
      // Nominal: about 28 dB at the horizon, 46 dB at the zenith.
      cno = 28.0f + 18.0f * static_cast<float>(std::sin(el * 3.14159265 / 180.0)) + cond.cno_offset +
            rng_.gauss() * cond.cno_spread;
    }
    cno = std::min(cno, 54.0f);
    const uint8_t cno_u = cno < kMinCnoTracked ? 0 : static_cast<uint8_t>(cno + 0.5f);

    cands[n++] = Cand{i, static_cast<int8_t>(el + 0.5), static_cast<uint16_t>(static_cast<int>(az) % 360), cno_u};
  }

  // Strongest signals are used first.
  std::sort(cands, cands + n, [](const Cand &a, const Cand &b) { return a.cno > b.cno; });

  uint8_t used = 0;
  for (int k = 0; k < n; ++k) {
    const Cand &c = cands[k];
    SatInfo &s = out.sats[out.num_sats++];
    s.gnss = orbits_[c.idx].gnss;
    s.svid = orbits_[c.idx].svid;
    s.elev_deg = c.el;
    s.azim_deg = c.az;
    s.cno = c.cno;
    s.used = c.cno >= kMinCnoUsed && used < cond.max_used;
    if (s.used) ++used;
  }

  // Keep a stable order for the output: by system, then by svid.
  std::sort(out.sats, out.sats + out.num_sats, [](const SatInfo &a, const SatInfo &b) {
    if (a.gnss != b.gnss) return static_cast<int>(a.gnss) < static_cast<int>(b.gnss);
    return a.svid < b.svid;
  });
  return used;
}
