#include "receiver_model.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr uint32_t kSpoofNormalMs = 20000;
constexpr uint32_t kSpoofActiveMs = 30000;
constexpr float kColdSettleS = 20.0f;  // time after the first 3D fix until "Static"
constexpr float kNoiseTauS = 30.0f;    // correlation time of the position noise

float clampf(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }

}  // namespace

const char *mode_name(Mode m) {
  switch (m) {
    case Mode::Silent: return "Silent";
    case Mode::NoFix: return "No fix";
    case Mode::ColdStart: return "Cold start";
    case Mode::Static: return "Static";
    case Mode::MoveSlow: return "Move slow";
    case Mode::MoveFast: return "Move fast";
    case Mode::Jamming: return "Jamming";
    case Mode::Spoofing: return "Spoofing";
  }
  return "?";
}

const char *mode_short_name(Mode m) {
  switch (m) {
    case Mode::Silent: return "Silent";
    case Mode::NoFix: return "NoFix";
    case Mode::ColdStart: return "Cold";
    case Mode::Static: return "Static";
    case Mode::MoveSlow: return "Slow";
    case Mode::MoveFast: return "Fast";
    case Mode::Jamming: return "Jam";
    case Mode::Spoofing: return "Spoof";
  }
  return "?";
}

const char *phase_name(Phase p) {
  switch (p) {
    case Phase::Off: return "off";
    case Phase::Searching: return "searching";
    case Phase::Acquiring: return "acquiring";
    case Phase::Fix: return "fix";
    case Phase::JamDegraded: return "jam-degraded";
    case Phase::JamLost: return "jam-lost";
    case Phase::Spoofed: return "spoofed";
  }
  return "?";
}

bool mode_is_valid(uint8_t n) { return n >= kModeFirst && n <= kModeLast; }

Mode mode_step(Mode m, int delta) {
  const int count = kModeLast - kModeFirst + 1;
  int i = static_cast<int>(m) - kModeFirst;
  i = ((i + delta) % count + count) % count;
  return static_cast<Mode>(i + kModeFirst);
}

ReceiverModel::ReceiverModel(uint32_t seed) : sky_(seed * 7919u + 13u), rng_(seed) { set_params(p_); }

void ReceiverModel::set_params(const ModelParams &p) {
  const bool line_changed = p.home.lat != p_.home.lat || p.home.lon != p_.home.lon ||
                            p.line_bearing_deg != p_.line_bearing_deg || p.line_distance_m != p_.line_distance_m;
  p_ = p;
  LineMotion::Params lp;
  lp.start = p_.home;
  lp.bearing_deg = p_.line_bearing_deg;
  lp.distance_m = p_.line_distance_m;
  lp.accel_mps2 = p_.accel_mps2;
  line_.set_params(lp);
  if (line_changed) line_.reset();
}

void ReceiverModel::set_mode(Mode m, uint32_t now_ms) {
  const Mode prev = mode_;
  mode_ = m;
  mode_start_ms_ = now_ms;

  if (prev == Mode::Silent && m != Mode::Silent) power_on_ms_ = now_ms;

  switch (m) {
    case Mode::Silent:
    case Mode::NoFix:
    case Mode::ColdStart:
      have_first_fix_ = false;
      ttff_ms_ = 0;
      if (m == Mode::ColdStart) {
        motion_mode_ = Mode::Static;
        line_.reset();
        power_on_ms_ = now_ms;
      }
      break;
    case Mode::Static:
      motion_mode_ = m;
      line_.reset();
      break;
    case Mode::MoveSlow:
    case Mode::MoveFast:
      motion_mode_ = m;
      break;
    case Mode::Jamming:
      enter_jam_stage(JamStage::Normal, now_ms);
      break;
    case Mode::Spoofing:
      spoof_cycle_start_ms_ = now_ms;
      spoof_drift_m_ = 0;
      break;
  }
  acquire_progress_ = 0;
  auto_change_ = false;
}

bool ReceiverModel::take_auto_mode_change(Mode &new_mode) {
  if (!auto_change_) return false;
  auto_change_ = false;
  new_mode = mode_;
  return true;
}

void ReceiverModel::enter_jam_stage(JamStage s, uint32_t now_ms) {
  jam_stage_ = s;
  float dur_s = 0;
  switch (s) {
    case JamStage::Normal: dur_s = rng_.range(10, 30); break;
    case JamStage::Degraded:
      dur_s = rng_.range(5, 10);
      jam_hdop_mult_ = rng_.range(3, 6);
      jam_max_used_ = static_cast<uint8_t>(rng_.irange(3, 6));
      break;
    case JamStage::Lost: dur_s = rng_.range(3, 15); break;
  }
  jam_stage_end_ms_ = now_ms + static_cast<uint32_t>(dur_s * 1000);
}

float ReceiverModel::target_speed() const {
  switch (motion_mode_) {
    case Mode::MoveSlow: return p_.speed_slow_mps;
    case Mode::MoveFast: return p_.speed_fast_mps;
    default: return 0;
  }
}

void ReceiverModel::step(uint32_t now_ms, int64_t utc_ms, bool time_valid, ReceiverState &out) {
  float dt = first_step_ ? 0.0f : static_cast<float>(now_ms - last_ms_) / 1000.0f;
  first_step_ = false;
  last_ms_ = now_ms;
  dt = clampf(dt, 0.0f, 2.0f);

  out.utc_ms = utc_ms;
  out.time_valid = time_valid;
  out.uptime_ms = now_ms - power_on_ms_;
  out.spoofed = false;

  if (mode_ == Mode::Silent) {
    phase_ = Phase::Off;
    out.output_enabled = false;
    out.fix = FixType::None;
    out.num_used = 0;
    out.num_sats = 0;
    return;
  }
  out.output_enabled = true;

  const float t_mode = static_cast<float>(now_ms - mode_start_ms_) / 1000.0f;

  // --- True motion ---------------------------------------------------------
  MotionSample truth{};
  if (motion_mode_ == Mode::Static) {
    truth.pos = p_.home;
    truth.speed_mps = 0;
    truth.course_deg = last_course_;
  } else {
    truth = line_.step(dt, target_speed());
  }

  // --- Signal conditions for this mode and phase -----------------------------
  SignalConditions cond;
  cond.gps_only = p_.gps_only;
  FixType want = FixType::Fix3D;
  float hdop_mult = 1.0f;
  float noise_mult = 1.0f;
  uint8_t jam = static_cast<uint8_t>(rng_.irange(15, 40));
  phase_ = Phase::Fix;

  switch (mode_) {
    case Mode::NoFix:
      phase_ = Phase::Searching;
      cond.cno_offset = -22;
      cond.cno_spread = 3;
      cond.max_used = 0;
      want = FixType::None;
      break;

    case Mode::ColdStart: {
      const float ttff = std::max<float>(5.0f, p_.ttff_s);
      const float p = t_mode / ttff;
      acquire_progress_ = clampf(p, 0, 1);
      if (p < 0.25f) {
        phase_ = Phase::Acquiring;
        cond.cno_offset = -40;  // nothing tracked yet
        cond.max_used = 0;
        want = FixType::None;
      } else if (p < 0.75f) {
        phase_ = Phase::Acquiring;
        cond.cno_offset = -20.0f + 16.0f * (p - 0.25f) / 0.5f;
        cond.max_used = 0;
        want = FixType::None;
      } else if (p < 0.9f) {
        phase_ = Phase::Acquiring;
        cond.cno_offset = -4;
        cond.max_used = 3;
        want = FixType::Fix2D;
        hdop_mult = 4;
        noise_mult = 5;
      } else {
        // 3D fix, accuracy gets better while it settles.
        const float settle = clampf((t_mode - 0.9f * ttff) / (0.1f * ttff + kColdSettleS), 0, 1);
        cond.cno_offset = -3.0f + 3.0f * settle;
        cond.max_used = static_cast<uint8_t>(5 + 9 * settle);
        hdop_mult = 2.5f - 1.5f * settle;
        noise_mult = 4.0f - 3.0f * settle;
        if (settle >= 1.0f) {
          // Acquisition is complete: continue as Static.
          mode_ = Mode::Static;
          mode_start_ms_ = now_ms;
          auto_change_ = true;
        }
      }
      break;
    }

    case Mode::Static:
    case Mode::MoveSlow:
    case Mode::MoveFast:
      cond.max_used = 14;
      break;

    case Mode::Jamming:
      if (static_cast<int32_t>(now_ms - jam_stage_end_ms_) >= 0) {
        const JamStage next = jam_stage_ == JamStage::Normal     ? JamStage::Degraded
                              : jam_stage_ == JamStage::Degraded ? JamStage::Lost
                                                                 : JamStage::Normal;
        enter_jam_stage(next, now_ms);
      }
      switch (jam_stage_) {
        case JamStage::Normal:
          cond.cno_offset = -3;
          cond.max_used = 12;
          jam = static_cast<uint8_t>(rng_.irange(40, 80));
          break;
        case JamStage::Degraded:
          phase_ = Phase::JamDegraded;
          cond.cno_offset = -10;
          cond.cno_spread = 4;
          cond.max_used = jam_max_used_;
          want = FixType::Fix2D;
          hdop_mult = jam_hdop_mult_;
          noise_mult = 6;
          jam = static_cast<uint8_t>(rng_.irange(140, 200));
          break;
        case JamStage::Lost:
          phase_ = Phase::JamLost;
          cond.cno_offset = -24;
          cond.cno_spread = 4;
          cond.max_used = 0;
          want = FixType::None;
          jam = static_cast<uint8_t>(rng_.irange(220, 250));
          break;
      }
      break;

    case Mode::Spoofing: {
      const uint32_t cycle = kSpoofNormalMs + kSpoofActiveMs;
      const uint32_t t_cycle = (now_ms - spoof_cycle_start_ms_) % cycle;
      cond.max_used = 14;
      if (t_cycle >= kSpoofNormalMs) {
        phase_ = Phase::Spoofed;
        out.spoofed = true;
        cond.flat_cno = true;
        jam = static_cast<uint8_t>(rng_.irange(60, 90));
        if (p_.spoof_kind == SpoofKind::Jump) {
          truth.pos = p_.spoof_point;
          truth.speed_mps = 0;
        } else {
          // Drift: the fake position walks away from the true one.
          spoof_drift_m_ += p_.spoof_drift_mps * dt;
          const double brg = geo::bearing_deg(p_.home, p_.spoof_point);
          truth.pos = geo::destination(truth.pos, brg, spoof_drift_m_);
          // Velocity of the fake position = true velocity + drift velocity.
          const double tr = truth.course_deg * geo::kDegToRad;
          const double dr = brg * geo::kDegToRad;
          const double vn = truth.speed_mps * std::cos(tr) + p_.spoof_drift_mps * std::cos(dr);
          const double ve = truth.speed_mps * std::sin(tr) + p_.spoof_drift_mps * std::sin(dr);
          truth.speed_mps = static_cast<float>(std::sqrt(vn * vn + ve * ve));
          truth.course_deg = static_cast<float>(geo::wrap360(std::atan2(ve, vn) * geo::kRadToDeg));
        }
      } else {
        spoof_drift_m_ = 0;
      }
      break;
    }

    case Mode::Silent:
      break;
  }

  // --- Satellites ------------------------------------------------------------
  const double t_sky = static_cast<double>(now_ms) / 1000.0;
  const uint8_t used = sky_.update(t_sky, cond, out);

  FixType fix = FixType::None;
  if (want == FixType::Fix3D && used >= 4) {
    fix = FixType::Fix3D;
  } else if (want != FixType::None && used >= 3) {
    fix = FixType::Fix2D;
  }
  out.fix = fix;
  out.num_used = fix == FixType::None ? 0 : used;
  out.jam_ind = jam;

  if (fix != FixType::None && !have_first_fix_) {
    have_first_fix_ = true;
    ttff_ms_ = std::max<uint32_t>(1000, now_ms - power_on_ms_);
  }
  out.ttff_ms = have_first_fix_ ? ttff_ms_ : 0;

  // --- Position noise (random walk with mean reversion) ---------------------
  const float alpha = std::exp(-dt / kNoiseTauS);
  const float sigma = p_.noise_m * noise_mult * std::sqrt(std::max(0.0f, 1.0f - alpha * alpha));
  noise_n_ = noise_n_ * alpha + rng_.gauss() * sigma;
  noise_e_ = noise_e_ * alpha + rng_.gauss() * sigma;
  noise_u_ = noise_u_ * alpha + rng_.gauss() * sigma * 1.5f;

  const geo::LatLon pos = geo::offset_ne(truth.pos, noise_n_, noise_e_);
  out.lat = pos.lat;
  out.lon = pos.lon;
  out.alt_msl_m = p_.home_alt_m + noise_u_;
  out.geoid_sep_m = p_.geoid_sep_m;

  // --- Velocity --------------------------------------------------------------
  const float v_noise = p_.noise_m > 0 ? 0.03f * noise_mult : 0.0f;
  const double cr = truth.course_deg * geo::kDegToRad;
  const float vn = static_cast<float>(truth.speed_mps * std::cos(cr)) + rng_.gauss() * v_noise;
  const float ve = static_cast<float>(truth.speed_mps * std::sin(cr)) + rng_.gauss() * v_noise;
  out.vel_n_mps = vn;
  out.vel_e_mps = ve;
  out.vel_d_mps = rng_.gauss() * v_noise;
  out.speed_mps = std::sqrt(vn * vn + ve * ve);
  if (truth.speed_mps > 0.3f) last_course_ = truth.course_deg;
  out.course_deg = last_course_;

  // --- DOP and accuracy ------------------------------------------------------
  if (fix != FixType::None) {
    out.hdop = std::max(0.5f, 0.75f * std::sqrt(10.0f / used) * hdop_mult);
    out.vdop = out.hdop * 1.4f;
    if (fix == FixType::Fix2D) out.vdop = 99.99f;
    out.pdop = std::min(99.99f, std::sqrt(out.hdop * out.hdop + out.vdop * out.vdop));
    out.h_acc_m = std::max(0.5f, out.hdop * 1.8f * std::max(1.0f, p_.noise_m));
    out.v_acc_m = fix == FixType::Fix3D ? out.h_acc_m * 1.6f : 9999.0f;
    out.s_acc_mps = 0.08f * noise_mult + 0.05f;
  } else {
    out.hdop = out.vdop = out.pdop = 99.99f;
    out.h_acc_m = out.v_acc_m = 9999.0f;
    out.s_acc_mps = 99.0f;
  }
}
