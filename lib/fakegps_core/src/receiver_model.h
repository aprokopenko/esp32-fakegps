#pragma once
// Fake GPS receiver: turns the selected mode and the elapsed time into a
// ReceiverState for each navigation epoch.
#include <cstdint>

#include "geo.h"
#include "motion.h"
#include "receiver_state.h"
#include "rng.h"
#include "sky.h"

enum class Mode : uint8_t {
  Silent = 1,
  NoFix = 2,
  ColdStart = 3,
  Static = 4,
  MoveSlow = 5,
  MoveFast = 6,
  Jamming = 7,
  Spoofing = 8,
};
constexpr uint8_t kModeFirst = 1;
constexpr uint8_t kModeLast = 8;

const char *mode_name(Mode m);        // "Static"
const char *mode_short_name(Mode m);  // "Static" -> same, short names for the menu line
bool mode_is_valid(uint8_t n);
// Next or previous mode in a ring.
Mode mode_step(Mode m, int delta);

enum class SpoofKind : uint8_t { Jump = 0, Drift = 1 };

struct ModelParams {
  geo::LatLon home{50.4501, 30.5234};
  float home_alt_m = 180;
  float geoid_sep_m = 25;
  float line_bearing_deg = 90;
  float line_distance_m = 1000;
  float speed_slow_mps = 1.5f;
  float speed_fast_mps = 15.0f;
  float accel_mps2 = 1.0f;
  uint16_t ttff_s = 45;
  float noise_m = 1.5f;
  SpoofKind spoof_kind = SpoofKind::Jump;
  geo::LatLon spoof_point{52.9, 30.5};
  float spoof_drift_mps = 3.0f;
  bool gps_only = false;
};

// Sub-state inside a mode. The LED and the status line use it.
enum class Phase : uint8_t {
  Off,          // Silent
  Searching,    // NoFix
  Acquiring,    // ColdStart before the first fix
  Fix,          // normal fix
  JamDegraded,  // Jamming: weak signal, 2D fix
  JamLost,      // Jamming: no fix
  Spoofed,      // Spoofing: position is fake
};

const char *phase_name(Phase p);

class ReceiverModel {
 public:
  explicit ReceiverModel(uint32_t seed = 1);

  void set_params(const ModelParams &p);
  const ModelParams &params() const { return p_; }

  void set_mode(Mode m, uint32_t now_ms);
  Mode mode() const { return mode_; }
  // Motion that Jamming and Spoofing use (Static, MoveSlow or MoveFast).
  Mode motion_mode() const { return motion_mode_; }
  Phase phase() const { return phase_; }
  // 0..1 progress of the cold start acquisition.
  float acquire_progress() const { return acquire_progress_; }

  // Compute one navigation epoch.
  void step(uint32_t now_ms, int64_t utc_ms, bool time_valid, ReceiverState &out);

  // True once when the model changed the mode itself (ColdStart -> Static).
  bool take_auto_mode_change(Mode &new_mode);

 private:
  enum class JamStage : uint8_t { Normal, Degraded, Lost };

  void enter_jam_stage(JamStage s, uint32_t now_ms);
  float target_speed() const;

  ModelParams p_;
  Mode mode_ = Mode::NoFix;
  Mode motion_mode_ = Mode::Static;
  Phase phase_ = Phase::Searching;
  float acquire_progress_ = 0;

  uint32_t mode_start_ms_ = 0;
  uint32_t power_on_ms_ = 0;
  uint32_t last_ms_ = 0;
  bool first_step_ = true;
  bool have_first_fix_ = false;
  uint32_t ttff_ms_ = 0;
  bool auto_change_ = false;

  JamStage jam_stage_ = JamStage::Normal;
  uint32_t jam_stage_end_ms_ = 0;
  float jam_hdop_mult_ = 1;
  uint8_t jam_max_used_ = 12;

  uint32_t spoof_cycle_start_ms_ = 0;
  float spoof_drift_m_ = 0;

  float noise_n_ = 0, noise_e_ = 0, noise_u_ = 0;
  float last_course_ = 0;

  LineMotion line_;
  Sky sky_;
  Rng rng_;
};
