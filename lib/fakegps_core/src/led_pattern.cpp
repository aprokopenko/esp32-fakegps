#include "led_pattern.h"

#include <cmath>

namespace {

constexpr double kPi = 3.14159265358979323846;

// Announcement timing.
constexpr uint32_t kAnnounceStepMs = 250;   // time from one flash start to the next
constexpr uint32_t kAnnounceFlashMs = 100;  // length of one flash
constexpr uint32_t kAnnouncePauseMs = 500;  // pause after the last flash

// Breathing (no fix).
constexpr double kBreathMax = 0.6;
constexpr double kBreathSlowMs = 3000.0;

// Charging (cold start): slow rise, sharp drop.
constexpr float kChargeSlowMs = 2000.0f;  // cycle at progress 0
constexpr float kChargeFastMs = 700.0f;   // cycle at progress 1
constexpr float kChargePeakMin = 0.3f;    // peak at progress 0
constexpr uint32_t kMaxGapMs = 200;       // a longer gap between calls is cut

// Flicker.
constexpr int kFlickerMinMs = 30;
constexpr int kFlickerMaxMs = 150;
constexpr float kJamLostScale = 0.4f;

// True if t is inside [from, to).
inline bool in_window(uint32_t t, uint32_t from, uint32_t to) { return t >= from && t < to; }

float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

// Flash pattern with one flash at the start of each 1000 ms.
float fix_static(uint32_t t) { return (t % 1000) < 80 ? 1.0f : 0.0f; }

float fix_move_slow(uint32_t t) {
  const uint32_t p = t % 1000;
  return (in_window(p, 0, 80) || in_window(p, 200, 280)) ? 1.0f : 0.0f;
}

float fix_move_fast(uint32_t t) {
  const uint32_t p = t % 1000;
  return (in_window(p, 0, 50) || in_window(p, 150, 200) || in_window(p, 300, 350)) ? 1.0f : 0.0f;
}

// Three short strobes, then a long light, then dark. Cycle 1500 ms.
float spoof_alarm(uint32_t t) {
  const uint32_t p = t % 1500;
  if (in_window(p, 0, 40) || in_window(p, 100, 140) || in_window(p, 200, 240)) return 1.0f;
  if (in_window(p, 400, 1000)) return 1.0f;
  return 0.0f;
}

}  // namespace

LedPattern::LedPattern(uint32_t seed) : rng_(seed) {}

void LedPattern::announce_mode(Mode m, uint32_t now_ms) {
  announce_active_ = true;
  announce_start_ms_ = now_ms;
  announce_count_ = static_cast<uint32_t>(static_cast<uint8_t>(m));
}

bool LedPattern::announcing(uint32_t now_ms) const {
  if (!announce_active_) return false;
  const uint32_t length = announce_count_ * kAnnounceStepMs + kAnnouncePauseMs;
  // Unsigned math: a time before the start gives a big value, so it is not announcing.
  return static_cast<uint32_t>(now_ms - announce_start_ms_) < length;
}

float LedPattern::announce_brightness(uint32_t now_ms) const {
  const uint32_t dt = now_ms - announce_start_ms_;
  const uint32_t k = dt / kAnnounceStepMs;
  if (k >= announce_count_) return 0.0f;  // the pause
  return (dt % kAnnounceStepMs) < kAnnounceFlashMs ? 1.0f : 0.0f;
}

double LedPattern::advance_phase(float period_ms, uint32_t now_ms) {
  if (breath_have_last_) {
    uint32_t dt = now_ms - breath_last_ms_;
    if (dt > kMaxGapMs) dt = kMaxGapMs;
    breath_phase_ += static_cast<double>(dt) / static_cast<double>(period_ms);
    breath_phase_ -= std::floor(breath_phase_);
  }
  breath_last_ms_ = now_ms;
  breath_have_last_ = true;
  return breath_phase_;
}

// "Charging": the light rises slowly and then goes off at once. The cycle
// gets shorter and the peak gets brighter while the satellites come in.
// The sharp drop makes it different from the soft breathing of "no fix".
float LedPattern::charging(float progress, uint32_t now_ms) {
  const float p = clamp01(progress);
  const float period = kChargeSlowMs + (kChargeFastMs - kChargeSlowMs) * p;
  const float peak = kChargePeakMin + (1.0f - kChargePeakMin) * p;
  const double ph = advance_phase(period, now_ms);
  return static_cast<float>(peak * ph * ph);
}

// New random level after a random time of 30..150 ms.
float LedPattern::flicker(uint32_t now_ms) {
  if (!flicker_started_ || static_cast<int32_t>(now_ms - flicker_next_ms_) >= 0) {
    flicker_started_ = true;
    flicker_level_ = (rng_.uniform() < 0.5f) ? 0.0f : rng_.range(0.3f, 1.0f);
    flicker_next_ms_ = now_ms + static_cast<uint32_t>(rng_.irange(kFlickerMinMs, kFlickerMaxMs));
  }
  return flicker_level_;
}

float LedPattern::brightness(const LedInput &in, uint32_t now_ms) {
  if (announcing(now_ms)) {
    // The announcement ignores the input.
    breath_have_last_ = false;
    return announce_brightness(now_ms);
  }
  announce_active_ = false;

  float out = 0.0f;
  const bool acquiring = (in.phase == Phase::Acquiring);
  if (!acquiring) breath_have_last_ = false;

  if (in.phase == Phase::Spoofed) {
    out = spoof_alarm(now_ms);
  } else if (in.phase == Phase::JamDegraded || in.phase == Phase::JamLost ||
             in.mode == Mode::Jamming) {
    out = flicker(now_ms);
    if (in.phase == Phase::JamLost) out *= kJamLostScale;
  } else {
    switch (in.phase) {
      case Phase::Off:
        out = (now_ms % 4000) < 30 ? 0.5f : 0.0f;
        break;
      case Phase::Searching:
        // Fixed period: the time gives the phase directly.
        out = static_cast<float>(
            kBreathMax *
            (0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(now_ms % 3000) / kBreathSlowMs)));
        break;
      case Phase::Acquiring:
        out = charging(in.acquire_progress, now_ms);
        break;
      case Phase::Fix:
        switch (in.mode) {
          case Mode::MoveSlow:
            out = fix_move_slow(now_ms);
            break;
          case Mode::MoveFast:
            out = fix_move_fast(now_ms);
            break;
          default:  // Static, ColdStart (settling), Spoofing (looks normal), others
            out = fix_static(now_ms);
            break;
        }
        break;
      default:
        break;
    }
  }
  return clamp01(out);
}
