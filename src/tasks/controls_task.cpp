#include "controls_task.h"

#include <atomic>

#include "app/event_bus.h"
#include "config.h"

namespace controls {

namespace {

constexpr uint32_t kStack = 3072;
constexpr UBaseType_t kPriority = 3;
constexpr uint32_t kPollMs = 20;
constexpr uint32_t kDebounceMs = 50;
constexpr uint32_t kHoldMs = 1500;
constexpr uint32_t kLongHoldMs = 5000;
// ESP32 touch value goes DOWN when you touch the pin.
constexpr float kPressRatio = 0.70f;
constexpr float kReleaseRatio = 0.80f;
constexpr uint16_t kMinBaseline = 10;  // below this the touch input is not usable

std::atomic<uint16_t> g_baseline{0};
std::atomic<uint16_t> g_value{0};

class PressDetector {
 public:
  PressDetector(EvSource src, bool long_hold) : src_(src), long_hold_(long_hold) {}

  void update(bool pressed, uint32_t now) {
    if (pressed && !down_) {
      down_ = true;
      t0_ = now;
      long_sent_ = false;
    } else if (pressed && down_) {
      if (long_hold_ && !long_sent_ && now - t0_ >= kLongHoldMs) {
        long_sent_ = true;
        send(EvType::ControlLongHold);
      }
    } else if (!pressed && down_) {
      down_ = false;
      const uint32_t d = now - t0_;
      if (long_sent_ || d < kDebounceMs) return;
      send(d < kHoldMs ? EvType::ControlTap : EvType::ControlHold);
    }
  }

 private:
  void send(EvType t) {
    Event ev{};
    ev.type = t;
    ev.control.source = src_;
    bus::publish(ev);
  }

  EvSource src_;
  bool long_hold_;
  bool down_ = false;
  bool long_sent_ = false;
  uint32_t t0_ = 0;
};

uint16_t read_touch_filtered() {
  // Median of three reads removes single spikes.
  uint16_t a = touchRead(TOUCH_PIN);
  uint16_t b = touchRead(TOUCH_PIN);
  uint16_t c = touchRead(TOUCH_PIN);
  if (a > b) std::swap(a, b);
  if (b > c) std::swap(b, c);
  if (a > b) std::swap(a, b);
  return b;
}

void task(void *) {
  PressDetector touch(EvSource::Touch, false);
  PressDetector boot(EvSource::BootButton, true);

  // Calibrate: average of untouched reads.
  uint32_t sum = 0;
  for (int i = 0; i < 32; ++i) {
    sum += read_touch_filtered();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  float baseline = sum / 32.0f;
  g_baseline = static_cast<uint16_t>(baseline);
  bool touched = false;

  for (;;) {
    const uint32_t now = millis();

    if (baseline >= kMinBaseline) {
      const uint16_t v = read_touch_filtered();
      g_value = v;
      if (!touched && v < baseline * kPressRatio) {
        touched = true;
      } else if (touched && v > baseline * kReleaseRatio) {
        touched = false;
      }
      // Follow slow drift (temperature, wire position) while not touched.
      if (!touched) baseline = baseline * 0.995f + v * 0.005f;
      g_baseline = static_cast<uint16_t>(baseline);
      touch.update(touched, now);
    }

    boot.update(digitalRead(BOOT_BTN_PIN) == LOW, now);
    vTaskDelay(pdMS_TO_TICKS(kPollMs));
  }
}

}  // namespace

void start() {
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  xTaskCreatePinnedToCore(task, "controls", kStack, nullptr, kPriority, nullptr, 1);
}

uint16_t touch_baseline() { return g_baseline; }
uint16_t touch_value() { return g_value; }

}  // namespace controls
