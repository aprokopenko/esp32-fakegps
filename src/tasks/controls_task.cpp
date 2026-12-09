#include "controls_task.h"

#include <atomic>

#include "app/event_bus.h"
#include "config.h"
#include "press_detector.h"

namespace controls {

namespace {

constexpr uint32_t kStack = 3072;
constexpr UBaseType_t kPriority = 3;
constexpr uint32_t kPollMs = 20;
constexpr uint32_t kTouchReleaseMs = 150;  // finger must be away this long
constexpr uint32_t kButtonReleaseMs = 60;
// ESP32 touch value goes DOWN when you touch the pin.
constexpr float kPressRatio = 0.70f;
constexpr float kReleaseRatio = 0.80f;
constexpr uint16_t kMinBaseline = 10;  // below this the touch input is not usable

std::atomic<uint16_t> g_baseline{0};
std::atomic<uint16_t> g_value{0};

void send(PressEvent e, EvSource src) {
  Event ev{};
  switch (e) {
    case PressEvent::Tap: ev.type = EvType::ControlTap; break;
    case PressEvent::Hold: ev.type = EvType::ControlHold; break;
    case PressEvent::LongHold: ev.type = EvType::ControlLongHold; break;
    case PressEvent::None: return;
  }
  ev.control.source = src;
  bus::publish(ev);
}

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
  // Touch: Hold comes at 1.5 s while the finger is on the pin, so the LED
  // shows the new mode at once. Short gaps in the touch signal are ignored.
  PressConfig tc;
  tc.release_ms = kTouchReleaseMs;
  tc.hold_while_pressed = true;
  tc.long_hold = false;
  PressDetector touch(tc);
  // BOOT: Hold comes on release (1.5..5 s), LongHold at 5 s (Bluetooth).
  PressConfig bc;
  bc.release_ms = kButtonReleaseMs;
  bc.hold_while_pressed = false;
  bc.long_hold = true;
  PressDetector boot(bc);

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
      send(touch.update(touched, now), EvSource::Touch);
    }

    send(boot.update(digitalRead(BOOT_BTN_PIN) == LOW, now), EvSource::BootButton);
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
