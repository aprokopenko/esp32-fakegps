#include "led_task.h"

#include <Arduino.h>

#include "app/event_bus.h"
#include "config.h"
#include "led_pattern.h"
#include "receiver_task.h"

namespace led {

namespace {

constexpr uint32_t kStack = 3072;
constexpr UBaseType_t kPriority = 2;
constexpr uint32_t kFrameMs = 20;
constexpr uint32_t kPwmFreq = 5000;
constexpr uint8_t kPwmBits = 10;
constexpr uint32_t kPwmMax = (1u << kPwmBits) - 1;

void write_level(float b) {
  b = b < 0 ? 0 : (b > 1 ? 1 : b);
  // Gamma 2.2: linear steps look linear to the eye.
  uint32_t duty = static_cast<uint32_t>(powf(b, 2.2f) * kPwmMax + 0.5f);
  if (!LED_ACTIVE_HIGH) duty = kPwmMax - duty;
  ledcWrite(LED_PIN, duty);
}

void task(void *) {
  QueueHandle_t q = bus::subscribe(ev_bit(EvType::ModeChanged), 4);
  LedPattern pattern(esp_random());

  // Short fade-in at power on.
  for (int i = 0; i <= 25; ++i) {
    write_level(i / 25.0f);
    vTaskDelay(pdMS_TO_TICKS(kFrameMs));
  }

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    Event ev;
    while (xQueueReceive(q, &ev, 0) == pdTRUE) {
      // Announce only the modes that a person selected. The automatic
      // change ColdStart -> Static is not announced.
      if (ev.type == EvType::ModeChanged && ev.mode.source != EvSource::Internal) {
        pattern.announce_mode(static_cast<Mode>(ev.mode.mode), millis());
      }
    }
    LedInput in{receiver::mode(), receiver::phase(), receiver::acquire_progress()};
    write_level(pattern.brightness(in, millis()));
    vTaskDelayUntil(&last, pdMS_TO_TICKS(kFrameMs));
  }
}

}  // namespace

void start() {
  ledcAttach(LED_PIN, kPwmFreq, kPwmBits);
  xTaskCreatePinnedToCore(task, "led", kStack, nullptr, kPriority, nullptr, 1);
}

}  // namespace led
