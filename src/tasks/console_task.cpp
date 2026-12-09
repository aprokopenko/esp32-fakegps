// Temporary console (stage 2): status line and mode changes on USB.
// Stage 4 replaces it with the interactive console.
#include "console_task.h"

#include <Arduino.h>

#include "app/event_bus.h"
#include "app/settings.h"
#include "app/status.h"
#include "output_task.h"
#include "receiver_task.h"

namespace console {

namespace {

void print_line(const char *s) {
  if (output::usb_is_gps()) return;
  Serial.println(s);
}

void task(void *) {
  QueueHandle_t q = bus::subscribe(ev_bit(EvType::ModeChanged) | ev_bit(EvType::FixChanged) |
                                       ev_bit(EvType::ControlLongHold),
                                   8);
  uint32_t last_status = 0;
  char line[200];
  for (;;) {
    Event ev;
    if (xQueueReceive(q, &ev, pdMS_TO_TICKS(100)) == pdTRUE) {
      switch (ev.type) {
        case EvType::ModeChanged:
          snprintf(line, sizeof line, "> Mode %u: %s", ev.mode.mode, mode_name(static_cast<Mode>(ev.mode.mode)));
          print_line(line);
          break;
        case EvType::FixChanged:
          snprintf(line, sizeof line, "> Fix %u, %s", ev.fix.fix, phase_name(static_cast<Phase>(ev.fix.phase)));
          print_line(line);
          break;
        case EvType::ControlLongHold:
          print_line("> BOOT long hold");
          break;
        default:
          break;
      }
    }
    const uint16_t period = settings::get().status_period_s;
    if (period && millis() - last_status >= period * 1000u) {
      last_status = millis();
      status::format_line(line, sizeof line);
      print_line(line);
    }
  }
}

}  // namespace

void start() { xTaskCreatePinnedToCore(task, "console", 4096, nullptr, 2, nullptr, 0); }

}  // namespace console
