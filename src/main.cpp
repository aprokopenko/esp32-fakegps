// ESP32 fake GPS receiver. Emulates a u-blox M8 GPS module.
// main only starts the modules; each module runs in its own task and talks
// to the others through the event bus.
#include <Arduino.h>

#include "app/settings.h"
#include "app/sysclock.h"
#include "config.h"
#include "tasks/console_task.h"
#include "tasks/controls_task.h"
#include "tasks/led_task.h"
#include "tasks/output_task.h"
#include "tasks/receiver_task.h"

void setup() {
  Serial.begin(CONSOLE_USB_BAUD);
  settings::init();
  sysclock::init();

  // Subscribers first, then the publishers.
  led::start();
  console::start();
  output::start();
  receiver::start();
  controls::start();

  Serial.println();
  Serial.println("FakeGPS started.");
}

void loop() {
  // All work is in the tasks.
  vTaskDelete(nullptr);
}
