#include <Arduino.h>

#include "config.h"

void setup() {
  Serial.begin(CONSOLE_USB_BAUD);
  pinMode(LED_PIN, OUTPUT);
}

void loop() {
  digitalWrite(LED_PIN, (millis() / 500) % 2);
  delay(10);
}
