#pragma once
// Single board configuration: pins and default values.
// Change this file to use a different board.
#include <stdint.h>

// ---------------------------------------------------------------------------
// Board: ESP32 DevKit v1 (esp32doit-devkit-v1)
// ---------------------------------------------------------------------------
constexpr uint8_t LED_PIN = 2;        // on-board blue LED
constexpr bool LED_ACTIVE_HIGH = true;
constexpr uint8_t BOOT_BTN_PIN = 0;   // on-board BOOT button, active low
constexpr uint8_t TOUCH_PIN = 13;     // T4: touch the pin or connect a wire
constexpr uint8_t GPS_TX_PIN = 17;    // UART2 TX -> RX of the host
constexpr uint8_t GPS_RX_PIN = 16;    // UART2 RX <- TX of the host
constexpr uint8_t PPS_PIN = 18;       // 1 Hz time pulse when fix is valid

// ---------------------------------------------------------------------------
// Console
// ---------------------------------------------------------------------------
constexpr uint32_t CONSOLE_USB_BAUD = 115200;
constexpr const char *BT_NAME_PREFIX = "FakeGPS-";

// ---------------------------------------------------------------------------
// Defaults (used on first boot and after "Defaults")
// ---------------------------------------------------------------------------
constexpr double DEFAULT_HOME_LAT = 50.4501;  // Kyiv
constexpr double DEFAULT_HOME_LON = 30.5234;
constexpr float DEFAULT_HOME_ALT_M = 180.0f;

constexpr float DEFAULT_LINE_BEARING_DEG = 90.0f;
constexpr float DEFAULT_LINE_DISTANCE_M = 1000.0f;
constexpr float DEFAULT_SPEED_SLOW_MPS = 1.5f;
constexpr float DEFAULT_SPEED_FAST_MPS = 15.0f;
constexpr float DEFAULT_ACCEL_MPS2 = 1.0f;

constexpr uint16_t DEFAULT_TTFF_S = 45;
constexpr float DEFAULT_NOISE_M = 1.5f;

constexpr double DEFAULT_SPOOF_LAT = 52.9;   // ~300 km north of Kyiv
constexpr double DEFAULT_SPOOF_LON = 30.5;
constexpr float DEFAULT_SPOOF_DRIFT_MPS = 3.0f;

constexpr uint32_t DEFAULT_GPS_BAUD = 9600;   // u-blox factory default
constexpr uint8_t DEFAULT_NAV_RATE_HZ = 1;
constexpr const char *DEFAULT_TZ = "EET-2EEST,M3.5.0/3,M10.5.0/4";  // Europe/Kyiv

constexpr uint16_t DEFAULT_STATUS_PERIOD_S = 5;
