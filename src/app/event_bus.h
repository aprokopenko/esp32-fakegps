#pragma once
// One event type for all modules. Each subscriber gets its own FreeRTOS
// queue and a mask of event types it wants.
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

enum class EvType : uint8_t {
  ModeSet,           // request: set mode         (mode.mode, mode.source)
  ModeStep,          // request: next/prev mode   (step.delta, step.source)
  ModeChanged,       // receiver mode changed     (mode.mode, mode.source)
  ControlTap,        // short press               (control.source)
  ControlHold,       // press 1.5..5 s            (control.source)
  ControlLongHold,   // press >= 5 s              (control.source)
  NavTick,           // new receiver state        (nav.epoch)
  FixChanged,        // fix type or phase changed (fix.fix, fix.phase)
  SettingsChanged,   // settings were changed     (settings.groups)
  TimeSet,           // system time was set       (time.quality)
  ConsoleMenuState,  // menu opened or closed     (flag.on)
  RadioToggle,       // request: Bluetooth on/off
  RadioChanged,      // Bluetooth state changed   (flag.on)
  Count
};

// Who started a request.
enum class EvSource : uint8_t { Internal, Touch, BootButton, Console, Host };

struct Event {
  EvType type;
  uint32_t ts_ms;
  union {
    struct {
      uint8_t mode;
      EvSource source;
    } mode;
    struct {
      int8_t delta;
      EvSource source;
    } step;
    struct {
      EvSource source;
    } control;
    struct {
      uint32_t epoch;
    } nav;
    struct {
      uint8_t fix;
      uint8_t phase;
    } fix;
    struct {
      uint32_t groups;
    } settings;
    struct {
      uint8_t quality;
    } time;
    struct {
      bool on;
    } flag;
  };
};

using EvMask = uint32_t;
static_assert(static_cast<int>(EvType::Count) <= 32, "EvMask is too small");

constexpr EvMask ev_bit(EvType t) { return 1u << static_cast<uint8_t>(t); }

namespace bus {

// Make a queue that receives the events in the mask. Call before the
// publishers start, or accept that early events are lost.
QueueHandle_t subscribe(EvMask mask, UBaseType_t depth);

// Send the event to all subscribers. Does not block. If a queue is full,
// the event is lost for that subscriber and a counter goes up.
void publish(Event ev);

// Helpers for frequent events.
void publish_mode_set(uint8_t mode, EvSource src);
void publish_mode_step(int8_t delta, EvSource src);
void publish_simple(EvType type);

uint32_t dropped_count();

}  // namespace bus
