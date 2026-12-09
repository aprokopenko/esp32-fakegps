#include "receiver_task.h"

#include <freertos/semphr.h>

#include <atomic>

#include "app/event_bus.h"
#include "app/settings.h"
#include "app/sysclock.h"

namespace receiver {

namespace {

constexpr uint32_t kStack = 6144;
constexpr UBaseType_t kPriority = 5;

ReceiverModel *g_model = nullptr;
ReceiverState g_state;
SemaphoreHandle_t g_mutex = nullptr;
QueueHandle_t g_queue = nullptr;

std::atomic<uint8_t> g_mode{static_cast<uint8_t>(Mode::NoFix)};
std::atomic<uint8_t> g_phase{static_cast<uint8_t>(Phase::Searching)};
std::atomic<float> g_progress{0};
std::atomic<uint16_t> g_period_ms{1000};

void publish_mode_changed(Mode m, EvSource src) {
  Event ev{};
  ev.type = EvType::ModeChanged;
  ev.mode.mode = static_cast<uint8_t>(m);
  ev.mode.source = src;
  bus::publish(ev);
}

void apply_mode(Mode m, EvSource src) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  g_model->set_mode(m, millis());
  xSemaphoreGive(g_mutex);
  g_mode = static_cast<uint8_t>(m);
  // Keep the mode that the user selected, so it comes back after reboot.
  settings::update(kSetDevice, [m](Settings &s) { s.last_mode = static_cast<uint8_t>(m); });
  publish_mode_changed(m, src);
}

void handle_event(const Event &ev) {
  switch (ev.type) {
    case EvType::ModeSet:
      if (mode_is_valid(ev.mode.mode)) apply_mode(static_cast<Mode>(ev.mode.mode), ev.mode.source);
      break;
    case EvType::ModeStep:
      apply_mode(mode_step(mode(), ev.step.delta), ev.step.source);
      break;
    case EvType::ControlTap:
      apply_mode(mode_step(mode(), +1), ev.control.source);
      break;
    case EvType::ControlHold:
      apply_mode(mode_step(mode(), -1), ev.control.source);
      break;
    case EvType::SettingsChanged:
      if (ev.settings.groups & (kSetLocation | kSetMotion | kSetReceiver | kSetOutput)) {
        const ModelParams p = settings::model_params(settings::get());
        xSemaphoreTake(g_mutex, portMAX_DELAY);
        g_model->set_params(p);
        xSemaphoreGive(g_mutex);
      }
      break;
    default:
      break;
  }
}

// Wait for the next epoch boundary in UTC (for example x.000 s at 1 Hz).
// Events are handled while waiting.
void wait_epoch() {
  for (;;) {
    const int64_t now = sysclock::now_utc_ms();
    const uint16_t period = g_period_ms.load();
    int64_t wait_ms = period - (now % period);
    if (wait_ms < 1) wait_ms = 1;  // never 0: always move to the next epoch
    if (wait_ms > period) wait_ms = period;

    Event ev;
    if (xQueueReceive(g_queue, &ev, pdMS_TO_TICKS(wait_ms)) == pdTRUE) {
      handle_event(ev);
      continue;  // time moved; compute the wait again
    }
    return;
  }
}

void task(void *) {
  uint32_t epoch = 0;
  FixType last_fix = FixType::None;
  Phase last_phase = Phase::Off;
  int64_t last_utc = 0;

  for (;;) {
    wait_epoch();

    // Round to the epoch, so the message time is "hhmmss.00".
    const uint16_t period = g_period_ms.load();
    int64_t utc = sysclock::now_utc_ms();
    utc = ((utc + period / 2) / period) * period;
    if (utc == last_utc) continue;  // woke up a bit early: same epoch again
    last_utc = utc;
    const bool time_valid = true;  // there is always some time source

    xSemaphoreTake(g_mutex, portMAX_DELAY);
    g_model->step(millis(), utc, time_valid, g_state);
    Mode auto_mode;
    const bool auto_changed = g_model->take_auto_mode_change(auto_mode);
    const FixType fix = g_state.fix;
    const Phase ph = g_model->phase();
    g_progress = g_model->acquire_progress();
    xSemaphoreGive(g_mutex);

    g_phase = static_cast<uint8_t>(ph);
    if (auto_changed) {
      g_mode = static_cast<uint8_t>(auto_mode);
      publish_mode_changed(auto_mode, EvSource::Internal);
    }

    Event tick{};
    tick.type = EvType::NavTick;
    tick.nav.epoch = epoch++;
    bus::publish(tick);

    if (fix != last_fix || ph != last_phase) {
      last_fix = fix;
      last_phase = ph;
      Event ev{};
      ev.type = EvType::FixChanged;
      ev.fix.fix = static_cast<uint8_t>(fix);
      ev.fix.phase = static_cast<uint8_t>(ph);
      bus::publish(ev);
    }

    sysclock::periodic_save();
  }
}

}  // namespace

void start() {
  g_mutex = xSemaphoreCreateMutex();
  g_model = new ReceiverModel(esp_random());
  const Settings s = settings::get();
  g_model->set_params(settings::model_params(s));
  g_period_ms = static_cast<uint16_t>(1000 / (s.rate_hz ? s.rate_hz : 1));

  const Mode m = mode_is_valid(s.last_mode) ? static_cast<Mode>(s.last_mode) : Mode::NoFix;
  g_model->set_mode(m, millis());
  g_mode = static_cast<uint8_t>(m);

  g_queue = bus::subscribe(ev_bit(EvType::ModeSet) | ev_bit(EvType::ModeStep) | ev_bit(EvType::ControlTap) |
                               ev_bit(EvType::ControlHold) | ev_bit(EvType::SettingsChanged),
                           16);
  xTaskCreatePinnedToCore(task, "receiver", kStack, nullptr, kPriority, nullptr, 1);
  publish_mode_changed(m, EvSource::Internal);
}

void copy_state(ReceiverState &out) {
  xSemaphoreTake(g_mutex, portMAX_DELAY);
  out = g_state;
  xSemaphoreGive(g_mutex);
}

Mode mode() { return static_cast<Mode>(g_mode.load()); }
Phase phase() { return static_cast<Phase>(g_phase.load()); }
float acquire_progress() { return g_progress.load(); }

void set_nav_period_ms(uint16_t ms) {
  if (ms < 100) ms = 100;
  if (ms > 10000) ms = 10000;
  g_period_ms = ms;
}

uint16_t nav_period_ms() { return g_period_ms.load(); }

}  // namespace receiver
