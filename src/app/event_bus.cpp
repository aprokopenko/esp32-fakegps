#include "event_bus.h"

#include <atomic>

namespace bus {

namespace {

struct Subscriber {
  QueueHandle_t queue;
  EvMask mask;
};

constexpr int kMaxSubscribers = 12;
Subscriber g_subs[kMaxSubscribers];
std::atomic<int> g_count{0};
std::atomic<uint32_t> g_dropped{0};
portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;

}  // namespace

QueueHandle_t subscribe(EvMask mask, UBaseType_t depth) {
  QueueHandle_t q = xQueueCreate(depth, sizeof(Event));
  if (!q) return nullptr;
  portENTER_CRITICAL(&g_lock);
  const int n = g_count.load();
  if (n >= kMaxSubscribers) {
    portEXIT_CRITICAL(&g_lock);
    vQueueDelete(q);
    return nullptr;
  }
  g_subs[n] = Subscriber{q, mask};
  g_count.store(n + 1);
  portEXIT_CRITICAL(&g_lock);
  return q;
}

void publish(Event ev) {
  if (ev.ts_ms == 0) ev.ts_ms = millis();
  const EvMask bit = ev_bit(ev.type);
  const int n = g_count.load();
  for (int i = 0; i < n; ++i) {
    if ((g_subs[i].mask & bit) == 0) continue;
    if (xQueueSend(g_subs[i].queue, &ev, 0) != pdTRUE) g_dropped.fetch_add(1);
  }
}

void publish_mode_set(uint8_t mode, EvSource src) {
  Event ev{};
  ev.type = EvType::ModeSet;
  ev.mode.mode = mode;
  ev.mode.source = src;
  publish(ev);
}

void publish_mode_step(int8_t delta, EvSource src) {
  Event ev{};
  ev.type = EvType::ModeStep;
  ev.step.delta = delta;
  ev.step.source = src;
  publish(ev);
}

void publish_simple(EvType type) {
  Event ev{};
  ev.type = type;
  publish(ev);
}

uint32_t dropped_count() { return g_dropped.load(); }

}  // namespace bus
