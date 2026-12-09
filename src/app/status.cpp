#include "status.h"

#include <time.h>

#include "app/settings.h"
#include "app/sysclock.h"
#include "tasks/output_task.h"
#include "tasks/receiver_task.h"

namespace status {

size_t format_line(char *buf, size_t len) {
  ReceiverState st;
  receiver::copy_state(st);
  const Mode m = receiver::mode();
  const Phase ph = receiver::phase();
  const output::Stats os = output::stats();

  const time_t t = static_cast<time_t>(sysclock::now_utc_ms() / 1000);
  struct tm lt {};
  localtime_r(&t, &lt);

  int n = snprintf(buf, len, "%02d:%02d:%02d %s | %u %s %s", lt.tm_hour, lt.tm_min, lt.tm_sec,
                   sysclock::quality_name(sysclock::quality()), static_cast<unsigned>(m), mode_short_name(m),
                   phase_name(ph));
  auto add = [&](const char *fmt, auto... args) {
    if (n < 0 || static_cast<size_t>(n) >= len) return;
    n += snprintf(buf + n, len - n, fmt, args...);
  };

  if (!st.output_enabled) {
    add(" | no output");
  } else if (st.has_fix()) {
    add(" | %s %usv HDOP %.2f | %.5f,%.5f %.1fm/s %.0fdeg", st.fix == FixType::Fix3D ? "3D" : "2D", st.num_used,
        st.hdop, st.lat, st.lon, st.speed_mps, st.course_deg);
  } else {
    int tracked = 0;
    for (uint8_t i = 0; i < st.num_sats; ++i) tracked += st.sats[i].cno > 0;
    add(" | no fix, %d tracked", tracked);
  }
  if (st.jam_ind > 100) add(" jam %u", st.jam_ind);
  const uint16_t period = os.period_ms ? os.period_ms : 1000;
  add(" | %s %lu %s %gHz", settings::port_name(os.port), static_cast<unsigned long>(os.baud),
      settings::proto_name(os.proto_mask), 1000.0 / period);
  if (os.unknown) add(" | unk:%lu", static_cast<unsigned long>(os.unknown));
  if (os.drops) add(" | drop:%lu", static_cast<unsigned long>(os.drops));
  return n < 0 ? 0 : (static_cast<size_t>(n) < len ? n : len - 1);
}

}  // namespace status
