#include "console_ui.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "value_parse.h"

namespace ui {

namespace {

// --- Parameters ------------------------------------------------------------

const char *const kSpoofKinds[] = {"jump", "drift"};
const char *const kBauds[] = {"4800", "9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600"};
const char *const kRates[] = {"1", "2", "5", "10"};
const char *const kProtos[] = {"nmea", "ubx", "nmea+ubx"};
const char *const kTalkers[] = {"gn", "gp"};
const char *const kOnOff[] = {"on", "off"};

#define CHOICES(a) a, static_cast<uint8_t>(sizeof(a) / sizeof(a[0]))

const ParamInfo kParams[] = {
    {Param::Home, "home", "Home point", "", "lat, lon (copy from Google Maps), e.g. 50.4501, 30.5234", nullptr, 0},
    {Param::HomeAlt, "alt", "Altitude", "m", "-400..9000", nullptr, 0},
    {Param::Bearing, "bearing", "Bearing", "deg", "0..360, direction of the line from home", nullptr, 0},
    {Param::Distance, "distance", "Distance", "m", "10..100000, length of the line", nullptr, 0},
    {Param::SpeedSlow, "slow", "Speed slow", "m/s", "0.1..100 (1.5 = walk)", nullptr, 0},
    {Param::SpeedFast, "fast", "Speed fast", "m/s", "0.1..300 (15 = car)", nullptr, 0},
    {Param::Accel, "accel", "Acceleration", "m/s2", "0.1..20", nullptr, 0},
    {Param::Ttff, "ttff", "Cold start time", "s", "5..600, time to first fix", nullptr, 0},
    {Param::Noise, "noise", "Position noise", "m", "0..50 (0 = no noise)", nullptr, 0},
    {Param::SpoofKind, "spoof", "Spoof type", "", "", CHOICES(kSpoofKinds)},
    {Param::SpoofPoint, "spoofpoint", "Spoof point", "", "lat, lon: the fake position (jump) or the drift direction from home (drift)", nullptr, 0},
    {Param::SpoofDrift, "drift", "Spoof drift speed", "m/s", "0.1..100", nullptr, 0},
    {Param::Baud, "baud", "Baud", "", "", CHOICES(kBauds)},
    {Param::Rate, "rate", "Rate", "Hz", "", CHOICES(kRates)},
    {Param::Proto, "proto", "Protocol", "", "", CHOICES(kProtos)},
    {Param::Talker, "talker", "NMEA talker", "", "", CHOICES(kTalkers)},
    {Param::Time, "time", "Time", "", "2025-12-09 14:30[:00], 14:30 or unix seconds. Add Z for UTC.", nullptr, 0},
    {Param::Tz, "tz", "Time zone", "", "POSIX TZ, e.g. EET-2EEST,M3.5.0/3,M10.5.0/4 or UTC0", nullptr, 0},
    {Param::StatusPeriod, "status", "Status period", "s", "0..3600 (0 = off)", nullptr, 0},
    {Param::UsbEcho, "echo", "USB echo", "", "", CHOICES(kOnOff)},
    {Param::Bluetooth, "bt", "Bluetooth", "", "", CHOICES(kOnOff)},
};
static_assert(sizeof(kParams) / sizeof(kParams[0]) == static_cast<size_t>(Param::Count), "param table");

// --- Menu tree -------------------------------------------------------------

enum class Kind : uint8_t { Sub, Par, Act };

struct Item {
  Kind kind;
  int target;  // menu index, Param or Action
  const char *label;  // for Sub and Act
  const char *desc;   // for Sub: what is inside
};

struct MenuDef {
  const char *title;
  int parent;  // -1 = root
  Item items[8];
  int n;
};

#define P(x) {Kind::Par, static_cast<int>(Param::x), nullptr, nullptr}
#define A(x, l) {Kind::Act, static_cast<int>(Action::x), l, nullptr}

const MenuDef kMenus[] = {
    {"Settings",
     -1,
     {{Kind::Sub, 1, "Location", "home point, altitude"},
      {Kind::Sub, 2, "Motion", "line direction and length, speeds"},
      {Kind::Sub, 3, "Receiver", "cold start time, noise, spoofing"},
      {Kind::Sub, 4, "Output", "GPS baud, rate, protocol, talker"},
      {Kind::Sub, 5, "Time", "set the time, time zone"},
      {Kind::Sub, 6, "Console", "status period, USB echo"},
      {Kind::Sub, 7, "Device", "Bluetooth, about, defaults, reboot"}},
     7},
    {"Location", 0, {P(Home), P(HomeAlt)}, 2},
    {"Motion", 0, {P(Bearing), P(Distance), P(SpeedSlow), P(SpeedFast), P(Accel)}, 5},
    {"Receiver", 0, {P(Ttff), P(Noise), P(SpoofKind), P(SpoofPoint), P(SpoofDrift)}, 5},
    {"Output", 0, {P(Baud), P(Rate), P(Proto), P(Talker)}, 4},
    {"Time", 0, {P(Time), P(Tz)}, 2},
    {"Console", 0, {P(StatusPeriod), P(UsbEcho)}, 2},
    {"Device", 0, {P(Bluetooth), A(About, "About"), A(Defaults, "Reset to defaults"), A(Reboot, "Reboot")}, 4},
};

#undef P
#undef A

const char *const kModeNames[] = {"?",         "Silent",    "No fix",  "Cold start", "Static",
                                  "Move slow", "Move fast", "Jamming", "Spoofing"};
const char *const kModeKeys[] = {"?", "silent", "nofix", "cold", "static", "slow", "fast", "jam", "spoof"};

bool is_fix_mode(uint8_t m) { return m >= 3 && m <= 8; }

// "1" .. "8" or a mode key -> mode number, 0 if none.
uint8_t parse_mode(const char *s) {
  char w[16];
  vparse::trim_copy(s, w, sizeof w);
  if (w[0] >= '1' && w[0] <= '8' && w[1] == 0) return static_cast<uint8_t>(w[0] - '0');
  for (uint8_t i = 1; i <= 8; ++i) {
    if (vparse::equals_ci(w, kModeKeys[i])) return i;
  }
  return 0;
}

// Split "word rest": copies the first word to w and returns the rest.
const char *split_word(const char *s, char *w, size_t len) {
  while (*s == ' ') ++s;
  size_t n = 0;
  while (*s && *s != ' ' && n + 1 < len) w[n++] = *s++;
  w[n] = 0;
  while (*s && *s != ' ') ++s;  // drop the part that did not fit
  while (*s == ' ') ++s;
  return s;
}

}  // namespace

const ParamInfo &param_info(Param p) { return kParams[static_cast<int>(p)]; }

const ParamInfo *find_param(const char *key) {
  for (const ParamInfo &pi : kParams) {
    if (vparse::equals_ci(pi.key, key)) return &pi;
  }
  return nullptr;
}

const char *console_mode_name(uint8_t mode) { return mode >= 1 && mode <= 8 ? kModeNames[mode] : "?"; }

// --- Output ----------------------------------------------------------------

void Output::printf(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  write(buf);
}

void Output::line(const char *text) {
  write(text);
  write("\r\n");
}

// --- Console -----------------------------------------------------------------

Console::Console(Backend &be, Output &out) : be_(be), out_(out) {}

void Console::print_banner() {
  out_.line("");
  out_.line("=== FakeGPS: u-blox M8 GPS emulator ===");
  print_keys();
}

void Console::print_keys() {
  out_.line("[1]Silent [2]NoFix [3]Cold [4]Static [5]Slow [6]Fast [7]Jam [8]Spoof");
  out_.line("[o] settings  [m] mirror  [s] status  [u] unknown UBX  [?] help");
}

void Console::print_help() {
  out_.line("Keys (press Enter after the key):");
  out_.line("  1..8   set the mode");
  out_.line("  o, #   open the settings menu (status output stops while you are in it)");
  out_.line("  m      mirror: show the GPS data to and from the host (m or q = stop)");
  out_.line("  s      show the status now");
  out_.line("  u      show unknown messages from the host (u c = clear)");
  out_.line("  ?      this help");
  out_.line("In the menu: number = select, b = back, m = menu top, q = exit.");
  out_.line("Commands for scripts (reply starts with OK or ERR):");
  out_.line("  /mode <1..8|name>  /next  /prev  /status");
  out_.line("  /home <lat>,<lon> [alt]  /line <bearing> <distance>  /speed <slow> <fast>");
  out_.line("  /time <time>  /set <key> <value>  /get <key|all>  /unknown [clear]");
  out_.line("  /defaults  /reboot");
  out_.write("Keys for /set:");
  for (const ParamInfo &pi : kParams) {
    out_.write(" ");
    out_.write(pi.key);
  }
  out_.line("");
}

void Console::print_status() {
  if (busy() || mirror_) return;
  char buf[256];
  be_.status_line(buf, sizeof buf);
  out_.line(buf);
}

void Console::notice(const char *text) {
  if (busy()) return;
  out_.printf("> %s\r\n", text);
}

void Console::set_mirror(bool on) {
  if (on == mirror_) return;
  mirror_ = on;
  if (on) {
    out_.line("Mirror on: GPS data on UART2. Lines with << come from the host.");
    out_.line("Status output is off. Press m or q to stop.");
  } else {
    out_.line("Mirror off.");
  }
}

void Console::mirror_line(const char *text) {
  if (mirror_ && !busy()) out_.line(text);
}

void Console::exit_to_main() {
  state_ = State::Main;
  out_.line("Menu closed. Status output continues.");
  print_keys();
}

void Console::on_line(const char *raw) {
  char s[128];
  vparse::trim_copy(raw, s, sizeof s);

  // Slash commands work in every state of the main screen.
  if (s[0] == '/' && state_ == State::Main) {
    command(s + 1);
    return;
  }

  switch (state_) {
    case State::Main: main_line(s); break;
    case State::Menu: menu_line(s); break;
    case State::Edit: edit_line(s); break;
    case State::Choose: choose_line(s); break;

    case State::ConfirmTime: {
      bool yes = false;
      if (s[0] && vparse::parse_bool(s, yes)) {
        if (yes) {
          state_ = State::EnterTime;
          out_.printf("Enter the time: %s\r\nEmpty line = cancel.\r\n", param_info(Param::Time).hint);
        } else {
          time_prompt_declined_ = true;
          state_ = State::Main;
          out_.line("OK. Time stays as it is.");
        }
      } else {
        out_.line("Answer y or n.");
      }
      break;
    }

    case State::EnterTime:
      if (s[0] == 0) {
        state_ = State::Main;
        out_.line("Cancelled.");
        break;
      }
      if (apply(Param::Time, s)) state_ = State::Main;
      break;

    case State::ConfirmAction: {
      bool yes = false;
      if (s[0] && vparse::parse_bool(s, yes)) {
        state_ = State::Menu;
        if (yes) {
          be_.run(pending_action_, out_);
        } else {
          out_.line("Cancelled.");
        }
        print_menu();
      } else {
        out_.line("Answer y or n.");
      }
      break;
    }
  }
}

void Console::main_line(const char *s) {
  if (s[0] == 0) {
    print_keys();
    return;
  }
  const uint8_t m = (s[1] == 0) ? parse_mode(s) : 0;
  if (m) {
    be_.set_mode(m);
    out_.printf("Mode %u: %s\r\n", m, console_mode_name(m));
    after_mode_set(m);
    return;
  }
  if (vparse::equals_ci(s, "m")) {
    set_mirror(!mirror_);
    if (!mirror_) print_keys();
    return;
  }
  if (vparse::equals_ci(s, "q") && mirror_) {
    set_mirror(false);
    print_keys();
    return;
  }
  if (vparse::equals_ci(s, "o") || vparse::equals_ci(s, "#")) {
    set_mirror(false);
    out_.line("Status output is paused. Press q to exit menu.");
    open_menu(0);
    return;
  }
  if (vparse::equals_ci(s, "s")) {
    char buf[256];
    be_.status_line(buf, sizeof buf);
    out_.line(buf);
    return;
  }
  if (vparse::equals_ci(s, "u")) {
    be_.dump_unknown(out_);
    return;
  }
  if (vparse::equals_ci(s, "u c")) {
    be_.clear_unknown();
    out_.line("Unknown message log is clear.");
    return;
  }
  if (vparse::equals_ci(s, "?") || vparse::equals_ci(s, "h") || vparse::equals_ci(s, "help")) {
    print_help();
    return;
  }
  out_.line("Unknown key. Press ? for help.");
}

void Console::after_mode_set(uint8_t mode) {
  if (!is_fix_mode(mode) || time_prompt_declined_ || be_.time_is_exact()) return;
  state_ = State::ConfirmTime;
  out_.line("Time is not set. Enter time now? (y/n)");
}

void Console::open_menu(int menu) {
  state_ = State::Menu;
  menu_ = menu;
  print_menu();
}

void Console::print_menu() {
  const MenuDef &m = kMenus[menu_];
  if (m.parent < 0) {
    out_.printf("== %s ==\r\n", m.title);
  } else {
    out_.printf("== %s > %s ==\r\n", kMenus[m.parent].title, m.title);
  }
  char val[64];
  for (int i = 0; i < m.n; ++i) {
    const Item &it = m.items[i];
    switch (it.kind) {
      case Kind::Sub:
        out_.printf(" %d %-9s > %s\r\n", i + 1, it.label, it.desc ? it.desc : "");
        break;
      case Kind::Act:
        out_.printf(" %d %s\r\n", i + 1, it.label);
        break;
      case Kind::Par: {
        const ParamInfo &pi = param_info(static_cast<Param>(it.target));
        be_.get(pi.id, val, sizeof val);
        // Dot leader for a simple table look.
        char label[32];
        snprintf(label, sizeof label, "%s ", pi.label);
        size_t n = strlen(label);
        while (n < 26) label[n++] = '.';
        label[n] = 0;
        out_.printf(" %d %s %s%s%s\r\n", i + 1, label, val, pi.unit[0] ? " " : "", pi.unit);
        break;
      }
    }
  }
  out_.line(m.parent < 0 ? " q exit" : " b back | m menu top | q exit");
}

bool Console::nav_key(const char *s) {
  if (vparse::equals_ci(s, "q")) {
    exit_to_main();
    return true;
  }
  if (vparse::equals_ci(s, "m")) {
    open_menu(0);
    return true;
  }
  return false;
}

void Console::menu_line(const char *s) {
  const MenuDef &m = kMenus[menu_];
  if (s[0] == 0) {
    print_menu();
    return;
  }
  if (nav_key(s)) return;
  if (vparse::equals_ci(s, "b")) {
    if (m.parent < 0) {
      exit_to_main();
    } else {
      open_menu(m.parent);
    }
    return;
  }
  if (vparse::equals_ci(s, "?")) {
    out_.line("Enter the item number. b = back, m = menu top, q = exit.");
    return;
  }
  char *end = nullptr;
  const long n = strtol(s, &end, 10);
  if (*end != 0 || n < 1 || n > m.n) {
    out_.printf("Enter 1..%d, b, m or q.\r\n", m.n);
    return;
  }
  const Item &it = m.items[n - 1];
  switch (it.kind) {
    case Kind::Sub:
      open_menu(it.target);
      break;
    case Kind::Par:
      start_edit(static_cast<Param>(it.target));
      break;
    case Kind::Act: {
      const Action a = static_cast<Action>(it.target);
      if (a == Action::About) {
        be_.run(a, out_);
        print_menu();
      } else {
        pending_action_ = a;
        state_ = State::ConfirmAction;
        out_.printf("%s? (y/n)\r\n", it.label);
      }
      break;
    }
  }
}

void Console::start_edit(Param p) {
  param_ = p;
  const ParamInfo &pi = param_info(p);
  char val[64];
  be_.get(p, val, sizeof val);
  if (pi.choices) {
    state_ = State::Choose;
    out_.printf("%s. Now: %s%s%s\r\n", pi.label, val, pi.unit[0] ? " " : "", pi.unit);
    for (uint8_t i = 0; i < pi.n_choices; ++i) {
      out_.printf(" %u %s%s\r\n", i + 1, pi.choices[i], vparse::equals_ci(val, pi.choices[i]) ? "  *" : "");
    }
    out_.line(" b back | m menu top | q exit");
  } else {
    state_ = State::Edit;
    out_.printf("%s. Now: %s%s%s\r\n", pi.label, val, pi.unit[0] ? " " : "", pi.unit);
    out_.printf("Enter %s.\r\nEmpty line or b = back, m = menu top, q = exit.\r\n", pi.hint);
  }
}

bool Console::apply(Param p, const char *value) {
  char msg[128] = "";
  if (be_.set(p, value, msg, sizeof msg)) {
    char val[64];
    be_.get(p, val, sizeof val);
    const ParamInfo &pi = param_info(p);
    out_.printf("OK: %s = %s%s%s\r\n", pi.label, val, pi.unit[0] ? " " : "", pi.unit);
    if (msg[0]) out_.line(msg);
    return true;
  }
  out_.printf("Error: %s\r\n", msg[0] ? msg : "bad value");
  return false;
}

void Console::edit_line(const char *s) {
  if (s[0] == 0 || vparse::equals_ci(s, "b")) {
    state_ = State::Menu;
    print_menu();
    return;
  }
  if (nav_key(s)) return;
  if (apply(param_, s)) {
    state_ = State::Menu;
    print_menu();
  } else {
    out_.line("Try again, or b = back, m = menu top.");
  }
}

void Console::choose_line(const char *s) {
  const ParamInfo &pi = param_info(param_);
  if (s[0] == 0 || vparse::equals_ci(s, "b")) {
    state_ = State::Menu;
    print_menu();
    return;
  }
  if (nav_key(s)) return;
  char *end = nullptr;
  const long n = strtol(s, &end, 10);
  if (*end != 0 || n < 1 || n > pi.n_choices) {
    out_.printf("Enter 1..%u, b, m or q.\r\n", pi.n_choices);
    return;
  }
  apply(param_, pi.choices[n - 1]);
  state_ = State::Menu;
  print_menu();
}

// --- Slash commands --------------------------------------------------------------

void Console::command(const char *s) {
  char cmd[16];
  const char *rest = split_word(s, cmd, sizeof cmd);
  char msg[128] = "";

  auto set_or_err = [&](Param p, const char *v) -> bool {
    msg[0] = 0;
    if (be_.set(p, v, msg, sizeof msg)) return true;
    out_.printf("ERR %s: %s\r\n", param_info(p).key, msg[0] ? msg : "bad value");
    return false;
  };

  if (vparse::equals_ci(cmd, "help")) {
    print_help();
  } else if (vparse::equals_ci(cmd, "status")) {
    char buf[256];
    be_.status_line(buf, sizeof buf);
    out_.printf("OK %s\r\n", buf);
  } else if (vparse::equals_ci(cmd, "mode")) {
    const uint8_t m = parse_mode(rest);
    if (!m) {
      out_.line("ERR mode: use 1..8 or silent|nofix|cold|static|slow|fast|jam|spoof");
      return;
    }
    be_.set_mode(m);
    out_.printf("OK mode %u %s\r\n", m, console_mode_name(m));
  } else if (vparse::equals_ci(cmd, "next") || vparse::equals_ci(cmd, "prev")) {
    be_.step_mode(vparse::equals_ci(cmd, "next") ? +1 : -1);
    out_.printf("OK mode %u %s\r\n", be_.mode(), console_mode_name(be_.mode()));
  } else if (vparse::equals_ci(cmd, "home")) {
    double lat, lon;
    const char *alt = nullptr;
    if (!vparse::parse_latlon(rest, lat, lon, &alt)) {
      out_.line("ERR home: use /home <lat>,<lon> [alt]");
      return;
    }
    char ll[48];
    snprintf(ll, sizeof ll, "%.7f, %.7f", lat, lon);
    if (!set_or_err(Param::Home, ll)) return;
    if (alt && !set_or_err(Param::HomeAlt, alt)) return;
    out_.line("OK home");
  } else if (vparse::equals_ci(cmd, "line")) {
    char b[16];
    const char *d = split_word(rest, b, sizeof b);
    if (!b[0] || !d[0]) {
      out_.line("ERR line: use /line <bearing> <distance>");
      return;
    }
    if (set_or_err(Param::Bearing, b) && set_or_err(Param::Distance, d)) out_.line("OK line");
  } else if (vparse::equals_ci(cmd, "speed")) {
    char a[16];
    const char *b = split_word(rest, a, sizeof a);
    if (!a[0] || !b[0]) {
      out_.line("ERR speed: use /speed <slow> <fast>");
      return;
    }
    if (set_or_err(Param::SpeedSlow, a) && set_or_err(Param::SpeedFast, b)) out_.line("OK speed");
  } else if (vparse::equals_ci(cmd, "time")) {
    if (set_or_err(Param::Time, rest)) {
      char val[64];
      be_.get(Param::Time, val, sizeof val);
      out_.printf("OK time %s\r\n", val);
    }
  } else if (vparse::equals_ci(cmd, "set")) {
    char key[16];
    const char *v = split_word(rest, key, sizeof key);
    const ParamInfo *pi = find_param(key);
    if (!pi) {
      out_.printf("ERR set: unknown key '%s'\r\n", key);
      return;
    }
    if (set_or_err(pi->id, v)) {
      char val[64];
      be_.get(pi->id, val, sizeof val);
      out_.printf("OK %s %s\r\n", pi->key, val);
      if (msg[0]) out_.line(msg);
    }
  } else if (vparse::equals_ci(cmd, "get")) {
    char key[16];
    split_word(rest, key, sizeof key);
    char val[64];
    if (vparse::equals_ci(key, "all") || key[0] == 0) {
      for (const ParamInfo &pi : kParams) {
        be_.get(pi.id, val, sizeof val);
        out_.printf("OK %s %s\r\n", pi.key, val);
      }
      return;
    }
    const ParamInfo *pi = find_param(key);
    if (!pi) {
      out_.printf("ERR get: unknown key '%s'\r\n", key);
      return;
    }
    be_.get(pi->id, val, sizeof val);
    out_.printf("OK %s %s\r\n", pi->key, val);
  } else if (vparse::equals_ci(cmd, "unknown")) {
    if (vparse::equals_ci(rest, "clear")) {
      be_.clear_unknown();
      out_.line("OK unknown clear");
    } else {
      be_.dump_unknown(out_);
    }
  } else if (vparse::equals_ci(cmd, "defaults")) {
    be_.run(Action::Defaults, out_);
    out_.line("OK defaults");
  } else if (vparse::equals_ci(cmd, "reboot")) {
    out_.line("OK reboot");
    be_.run(Action::Reboot, out_);
  } else {
    out_.printf("ERR unknown command '/%s'. Use /help.\r\n", cmd);
  }
}

}  // namespace ui
