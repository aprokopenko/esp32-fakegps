#pragma once
// Interactive line console: main screen, settings menu tree, slash commands.
// It does not know the hardware. The firmware gives a Backend (values and
// actions) and one Output per transport (USB, Bluetooth).
#include <cstdarg>
#include <cstddef>
#include <cstdint>

namespace ui {

// Settings that the console can show and change.
enum class Param : uint8_t {
  Home,          // "lat, lon"
  HomeAlt,       // m
  Bearing,       // deg
  Distance,      // m
  SpeedSlow,     // m/s
  SpeedFast,     // m/s
  Accel,         // m/s2
  Ttff,          // s
  Noise,         // m
  SpoofKind,     // jump | drift
  SpoofPoint,    // "lat, lon"
  SpoofDrift,    // m/s
  Baud,          // 4800..921600
  Rate,          // Hz
  Proto,         // nmea | ubx | nmea+ubx
  Talker,        // gn | gp
  Time,          // shows local time; set from text
  Tz,            // POSIX TZ
  StatusPeriod,  // s
  UsbEcho,       // on | off
  Bluetooth,     // on | off
  Count
};

enum class Action : uint8_t { Defaults, Reboot, About };

struct ParamInfo {
  Param id;
  const char *key;     // name for "/set key value"
  const char *label;   // name in the menu
  const char *unit;    // "" if none
  const char *hint;    // input help
  const char *const *choices;  // nullptr = free input
  uint8_t n_choices;
};

const ParamInfo &param_info(Param p);
const ParamInfo *find_param(const char *key);

class Output {
 public:
  virtual ~Output() = default;
  virtual void write(const char *text) = 0;
  void printf(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
  void line(const char *text);  // text + "\r\n"
};

class Backend {
 public:
  virtual ~Backend() = default;
  // Current value as text, for example "1.5" or "uart".
  virtual void get(Param p, char *buf, size_t len) = 0;
  // Set the value. On success msg can hold a note, on failure the error.
  virtual bool set(Param p, const char *value, char *msg, size_t len) = 0;
  virtual bool run(Action a, Output &out) = 0;

  virtual uint8_t mode() = 0;                    // 1..8
  virtual void set_mode(uint8_t mode) = 0;
  virtual void step_mode(int delta) = 0;
  virtual bool time_is_exact() = 0;              // set by a person or a script
  virtual void status_line(char *buf, size_t len) = 0;
  virtual void dump_unknown(Output &out) = 0;
  virtual void clear_unknown() = 0;
};

class Console {
 public:
  Console(Backend &be, Output &out);

  // Handle one input line (without CR/LF).
  void on_line(const char *line);

  // True while the person is in the menu or answers a question. Then the
  // console does not print status lines, notices or mirror lines.
  bool busy() const { return state_ != State::Main; }

  // Mirror: the console shows the GPS traffic (lines from the firmware).
  // Status lines stop while the mirror is on. Keys m and q stop it, and the
  // menu stops it too.
  bool mirror() const { return mirror_; }
  void set_mirror(bool on);
  void mirror_line(const char *text);

  // Periodic status line (the caller decides the period).
  void print_status();
  // Notice from another source (for example "Mode 5 (touch)").
  void notice(const char *text);
  // Main screen help with the keys.
  void print_keys();
  void print_banner();

 private:
  enum class State : uint8_t { Main, Menu, Edit, Choose, ConfirmTime, EnterTime, ConfirmAction };

  void main_line(const char *s);
  void menu_line(const char *s);
  void edit_line(const char *s);
  void choose_line(const char *s);
  void command(const char *s);
  void open_menu(int menu);
  void print_menu();
  void start_edit(Param p);
  void exit_to_main();
  bool nav_key(const char *s);  // q = exit, m = menu top
  void after_mode_set(uint8_t mode);
  void print_help();
  bool apply(Param p, const char *value);

  Backend &be_;
  Output &out_;
  State state_ = State::Main;
  int menu_ = 0;
  Param param_ = Param::Home;
  Action pending_action_ = Action::About;
  bool time_prompt_declined_ = false;
  bool mirror_ = false;
};

// Mode names for the console (index = mode number 1..8).
const char *console_mode_name(uint8_t mode);

}  // namespace ui
