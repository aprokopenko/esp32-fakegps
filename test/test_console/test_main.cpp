// Host tests for the console: main screen, menu tree, edit, slash commands.
#include <unity.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "console_ui.h"

void setUp() {}
void tearDown() {}

// ---- Mocks ------------------------------------------------------------------

// Output that keeps all text in a string.
class MockOutput : public ui::Output {
 public:
  std::string text;

  void write(const char *t) override { text += t; }
  void clear() { text.clear(); }
  bool contains(const char *s) const { return text.find(s) != std::string::npos; }
  int count(const char *s) const {
    int n = 0;
    for (size_t pos = text.find(s); pos != std::string::npos; pos = text.find(s, pos + 1)) ++n;
    return n;
  }
};

// Backend that stores values and records all calls.
class MockBackend : public ui::Backend {
 public:
  std::map<int, std::string> values;
  std::vector<int> set_params;  // Param of each set() call
  std::vector<int> set_mode_calls;
  std::vector<int> step_calls;
  std::vector<ui::Action> run_calls;
  int dump_count = 0;
  int clear_count = 0;
  uint8_t mode_value = 1;
  bool time_exact = false;

  std::string value(ui::Param p) const {
    const auto it = values.find(static_cast<int>(p));
    return it == values.end() ? std::string("<unset>") : it->second;
  }

  void get(ui::Param p, char *buf, size_t len) override {
    const auto it = values.find(static_cast<int>(p));
    snprintf(buf, len, "%s", it == values.end() ? "-" : it->second.c_str());
  }
  bool set(ui::Param p, const char *v, char *msg, size_t len) override {
    set_params.push_back(static_cast<int>(p));
    if (strcmp(v, "bad") == 0) {
      snprintf(msg, len, "bad value");
      return false;
    }
    values[static_cast<int>(p)] = v;
    return true;
  }
  bool run(ui::Action a, ui::Output &) override {
    run_calls.push_back(a);
    return true;
  }
  uint8_t mode() override { return mode_value; }
  void set_mode(uint8_t m) override { set_mode_calls.push_back(m); }
  void step_mode(int delta) override { step_calls.push_back(delta); }
  bool time_is_exact() override { return time_exact; }
  void status_line(char *buf, size_t len) override { snprintf(buf, len, "STATUS"); }
  void dump_unknown(ui::Output &) override { ++dump_count; }
  void clear_unknown() override { ++clear_count; }
};

// One console with its mocks.
struct Rig {
  MockBackend be;
  MockOutput out;
  ui::Console con;
  Rig() : con(be, out) {}

  void send(const char *line) { con.on_line(line); }
  void send(std::initializer_list<const char *> lines) {
    for (const char *l : lines) con.on_line(l);
  }
};

#define ASSERT_OUT(rig, text) TEST_ASSERT_TRUE_MESSAGE((rig).out.contains(text), "missing in output: " text)
#define ASSERT_NOT_OUT(rig, text) TEST_ASSERT_FALSE_MESSAGE((rig).out.contains(text), "unexpected in output: " text)

// ---- Main screen: mode keys and the time question ---------------------------

static void test_main_mode_asks_for_time() {
  Rig r;
  r.send("4");
  TEST_ASSERT_EQUAL(1, r.be.set_mode_calls.size());
  TEST_ASSERT_EQUAL(4, r.be.set_mode_calls[0]);
  ASSERT_OUT(r, "Mode 4: Static");
  ASSERT_OUT(r, "Enter time now? (y/n)");
  TEST_ASSERT_TRUE(r.con.busy());
}

static void test_main_time_question_declined_once() {
  Rig r;
  r.send("4");
  r.out.clear();
  r.send("n");
  TEST_ASSERT_FALSE(r.con.busy());
  ASSERT_OUT(r, "Time stays");

  r.out.clear();
  r.send("5");
  ASSERT_OUT(r, "Mode 5");
  ASSERT_NOT_OUT(r, "Enter time now");
  TEST_ASSERT_FALSE(r.con.busy());
  TEST_ASSERT_EQUAL(2, r.be.set_mode_calls.size());
}

static void test_main_time_exact_no_question() {
  Rig r;
  r.be.time_exact = true;
  r.send("4");
  ASSERT_OUT(r, "Mode 4: Static");
  ASSERT_NOT_OUT(r, "Enter time now");
  TEST_ASSERT_FALSE(r.con.busy());
}

static void test_main_silent_and_nofix_never_ask() {
  Rig r;
  r.send("1");
  ASSERT_OUT(r, "Mode 1: Silent");
  TEST_ASSERT_FALSE(r.con.busy());
  r.out.clear();
  r.send("2");
  ASSERT_OUT(r, "Mode 2: No fix");
  TEST_ASSERT_FALSE(r.con.busy());
  ASSERT_NOT_OUT(r, "Enter time now");
}

// ---- Time flow --------------------------------------------------------------

static void test_time_flow_sets_time() {
  Rig r;
  r.send({"4", "y"});
  TEST_ASSERT_TRUE(r.con.busy());
  ASSERT_OUT(r, "Enter the time");
  r.send("14:30");
  TEST_ASSERT_EQUAL_STRING("14:30", r.be.value(ui::Param::Time).c_str());
  TEST_ASSERT_FALSE(r.con.busy());
}

static void test_time_flow_bad_value_stays() {
  Rig r;
  r.send({"4", "y"});
  r.out.clear();
  r.send("bad");
  ASSERT_OUT(r, "Error: bad value");
  TEST_ASSERT_TRUE(r.con.busy());
}

static void test_time_flow_empty_cancels() {
  Rig r;
  r.send({"4", "y"});
  r.out.clear();
  r.send("");
  ASSERT_OUT(r, "Cancelled.");
  TEST_ASSERT_FALSE(r.con.busy());
  TEST_ASSERT_EQUAL(0, r.be.set_params.size());
}

static void test_time_flow_unexpected_answer() {
  Rig r;
  r.send("4");
  r.out.clear();
  r.send("x");
  ASSERT_OUT(r, "Answer y or n.");
  TEST_ASSERT_TRUE(r.con.busy());
  // A valid answer still works after that.
  r.send("n");
  TEST_ASSERT_FALSE(r.con.busy());
}

// ---- Menu open, close, navigation -------------------------------------------

static void test_menu_open_and_quit() {
  Rig r;
  r.send("o");
  TEST_ASSERT_TRUE(r.con.busy());
  ASSERT_OUT(r, "Status output is paused");
  ASSERT_OUT(r, "== Settings ==");
  r.out.clear();
  r.send("q");
  TEST_ASSERT_FALSE(r.con.busy());
  ASSERT_OUT(r, "Menu closed");
}

static void test_menu_open_with_hash() {
  Rig r;
  r.send("#");
  TEST_ASSERT_TRUE(r.con.busy());
  ASSERT_OUT(r, "== Settings ==");
}

static void test_menu_navigation() {
  Rig r;
  r.send({"o", "2"});
  ASSERT_OUT(r, "Settings > Motion");
  r.out.clear();
  r.send("b");
  ASSERT_OUT(r, "== Settings ==");
  TEST_ASSERT_TRUE(r.con.busy());
  r.send("b");
  TEST_ASSERT_FALSE(r.con.busy());
  ASSERT_OUT(r, "Menu closed");
}

static void test_menu_root_out_of_range() {
  Rig r;
  r.send("o");
  r.out.clear();
  r.send("9");
  ASSERT_OUT(r, "Enter 1..7");
  TEST_ASSERT_TRUE(r.con.busy());
  r.out.clear();
  r.send("0");
  ASSERT_OUT(r, "Enter 1..7");
  r.out.clear();
  r.send("abc");
  ASSERT_OUT(r, "Enter 1..7");
}

// ---- Edit -------------------------------------------------------------------

static void test_edit_sets_value() {
  Rig r;
  r.send({"o", "2", "3"});
  ASSERT_OUT(r, "Speed slow");
  TEST_ASSERT_TRUE(r.con.busy());
  r.out.clear();
  r.send("2.5");
  TEST_ASSERT_EQUAL_STRING("2.5", r.be.value(ui::Param::SpeedSlow).c_str());
  ASSERT_OUT(r, "OK: Speed slow");
  ASSERT_OUT(r, "Settings > Motion");
  TEST_ASSERT_TRUE(r.con.busy());
}

static void test_edit_bad_value_stays() {
  Rig r;
  r.send({"o", "2", "3"});
  r.out.clear();
  r.send("bad");
  ASSERT_OUT(r, "Error: bad value");
  TEST_ASSERT_TRUE(r.con.busy());
  // Still in edit: a second try with a good value is accepted.
  r.send("1.5");
  TEST_ASSERT_EQUAL_STRING("1.5", r.be.value(ui::Param::SpeedSlow).c_str());

  // New try: bad value, then back to the menu, then quit.
  r.send("3");
  r.send("bad");
  r.out.clear();
  r.send("b");
  ASSERT_OUT(r, "== Settings > Motion ==");
  TEST_ASSERT_TRUE(r.con.busy());
  r.send("q");
  TEST_ASSERT_FALSE(r.con.busy());
}

static void test_edit_empty_line_goes_back() {
  Rig r;
  r.send({"o", "2", "3"});
  r.out.clear();
  r.send("");
  ASSERT_OUT(r, "== Settings > Motion ==");
  TEST_ASSERT_TRUE(r.con.busy());
  TEST_ASSERT_EQUAL(0, r.be.set_params.size());
}

// ---- Choice -----------------------------------------------------------------

static void test_choice_lists_and_sets() {
  Rig r;
  r.send({"o", "4", "3"});  // Output > Protocol
  ASSERT_OUT(r, "Protocol");
  ASSERT_OUT(r, "1 nmea");
  ASSERT_OUT(r, "2 ubx");
  ASSERT_OUT(r, "3 nmea+ubx");
  r.out.clear();
  r.send("2");
  TEST_ASSERT_EQUAL_STRING("ubx", r.be.value(ui::Param::Proto).c_str());
  ASSERT_OUT(r, "OK: Protocol");
  TEST_ASSERT_TRUE(r.con.busy());
}

static void test_choice_out_of_range() {
  Rig r;
  r.send({"o", "4", "3"});
  r.out.clear();
  r.send("9");
  ASSERT_OUT(r, "Enter 1..3");
  TEST_ASSERT_EQUAL(0, r.be.set_params.size());
  TEST_ASSERT_TRUE(r.con.busy());
}

// ---- Menu top (m) and descriptions -------------------------------------------

static void test_root_menu_has_descriptions() {
  Rig r;
  r.send("o");
  ASSERT_OUT(r, "Location  > home point, altitude");
  ASSERT_OUT(r, "Device    > Bluetooth");
  ASSERT_OUT(r, " q exit");
}

static void test_m_from_submenu_goes_to_top() {
  Rig r;
  r.send({"o", "2"});
  ASSERT_OUT(r, "m menu top");
  r.out.clear();
  r.send("m");
  ASSERT_OUT(r, "== Settings ==");
  TEST_ASSERT_TRUE(r.con.busy());
  TEST_ASSERT_FALSE(r.con.mirror());
}

static void test_m_from_edit_goes_to_top() {
  Rig r;
  r.send({"o", "2", "3"});  // edit Speed slow
  ASSERT_OUT(r, "m = menu top");
  r.out.clear();
  r.send("m");
  ASSERT_OUT(r, "== Settings ==");
  TEST_ASSERT_EQUAL(0, r.be.set_params.size());
  TEST_ASSERT_TRUE(r.con.busy());
}

static void test_m_from_choice_goes_to_top() {
  Rig r;
  r.send({"o", "4", "3"});  // choose Protocol
  r.out.clear();
  r.send("m");
  ASSERT_OUT(r, "== Settings ==");
  TEST_ASSERT_EQUAL(0, r.be.set_params.size());
  r.send("q");
  TEST_ASSERT_FALSE(r.con.busy());
}

// ---- Mirror -------------------------------------------------------------------

static void test_mirror_on_off_with_m() {
  Rig r;
  r.con.mirror_line("$GNGGA,1");
  ASSERT_NOT_OUT(r, "$GNGGA,1");  // mirror is off: no lines
  r.send("m");
  TEST_ASSERT_TRUE(r.con.mirror());
  TEST_ASSERT_FALSE(r.con.busy());
  ASSERT_OUT(r, "Mirror on");
  ASSERT_OUT(r, "Press m or q to stop");
  r.con.mirror_line("$GNGGA,2");
  ASSERT_OUT(r, "$GNGGA,2");
  r.send("m");
  TEST_ASSERT_FALSE(r.con.mirror());
  ASSERT_OUT(r, "Mirror off");
}

static void test_mirror_stops_status_not_commands() {
  Rig r;
  r.send("m");
  r.out.clear();
  r.con.print_status();
  TEST_ASSERT_EQUAL_STRING("", r.out.text.c_str());
  r.send("s");  // a command still works
  ASSERT_OUT(r, "STATUS");
  r.send("5");
  TEST_ASSERT_EQUAL(5, r.be.set_mode_calls.back());
  TEST_ASSERT_TRUE(r.con.mirror());
}

static void test_mirror_q_stops() {
  Rig r;
  r.send({"m", "q"});
  TEST_ASSERT_FALSE(r.con.mirror());
  TEST_ASSERT_FALSE(r.con.busy());
  ASSERT_OUT(r, "Mirror off");
}

static void test_mirror_menu_stops_it() {
  Rig r;
  r.send({"m", "o"});
  TEST_ASSERT_FALSE(r.con.mirror());
  TEST_ASSERT_TRUE(r.con.busy());
  ASSERT_OUT(r, "== Settings ==");
  r.out.clear();
  r.con.mirror_line("$GNRMC,3");
  TEST_ASSERT_EQUAL_STRING("", r.out.text.c_str());
}

static void test_mirror_set_from_outside() {
  Rig r;
  r.con.set_mirror(true);
  TEST_ASSERT_TRUE(r.con.mirror());
  r.con.set_mirror(false);
  TEST_ASSERT_FALSE(r.con.mirror());
}

// ---- Actions ----------------------------------------------------------------

static void test_action_confirm_and_cancel() {
  Rig r;
  r.send({"o", "7", "3"});
  ASSERT_OUT(r, "Reset to defaults");
  ASSERT_OUT(r, "(y/n)");
  r.out.clear();
  r.send("n");
  ASSERT_OUT(r, "Cancelled.");
  TEST_ASSERT_EQUAL(0, r.be.run_calls.size());

  r.send({"3", "y"});
  TEST_ASSERT_EQUAL(1, r.be.run_calls.size());
  TEST_ASSERT_EQUAL(static_cast<int>(ui::Action::Defaults), static_cast<int>(r.be.run_calls[0]));
  TEST_ASSERT_TRUE(r.con.busy());
}

static void test_action_unexpected_answer() {
  Rig r;
  r.send({"o", "7", "3"});
  r.out.clear();
  r.send("x");
  ASSERT_OUT(r, "Answer y or n.");
  TEST_ASSERT_EQUAL(0, r.be.run_calls.size());
}

static void test_action_about_without_question() {
  Rig r;
  r.send({"o", "7"});
  r.out.clear();
  r.send("2");
  TEST_ASSERT_EQUAL(1, r.be.run_calls.size());
  TEST_ASSERT_EQUAL(static_cast<int>(ui::Action::About), static_cast<int>(r.be.run_calls[0]));
  ASSERT_NOT_OUT(r, "(y/n)");
  TEST_ASSERT_TRUE(r.con.busy());
}

// ---- busy(), print_status(), notice() ---------------------------------------

static void test_busy_blocks_status_and_notice() {
  Rig r;
  r.send("o");
  const size_t before = r.out.text.size();
  r.con.print_status();
  r.con.notice("X");
  TEST_ASSERT_EQUAL(before, r.out.text.size());
}

static void test_main_status_and_notice() {
  Rig r;
  r.con.print_status();
  ASSERT_OUT(r, "STATUS");
  r.con.notice("X");
  ASSERT_OUT(r, "> X");
}

// ---- Slash commands ---------------------------------------------------------

static void test_cmd_mode() {
  Rig r;
  r.send("/mode 5");
  TEST_ASSERT_EQUAL(1, r.be.set_mode_calls.size());
  TEST_ASSERT_EQUAL(5, r.be.set_mode_calls[0]);
  ASSERT_OUT(r, "OK mode 5");
  // A slash command does not ask for the time.
  TEST_ASSERT_FALSE(r.con.busy());

  r.send("/mode static");
  TEST_ASSERT_EQUAL(2, r.be.set_mode_calls.size());
  TEST_ASSERT_EQUAL(4, r.be.set_mode_calls[1]);

  r.out.clear();
  r.send("/mode 9");
  ASSERT_OUT(r, "ERR mode");
  TEST_ASSERT_EQUAL(2, r.be.set_mode_calls.size());
}

static void test_cmd_next_prev() {
  Rig r;
  r.be.mode_value = 6;
  r.send("/next");
  r.send("/prev");
  TEST_ASSERT_EQUAL(2, r.be.step_calls.size());
  TEST_ASSERT_EQUAL(+1, r.be.step_calls[0]);
  TEST_ASSERT_EQUAL(-1, r.be.step_calls[1]);
  ASSERT_OUT(r, "OK mode 6 Move fast");
}

static void test_cmd_home() {
  Rig r;
  r.send("/home 50.45, 30.52 180");
  const std::string home = r.be.value(ui::Param::Home);
  TEST_ASSERT_TRUE_MESSAGE(home.find("50.45") != std::string::npos, home.c_str());
  TEST_ASSERT_TRUE_MESSAGE(home.find("30.52") != std::string::npos, home.c_str());
  TEST_ASSERT_EQUAL_STRING("180", r.be.value(ui::Param::HomeAlt).c_str());
  ASSERT_OUT(r, "OK home");

  r.out.clear();
  r.send("/home 99,0");
  ASSERT_OUT(r, "ERR home");
  ASSERT_NOT_OUT(r, "OK home");
}

static void test_cmd_home_without_alt() {
  Rig r;
  r.send("/home 50.45 30.52");
  ASSERT_OUT(r, "OK home");
  TEST_ASSERT_EQUAL(1, r.be.set_params.size());
  TEST_ASSERT_EQUAL(static_cast<int>(ui::Param::Home), r.be.set_params[0]);
}

static void test_cmd_line() {
  Rig r;
  r.send("/line 90 1000");
  TEST_ASSERT_EQUAL_STRING("90", r.be.value(ui::Param::Bearing).c_str());
  TEST_ASSERT_EQUAL_STRING("1000", r.be.value(ui::Param::Distance).c_str());
  ASSERT_OUT(r, "OK line");

  r.out.clear();
  r.send("/line 90");
  ASSERT_OUT(r, "ERR line");
  ASSERT_NOT_OUT(r, "OK line");
}

static void test_cmd_speed() {
  Rig r;
  r.send("/speed 2 20");
  TEST_ASSERT_EQUAL_STRING("2", r.be.value(ui::Param::SpeedSlow).c_str());
  TEST_ASSERT_EQUAL_STRING("20", r.be.value(ui::Param::SpeedFast).c_str());
  ASSERT_OUT(r, "OK speed");
  r.out.clear();
  r.send("/speed 2");
  ASSERT_OUT(r, "ERR speed");
}

static void test_cmd_set() {
  Rig r;
  r.send("/set baud 115200");
  TEST_ASSERT_EQUAL_STRING("115200", r.be.value(ui::Param::Baud).c_str());
  ASSERT_OUT(r, "OK baud");

  r.out.clear();
  r.send("/set nokey 1");
  ASSERT_OUT(r, "ERR set: unknown key");

  r.out.clear();
  r.send("/set baud bad");
  ASSERT_OUT(r, "ERR baud: bad value");
  // The value stays the same after the error.
  TEST_ASSERT_EQUAL_STRING("115200", r.be.value(ui::Param::Baud).c_str());
}

static void test_cmd_get() {
  Rig r;
  r.be.values[static_cast<int>(ui::Param::Baud)] = "9600";
  r.send("/get baud");
  ASSERT_OUT(r, "OK baud 9600");
  r.out.clear();
  r.send("/get nokey");
  ASSERT_OUT(r, "ERR get: unknown key");
}

static void test_cmd_get_all() {
  Rig r;
  r.send("/get all");
  TEST_ASSERT_EQUAL(static_cast<int>(ui::Param::Count), r.out.count("OK "));
  ASSERT_OUT(r, "OK home ");
  ASSERT_OUT(r, "OK bt ");
}

static void test_cmd_time() {
  Rig r;
  r.send("/time 1765280000");
  TEST_ASSERT_EQUAL_STRING("1765280000", r.be.value(ui::Param::Time).c_str());
  ASSERT_OUT(r, "OK time");
}

static void test_cmd_unknown_log() {
  Rig r;
  r.send("/unknown");
  TEST_ASSERT_EQUAL(1, r.be.dump_count);
  TEST_ASSERT_EQUAL(0, r.be.clear_count);
  r.send("/unknown clear");
  TEST_ASSERT_EQUAL(1, r.be.dump_count);
  TEST_ASSERT_EQUAL(1, r.be.clear_count);
  ASSERT_OUT(r, "OK unknown clear");
}

static void test_cmd_defaults_and_unknown_command() {
  Rig r;
  r.send("/defaults");
  TEST_ASSERT_EQUAL(1, r.be.run_calls.size());
  TEST_ASSERT_EQUAL(static_cast<int>(ui::Action::Defaults), static_cast<int>(r.be.run_calls[0]));
  ASSERT_OUT(r, "OK defaults");

  r.out.clear();
  r.send("/xyz");
  ASSERT_OUT(r, "ERR unknown command");
}

static void test_cmd_status_and_case() {
  Rig r;
  r.send("/status");
  ASSERT_OUT(r, "OK STATUS");
  r.out.clear();
  r.send("/MODE 3");
  ASSERT_OUT(r, "OK mode 3 Cold start");
}

// ---- Keys on the main screen ------------------------------------------------

static void test_keys_status_and_unknown() {
  Rig r;
  r.send("s");
  ASSERT_OUT(r, "STATUS");
  r.send("u");
  TEST_ASSERT_EQUAL(1, r.be.dump_count);
  TEST_ASSERT_EQUAL(0, r.be.clear_count);
  r.send("u c");
  TEST_ASSERT_EQUAL(1, r.be.clear_count);
}

static void test_keys_help_and_unknown_key() {
  Rig r;
  r.send("?");
  ASSERT_OUT(r, "/set");
  r.out.clear();
  r.send("zzz");
  ASSERT_OUT(r, "Unknown key");
}

static void test_keys_empty_line_prints_hint() {
  Rig r;
  r.send("");
  ASSERT_OUT(r, "[1]Silent");
}

static void test_input_is_trimmed() {
  Rig r;
  r.send("  o \r");
  TEST_ASSERT_TRUE(r.con.busy());
}

// ---- Parameter table and mode names -----------------------------------------

static void test_find_param() {
  const ui::ParamInfo *pi = ui::find_param("BAUD");
  TEST_ASSERT_NOT_NULL(pi);
  TEST_ASSERT_EQUAL(static_cast<int>(ui::Param::Baud), static_cast<int>(pi->id));
  TEST_ASSERT_NULL(ui::find_param("nokey"));
  TEST_ASSERT_NULL(ui::find_param(""));
}

static void test_param_table() {
  const int n = static_cast<int>(ui::Param::Count);
  for (int i = 0; i < n; ++i) {
    const ui::ParamInfo &a = ui::param_info(static_cast<ui::Param>(i));
    TEST_ASSERT_EQUAL(i, static_cast<int>(a.id));
    TEST_ASSERT_NOT_NULL(a.key);
    TEST_ASSERT_NOT_NULL(a.label);
    TEST_ASSERT_NOT_NULL(a.unit);
    TEST_ASSERT_NOT_NULL(a.hint);
    for (int j = i + 1; j < n; ++j) {
      const ui::ParamInfo &b = ui::param_info(static_cast<ui::Param>(j));
      TEST_ASSERT_NOT_EQUAL_MESSAGE(0, strcmp(a.key, b.key), a.key);
    }
    if (a.choices) {
      TEST_ASSERT_TRUE(a.n_choices > 0);
    } else {
      TEST_ASSERT_EQUAL(0, a.n_choices);
    }
  }
}

static void test_mode_names() {
  for (uint8_t m = 1; m <= 8; ++m) {
    TEST_ASSERT_NOT_EQUAL(0, strcmp(ui::console_mode_name(m), "?"));
  }
  TEST_ASSERT_EQUAL_STRING("?", ui::console_mode_name(0));
  TEST_ASSERT_EQUAL_STRING("?", ui::console_mode_name(9));
  TEST_ASSERT_EQUAL_STRING("Silent", ui::console_mode_name(1));
  TEST_ASSERT_EQUAL_STRING("Spoofing", ui::console_mode_name(8));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_main_mode_asks_for_time);
  RUN_TEST(test_main_time_question_declined_once);
  RUN_TEST(test_main_time_exact_no_question);
  RUN_TEST(test_main_silent_and_nofix_never_ask);

  RUN_TEST(test_time_flow_sets_time);
  RUN_TEST(test_time_flow_bad_value_stays);
  RUN_TEST(test_time_flow_empty_cancels);
  RUN_TEST(test_time_flow_unexpected_answer);

  RUN_TEST(test_menu_open_and_quit);
  RUN_TEST(test_menu_open_with_hash);
  RUN_TEST(test_menu_navigation);
  RUN_TEST(test_menu_root_out_of_range);

  RUN_TEST(test_edit_sets_value);
  RUN_TEST(test_edit_bad_value_stays);
  RUN_TEST(test_edit_empty_line_goes_back);

  RUN_TEST(test_choice_lists_and_sets);
  RUN_TEST(test_choice_out_of_range);

  RUN_TEST(test_action_confirm_and_cancel);
  RUN_TEST(test_action_unexpected_answer);
  RUN_TEST(test_action_about_without_question);

  RUN_TEST(test_busy_blocks_status_and_notice);
  RUN_TEST(test_main_status_and_notice);

  RUN_TEST(test_cmd_mode);
  RUN_TEST(test_cmd_next_prev);
  RUN_TEST(test_cmd_home);
  RUN_TEST(test_cmd_home_without_alt);
  RUN_TEST(test_cmd_line);
  RUN_TEST(test_cmd_speed);
  RUN_TEST(test_cmd_set);
  RUN_TEST(test_cmd_get);
  RUN_TEST(test_cmd_get_all);
  RUN_TEST(test_cmd_time);
  RUN_TEST(test_cmd_unknown_log);
  RUN_TEST(test_cmd_defaults_and_unknown_command);
  RUN_TEST(test_cmd_status_and_case);

  RUN_TEST(test_keys_status_and_unknown);
  RUN_TEST(test_keys_help_and_unknown_key);
  RUN_TEST(test_keys_empty_line_prints_hint);
  RUN_TEST(test_input_is_trimmed);

  RUN_TEST(test_find_param);
  RUN_TEST(test_param_table);
  RUN_TEST(test_mode_names);
  RUN_TEST(test_root_menu_has_descriptions);
  RUN_TEST(test_m_from_submenu_goes_to_top);
  RUN_TEST(test_m_from_edit_goes_to_top);
  RUN_TEST(test_m_from_choice_goes_to_top);
  RUN_TEST(test_mirror_on_off_with_m);
  RUN_TEST(test_mirror_stops_status_not_commands);
  RUN_TEST(test_mirror_q_stops);
  RUN_TEST(test_mirror_menu_stops_it);
  RUN_TEST(test_mirror_set_from_outside);
  return UNITY_END();
}
