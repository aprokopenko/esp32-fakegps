#pragma once
// Firmware side of the console: reads and changes the settings, the mode
// and the time for ui::Console.
#include "console_ui.h"

class ConsoleBackend : public ui::Backend {
 public:
  void get(ui::Param p, char *buf, size_t len) override;
  bool set(ui::Param p, const char *value, char *msg, size_t len) override;
  bool run(ui::Action a, ui::Output &out) override;

  uint8_t mode() override;
  void set_mode(uint8_t mode) override;
  void step_mode(int delta) override;
  bool time_is_exact() override;
  void status_line(char *buf, size_t len) override;
  void dump_unknown(ui::Output &out) override;
  void clear_unknown() override;
};

// Bluetooth device name, for example "FakeGPS-3A7F".
const char *bt_device_name();
