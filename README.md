# FakeGPS

A GPS module emulator for an ESP32 dev board.
Use it when you do not have a real GPS module, or when you want to test different GPS states, positions and motion.

The firmware emulates a u-blox NEO-M8N. It sends NMEA 0183 v4.10 and UBX messages.

## Features

- Eight modes: silent, no fix, cold start, static, slow motion, fast motion, jamming and spoofing.
- NMEA output: GGA, GLL, GSA, GSV, RMC and VTG. The talker is GN (multi-GNSS) or GP (GPS only).
- UBX output: NAV-PVT, NAV-POSLLH, NAV-VELNED, NAV-STATUS, NAV-SOL, NAV-DOP, NAV-SAT, NAV-SVINFO, NAV-TIMEGPS, NAV-TIMEUTC, MON-HW and MON-HW2.
- The firmware answers the UBX and `$PUBX` configuration messages that a host sends at start-up.
- Fake sky: 12 GPS, 6 GLONASS and 6 Galileo satellites that move slowly.
- Motion on one line: the object goes from the home point to the end point and back.
- PPS output (100 ms pulse each second, only when there is a fix).
- GPS data goes out on UART2 (TX/RX pins, like a real module).
- Mirror: the console can show the GPS traffic to and from the host as readable lines.
- Control with a touch wire and the BOOT button. The on-board LED shows the state.
- Console on USB and on Bluetooth Classic (SPP): menu, keys and `/commands`.
- Settings are saved in flash (NVS). The last mode comes back after a reboot.
- Log of host messages that the emulator does not know. Use it to debug a flight controller.
- PC tools: a setup script and a stream checker.

## Hardware

You need only an ESP32 DevKit v1 (board `esp32doit-devkit-v1`) and a USB cable.
You need no extra parts.
To control the modes with touch, touch GPIO13 with a finger, or connect a short wire to it. On the 30-pin board GPIO13 is the third pin from the bottom on the left side (USB at the bottom), next to GND.

| Function | ESP32 pin | Connect to |
|---|---|---|
| GPS TX (UART2 TX) | GPIO17 | RX of the host |
| GPS RX (UART2 RX) | GPIO16 | TX of the host |
| Ground | GND | GND of the host |
| PPS | GPIO18 | PPS input of the host (optional) |
| Touch input (T4) | GPIO13 | Your finger, or a short wire (optional) |
| LED | GPIO2 | On-board blue LED |
| BOOT button | GPIO0 | On-board BOOT button |

The pins are set in `include/config.h`.

**Warning: the ESP32 uses 3.3 V logic.**

- Do not connect 5 V to any ESP32 pin.
- If the host TX is 5 V, use a voltage divider on GPIO16. For example, use 1 kΩ in series from the host TX to GPIO16, and 2 kΩ from GPIO16 to GND.
- The host RX usually accepts 3.3 V from GPIO17. Check the data sheet of your host.
- Always connect GND between the two boards.

## Build and flash

Install PlatformIO. Then run these commands in the project folder.

```sh
pio run -t upload       # build and flash the board
pio device monitor      # open the USB console (115200 baud)
pio test -e native      # run the unit tests on the PC (no board needed)
```

Notes:

- The default environment is `esp32v1-dev`. The platform is `espressif32 @ ~8.0.0` with the Arduino framework.
- The project uses the `huge_app.csv` partition table (3 MB app, no OTA). Bluetooth Classic makes the firmware large, and the default partition is too small.
- The flash upload speed is 460800 baud.
- The unit tests cover `lib/fakegps_core`. This library has no Arduino code.

## Modes

Select a mode with the touch wire, the BOOT button or the console.
After first boot, the mode is 2 (No fix).
The motion of a mode is its "motion mode". Jamming and Spoofing keep the motion of the last Static, Move slow or Move fast mode.

| # | Name | What the host sees |
|---|---|---|
| 1 | Silent | The module sends nothing. It does not answer host messages. No PPS. |
| 2 | No fix | NMEA and UBX messages with no fix. The module tracks weak signals only. HDOP is 99.99. |
| 3 | Cold start | See "Cold start" below. After the start, the mode changes to 4 by itself. |
| 4 | Static | 3D fix at the home point. Speed is 0. The position has a small noise (default 1.5 m). |
| 5 | Move slow | 3D fix. The object moves on the line at the slow speed (default 1.5 m/s). |
| 6 | Move fast | 3D fix. The object moves on the line at the fast speed (default 15 m/s). |
| 7 | Jamming | The signal gets worse in a loop. See "Jamming" below. |
| 8 | Spoofing | The position is correct for 20 s, then wrong for 30 s, in a loop. See "Spoofing" below. |

### Cold start

The time to the first fix is the TTFF (default 45 s, set with `ttff`).
The model uses this fraction of the TTFF:

| Time | What the host sees |
|---|---|
| 0 to 25 % | No fix. No satellite is tracked. |
| 25 to 75 % | No fix. The signals get stronger. |
| 75 to 90 % | 2D fix with 3 satellites. HDOP is high and the noise is large. |
| 90 % and later | 3D fix. Accuracy gets better for about `0.1 x TTFF + 20 s`. |
| After the settling | The mode changes to 4 (Static) by itself. |

The module reports the time to first fix in UBX. A new Cold start resets it.
The motion starts again at the home point.

### Jamming

The mode goes through three stages in a loop. Each stage has a random length.

| Stage | Length | What the host sees |
|---|---|---|
| Normal | 10 to 30 s | 3D fix, up to 12 satellites, a small rise of the jamming indicator (MON-HW `jamInd`). |
| Degraded | 5 to 10 s | 2D fix with 3 to 6 satellites, high HDOP, large noise, high `jamInd`. |
| Lost | 3 to 15 s | No fix. Very weak signals. Very high `jamInd`. |

After the Lost stage, the loop starts again with the Normal stage.
The status line shows `jam N` when the indicator is more than 100.

### Spoofing

The cycle is 50 s long: 20 s normal, then 30 s spoofed.
In the normal part, the fix is correct.
In the spoofed part, all signals have almost the same strength (a sign of a spoofer), and the position is fake.
The `spoof` setting selects the type:

| Type | What the host sees during the 30 s |
|---|---|
| `jump` | The position jumps to the spoof point (default 52.9, 30.5). The speed is 0. |
| `drift` | The fake position moves away from the true position, in the direction of the spoof point, at the drift speed (default 3 m/s). The speed and course include the drift. The drift starts from 0 at each cycle. |

In `drift` type, the spoof point sets the direction only. The distance does not stop at the spoof point.
After the spoofed part, the position returns to the true position at once.

## Controls

| Action | Result |
|---|---|
| Tap the touch wire or tap BOOT | Next mode (8 is followed by 1) |
| Hold the touch pin for 1.5 s | Previous mode (1 is followed by 8). The change comes at 1.5 s; the LED shows the new mode, then you can release. |
| Hold BOOT for 1.5 to 5 s, then release | Previous mode |
| Hold BOOT for 5 s | Bluetooth on or off |

Notes:

- The mode is saved. It comes back after a reboot.
- The firmware reads the touch input at start-up. Do not touch the wire during the first second after power on.
- The firmware counts the touch when the value is below 70 % of the untouched value.
- A short gap in the touch signal (less than 150 ms) does not end the touch. One long touch gives one step back, also with an unsteady finger.
- The 5 s BOOT action starts when you reach 5 s. You do not need to release the button.
- The BOOT button also puts the ESP32 in download mode if you hold it while you reset the board. Do not hold it at reset.

## LED legend

The LED uses the on-board blue LED on GPIO2.
After power on, the LED fades in for about 0.5 s.

| Pattern | Meaning |
|---|---|
| One short pulse (30 ms, half brightness) every 4 s | Mode 1, Silent |
| Slow breathing (3 s period) | Mode 2, No fix. The module is searching. |
| "Charging": the light rises slowly, then goes off at once. The cycle gets shorter (2 s down to 0.7 s) and the peak brighter. | Mode 3, Cold start. The module is acquiring. It gets faster as the TTFF gets closer. |
| One flash per second | Fix. Mode 4, or Mode 3 after the first 3D fix. Like real GPS modules. |
| Two flashes per second | Mode 5, Move slow, with a fix |
| Three short flashes per second | Mode 6, Move fast, with a fix |
| Random flicker | Mode 7, Jamming |
| Random flicker, dimmer | Mode 7, Jamming, stage Lost (no fix) |
| Mode 8 normal part: one flash per second | Mode 8, Spoofing, correct position |
| Three strobes, one long light, dark (1.5 s cycle) | Mode 8, Spoofing, fake position |

After a person changes the mode, the LED shows the mode number: N quick flashes (N = mode number), then a pause of 0.5 s.
The LED does not show this for the automatic change from Cold start to Static, or at power on.

In mode 7, the LED flickers in all stages, also in the Normal stage.
In mode 8, the LED pattern for a correct position is the one-flash pattern. It does not change with the motion mode.

## Console

The console runs on two transports at the same time:

- **USB**: 115200 baud, 8N1. Use `pio device monitor` or any terminal program. USB echo is on by default (`echo` setting).
- **Bluetooth Classic (SPP)**: the device name is `FakeGPS-XXXX` (the last two bytes of the Bluetooth MAC address). Pair with the phone or PC, then open a serial terminal. On Android, use the app "Serial Bluetooth Terminal". Tip: put `1` to `8`, `o`, `m`, `q` and `b` on its macro buttons. The console prints a banner when a client connects.

Send one line at a time. Press Enter after each key. The maximum line length is 127 characters.

### Main keys

| Key | Action |
|---|---|
| `1` to `8` | Set the mode. A name also works in `/mode` (see below). |
| `o` or `#` | Open the settings menu. Status output stops while you are in the menu. |
| `m` | Mirror on or off (see below) |
| `s` | Show the status line now |
| `u` | Show the log of unknown host messages |
| `u c` | Clear that log |
| `?`, `h` or `help` | Show help |
| Empty line | Show the key list |

The device prints a status line every 5 s (set with `status`; 0 = off). Example:

```
13:01:02 set | 4 Static fix | 3D 14sv HDOP 0.64 | 50.45010,30.52340 0.0m/s 90deg | 9600 nmea 1Hz
```

The fields are: local time and time source, mode number and name, phase, fix type with number of satellites and HDOP, position, speed and course, and the output (baud, protocols that go out now, rate).
The device also prints short notices that start with `> `, for example `> Mode 5: Move slow (touch)`, `> Fix: 3D` and `> Time: ...`.

### Mirror

Press `m` to see the GPS traffic on UART2 in this console (USB or Bluetooth, the one where you pressed the key).

```
$GNRMC,113420.00,A,5027.00565,N,03031.40472,E,0.069,0.00,091225,,,A,V*0F
$GNGGA,113420.00,5027.00565,N,03031.40472,E,1,14,0.63,178.6,M,25.0,M,,*4A
<< $PUBX,41,1,0003,0001,115200,0*1E
-- baud 115200
<< <UBX CFG-MSG 3B>
<UBX ACK-ACK 2B>
<UBX NAV-PVT 92B>
```

- NMEA sentences show as they are. Each UBX message shows as one line with its name and payload length.
- Lines with `<< ` come from the host. Lines with `-- ` are changes of the module (baud, rate, power on).
- Status lines stop while the mirror is on. Notices and all keys and commands work as usual.
- Press `m` or `q` to stop. The menu (`o`) also stops the mirror. A Bluetooth disconnect stops it too.
- If the console is too slow (high rate on USB), some mirror lines are lost. `About` shows the count. The GPS output itself does not lose data.

### Settings menu

Press `o`. Enter the number of an item. In the menu, `b` goes back one level, `m` goes to the top of the menu (from any level, also from an edit prompt), and `q` exits to the main screen. On the main screen `m` is the mirror; in the menu it is "menu top".
An empty line in an edit prompt goes back.
A change is saved at once.

```
Settings
 1 Location  > home point, altitude
     Home point ............ lat, lon
     Altitude .............. m
 2 Motion    > line direction and length, speeds
     Bearing ............... deg
     Distance .............. m
     Speed slow ............ m/s
     Speed fast ............ m/s
     Acceleration .......... m/s2
 3 Receiver  > cold start time, noise, spoofing
     Cold start time ....... s
     Position noise ........ m
     Spoof type ............ jump | drift
     Spoof point ........... lat, lon
     Spoof drift speed ..... m/s
 4 Output    > GPS baud, rate, protocol, talker
     Baud .................. 4800 ... 921600
     Rate .................. Hz
     Protocol .............. nmea | ubx | nmea+ubx
     NMEA talker ........... gn | gp
 5 Time      > set the time, time zone
     Time
     Time zone
 6 Console   > status period, USB echo
     Status period ......... s
     USB echo .............. on | off
 7 Device    > Bluetooth, about, defaults, reboot
     Bluetooth ............. on | off
     About
     Reset to defaults
     Reboot
```

"Reset to defaults" and "Reboot" ask `(y/n)`. "About" shows the build date, the Bluetooth name, the uptime and the output counters.
You can type a coordinate as `50.4501, 30.5234` (the format of Google Maps).

### Time question

In the console, after you select a mode from 3 to 8, the console may ask:

```
Time is not set. Enter time now? (y/n)
```

The console asks when the time was not set by a person or a script. Answer `y` to enter the time (an empty line cancels). Answer `n` and the console does not ask again until the next reboot.

### Slash commands

A line that starts with `/` is a command for scripts. It works on the main screen (not inside the menu).
The reply line starts with `OK` or `ERR`.
Some commands print extra lines (for example a note after `OK`).
A script must read lines until it finds one that starts with `OK` or `ERR`.
Periodic status lines and `> ` notices can come at any time. Set `/set status 0` to stop the status lines.

| Command | Example | Action |
|---|---|---|
| `/mode <1..8\|name>` | `/mode 4`, `/mode jam` | Set the mode. Names: `silent`, `nofix`, `cold`, `static`, `slow`, `fast`, `jam`, `spoof`. |
| `/next`, `/prev` | `/next` | Next or previous mode |
| `/status` | `/status` | Show the status line (`OK <line>`) |
| `/home <lat>,<lon> [alt]` | `/home 50.4501,30.5234 180` | Set the home point and, optionally, the altitude |
| `/line <bearing> <distance>` | `/line 90 1000` | Set the line direction (deg) and length (m) |
| `/speed <slow> <fast>` | `/speed 1.5 15` | Set the speeds (m/s) |
| `/time <time>` | `/time 2025-12-09 14:30` | Set the time (see "Time") |
| `/set <key> <value>` | `/set baud 115200` | Change a setting |
| `/get <key\|all>` | `/get all` | Read one setting or all settings |
| `/unknown [clear]` | `/unknown` | Show or clear the unknown-message log |
| `/defaults` | `/defaults` | Reset all settings |
| `/reboot` | `/reboot` | Restart the board |
| `/help` | `/help` | Show help |

Example replies:

```
> /mode 4
OK mode 4 Static
> /set rate 5
OK rate 5
> /set rate 3
ERR rate: use 1, 2, 5 or 10
```

### Settings keys (`/set` and `/get`)

| Key | Meaning | Values | Default |
|---|---|---|---|
| `home` | Home point | `lat, lon` | 50.4501, 30.5234 |
| `alt` | Altitude | -400 to 9000 m | 180 |
| `bearing` | Line direction | 0 to 360 deg | 90 |
| `distance` | Line length | 10 to 100000 m | 1000 |
| `slow` | Slow speed | 0.1 to 100 m/s | 1.5 |
| `fast` | Fast speed | 0.1 to 300 m/s | 15 |
| `accel` | Acceleration and braking | 0.1 to 20 m/s2 | 1.0 |
| `ttff` | Cold start time | 5 to 600 s | 45 |
| `noise` | Position noise (0 = none) | 0 to 50 m | 1.5 |
| `spoof` | Spoof type | `jump`, `drift` | jump |
| `spoofpoint` | Fake position (jump) or drift direction from home (drift) | `lat, lon` | 52.9, 30.5 |
| `drift` | Spoof drift speed | 0.1 to 100 m/s | 3.0 |
| `baud` | Baud rate (the module restarts, host UBX config is cleared) | 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 | 9600 |
| `rate` | Update rate (the module restarts) | 1, 2, 5, 10 Hz | 1 |
| `proto` | Output protocols (the module restarts) | `nmea`, `ubx`, `nmea+ubx` | nmea |
| `talker` | NMEA talker | `gn`, `gp` | gn |
| `time` | Time (shows local time) | see "Time" | - |
| `tz` | Time zone (POSIX TZ string, 47 characters at most) | for example `UTC0` | `EET-2EEST,M3.5.0/3,M10.5.0/4` |
| `status` | Status line period (0 = off) | 0 to 3600 s | 5 |
| `echo` | USB echo | `on`, `off` | on |
| `bt` | Bluetooth | `on`, `off` | on |

The line moves back and forth. The object accelerates and brakes with `accel`, and stops at each end.
Mode 4 (Static) puts the object at the home point.
Boolean values also accept `yes`/`no`, `y`/`n`, `1`/`0` and `true`/`false`.

When you change `baud`, `rate`, `proto` or `talker`, the emulated module restarts with these values.
This also removes any setting that the host sent with UBX.

### Unknown host messages

The emulator logs the host messages that it does not fully know:

- a UBX message that the emulator does not support (some are answered with ACK, some with NAK, some with nothing);
- an NMEA command that is not `$PUBX,40` or `$PUBX,41`, or that has a bad checksum;
- a NAV poll before the first epoch.

The status line shows the count as `unk:N`.
The `u` key (or `/unknown`) prints the log between two markers:

```
--- BEGIN UNKNOWN UBX (2 entries, 5 messages) ---
UBX 06-8A CFG-VALSET len=12 x3, 4s ago: 00 01 00 00 01 00 21 30 ...
UBX 06-71 CFG-TMODE3 len=0 (ACK sent) x2, 4s ago:
--- END UNKNOWN UBX ---
```

The log keeps 32 entries. The same message is counted in one entry. `u c` clears the log.

**If a flight controller does not work with the emulator, copy this block from `u` and send it with your report.**

## Time

The emulator keeps a UTC clock. It has three sources:

| Source | Shown as | Description |
|---|---|---|
| Set | `set` | A person or a script set the time. This is the only exact source. |
| Approx | `approx` | The last saved time, loaded after a reboot. It is behind by the time the board was off. |
| Build | `build` | The firmware build time. The firmware uses it when nothing else exists. |

The firmware saves the time when you set it, and then every 10 minutes (not when the source is `build`).

Set the time with the console (menu "Time" or `/time`) or with `tools/fakegps_setup.py`, which sends the PC time.
Accepted formats:

| Format | Example |
|---|---|
| Unix seconds (UTC) | `1765280000` |
| Unix milliseconds (UTC, 13 digits) | `1765280000123` |
| Date and time (seconds are optional) | `2025-12-09 14:30` or `2025-12-09 14:30:00` |
| ISO 8601 | `2025-12-09T14:30:00Z` |
| Time only (the date stays as it is) | `14:30` or `14:30:20` |

Date and time without a suffix are local time. The local time zone is the `tz` setting.
The default is Europe/Kyiv as a POSIX string: `EET-2EEST,M3.5.0/3,M10.5.0/4`.
Add `Z` or ` utc` at the end to give UTC, for example `2025-12-09 12:30 utc`.
Years from 1980 to 2100 are accepted. The time must be after 2017.

## GPS output details

After power on, the emulated module acts like a u-blox module with factory settings:

- 9600 baud, 8N1, 1 Hz.
- NMEA output on: GGA, GLL, GSA, GSV, RMC and VTG, each in every epoch.
- Talker `GN`. With `talker` = `gp`, the module shows and uses GPS satellites only and the talker is `GP`. With `GN`, the GSV messages use the talkers `GP`, `GL` and `GA`.
- UBX protocol on, but no UBX message is enabled. The host must enable the messages (CFG-MSG).
- With `proto` = `ubx` or `nmea+ubx`, the module starts with NAV-PVT, NAV-STATUS and NAV-DOP in every epoch and NAV-SAT in every fifth epoch. With `proto` = `ubx`, NMEA is off.

The host can change the module with UBX or `$PUBX` messages. The firmware does not save these changes. They are lost at reboot.
A high rate at a low baud rate does not fit (for example, 10 Hz UBX at 9600 baud). Then:
- The module drops navigation epochs. The status line shows `drop:N` and the mirror shows a note every 5 s. Use a higher baud rate.
- The UART queue keeps at most two epochs. Responses to the host (ACK, NAK, poll answers) always go out, so a baud change from the host is not late.

### UBX output messages

NAV-PVT, NAV-POSLLH, NAV-VELNED, NAV-STATUS, NAV-SOL, NAV-DOP, NAV-SAT, NAV-SVINFO, NAV-TIMEGPS, NAV-TIMEUTC, MON-HW and MON-HW2.
The host enables them with CFG-MSG. The host can also poll the NAV messages, MON-HW and MON-HW2 (a NAV poll works after the first epoch).
NAV-SVINFO shows chip generation 4 (u-blox 8). ArduPilot polls NAV-SVINFO to find the generation.

### NMEA output messages

GGA, GLL, GSA, GSV, RMC and VTG. The host can change the rate of each message with CFG-MSG (class 0xF0, IDs 0 to 5) or with `$PUBX,40`.

### Host messages that the emulator accepts

| Message | Behavior |
|---|---|
| CFG-PRT | Poll and set. Port 1 (UART) (port 3 is accepted too). Sets protocols and baud rate. |
| CFG-MSG | Poll and set (3-byte and 8-byte forms). |
| CFG-RATE | Poll and set. Measurement period 100 ms or more (10 Hz at most). |
| CFG-CFG | ACK. The firmware saves nothing. |
| CFG-NAV5, CFG-GNSS, CFG-SBAS, CFG-TP5, CFG-INF, CFG-RXM, CFG-ANT, CFG-ODO, CFG-NAVX5, CFG-ITFM, CFG-PM2, CFG-PMS | A set is stored and gets ACK. A poll returns the stored value, or a default value. |
| MON-VER | Poll. The answer is like a NEO-M8N: `ROM CORE 3.01`, `PROTVER=18.00`, `MOD=NEO-M8N-0`. |
| MON-HW, MON-HW2 | Poll. |
| NAV-* (the 10 messages above) | Poll. |
| `$PUBX,41` | Port, protocols and baud rate. |
| `$PUBX,40` | Rate of each NMEA message. |
| CFG-VALSET, CFG-VALGET, CFG-VALDEL | NAK. The M8 uses protocol 18, and these messages are for later generations. |
| CFG-RST | No answer (like a real module). The firmware does not restart. |

Other CFG messages get ACK and are written in the unknown log.
In mode 1 (Silent), the emulator ignores all host messages.

### PPS

GPIO18 goes high for 100 ms at the start of each full second, when there is a 2D or 3D fix.
The timing is made in software. It is not as exact as a real PPS.

## Host recipes

These recipes are short. Not every host is tested. If a host does not work, copy the `u` block (see "Unknown host messages").
All recipes need the wiring in "Hardware" and a mode with a fix (4, 5 or 6).

### ArduPilot

- Set `SERIALx_PROTOCOL` = 5 (GPS) for the serial port that you connect.
- Set `GPS_TYPE` = 1 (auto) or 2 (u-blox). In ArduPilot 4.6 and later the name is `GPS1_TYPE`.
- The auto-configuration should work: it sends CFG-PRT, CFG-MSG, CFG-RATE, CFG-NAV5 and CFG-GNSS, and it polls MON-VER.

### INAV

- INAV uses UBX. It needs a u-blox module.
- In the Ports tab, enable the GPS function on the serial port that you connect.
- In the Configuration tab, enable GPS and set the protocol to u-blox. The baud rate should be detected by itself.

### Betaflight

- In the Ports tab, enable GPS on the serial port that you connect.
- In the Configuration tab, enable GPS and set the provider to UBLOX or NMEA.
- For NMEA, the baud rate of the port must match the emulator (9600 by default).

### Raspberry Pi or PC with gpsd

- Connect a USB serial adapter (3.3 V) to the GPS pins: adapter RX to GPIO17, adapter TX to GPIO16, GND to GND.
- Start gpsd and a client:

```sh
gpsd -N -D2 /dev/ttyUSB0
cgps
```

- `/dev/ttyUSB0` here is the adapter, not the USB port of the ESP32 board (that one is the console).
- The GPS baud rate is 9600 by default. gpsd should detect it.
- To see the data without an adapter, use the mirror (`m`) in the console.

### ESP32 or Arduino with TinyGPS++

- Use NMEA at 9600 baud.
- Connect GPIO17 of the emulator to the RX pin of the host UART, and GND to GND.
- Feed the bytes of the UART to `TinyGPSPlus::encode()`.

## PC tools

The tools are in `tools/`. They need Python 3.

Install the packages in a virtual environment:

```sh
python -m venv .venv
source .venv/bin/activate
pip install -r tools/requirements.txt    # pyserial, pyubx2
```

Copy the example settings and edit them:

```sh
cp .env.example .env
```

| Variable | Used by | Meaning | Default in `.env.example` |
|---|---|---|---|
| `FAKEGPS_PORT` | `fakegps_setup.py` | Serial port of the device console (USB or Bluetooth rfcomm) | `/dev/ttyUSB0` |
| `FAKEGPS_BAUD` | `fakegps_setup.py` | Baud rate of the console | `115200` |
| `GPS_CHECK_PORT` | `gps_check.py` | USB serial adapter on the GPS pins | `/dev/ttyUSB0` |
| `GPS_CHECK_BAUD` | `gps_check.py` | Baud rate of the GPS stream | `9600` |

Command-line flags override `.env`. The `.env` file is not committed.

### fakegps_setup.py

The script sets the home point, the line, the speeds and the time. It sends `/home`, `/line`, `/speed`, `/time` (the PC time), and optionally `/mode`, and then `/status`.
It needs the console: the USB port of the board (for example `/dev/ttyUSB0`) or Bluetooth (for example `/dev/rfcomm0`).
`--address` and `--to` use the Nominatim search service of OpenStreetMap. They need an internet connection.

```sh
# Interactive: the script asks for each value
python tools/fakegps_setup.py

# Scripted: home point and direction
python tools/fakegps_setup.py --home 50.4501,30.5234 --bearing 90 --distance 1000 -y

# Home by address, direction to a target (the bearing and length are calculated)
python tools/fakegps_setup.py --address "Kyiv, Maidan Nezalezhnosti" --to "49.84,24.03"

# Speeds with units, and a mode at the end
python tools/fakegps_setup.py --home 50.45,30.52 --bearing 45 --slow 5kmh --fast 50kmh --mode 5

# Do not open the port. Print the commands. Write a GPX file to check the line on a map.
python tools/fakegps_setup.py --home 50.45,30.52 --bearing 45 --dry-run --gpx line.gpx
```

Options: `--port`, `--baud`, `--home LAT,LON` or `--address`, `--alt M`, `--bearing DEG` or `--to PLACE`, `--distance M`, `--slow`, `--fast`, `--mode N`, `--gpx PATH`, `--dry-run`, `-y`.

### gps_check.py

The script reads NMEA and UBX from a serial port or a capture file, and prints one summary line per second.
To read the GPS port, connect a USB serial adapter (3.3 V) to GPIO17/GPIO16 and GND. The USB port of the board is the console, not the GPS port. Without an adapter, use the mirror (`m`) to look at the data.

```sh
python tools/gps_check.py --port /dev/ttyUSB0 --baud 9600
python tools/gps_check.py --port /dev/ttyUSB0 --raw --save capture.bin --duration 60
python tools/gps_check.py --file capture.bin
python tools/gps_check.py --port /dev/ttyUSB0 --probe
```

Options: `--port`, `--baud`, `--file PATH`, `--duration SEC`, `--raw` (print each message), `--save PATH` (write the raw bytes), `--probe`.

`--probe` acts like a flight controller at start-up:

1. It sends `$PUBX,41` to switch the port to 115200 baud.
2. It enables NAV-PVT, NAV-DOP and NAV-SAT with CFG-MSG.
3. It polls MON-VER, CFG-NAV5 and CFG-RATE.
4. It prints `OK` or `MISSING` for each answer (ACK for CFG-MSG, MON-VER with PROTVER, the CFG-NAV5 and CFG-RATE payloads, and the three NAV message streams). The exit code is 1 if one answer is missing.

Use it on the GPS port (mode 2 or higher). The probe changes the baud rate of the module to 115200. Reboot the board (or change an output setting) to go back to the power-on state.

## Project layout

```
include/config.h          Pins and default values (one file for the board)
platformio.ini            Build environments: esp32v1-dev, native (host tests)
src/
  main.cpp                Starts the modules. Nothing else.
  app/
    event_bus.*           One Event struct, one queue per subscriber
    settings.*            Settings in NVS (flash)
    sysclock.*            UTC clock, time source, time zone, saved time
    status.*              Status line
    console_backend.*     Connects the console to settings, mode and time
  tasks/
    receiver_task.*       Runs the receiver model at each epoch
    output_task.*         NMEA and UBX output, host input, PPS
    controls_task.*       Touch wire and BOOT button
    led_task.*            LED PWM
    console_task.*        USB and Bluetooth consoles
lib/fakegps_core/src/     Pure C++ (no Arduino). Tested on the PC.
  receiver_model.*        Mode state machine (cold start, jamming, spoofing)
  motion.*, geo.*         Motion on a line, geodesy
  sky.*                   Fake satellites and signal strength
  nmea.*, ubx.*           Message encoders, UBX parser, emulated u-blox module
  gps_time.*, time_parse.h  GPS time, time text parser
  led_pattern.*           LED brightness patterns
  console_ui.*            Menu tree, keys and slash commands
  value_parse.*           Number and coordinate parsers
test/                     Unity tests for lib/fakegps_core (pio test -e native)
tools/                    fakegps_setup.py, gps_check.py, requirements.txt
.env.example              Example settings for the PC tools
PLAN.md                   Design plan (in Ukrainian)
```

### Architecture

- All modules use one `Event` struct. A module publishes an event to the event bus. Each subscriber has its own FreeRTOS queue and a mask of the event types that it wants.
- The event types are: `ModeSet`, `ModeStep`, `ModeChanged`, `ControlTap`, `ControlHold`, `ControlLongHold`, `NavTick`, `FixChanged`, `SettingsChanged` and `TimeSet`.
- The big receiver state is in a shared buffer with a mutex. The events only tell the modules that it changed.
- `main` starts the tasks. Each task has one job:

| Task | Job |
|---|---|
| `receiver` | Waits for each UTC epoch, runs the receiver model, publishes `NavTick`, `FixChanged` and `ModeChanged`. Handles the mode requests and saves the mode. |
| `output` | On `NavTick`, encodes NMEA and UBX and writes them to UART2. Reads the host input. Drives PPS. Restarts the emulated module when output settings change. Makes the mirror lines. |
| `controls` | Reads the touch wire and BOOT every 20 ms. Publishes tap, hold and long hold. |
| `led` | Makes the LED pattern (20 ms frames, PWM). Shows the mode number after a change. |
| `console` | Runs the USB and Bluetooth consoles. Prints status lines, notices and mirror lines. Turns Bluetooth on and off. |

## Known limits

- The firmware does not do real satellite physics. The sky is a simple model, and the signal strength follows simple rules.
- The motion is on one line only (out and back). There are no routes.
- Bluetooth Classic uses the `BluetoothSerial` library. Arduino core 4.x removes it by default. The project uses `espressif32 @ ~8.0.0` to keep it.
- The time is exact only when you set it. After a reboot it is the saved time, which is behind. The NMEA and UBX messages always show a time, also when the source is `approx` or `build`.
- The PPS signal has software timing.
- UBX messages for newer generations (CFG-VALSET and others) get NAK.
- Not every flight controller is tested.

## Roadmap

These items are not done. The architecture does not block them.

- WiFi setup from the Bluetooth terminal (scan, select a network, enter a password), and NTP time.
- Road routes (points from OSRM) uploaded over USB or Bluetooth, and a `path line|route` setting.
- A web UI or Web Bluetooth page, only if it is needed.
