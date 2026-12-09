#!/usr/bin/env python3
"""Read the GPS stream of the fake GPS device and print a summary.

The tool reads NMEA and UBX messages from a serial port or from a capture
file. Once per second it prints one line with the main values.

Setup:   pip install -r tools/requirements.txt
Example: python tools/gps_check.py --port /dev/ttyUSB0 --baud 9600
"""

import argparse
import os
import sys
import threading
import time
from pathlib import Path

try:
    from pyubx2 import (
        ERR_LOG,
        GET,
        NMEA_PROTOCOL,
        POLL,
        SET,
        UBX_PROTOCOL,
        UBXMessage,
        UBXReader,
    )
except ImportError:
    print("Error: the pyubx2 module is missing.", file=sys.stderr)
    print("Install it with: pip install -r tools/requirements.txt", file=sys.stderr)
    sys.exit(2)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BAUD = 9600
PROBE_BAUD = 115200
PROBE_WAIT_S = 5.0  # time to wait for the answers of the probe
NO_DATA_WARN_S = 3.0
KNOTS_TO_MPS = 0.514444
FIX_NAMES = {0: "none", 1: "DR", 2: "2D", 3: "3D", 4: "GNSS+DR", 5: "time"}


# ---- Config ---------------------------------------------------------------


def load_env_file(path):
    """Read KEY=VALUE lines. Skip comments and empty lines."""
    values = {}
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError:
        return values
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, value = line.partition("=")
        key = key.strip()
        if key.startswith("export "):
            key = key[len("export "):].strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        values[key] = value
    return values


def fail(text, code=1):
    print("Error: " + text, file=sys.stderr)
    sys.exit(code)


# ---- Small helpers ------------------------------------------------------------


def num(value):
    """Convert to float. Return None for empty or bad values."""
    try:
        if value is None or value == "":
            return None
        return float(value)
    except (TypeError, ValueError):
        return None


def text_of(value):
    """Convert a string or bytes field to clean text."""
    if isinstance(value, bytes):
        value = value.decode("ascii", errors="replace")
    return str(value).rstrip("\x00 ").strip()


def fmt(value, pattern, unit=""):
    if value is None:
        return "-"
    return (pattern % value) + unit


def fmt_time(t):
    """Format a datetime.time or a (h, m, s) tuple."""
    if t is None:
        return "--:--:--"
    if isinstance(t, tuple):
        return "%02d:%02d:%02d" % t
    return "%02d:%02d:%02d" % (t.hour, t.minute, t.second)


def second_of(t):
    """Key of a time value with one-second resolution."""
    if t is None:
        return None
    if isinstance(t, tuple):
        return t
    return (t.hour, t.minute, t.second)


# ---- Byte source -----------------------------------------------------------------


class ByteSource:
    """File-like object for UBXReader. It reads from a serial port or a file.

    It counts the bytes and can copy them to a capture file.
    """

    def __init__(self, raw, stop, is_serial, save_file=None):
        self.raw = raw
        self.stop = stop
        self.is_serial = is_serial
        self.save_file = save_file
        self.rx_bytes = 0
        self.last_rx = time.monotonic()

    def _note(self, chunk):
        self.rx_bytes += len(chunk)
        self.last_rx = time.monotonic()
        if self.save_file:
            self.save_file.write(chunk)
            self.save_file.flush()

    def read(self, size):
        data = b""
        while len(data) < size:
            chunk = self.raw.read(size - len(data))
            if chunk:
                self._note(chunk)
                data += chunk
                continue
            if not self.is_serial:
                return data  # end of file
            if self.stop.is_set():
                return b""
        return data

    def readline(self):
        data = b""
        while not data.endswith(b"\n"):
            if self.is_serial:
                chunk = self.raw.read_until(b"\n")
            else:
                chunk = self.raw.readline()
            if chunk:
                self._note(chunk)
                data += chunk
                continue
            if not self.is_serial:
                return data
            if self.stop.is_set():
                return b""
        return data


# ---- Statistics ----------------------------------------------------------------------


class Stats:
    """Collect the values from decoded messages and print the summary lines."""

    def __init__(self, file_mode, source):
        self.lock = threading.Lock()
        self.file_mode = file_mode
        self.source = source
        self.fix = None
        self.num_sv = None
        self.lat = None
        self.lon = None
        self.speed = None
        self.course = None
        self.hdop = None
        self.in_view_ubx = None
        self.gsv_by_talker = {}
        self.in_view_nmea = None
        self.clock = None  # last UTC time from the device
        self.tick_clock = None  # time key of the last printed line (file mode)
        self.counts = {}
        self.total_counts = {}
        self.protocols = set()
        self.errors = 0
        self.total_errors = 0
        self.last_msg = time.monotonic()
        self.last_bytes = 0
        self.start = time.monotonic()
        self.lines_printed = 0

    # -- input --

    def on_error(self, err):
        with self.lock:
            self.errors += 1
            self.total_errors += 1

    def on_message(self, msg):
        with self.lock:
            if msg is None:
                return
            if self.file_mode:
                key = second_of(self._message_time(msg))
                if key is not None:
                    if self.tick_clock is not None and key != self.tick_clock:
                        self._tick_locked()
                    self.tick_clock = key
            self.last_msg = time.monotonic()
            if hasattr(msg, "talker"):
                self._on_nmea(msg)
            else:
                self._on_ubx(msg)

    @staticmethod
    def _message_time(msg):
        if hasattr(msg, "talker"):
            if msg.msgID in ("GGA", "RMC", "GLL", "ZDA"):
                t = getattr(msg, "time", None)
                return t if t not in (None, "") else None
            return None
        if msg.identity == "NAV-PVT":
            return (int(msg.hour), int(msg.min), int(msg.second))
        return None

    def _count(self, name, protocol):
        self.protocols.add(protocol)
        self.counts[name] = self.counts.get(name, 0) + 1
        self.total_counts[name] = self.total_counts.get(name, 0) + 1

    def _on_nmea(self, msg):
        kind = msg.msgID
        self._count(kind, "NMEA")
        if kind in ("GGA", "RMC", "GLL", "ZDA"):
            t = getattr(msg, "time", None)
            if t not in (None, ""):
                self.clock = t
        if kind == "GGA":
            self.num_sv = num(msg.numSV)
            self.hdop = num(msg.HDOP)
            self._set_position(msg.lat, msg.lon)
            if num(msg.quality) == 0:
                self.fix = "none"
        elif kind == "RMC":
            self._set_position(msg.lat, msg.lon)
            spd = num(msg.spd)
            self.speed = None if spd is None else spd * KNOTS_TO_MPS
            self.course = num(msg.cog)
        elif kind == "VTG":
            kmh = num(msg.sogk)
            if kmh is not None:
                self.speed = kmh / 3.6
            cog = num(msg.cogt)
            if cog is not None:
                self.course = cog
        elif kind == "GSA":
            nav_mode = num(msg.navMode)
            if nav_mode is not None:
                self.fix = {1: "none", 2: "2D", 3: "3D"}.get(int(nav_mode), "?")
            self.hdop = num(msg.HDOP)
        elif kind == "GSV":
            n = num(msg.numSV)
            if n is not None:
                self.gsv_by_talker[msg.talker] = int(n)
                self.in_view_nmea = sum(self.gsv_by_talker.values())

    def _set_position(self, lat, lon):
        lat, lon = num(lat), num(lon)
        if lat is not None and lon is not None:
            self.lat, self.lon = lat, lon

    def _on_ubx(self, msg):
        name = msg.identity
        self._count(name, "UBX")
        if name == "NAV-PVT":
            self.clock = (int(msg.hour), int(msg.min), int(msg.second))
            self.fix = FIX_NAMES.get(int(msg.fixType), "?")
            self.num_sv = int(msg.numSV)
            self.lat = float(msg.lat)
            self.lon = float(msg.lon)
            self.speed = float(msg.gSpeed) / 1000.0
            self.course = float(msg.headMot)
        elif name == "NAV-DOP":
            self.hdop = float(msg.hDOP)
        elif name == "NAV-SAT":
            self.in_view_ubx = int(msg.numSvs)

    # -- output --

    def tick(self):
        with self.lock:
            self._tick_locked()

    def _tick_locked(self):
        now = time.monotonic()
        counts = self.counts
        protocols = self.protocols
        errors = self.errors
        self.counts = {}
        self.protocols = set()
        self.errors = 0

        in_view = self.in_view_ubx if self.in_view_ubx is not None else self.in_view_nmea
        parts = [
            fmt_time(self.clock),
            "+".join(sorted(protocols)) or "-",
            "fix=" + (self.fix or "-"),
            "sv=" + fmt(self.num_sv, "%d"),
            "lat=" + fmt(self.lat, "%.6f"),
            "lon=" + fmt(self.lon, "%.6f"),
            "spd=" + fmt(self.speed, "%.2f", "m/s"),
            "cog=" + fmt(self.course, "%.1f"),
            "hdop=" + fmt(self.hdop, "%.2f"),
            "view=" + fmt(in_view, "%d"),
        ]
        line = " ".join(parts)
        line += " | " + (" ".join("%s:%d" % kv for kv in sorted(counts.items())) or "no messages")
        if errors:
            line += " | errors:%d" % errors
        if not self.file_mode:
            warn = self._no_data_warning(now)
            if warn:
                line += " | WARNING: " + warn
        print(line, flush=True)
        self.lines_printed += 1

    def _no_data_warning(self, now):
        if now - self.last_msg < NO_DATA_WARN_S:
            return ""
        silent = now - self.last_msg
        if now - self.source.last_rx >= NO_DATA_WARN_S:
            return "no data for %.0f s" % silent
        return "bytes arrive but no valid message for %.0f s (wrong baud rate?)" % silent

    def print_total(self, label):
        with self.lock:
            if self.counts:
                self._tick_locked()
            total = sum(self.total_counts.values())
            kinds = " ".join("%s:%d" % kv for kv in sorted(self.total_counts.items()))
            print("%s: %d messages, %d bytes, %d parse errors" % (label, total, self.source.rx_bytes, self.total_errors))
            if kinds:
                print("Totals: " + kinds)


# ---- Probe -------------------------------------------------------------------------------


class ProbeResult:
    """Collect the answers of the device during the probe."""

    def __init__(self):
        self.lock = threading.Lock()
        self.cfg_msg_acks = 0
        self.cfg_msg_naks = 0
        self.mon_ver = None
        self.nav5 = None
        self.rate = None
        self.counts = {"NAV-PVT": 0, "NAV-DOP": 0, "NAV-SAT": 0}

    def on_message(self, msg):
        if msg is None or hasattr(msg, "talker"):
            return
        name = msg.identity
        with self.lock:
            if name in ("ACK-ACK", "ACK-NAK"):
                if (int(msg.clsID), int(msg.msgID)) == (0x06, 0x01):
                    if name == "ACK-ACK":
                        self.cfg_msg_acks += 1
                    else:
                        self.cfg_msg_naks += 1
            elif name == "MON-VER":
                self.mon_ver = self._ver_text(msg)
            elif name == "CFG-NAV5":
                self.nav5 = "dynModel=%s fixMode=%s" % (msg.dynModel, msg.fixMode)
            elif name == "CFG-RATE":
                self.rate = "measRate=%s ms, navRate=%s" % (msg.measRate, msg.navRate)
            elif name in self.counts:
                self.counts[name] += 1

    @staticmethod
    def _ver_text(msg):
        texts = [text_of(msg.swVersion), text_of(msg.hwVersion)]
        for attr in sorted(a for a in dir(msg) if a.startswith("extension")):
            texts.append(text_of(getattr(msg, attr)))
        return "; ".join(t for t in texts if t)

    def done(self):
        with self.lock:
            return (
                self.cfg_msg_acks + self.cfg_msg_naks >= 3
                and self.mon_ver is not None
                and self.nav5 is not None
                and self.rate is not None
                and all(n > 0 for n in self.counts.values())
            )

    def report(self):
        """Print one line per expected answer. Return True if all are OK."""
        with self.lock:
            checks = []
            acks = self.cfg_msg_acks
            checks.append((acks >= 3, "ACK-ACK for CFG-MSG: %d of 3" % acks))
            has_proto = self.mon_ver is not None and "PROTVER" in self.mon_ver
            checks.append((has_proto, "MON-VER with PROTVER: " + (self.mon_ver or "no answer")))
            checks.append((self.nav5 is not None, "CFG-NAV5 payload: " + (self.nav5 or "no answer")))
            checks.append((self.rate is not None, "CFG-RATE payload: " + (self.rate or "no answer")))
            for name, n in self.counts.items():
                checks.append((n > 0, "%s frames: %d" % (name, n)))
            for ok, text in checks:
                print("%-8s%s" % ("OK" if ok else "MISSING", text))
            return all(ok for ok, _ in checks)


def send_ubx(port, msg):
    port.write(msg.serialize())
    port.flush()
    time.sleep(0.05)


def run_probe(port, result):
    """Do the same steps as a flight controller at start-up."""
    print("Probe: send $PUBX,41 to switch the port to %d baud." % PROBE_BAUD)
    port.write(b"$PUBX,41,1,0003,0001,115200,0*1E\r\n")
    port.flush()
    time.sleep(0.2)
    port.baudrate = PROBE_BAUD
    port.reset_input_buffer()
    print("Probe: local port is now %d baud." % PROBE_BAUD)
    for msg_id, name in ((0x07, "NAV-PVT"), (0x04, "NAV-DOP"), (0x35, "NAV-SAT")):
        print("Probe: enable %s (rate 1)." % name)
        send_ubx(port, UBXMessage("CFG", "CFG-MSG", SET, msgClass=0x01, msgID=msg_id, rateUART1=1))
    print("Probe: poll MON-VER, CFG-NAV5 and CFG-RATE.")
    send_ubx(port, UBXMessage("MON", "MON-VER", POLL))
    send_ubx(port, UBXMessage("CFG", "CFG-NAV5", POLL))
    send_ubx(port, UBXMessage("CFG", "CFG-RATE", POLL))
    deadline = time.monotonic() + PROBE_WAIT_S
    while time.monotonic() < deadline and not result.done():
        time.sleep(0.1)


# ---- Main loop --------------------------------------------------------------------------


def reader_loop(source, handlers, raw_print, state):
    """Parse the stream. Run in its own thread."""
    reader = UBXReader(
        source,
        msgmode=GET,
        protfilter=NMEA_PROTOCOL | UBX_PROTOCOL,
        quitonerror=ERR_LOG,
        errorhandler=handlers[0],
    )
    try:
        while not source.stop.is_set():
            raw, msg = reader.read()
            if raw is None:
                break  # end of file or stop
            if raw_print:
                print(msg, flush=True)
            for h in handlers[1:]:
                h(msg)
    except Exception as exc:  # noqa: BLE001 - report all errors to the main thread
        state["error"] = exc
    finally:
        state["done"] = True


def open_port(port_name, baud):
    try:
        import serial
    except ImportError:
        print("Error: the pyserial module is missing.", file=sys.stderr)
        print("Install it with: pip install -r tools/requirements.txt", file=sys.stderr)
        sys.exit(2)
    try:
        return serial.Serial(port_name, baud, timeout=0.2)
    except serial.SerialException as exc:
        text = str(exc)
        code = getattr(exc, "errno", None)
        if code == 13 or "Permission denied" in text:
            fail(
                "no permission for %s.\nAdd your user to the serial group "
                "(dialout or uucp), then log in again:\n  sudo usermod -aG dialout $USER" % port_name
            )
        if code == 2 or "No such file" in text or "could not open port" in text:
            fail("port %s not found. Check the cable and the port name (--port)." % port_name)
        fail("cannot open %s: %s" % (port_name, text))
    except OSError as exc:
        fail("cannot open %s: %s" % (port_name, exc))


def parse_args():
    p = argparse.ArgumentParser(
        description="Read NMEA and UBX messages from the fake GPS device. "
        "Print one summary line per second.",
        epilog="Defaults for --port and --baud come from GPS_CHECK_PORT and GPS_CHECK_BAUD in the .env file "
        "in the project root.",
    )
    p.add_argument("--port", help="serial port, for example /dev/ttyUSB0")
    p.add_argument("--baud", type=int, help="baud rate of the port (default: %d)" % DEFAULT_BAUD)
    p.add_argument("--file", metavar="PATH", help="read a raw capture file instead of a port")
    p.add_argument("--duration", type=float, metavar="SEC", help="stop after this time (default: run until Ctrl+C)")
    p.add_argument("--raw", action="store_true", help="print each decoded message")
    p.add_argument("--save", metavar="PATH", help="write the raw bytes to a capture file")
    p.add_argument(
        "--probe",
        action="store_true",
        help="act like a flight controller: switch to %d baud, enable NAV-PVT, NAV-DOP and NAV-SAT, "
        "poll MON-VER, CFG-NAV5 and CFG-RATE. Then report OK or MISSING for each answer." % PROBE_BAUD,
    )
    return p.parse_args()


def main():
    args = parse_args()
    env = load_env_file(PROJECT_ROOT / ".env")

    if args.probe and args.file:
        fail("--probe needs a serial port. Do not use it with --file.")

    stop = threading.Event()
    save_file = None
    port = None
    if args.save:
        try:
            save_file = open(args.save, "wb")
        except OSError as exc:
            fail("cannot write %s: %s" % (args.save, exc))

    if args.file:
        try:
            raw = open(args.file, "rb")
        except OSError as exc:
            fail("cannot read %s: %s" % (args.file, exc))
        source = ByteSource(raw, stop, False, save_file)
    else:
        port_name = args.port or env.get("GPS_CHECK_PORT")
        if not port_name:
            fail("no port given. Use --port or set GPS_CHECK_PORT in .env.")
        baud_text = args.baud if args.baud is not None else env.get("GPS_CHECK_BAUD", DEFAULT_BAUD)
        try:
            baud = int(baud_text)
        except ValueError:
            fail("bad baud rate: %r" % (baud_text,))
        port = open_port(port_name, baud)
        source = ByteSource(port, stop, True, save_file)
        hint = "" if args.probe else " Press Ctrl+C to stop."
        print("Reading %s at %d baud.%s" % (port_name, baud, hint), file=sys.stderr)

    stats = Stats(file_mode=bool(args.file), source=source)
    probe = ProbeResult() if args.probe else None
    handlers = [stats.on_error]
    if probe:
        handlers.append(probe.on_message)
    else:
        handlers.append(stats.on_message)

    state = {"done": False, "error": None}
    thread = threading.Thread(target=reader_loop, args=(source, handlers, args.raw, state), daemon=True)
    thread.start()

    exit_code = 0
    try:
        if probe:
            run_probe(port, probe)
            if not probe.report():
                exit_code = 1
        else:
            end = time.monotonic() + args.duration if args.duration is not None else None
            next_tick = time.monotonic() + 1.0
            while not state["done"]:
                now = time.monotonic()
                if end is not None and now >= end:
                    break
                if args.file:
                    time.sleep(0.05)  # lines are printed when the device time changes
                elif now >= next_tick:
                    stats.tick()
                    next_tick += 1.0
                    if next_tick < now:
                        next_tick = now + 1.0
                    time.sleep(0.01)
                else:
                    time.sleep(min(0.05, next_tick - now))
    except KeyboardInterrupt:
        print("", file=sys.stderr)
    finally:
        stop.set()
        thread.join(timeout=2.0)
        if port is not None:
            port.close()
        if save_file:
            save_file.close()

    if state["error"] is not None:
        print("Error: stream stopped: %s" % state["error"], file=sys.stderr)
        exit_code = 1
    if not probe:
        stats.print_total("Done")
        if stats.total_counts == {}:
            exit_code = exit_code or 1
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
