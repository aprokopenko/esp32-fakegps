#!/usr/bin/env python3
"""Set up the fake GPS device from the command line.

The tool asks for a home place and a direction. It then sends the
commands /home, /line, /speed and /time to the device console. It can
also set a mode, show the status and write a GPX file for a map check.

The console runs on USB serial or on Bluetooth SPP (/dev/rfcomm0).
Settings can come from .env in the project root (FAKEGPS_PORT,
FAKEGPS_BAUD). Command line flags override .env.

Examples:
  fakegps_setup.py                       (asks for everything)
  fakegps_setup.py --home 50.4501,30.5234 --bearing 90 --distance 1000
  fakegps_setup.py --address "Kyiv, Maidan Nezalezhnosti" --to "49.84,24.03"
  fakegps_setup.py --home 50.45,30.52 --bearing 45 --dry-run --gpx line.gpx
"""

import argparse
import glob
import json
import math
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from xml.sax.saxutils import escape

EARTH_RADIUS_M = 6371008.8  # spherical Earth
NOMINATIM_URL = "https://nominatim.openstreetmap.org/search"
USER_AGENT = "fakegps-setup/0.1"
DEFAULT_BAUD = 115200
DEFAULT_DISTANCE_M = 1000.0
DEFAULT_SLOW_MPS = 1.5
DEFAULT_FAST_MPS = 15.0
REPLY_TIMEOUT_S = 3.0
PROJECT_ROOT = Path(__file__).resolve().parent.parent


class ToolError(Exception):
    """An error with a message that is ready to show to the user."""


# --------------------------------------------------------------------------
# Config
# --------------------------------------------------------------------------

def load_env(path):
    """Read a simple KEY=VALUE file. Return a dict. Missing file gives {}."""
    values = {}
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError:
        return values
    for raw in text.splitlines():
        line = raw.strip()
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


# --------------------------------------------------------------------------
# Parsing
# --------------------------------------------------------------------------

_NUMBER = r"[+-]?\d+(?:\.\d+)?"
_LATLON_RE = re.compile(rf"^\s*({_NUMBER})\s*[,; ]\s*({_NUMBER})\s*$")
_SPEED_RE = re.compile(
    r"^\s*([+-]?\d+(?:\.\d+)?)\s*(kmh|km/h|kph|mps|m/s|ms)?\s*$", re.I)
_DIST_RE = re.compile(r"^\s*([+-]?\d+(?:\.\d+)?)\s*(km|m)?\s*$", re.I)


def parse_latlon(text):
    """Return (lat, lon) if text is two numbers. Return None if it is not.

    Raise ToolError if the numbers are out of range.
    """
    match = _LATLON_RE.match(text)
    if not match:
        return None
    lat, lon = float(match.group(1)), float(match.group(2))
    if not -90.0 <= lat <= 90.0:
        raise ToolError(f"Latitude {lat} is out of range (-90 to 90).")
    if not -180.0 <= lon <= 180.0:
        raise ToolError(f"Longitude {lon} is out of range (-180 to 180).")
    return lat, lon


def parse_speed(text):
    """Parse a speed. A plain number is m/s. The suffix kmh means km/h."""
    match = _SPEED_RE.match(str(text))
    if not match:
        raise ValueError(f"Bad speed: {text!r}. Use for example 1.5 or 50kmh.")
    value = float(match.group(1))
    unit = (match.group(2) or "").lower()
    if unit in ("kmh", "km/h", "kph"):
        value /= 3.6
    if value <= 0:
        raise ValueError("Speed must be more than 0.")
    return value


def parse_distance(text):
    """Parse a distance. A plain number is meters. The suffix km is allowed."""
    match = _DIST_RE.match(str(text))
    if not match:
        raise ValueError(f"Bad distance: {text!r}. Use for example 1000 or 2km.")
    value = float(match.group(1))
    if (match.group(2) or "").lower() == "km":
        value *= 1000.0
    if value <= 0:
        raise ValueError("Distance must be more than 0.")
    return value


def parse_bearing(text):
    """Parse a bearing in degrees. Return None if text is not one number."""
    try:
        return float(str(text).strip()) % 360.0
    except ValueError:
        return None


# --------------------------------------------------------------------------
# Geo
# --------------------------------------------------------------------------

def bearing_and_distance(lat1, lon1, lat2, lon2):
    """Return (initial bearing in degrees, distance in meters)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    bearing = math.degrees(math.atan2(y, x)) % 360.0
    dp = p2 - p1
    a = (math.sin(dp / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
    distance = 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))
    return bearing, distance


def destination_point(lat, lon, bearing_deg, distance_m):
    """Return (lat, lon) after a great-circle move from the start point."""
    p1, l1 = math.radians(lat), math.radians(lon)
    theta = math.radians(bearing_deg)
    delta = distance_m / EARTH_RADIUS_M
    p2 = math.asin(math.sin(p1) * math.cos(delta)
                   + math.cos(p1) * math.sin(delta) * math.cos(theta))
    l2 = l1 + math.atan2(math.sin(theta) * math.sin(delta) * math.cos(p1),
                         math.cos(delta) - math.sin(p1) * math.sin(p2))
    lon2 = (math.degrees(l2) + 540.0) % 360.0 - 180.0
    return math.degrees(p2), lon2


# --------------------------------------------------------------------------
# Geocoding
# --------------------------------------------------------------------------

_last_request = 0.0


def geocode(query):
    """Search Nominatim. Return a list of (name, lat, lon), up to 5 items."""
    global _last_request
    # The Nominatim policy allows one request per second.
    wait = 1.0 - (time.monotonic() - _last_request)
    if wait > 0:
        time.sleep(wait)
    params = urllib.parse.urlencode({"format": "jsonv2", "limit": 5, "q": query})
    request = urllib.request.Request(
        f"{NOMINATIM_URL}?{params}", headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(request, timeout=10) as response:
            data = json.loads(response.read().decode("utf-8"))
    except (urllib.error.URLError, OSError, TimeoutError) as exc:
        raise ToolError(
            f"Cannot reach Nominatim: {exc}. "
            "Enter the place as lat,lon instead.") from exc
    except ValueError as exc:
        raise ToolError(f"Nominatim sent a reply that is not valid: {exc}") from exc
    finally:
        _last_request = time.monotonic()
    results = []
    for item in data:
        try:
            results.append((item["display_name"],
                            float(item["lat"]), float(item["lon"])))
        except (KeyError, TypeError, ValueError):
            continue
    if not results:
        raise ToolError(
            f"No geocode result for {query!r}. "
            "Try a longer address or enter lat,lon.")
    return results[:5]


# --------------------------------------------------------------------------
# Input helpers
# --------------------------------------------------------------------------

def ask(prompt, default=None):
    """Ask one question. Return the answer or the default on empty input."""
    suffix = f" [{default}]" if default not in (None, "") else ""
    try:
        answer = input(f"{prompt}{suffix}: ").strip()
    except EOFError as exc:
        raise ToolError("Input ended before all answers were given.") from exc
    return answer if answer else (default if default is not None else "")


def resolve_place(text, interactive):
    """Turn "lat,lon" or an address into (lat, lon, name)."""
    latlon = parse_latlon(text)
    if latlon:
        return latlon[0], latlon[1], f"{latlon[0]:.6f},{latlon[1]:.6f}"
    print(f"Search for: {text}")
    results = geocode(text)
    if len(results) == 1 or not interactive:
        name, lat, lon = results[0]
        print(f"Use: {name} ({lat:.6f}, {lon:.6f})")
        return lat, lon, name
    for number, (name, lat, lon) in enumerate(results, 1):
        print(f"  {number}. {name} ({lat:.6f}, {lon:.6f})")
    while True:
        choice = ask(f"Pick 1-{len(results)}", "1")
        if choice.isdigit() and 1 <= int(choice) <= len(results):
            name, lat, lon = results[int(choice) - 1]
            return lat, lon, name
        print("Please enter a number from the list.")


def ask_speed(label, default):
    """Ask for a speed until the answer is valid."""
    while True:
        answer = ask(f"{label} speed in m/s (or like 50kmh)", f"{default:g}")
        try:
            return parse_speed(answer)
        except ValueError as exc:
            print(exc)


def ask_distance(default):
    """Ask for a distance until the answer is valid."""
    while True:
        answer = ask("Line length in meters (or like 2km)", f"{default:.0f}")
        try:
            return parse_distance(answer)
        except ValueError as exc:
            print(exc)


# --------------------------------------------------------------------------
# GPX
# --------------------------------------------------------------------------

def write_gpx(path, home, end, home_name="Home", end_name="Line end"):
    """Write a GPX file. It has two waypoints and a track with two points."""
    def wpt(tag, point, name):
        return (f'  <{tag} lat="{point[0]:.7f}" lon="{point[1]:.7f}">'
                f"<name>{escape(name)}</name></{tag}>")

    def trkpt(point):
        return f'      <trkpt lat="{point[0]:.7f}" lon="{point[1]:.7f}"/>'

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<gpx version="1.1" creator="fakegps-setup" '
        'xmlns="http://www.topografix.com/GPX/1/1">',
        wpt("wpt", home, home_name),
        wpt("wpt", end, end_name),
        "  <trk>",
        "    <name>fakegps line</name>",
        "    <trkseg>",
        trkpt(home),
        trkpt(end),
        "    </trkseg>",
        "  </trk>",
        "</gpx>",
        "",
    ]
    try:
        Path(path).write_text("\n".join(lines), encoding="utf-8")
    except OSError as exc:
        raise ToolError(f"Cannot write the GPX file {path}: {exc}") from exc


# --------------------------------------------------------------------------
# Device
# --------------------------------------------------------------------------

class DeviceLink:
    """A link to the device console on a serial port."""

    def __init__(self, port, baud=DEFAULT_BAUD, reply_timeout=REPLY_TIMEOUT_S):
        self.port = port
        self.baud = baud
        self.reply_timeout = reply_timeout
        self.ser = None

    def open(self):
        """Open the port without a board reset, then clear old input."""
        import serial  # imported here so that --dry-run needs no pyserial

        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baud
        ser.timeout = 0.1
        # Do not pull DTR and RTS. This stops the reset of ESP32 boards.
        try:
            ser.dtr = False
            ser.rts = False
        except (OSError, ValueError, serial.SerialException):
            pass
        try:
            ser.open()
        except serial.SerialException as exc:
            raise ToolError(self._open_message(exc)) from exc
        except OSError as exc:
            raise ToolError(self._open_message(exc)) from exc
        self.ser = ser
        time.sleep(0.3)
        ser.write(b"\r\n")
        ser.flush()
        self._drain(0.5)

    def _open_message(self, exc):
        code = getattr(exc, "errno", None)
        if code == 13 or "ermission denied" in str(exc):
            return (f"No permission to open {self.port}. "
                    "Add your user to the uucp or dialout group, "
                    "then log in again.")
        if code == 2 or not os.path.exists(self.port):
            return (f"Port {self.port} not found. "
                    "Check the cable or the rfcomm bind, "
                    "or choose another port with --port.")
        if code == 16 or "busy" in str(exc).lower():
            return f"Port {self.port} is busy. Close other programs that use it."
        return f"Cannot open port {self.port}: {exc}"

    def _drain(self, seconds):
        """Read and drop all input for some seconds."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ser.read(256)

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            finally:
                self.ser = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc_info):
        self.close()

    def send(self, cmd):
        """Send one command. Return the first reply line (OK... or ERR...).

        The device may print other lines at any time. This method skips
        them. It raises ToolError on an ERR reply or on a timeout.
        """
        if self.ser is None:
            raise ToolError("The port is not open.")
        self.ser.reset_input_buffer()
        self.ser.write(cmd.encode("ascii") + b"\r\n")
        self.ser.flush()
        deadline = time.monotonic() + self.reply_timeout
        buf = b""
        while time.monotonic() < deadline:
            chunk = self.ser.read(256)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, _, buf = buf.partition(b"\n")
                line = raw.decode("utf-8", errors="replace").strip()
                if line.startswith("ERR"):
                    raise ToolError(f"The device rejected {cmd!r}: {line}")
                if line.startswith("OK"):
                    return line
        raise ToolError(f"No reply from the device to {cmd!r} "
                        f"within {self.reply_timeout:g} s.")


# --------------------------------------------------------------------------
# Port choice
# --------------------------------------------------------------------------

def list_ports():
    """Return a list of (device, description) for serial ports."""
    found = []
    try:
        from serial.tools import list_ports as lp
        for info in sorted(lp.comports(), key=lambda p: p.device):
            found.append((info.device, info.description or ""))
    except ImportError:
        pass
    known = {device for device, _ in found}
    for device in sorted(glob.glob("/dev/rfcomm*")):
        if device not in known:
            found.append((device, "Bluetooth rfcomm"))
    return found


def choose_port():
    """Ask the user to choose a port."""
    ports = list_ports()
    if ports:
        print("Serial ports:")
        for number, (device, desc) in enumerate(ports, 1):
            print(f"  {number}. {device}  {desc}")
    else:
        print("No serial ports found.")
    while True:
        answer = ask("Port (number or path)", "1" if ports else None)
        if answer.isdigit() and 1 <= int(answer) <= len(ports):
            return ports[int(answer) - 1][0]
        if answer and not answer.isdigit():
            return answer
        print("Please enter a number from the list or a path.")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def build_parser():
    parser = argparse.ArgumentParser(
        description="Set up the fake GPS device: home point, line, speeds, time.",
        epilog="Settings can also come from .env (FAKEGPS_PORT, FAKEGPS_BAUD). "
               "Flags override .env.")
    parser.add_argument("--port", help="serial port, for example /dev/ttyUSB0 "
                                       "or /dev/rfcomm0")
    parser.add_argument("--baud", type=int, help="baud rate (default 115200)")
    place = parser.add_mutually_exclusive_group()
    place.add_argument("--home", metavar="LAT,LON", help="home point")
    place.add_argument("--address", help="home address (Nominatim search)")
    parser.add_argument("--alt", type=float, metavar="M",
                        help="altitude in meters (default: do not change)")
    direction = parser.add_mutually_exclusive_group()
    direction.add_argument("--bearing", type=float, metavar="DEG",
                           help="line direction in degrees (0 = north)")
    direction.add_argument("--to", metavar="PLACE",
                           help="target as address or lat,lon")
    parser.add_argument("--distance", metavar="M",
                        help="line length in meters (default 1000, "
                             "or the distance to --to)")
    parser.add_argument("--slow", metavar="MPS",
                        help="slow speed in m/s, or like 5kmh (default 1.5)")
    parser.add_argument("--fast", metavar="MPS",
                        help="fast speed in m/s, or like 50kmh (default 15)")
    parser.add_argument("--mode", type=int, choices=range(1, 9), metavar="N",
                        help="mode to set at the end (1 to 8)")
    parser.add_argument("--gpx", metavar="PATH",
                        help="also write a GPX file to check the line on a map")
    parser.add_argument("--dry-run", action="store_true",
                        help="do not open the port, only print the commands")
    parser.add_argument("-y", "--yes", action="store_true",
                        help="do not ask questions, use defaults")
    return parser


def cli_number(parse, text, flag):
    """Parse a flag value with a parse function and give a clear error."""
    try:
        return parse(text)
    except ValueError as exc:
        raise ToolError(f"{flag}: {exc}") from exc


def get_home(args, interactive):
    """Return (lat, lon, name) for the home point."""
    if args.home:
        latlon = parse_latlon(args.home)
        if not latlon:
            raise ToolError("--home needs the form lat,lon, "
                            "for example 50.4501,30.5234. "
                            "Use --address for a text search.")
        return latlon[0], latlon[1], "Home"
    if args.address:
        return resolve_place(args.address, interactive)
    if not interactive:
        raise ToolError("No home point. Use --home or --address.")
    while True:
        text = ask("Address or lat,lon")
        if text:
            return resolve_place(text, interactive)


def get_direction(args, home, interactive):
    """Return (bearing, default distance, target name or None, target point)."""
    if args.bearing is not None:
        return args.bearing % 360.0, DEFAULT_DISTANCE_M, None, None
    text = args.to
    if text is None:
        if not interactive:
            raise ToolError("No direction. Use --bearing or --to.")
        while True:
            text = ask("Bearing in degrees or a target (address or lat,lon)")
            if text:
                break
        bearing = parse_bearing(text)
        if bearing is not None:
            return bearing, DEFAULT_DISTANCE_M, None, None
    lat, lon, name = resolve_place(text, interactive)
    bearing, distance = bearing_and_distance(home[0], home[1], lat, lon)
    if distance < 1.0:
        raise ToolError("The target is at the home point. "
                        "Choose a different target.")
    return bearing, distance, name, (lat, lon)


def build_commands(args, home, bearing, distance, slow, fast):
    """Return the list of commands to send, in order."""
    lat, lon = home
    home_cmd = f"/home {lat:.6f},{lon:.6f}"
    if args.alt is not None:
        home_cmd += f" {args.alt:.1f}"
    commands = [
        home_cmd,
        f"/line {bearing:.1f} {distance:.1f}",
        f"/speed {slow:.2f} {fast:.2f}",
        f"/time {int(time.time())}",
    ]
    if args.mode is not None:
        commands.append(f"/mode {args.mode}")
    commands.append("/status")
    return commands


def run(args):
    env = load_env(PROJECT_ROOT / ".env")
    interactive = sys.stdin.isatty() and not args.yes

    # Step 2 and 3: places and direction.
    lat, lon, home_name = get_home(args, interactive)
    print(f"Home: {lat:.6f}, {lon:.6f}")
    bearing, default_distance, target_name, _ = get_direction(
        args, (lat, lon), interactive)

    # Step 4: distance.
    if args.distance is not None:
        distance = cli_number(parse_distance, args.distance, "--distance")
    elif interactive:
        distance = ask_distance(default_distance)
    else:
        distance = default_distance

    # Step 5: speeds.
    if args.slow is not None:
        slow = cli_number(parse_speed, args.slow, "--slow")
    elif interactive:
        slow = ask_speed("Slow", DEFAULT_SLOW_MPS)
    else:
        slow = DEFAULT_SLOW_MPS
    if args.fast is not None:
        fast = cli_number(parse_speed, args.fast, "--fast")
    elif interactive:
        fast = ask_speed("Fast", DEFAULT_FAST_MPS)
    else:
        fast = DEFAULT_FAST_MPS
    if fast < slow:
        print("Note: the fast speed is lower than the slow speed.")

    end = destination_point(lat, lon, bearing, distance)
    print(f"Line: bearing {bearing:.1f} deg, length {distance:.1f} m")
    print(f"End point: {end[0]:.6f}, {end[1]:.6f}")

    if args.gpx:
        write_gpx(args.gpx, (lat, lon), end, home_name,
                  f"Line end ({target_name})" if target_name else "Line end")
        print(f"GPX file written: {args.gpx}")

    commands = build_commands(args, (lat, lon), bearing, distance, slow, fast)

    if args.dry_run:
        print("Dry run. The port is not opened. These commands would be sent:")
        for cmd in commands:
            print(f"> {cmd}")
        return 0

    # Step 1: port. Flags first, then .env, then ask.
    port = args.port or env.get("FAKEGPS_PORT")
    if not port:
        if not interactive:
            raise ToolError("No port. Use --port or set FAKEGPS_PORT in .env.")
        port = choose_port()
    baud = args.baud
    if baud is None:
        try:
            baud = int(env.get("FAKEGPS_BAUD", DEFAULT_BAUD))
        except ValueError as exc:
            raise ToolError("FAKEGPS_BAUD in .env is not a number.") from exc

    # Step 7: send the commands.
    print(f"Open {port} at {baud} baud.")
    with DeviceLink(port, baud) as link:
        reply = ""
        for cmd in commands:
            print(f"> {cmd}")
            reply = link.send(cmd)
            print(f"< {reply}")
    print(f"Status: {reply}")
    return 0


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        return run(args)
    except ToolError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nStopped.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
