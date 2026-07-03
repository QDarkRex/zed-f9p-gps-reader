#!/usr/bin/env python3
"""
Read GPS data from a u-blox ZED-F9P-02B-00 over a CH340 USB-TTL adapter.

Wiring (CH340 <-> ZED-F9P UART1):
    CH340 TX  -> F9P RX (UART1)
    CH340 RX  -> F9P TX (UART1)
    CH340 GND -> F9P GND
    (power the F9P separately or from the CH340 3V3 line - do NOT use 5V on the F9P RX)

This script opens the serial port and understands BOTH protocols the F9P can
emit, auto-detecting whichever is present:
  * NMEA-0183 text sentences (GGA, RMC, VTG, GSA) - the factory default, and
  * UBX binary messages (NAV-PVT) - what u-center usually leaves enabled.
It prints a live position fix (lat / lon / altitude / fix quality / satellites /
accuracy / UTC time). Factory UART1 default is 38400 baud.

Usage:
    python read_gps.py                 # auto-detect the CH340 port, 38400 baud
    python read_gps.py --port COM5     # force a port
    python read_gps.py --baud 9600     # force a baud rate
    python read_gps.py --raw           # also print every raw NMEA line
    python read_gps.py --log track.csv # append fixes to a CSV file
    python read_gps.py --list          # list serial ports and exit
"""

import argparse
import csv
import struct
import sys
import time
from datetime import datetime, timezone

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required.  Install it with:  pip install pyserial")


# Baud rates to try when auto-detecting (F9P UART1 default is 38400).
COMMON_BAUDS = [38400, 9600, 115200, 460800, 57600, 19200]


# --------------------------------------------------------------------------- #
# Port discovery
# --------------------------------------------------------------------------- #
def list_serial_ports():
    """Return a list of (device, description, hwid) for every serial port."""
    return [(p.device, p.description, p.hwid) for p in list_ports.comports()]


def find_ch340_port():
    """
    Try to locate the CH340 adapter automatically.

    The CH340/CH341 chips report USB VID:PID 1A86:7523 (and a description that
    usually contains 'CH340').  Fall back to the first available port.
    """
    ports = list(list_ports.comports())
    for p in ports:
        hwid = (p.hwid or "").upper()
        desc = (p.description or "").upper()
        if "1A86:7523" in hwid or "CH340" in desc or "CH341" in desc:
            return p.device
    # Fall back to the only / first port if there is exactly one.
    if len(ports) == 1:
        return ports[0].device
    return None


# --------------------------------------------------------------------------- #
# NMEA parsing
# --------------------------------------------------------------------------- #
FIX_QUALITY = {
    "0": "no fix",
    "1": "GPS (SPS)",
    "2": "DGPS",
    "3": "PPS",
    "4": "RTK fixed",
    "5": "RTK float",
    "6": "estimated",
    "7": "manual",
    "8": "simulation",
}


def nmea_checksum_ok(line: str) -> bool:
    """Validate the *xx checksum at the end of an NMEA sentence."""
    if "*" not in line or not line.startswith("$"):
        return False
    body, _, cksum = line[1:].partition("*")
    cksum = cksum.strip()
    if len(cksum) < 2:
        return False
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(cksum[:2], 16)
    except ValueError:
        return False


def dm_to_deg(value: str, hemi: str):
    """Convert NMEA ddmm.mmmm + hemisphere to signed decimal degrees."""
    if not value or not hemi:
        return None
    try:
        v = float(value)
    except ValueError:
        return None
    deg = int(v // 100)
    minutes = v - deg * 100
    dec = deg + minutes / 60.0
    if hemi in ("S", "W"):
        dec = -dec
    return dec


class GpsFix:
    """Accumulates the latest values seen across the NMEA sentences."""

    def __init__(self):
        self.utc_time = None       # "HH:MM:SS"
        self.date = None           # "YYYY-MM-DD"
        self.lat = None            # decimal degrees
        self.lon = None            # decimal degrees
        self.alt_m = None          # metres above mean sea level
        self.fix_quality = None    # human readable
        self.num_sats = None       # satellites used
        self.hdop = None           # horizontal dilution of precision
        self.speed_kmh = None      # ground speed
        self.course = None         # true course over ground (degrees)
        self.hacc_m = None         # horizontal accuracy estimate (metres, UBX only)

    def has_position(self):
        return self.lat is not None and self.lon is not None


def _parse_time(field: str):
    """hhmmss.ss -> 'HH:MM:SS'."""
    if not field or len(field) < 6:
        return None
    try:
        return f"{field[0:2]}:{field[2:4]}:{field[4:6]}"
    except (ValueError, IndexError):
        return None


def parse_nmea(line: str, fix: GpsFix):
    """Update *fix* in-place from a single NMEA sentence. Returns the talker+type."""
    parts = line.split("*")[0].split(",")
    if not parts or len(parts[0]) < 6:
        return None
    sentence = parts[0][3:]  # strip talker id (GP/GN/GL/GA...) -> GGA, RMC, ...

    try:
        if sentence == "GGA":
            # $--GGA,time,lat,N,lon,E,fixQ,numSats,hdop,alt,M,...
            fix.utc_time = _parse_time(parts[1]) or fix.utc_time
            lat = dm_to_deg(parts[2], parts[3])
            lon = dm_to_deg(parts[4], parts[5])
            if lat is not None:
                fix.lat = lat
            if lon is not None:
                fix.lon = lon
            fix.fix_quality = FIX_QUALITY.get(parts[6], parts[6] or None)
            fix.num_sats = int(parts[7]) if parts[7] else fix.num_sats
            fix.hdop = float(parts[8]) if parts[8] else fix.hdop
            if parts[9]:
                fix.alt_m = float(parts[9])

        elif sentence == "RMC":
            # $--RMC,time,status,lat,N,lon,E,speedKnots,course,date,...
            fix.utc_time = _parse_time(parts[1]) or fix.utc_time
            lat = dm_to_deg(parts[3], parts[4])
            lon = dm_to_deg(parts[5], parts[6])
            if lat is not None:
                fix.lat = lat
            if lon is not None:
                fix.lon = lon
            if parts[7]:
                fix.speed_kmh = float(parts[7]) * 1.852  # knots -> km/h
            if parts[8]:
                fix.course = float(parts[8])
            if parts[9] and len(parts[9]) == 6:
                dd, mm, yy = parts[9][0:2], parts[9][2:4], parts[9][4:6]
                fix.date = f"20{yy}-{mm}-{dd}"

        elif sentence == "VTG":
            # $--VTG,course,T,,M,speedKnots,N,speedKmh,K,...
            if len(parts) > 7 and parts[7]:
                fix.speed_kmh = float(parts[7])

        elif sentence == "GSA":
            # $--GSA,mode,fixtype,...,pdop,hdop,vdop
            if len(parts) > 16 and parts[16]:
                fix.hdop = float(parts[16])
    except (ValueError, IndexError):
        # Malformed field - keep whatever we already had.
        pass

    return sentence


# --------------------------------------------------------------------------- #
# UBX binary parsing (u-blox proprietary protocol)
# --------------------------------------------------------------------------- #
UBX_SYNC = b"\xb5\x62"          # every UBX frame starts with these two bytes
UBX_NAV_PVT = (0x01, 0x07)      # class NAV, id PVT - the all-in-one nav message

# NAV-PVT fix types and RTK carrier-solution states.
UBX_FIXTYPE = {
    0: "no fix", 1: "dead reckoning", 2: "2D fix",
    3: "3D fix", 4: "GNSS+DR", 5: "time only",
}
UBX_CARRSOLN = {0: "", 1: "RTK float", 2: "RTK fixed"}


def ubx_checksum(payload: bytes):
    """8-bit Fletcher checksum over class+id+len+payload (UBX spec)."""
    ck_a = ck_b = 0
    for b in payload:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return ck_a, ck_b


def parse_ubx_nav_pvt(payload: bytes, fix: GpsFix):
    """Decode a NAV-PVT payload (92 bytes) into *fix*."""
    if len(payload) < 92:
        return
    (iTOW, year, month, day, hour, minute, sec, valid, tAcc, nano,
     fixType, flags, flags2, numSV, lon, lat, height, hMSL, hAcc, vAcc,
     velN, velE, velD, gSpeed, headMot, sAcc, headAcc, pDOP) = struct.unpack_from(
        "<IHBBBBBBIiBBBBiiiiIIiiiiiIIH", payload, 0)

    if 1 <= month <= 12 and 1 <= day <= 31:
        fix.date = f"{year:04d}-{month:02d}-{day:02d}"
    fix.utc_time = f"{hour:02d}:{minute:02d}:{sec:02d}"
    fix.lon = lon * 1e-7
    fix.lat = lat * 1e-7
    fix.alt_m = hMSL / 1000.0          # mm -> m (mean sea level)
    fix.num_sats = numSV
    fix.hacc_m = hAcc / 1000.0         # mm -> m
    fix.hdop = pDOP * 0.01             # pDOP actually, close enough for display
    fix.speed_kmh = gSpeed * 0.0036    # mm/s -> km/h
    fix.course = headMot * 1e-5

    carr = (flags >> 6) & 0x03
    base = UBX_FIXTYPE.get(fixType, f"fix {fixType}")
    rtk = UBX_CARRSOLN.get(carr, "")
    fix.fix_quality = f"{base} ({rtk})" if rtk else base


def extract_ubx_frames(buf: bytearray):
    """
    Pull complete, checksum-valid UBX frames out of *buf* (modified in place).
    Yields (msg_class, msg_id, payload) tuples. Leaves any partial frame in buf.
    """
    while True:
        start = buf.find(UBX_SYNC)
        if start == -1:
            # No sync at all - keep only the last byte (could be a lone 0xB5).
            if len(buf) > 1:
                del buf[:-1]
            return
        if start > 0:
            del buf[:start]  # drop noise before the sync word
        if len(buf) < 6:
            return           # need at least sync+class+id+len
        length = buf[4] | (buf[5] << 8)
        frame_len = 6 + length + 2
        if len(buf) < frame_len:
            return           # wait for the rest of the frame
        frame = bytes(buf[:frame_len])
        body = frame[2:6 + length]           # class+id+len+payload
        ck_a, ck_b = ubx_checksum(body)
        if ck_a == frame[-2] and ck_b == frame[-1]:
            del buf[:frame_len]
            yield frame[2], frame[3], frame[6:6 + length]
        else:
            # Bad checksum - skip this sync word and resync from the next byte.
            del buf[:2]


# --------------------------------------------------------------------------- #
# Display
# --------------------------------------------------------------------------- #
def render(fix: GpsFix):
    """Return a compact multi-line status string for the current fix."""
    when = " ".join(x for x in (fix.date, fix.utc_time) if x) or "--"
    if fix.has_position():
        pos = f"{fix.lat:.7f}, {fix.lon:.7f}"
    else:
        pos = "(no fix yet)"
    lines = [
        f"UTC        : {when}",
        f"Position   : {pos}",
        f"Altitude   : {fix.alt_m:.1f} m" if fix.alt_m is not None else "Altitude   : --",
        f"Fix        : {fix.fix_quality or '--'}   Sats: {fix.num_sats if fix.num_sats is not None else '--'}   DOP: {fix.hdop if fix.hdop is not None else '--'}",
    ]
    if fix.hacc_m is not None:
        lines.append(f"Accuracy   : +/- {fix.hacc_m:.2f} m (horizontal)")
    if fix.speed_kmh is not None:
        course = f"  Course: {fix.course:.0f} deg" if fix.course is not None else ""
        lines.append(f"Speed      : {fix.speed_kmh:.1f} km/h{course}")
    return "\n".join(lines)


# --------------------------------------------------------------------------- #
# Serial connection
# --------------------------------------------------------------------------- #
def open_serial(port, baud, autodetect_baud):
    """Open the serial port, optionally probing several baud rates for NMEA data."""
    bauds = [baud] if not autodetect_baud else ([baud] + [b for b in COMMON_BAUDS if b != baud])
    for b in bauds:
        try:
            ser = serial.Serial(port, b, timeout=1)
        except serial.SerialException as e:
            raise SystemExit(f"Could not open {port}: {e}")
        # Sniff a little data to see if it looks like NMEA.
        ser.reset_input_buffer()
        deadline = time.time() + 2.5
        looks_nmea = False
        while time.time() < deadline:
            try:
                raw = ser.readline()
            except serial.SerialException:
                break
            if b"$G" in raw or b"$P" in raw or UBX_SYNC in raw:
                looks_nmea = True
                break
        if looks_nmea:
            if autodetect_baud and b != baud:
                print(f"[i] Detected NMEA data at {b} baud.")
            return ser
        ser.close()
    # Nothing looked like NMEA; open at the requested baud anyway.
    return serial.Serial(port, baud, timeout=1)


# --------------------------------------------------------------------------- #
# Main loop
# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(
        description="Read GPS data from a u-blox ZED-F9P via CH340 USB-TTL."
    )
    ap.add_argument("--port", help="Serial port (e.g. COM5). Auto-detects CH340 if omitted.")
    ap.add_argument("--baud", type=int, default=38400, help="Baud rate (default 38400).")
    ap.add_argument("--raw", action="store_true", help="Print every raw NMEA line.")
    ap.add_argument("--log", metavar="FILE", help="Append parsed fixes to a CSV file.")
    ap.add_argument("--list", action="store_true", help="List serial ports and exit.")
    ap.add_argument("--no-autobaud", action="store_true",
                    help="Do not probe other baud rates if the first one is silent.")
    args = ap.parse_args()

    if args.list:
        ports = list_serial_ports()
        if not ports:
            print("No serial ports found.")
        else:
            print("Available serial ports:")
            for dev, desc, hwid in ports:
                print(f"  {dev:10s}  {desc}   [{hwid}]")
        return

    port = args.port or find_ch340_port()
    if not port:
        print("Could not auto-detect the CH340 port. Use --list to see ports, "
              "then pass --port COMx.")
        return

    print(f"[i] Opening {port} @ {args.baud} baud ...  (Ctrl+C to stop)")
    ser = open_serial(port, args.baud, autodetect_baud=not args.no_autobaud)

    log_writer = None
    log_file = None
    if args.log:
        new_file = False
        try:
            with open(args.log, "r"):
                pass
        except FileNotFoundError:
            new_file = True
        log_file = open(args.log, "a", newline="")
        log_writer = csv.writer(log_file)
        if new_file:
            log_writer.writerow(
                ["pc_timestamp", "utc_date", "utc_time", "lat", "lon",
                 "alt_m", "fix", "sats", "hdop", "speed_kmh", "course"]
            )

    fix = GpsFix()
    last_print = 0.0
    buf = bytearray()          # rolling byte buffer for UBX frame extraction
    nmea_buf = bytearray()     # rolling byte buffer for NMEA line assembly

    def write_log_row():
        if log_writer and fix.has_position():
            log_writer.writerow([
                datetime.now(timezone.utc).isoformat(timespec="seconds"),
                fix.date, fix.utc_time, fix.lat, fix.lon, fix.alt_m,
                fix.fix_quality, fix.num_sats, fix.hdop,
                fix.speed_kmh, fix.course,
            ])
            log_file.flush()

    def maybe_render():
        nonlocal last_print
        now = time.time()
        if now - last_print < 1.0:
            return
        if not args.raw:
            print("\033[2J\033[H", end="")   # clear screen + home cursor
            print(f"u-blox ZED-F9P  |  {port}  |  "
                  f"{datetime.now().strftime('%H:%M:%S')}")
            print("-" * 48)
        print(render(fix))
        if not args.raw:
            print("-" * 48)
            print("Ctrl+C to stop.")
        last_print = now

    try:
        while True:
            # Read whatever is available (byte stream carries both UBX and NMEA).
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue

            # --- UBX binary frames ------------------------------------------
            buf.extend(chunk)
            for cls, mid, payload in extract_ubx_frames(buf):
                if (cls, mid) == UBX_NAV_PVT:
                    parse_ubx_nav_pvt(payload, fix)
                    if args.raw:
                        print(f"[UBX NAV-PVT] {fix.date} {fix.utc_time}  "
                              f"{fix.lat:.7f},{fix.lon:.7f}  {fix.fix_quality}")
                    write_log_row()
                    maybe_render()
                elif args.raw:
                    print(f"[UBX 0x{cls:02X}/0x{mid:02X}] {len(payload)} byte payload")

            # --- NMEA text lines (in case NMEA is also/only enabled) ---------
            nmea_buf.extend(chunk)
            while b"\n" in nmea_buf:
                nl = nmea_buf.index(b"\n")
                raw_line = bytes(nmea_buf[:nl])
                del nmea_buf[:nl + 1]
                line = raw_line.decode("ascii", errors="replace").strip()
                if not line.startswith("$"):
                    continue
                if args.raw:
                    print(line)
                if not nmea_checksum_ok(line):
                    continue
                parse_nmea(line, fix)
                write_log_row()
                maybe_render()
            if len(nmea_buf) > 4096:      # guard against unbounded growth
                del nmea_buf[:-256]

    except KeyboardInterrupt:
        print("\n[i] Stopped.")
    finally:
        ser.close()
        if log_file:
            log_file.close()


if __name__ == "__main__":
    main()
