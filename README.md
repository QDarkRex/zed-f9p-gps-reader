# u-blox ZED-F9P GPS Reader (CH340 USB-TTL)

Reads live GPS data from a **u-blox ZED-F9P-02B-00** connected to the PC through a
**CH340 USB-to-TTL** adapter (RX/TX serial), parses the NMEA output and prints a
live position fix.

## Wiring

| CH340 (USB-TTL) | ZED-F9P (UART1) |
|-----------------|-----------------|
| TX              | RX              |
| RX              | TX              |
| GND             | GND             |
| 3V3             | VCC (3.3 V)     |

> **Important:** the ZED-F9P is a **3.3 V** device. Make sure the CH340 jumper is
> set to **3.3 V**, not 5 V, or you may damage the module. TX/RX are crossed
> (adapter TX → module RX, adapter RX → module TX).

## Setup

1. Install the **CH340 driver** (if Windows doesn't detect it automatically) —
   the module then shows up as a `COMx` port in Device Manager.
2. Install the Python dependency:

   ```powershell
   pip install -r requirements.txt
   ```

## Usage

```powershell
# Auto-detect the CH340 port, default 38400 baud (F9P UART1 default)
python read_gps.py

# List all serial ports first
python read_gps.py --list

# Force a specific port / baud
python read_gps.py --port COM5 --baud 38400

# Show the raw NMEA sentences as they arrive
python read_gps.py --raw

# Log every fix to a CSV file
python read_gps.py --log track.csv
```

Press **Ctrl+C** to stop.

## Output

```
u-blox ZED-F9P  |  COM5  |  16:04:12
------------------------------------------------
UTC        : 2026-07-01 09:04:12
Position   : -6.9174500, 107.6191300
Altitude   : 715.3 m
Fix        : RTK fixed   Sats: 24   HDOP: 0.6
Speed      : 0.0 km/h
------------------------------------------------
```

## Protocols

The script understands **both** protocols the F9P can output and auto-detects
whichever is on the wire:

- **NMEA-0183** text (GGA, RMC, GSA, VTG) — the factory default.
- **UBX binary** `NAV-PVT` — what **u-center / u-center 2 usually leaves enabled**.
  This one message carries position, altitude, fix type, RTK status, speed,
  heading and horizontal accuracy.

So if u-center shows data but a plain NMEA reader shows nothing, the port is
emitting UBX — this script reads it directly, no reconfiguration needed. Only
`pyserial` is required.

## Notes

- If the F9P was set to a non-default baud in u-center (e.g. **460800**), pass it:
  `python read_gps.py --baud 460800 --no-autobaud`.
- Only **one** program can hold the COM port — **disconnect u-center** before
  running this script (and vice-versa).
- If nothing appears, the script auto-probes common baud rates
  (38400, 9600, 115200, …). Disable with `--no-autobaud`.
- Default UART1 baud from the factory is **38400**. If you changed it in
  u-center, pass the matching `--baud`.
- The `Fix` field shows `RTK fixed` / `RTK float` when the F9P is receiving RTCM
  corrections; otherwise `GPS (SPS)` for a standard fix.
```
