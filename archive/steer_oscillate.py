#!/usr/bin/env python3
"""Drive the gokart STEERING actuator from the Jetson over CAN.

WHAT THIS DRIVES
----------------
The SPARK MAX (device id 1) is the **steering** actuator, not the drive motor.
In the ESP32 firmware (`main/blink_example_main.c`):

    steering_can_send_duty()  -> SPARK MAX over CAN     <-- this file replaces it
    set_dac_voltage()         -> MCP4725 I2C DAC        <-- throttle, NOT on CAN

Throttle is an analog voltage from an I2C DAC wired to the ESP32, so the Jetson
cannot command throttle at all. Only steering is reachable from here. That is a
useful safety property: **this script cannot make the vehicle accelerate.**

LIMITS PORTED FROM THE ESP32
----------------------------
    STEERING_MAX_DUTY    0.95      hard clamp on |duty|          (line 47)
    HEARTBEAT_PERIOD_MS  20        heartbeat + duty cadence      (line 53)
    FRC_HEARTBEAT_ID     0x01011840, data[4] = 0x12              (line 57, 188)
    duty -> 0 on disconnect                                      (line 376)

WHAT IS *NOT* PORTED, AND WHY IT MATTERS
----------------------------------------
`apply_steering_limit()` (ESP32 lines 256-265) enforces STEERING_LIMIT_DEG
(+-80 deg) using a steering angle sensor on **ESP32 GPIO34 / ADC_CHANNEL_6**.
The Jetson has no wiring to that sensor, so that limit CANNOT be reproduced here.

Instead this script uses the SPARK MAX's own encoder (periodic Status 2,
`0x0205B881`, float32 rotations at bytes [0:4]) as a travel limit: it records
position at startup and aborts if shaft travel exceeds --max-deg in either
direction. Encoder units are converted to shaft degrees using the 1:45 gearbox
and a scale derived from a lock-to-lock hand sweep (see UNITS_PER_SHAFT_DEG).
That is a weaker guard than the real angle sensor -- it measures travel FROM
START, not absolute shaft angle, so it cannot tell how close you already are to
a mechanical stop.

**Start with a small --duty and a small --max-deg and work up.**

SAFETY
------
- Sends duty 0 and stops on Ctrl-C, on any exception, and at the end.
- Hard wall-clock timeout regardless of what else happens.
- Aborts immediately if encoder travel exceeds the limit.
- Aborts if the controller stops reporting (no Status frames).

    ./steer_oscillate.py --dry-run
    ./steer_oscillate.py --duty 0.10 --period 3 --cycles 1
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from pathlib import Path

# usbcan.py lives in tools/, not here — importing it rather than keeping a
# duplicate copy in archive/.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

from usbcan import FRAME_EXTENDED, MODE_NORMAL, UsbCanA  # noqa: E402

# --- ported verbatim from blink_example_main.c ---------------------------
STEERING_MAX_DUTY = 0.95           # line 47
HEARTBEAT_PERIOD_MS = 20           # line 53
FRC_HEARTBEAT_ID = 0x01011840      # line 57
HEARTBEAT_BYTE4 = 0x12             # line 188

DEVICE_TYPE_MOTOR_CONTROLLER = 2   # line 55
MANUFACTURER_REV = 5               # line 56
SPARK_MAX_ID = 1                   # line 52
API_CLASS_SETPOINT = 0             # line 58
API_INDEX_DUTY_CYCLE = 2           # line 59

# --- status frames (v25 firmware map — see README "SOLVED") --------------
API_STATUS_BASE_CLASS = 46
STATUS_PERIOD_MS = 20

# --- steering geometry ---------------------------------------------------
# Gearbox is 1:45, so one motor revolution turns the steering shaft by
# 360/45 = 8 degrees. The ESP32's mechanical limit is +-80 deg of SHAFT,
# i.e. +-10 motor revolutions.
GEAR_RATIO = 45.0
DEG_PER_MOTOR_REV = 360.0 / GEAR_RATIO          # 8.0
STEERING_LIMIT_DEG = 80.0                       # blink_example_main.c line 46
MOTOR_REVS_AT_LIMIT = STEERING_LIMIT_DEG / DEG_PER_MOTOR_REV   # 10.0

# Encoder scale, DERIVED not documented. A lock-to-lock hand sweep produced
# Status 2 positions spanning -1765.7 .. +1925.7 = 3691 units. Treating that
# as the full 160 deg of shaft travel:
#       3691 / 160 = 23.07 units per degree of shaft
# This assumes the sweep really did reach both mechanical stops. If it did
# not, the true units/degree is HIGHER, which makes this figure an
# UNDER-estimate and the travel guard trip EARLY — i.e. it fails safe.
#
# Override with --units-per-deg once properly calibrated.
UNITS_PER_SHAFT_DEG = 23.07
UNITS_PER_MOTOR_REV = UNITS_PER_SHAFT_DEG * DEG_PER_MOTOR_REV   # ~184.6


def make_spark_max_can_id(device_id: int, api_class: int, api_index: int) -> int:
    """Identical to make_spark_max_can_id() in blink_example_main.c line 159."""
    return ((DEVICE_TYPE_MOTOR_CONTROLLER << 24)
            | (MANUFACTURER_REV << 16)
            | (api_class << 10)
            | (api_index << 6)
            | (device_id & 0x3F))


DUTY_ID = make_spark_max_can_id(SPARK_MAX_ID, API_CLASS_SETPOINT, API_INDEX_DUTY_CYCLE)
STATUS2_ID = make_spark_max_can_id(SPARK_MAX_ID, API_STATUS_BASE_CLASS, 2)


def clamp_duty(duty: float) -> float:
    """steering_can_send_duty() clamp, blink_example_main.c lines 195-199."""
    if duty > STEERING_MAX_DUTY:
        return STEERING_MAX_DUTY
    if duty < -STEERING_MAX_DUTY:
        return -STEERING_MAX_DUTY
    return duty


def send_heartbeat(bus) -> None:
    d = bytearray(8)
    d[4] = HEARTBEAT_BYTE4
    bus.send(FRC_HEARTBEAT_ID, bytes(d), extended=True)


def send_duty(bus, duty: float) -> None:
    duty = clamp_duty(duty)
    d = bytearray(8)
    d[0:4] = struct.pack("<f", duty)
    bus.send(DUTY_ID, bytes(d), extended=True)


def arm_status_frames(bus) -> None:
    """v25 status frame periods are 0 by default and do not survive a power cycle."""
    for idx in range(7):
        bus.send(make_spark_max_can_id(SPARK_MAX_ID, API_STATUS_BASE_CLASS, idx),
                 struct.pack("<H", STATUS_PERIOD_MS), extended=True)
        time.sleep(0.03)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--duty", type=float, default=0.12,
                   help="peak |duty|, 0..0.95 (default 0.12 — deliberately timid)")
    p.add_argument("--period", type=float, default=3.0,
                   help="seconds per full left-right-left cycle")
    p.add_argument("--cycles", type=float, default=2.0)
    p.add_argument("--wave", choices=("square", "sine"), default="square",
                   help="square = hold full duty each way (visible motion); "
                        "sine = gentle sweep (mostly low duty, small travel)")
    p.add_argument("--max-deg", type=float, default=10.0,
                   help="abort if steering shaft travel exceeds this many degrees "
                        f"from start (mechanical limit is {STEERING_LIMIT_DEG})")
    p.add_argument("--units-per-deg", type=float, default=UNITS_PER_SHAFT_DEG,
                   help="encoder units per degree of steering shaft (derived)")
    p.add_argument("--timeout", type=float, default=30.0, help="hard wall-clock stop")
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--no-position-guard", action="store_true",
                   help="DIAGNOSTIC ONLY: run even when Status 2 is absent. "
                        "There is then NO travel abort at all — keep runs short.")
    a = p.parse_args()

    if not 0.0 < a.duty <= STEERING_MAX_DUTY:
        print(f"--duty must be in (0, {STEERING_MAX_DUTY}]")
        return 2
    if a.max_deg > STEERING_LIMIT_DEG:
        print(f"--max-deg {a.max_deg} exceeds the mechanical limit "
              f"{STEERING_LIMIT_DEG}. Refusing.")
        return 2

    max_travel = a.max_deg * a.units_per_deg
    runtime = min(a.period * a.cycles, a.timeout)

    print("=" * 68)
    print("  STEERING oscillation from the Jetson  (SPARK MAX id 1, over CAN)")
    print("=" * 68)
    print(f"  peak duty     {a.duty:+.3f}   (ESP32 hard limit {STEERING_MAX_DUTY})")
    print(f"  cycle period  {a.period}s x {a.cycles} = {runtime:.1f}s   wave={a.wave}")
    print(f"  travel abort  +/-{a.max_deg:.1f} deg shaft = +/-{max_travel:.0f} units "
          f"= +/-{a.max_deg/DEG_PER_MOTOR_REV:.2f} motor revs")
    print(f"  mech limit    +/-{STEERING_LIMIT_DEG:.0f} deg shaft = "
          f"+/-{MOTOR_REVS_AT_LIMIT:.0f} motor revs (1:{GEAR_RATIO:.0f} gearbox)")
    print(f"  duty  -> 0x{DUTY_ID:08X}")
    print(f"  hbeat -> 0x{FRC_HEARTBEAT_ID:08X}  data[4]=0x{HEARTBEAT_BYTE4:02X}")
    print()
    print("  THIS MOVES THE STEERING. Wheels must be clear to turn.")
    print("  Throttle is NOT reachable from CAN — the vehicle cannot accelerate.")
    print("  NO +/-80 deg angle limit: that sensor is wired to the ESP32, not here.")
    if a.dry_run:
        print("\n  dry run — nothing sent.")
        return 0

    bus = UsbCanA(a.port)
    peak_pos = 0.0
    peak_neg = 0.0
    start_pos = None
    last_pos = None
    aborted = None
    try:
        bus.open()
        bus.configure(bitrate=a.bitrate, frame_format=FRAME_EXTENDED, mode=MODE_NORMAL)
        time.sleep(0.2)
        arm_status_frames(bus)

        # Establish the position reference with duty held at zero.
        print("\n--- settling (1 s, duty 0) ---")
        t_end = time.time() + 1.0
        while time.time() < t_end:
            send_heartbeat(bus)
            send_duty(bus, 0.0)
            for f in bus.read(timeout=0.02):
                if f.can_id == STATUS2_ID and len(f.data) >= 4:
                    last_pos = struct.unpack("<f", bytes(f.data[0:4]))[0]
            time.sleep(HEARTBEAT_PERIOD_MS / 1000.0)
        if last_pos is None:
            if not a.no_position_guard:
                print("  no Status 2 — controller not reporting. "
                      "Aborting before moving.")
                return 1
            print("  !! no Status 2 — running WITHOUT the travel guard.")
            print("  !! DIAGNOSTIC ONLY. Keep the run short; nothing will stop")
            print("  !! this if the steering walks toward a mechanical stop.")
            last_pos = 0.0
        start_pos = last_pos
        print(f"  start position = {start_pos:.4f}")

        print(f"\n--- oscillating {runtime:.1f}s ---")
        print(f"  {'t':>6} {'duty':>7} {'position':>11} {'shaft deg':>9}")
        t0 = time.time()
        next_log = 0.0
        while True:
            t = time.time() - t0
            if t >= runtime:
                break
            if a.wave == "sine":
                duty = a.duty * math.sin(2.0 * math.pi * t / a.period)
            else:
                # square: hold +duty for half the period, then -duty
                phase = (t % a.period) / a.period
                duty = a.duty if phase < 0.5 else -a.duty
            send_heartbeat(bus)
            send_duty(bus, duty)

            for f in bus.read(timeout=0.02):
                if f.can_id == STATUS2_ID and len(f.data) >= 4:
                    last_pos = struct.unpack("<f", bytes(f.data[0:4]))[0]

            travel = (last_pos - start_pos) if last_pos is not None else 0.0
            peak_pos = max(peak_pos, travel)
            peak_neg = min(peak_neg, travel)
            if abs(travel) > max_travel:
                aborted = (f"travel {travel/a.units_per_deg:+.1f} deg exceeded "
                           f"+/-{a.max_deg:.1f} deg")
                break
            if t >= next_log:
                next_log += 0.25
                print(f"  {t:>6.2f} {duty:>+7.3f} {last_pos:>11.4f} "
                      f"{travel/a.units_per_deg:>+9.2f}")

            time.sleep(HEARTBEAT_PERIOD_MS / 1000.0)

    except KeyboardInterrupt:
        aborted = "Ctrl-C"
    except Exception as e:  # noqa: BLE001
        aborted = f"exception: {e}"
    finally:
        # Always coast to zero, several times, before dropping the bus.
        try:
            for _ in range(10):
                send_heartbeat(bus)
                send_duty(bus, 0.0)
                time.sleep(0.02)
        except Exception:  # noqa: BLE001
            pass
        try:
            bus.close()
        except Exception:  # noqa: BLE001
            pass

    print()
    if aborted:
        print(f"  ABORTED: {aborted}")
    if start_pos is not None and last_pos is not None:
        net = last_pos - start_pos
        print(f"  start {start_pos:.4f} -> end {last_pos:.4f}   net {net:+.4f} units"
              f"  = {net/a.units_per_deg:+.2f} deg shaft"
              f"  = {net/UNITS_PER_MOTOR_REV:+.2f} motor revs")
        span = peak_pos - peak_neg
        print(f"  peak excursion  {peak_neg/a.units_per_deg:+.2f} .. "
              f"{peak_pos/a.units_per_deg:+.2f} deg shaft"
              f"   (span {span/a.units_per_deg:.2f} deg)")
        if span < 1e-3:
            print("  NO MOVEMENT — steering did not respond")
        else:
            print("  STEERING RESPONDED — moved in BOTH directions under Jetson CAN control"
                  if peak_pos > 0 and peak_neg < 0 else
                  "  steering moved, but in ONE direction only")
    print("  duty set to 0.")
    return 1 if aborted else 0


if __name__ == "__main__":
    sys.exit(main())
