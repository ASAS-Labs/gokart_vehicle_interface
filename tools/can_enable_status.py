#!/usr/bin/env python3
"""Ask the SPARK MAX to emit its velocity/position status frames.

Background
----------
REV's official CAN spec and the Arduino reference sketch (Chief Delphi
"Non-FRC Spark Max CAN Control") both target SPARK MAX firmware **v24 and
below**, where the periodic status frames live at API class 6:

    Status 0  0x2051800   applied output (int16 / 32764), faults
    Status 1  0x2051840   velocity, float32 LE, RPM
    Status 2  0x2051880   position, float32 LE, rotations

Sending 2 bytes (uint16 LE, milliseconds) to one of those IDs sets that
frame's period -- that is `set_status_frame_period()` in the sketch.

**Firmware v25+ changed all the frame ID constants.** This vehicle's controller
emits API class 46/47 instead of 6, and its applied-output scale is /4096 rather
than /32764 -- so both the IDs and at least one payload layout differ.

This tool sends period-set requests to the class-6 IDs *and* to the class-46
equivalents, then listens to see which (if any) produce new traffic.

Writing a frame period only changes telemetry rate. No setpoint, enable, or
heartbeat frame is sent, so the motor cannot move.

    ./can_enable_status.py --dry-run     # show what would be sent
    ./can_enable_status.py               # send, then listen
"""

from __future__ import annotations

import argparse
import collections
import struct
import sys
import time

from usbcan import FRAME_EXTENDED, MODE_NORMAL, MODE_SILENT, UsbCanA

DEV_TYPE = 2
MFR_REV = 5


def can_id(api10: int, device_id: int) -> int:
    return (DEV_TYPE << 24) | (MFR_REV << 16) | (api10 << 6) | (device_id & 0x3F)


def api(cls: int, idx: int) -> int:
    return (cls << 4) | idx


# (label, api class, api index)
TARGETS = [
    ("v24 Status 0  (applied output)", 6, 0),
    ("v24 Status 1  (velocity)", 6, 1),
    ("v24 Status 2  (position)", 6, 2),
    ("v25? Status 0 (observed live)", 46, 0),
    ("v25? Status 1 (observed live)", 46, 1),
    ("v25? Status 2 (never seen)", 46, 2),
    ("v25? Status 3", 46, 3),
    ("v25? class47 idx0 (observed)", 47, 0),
    ("v25? class47 idx1", 47, 1),
]


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--device-id", type=int, default=1)
    p.add_argument("--period-ms", type=int, default=20)
    p.add_argument("--listen", type=float, default=6.0)
    p.add_argument("--dry-run", action="store_true")
    a = p.parse_args()

    payload = struct.pack("<H", a.period_ms)

    print("=" * 66)
    print("  SPARK MAX - request velocity/position status frames")
    print("=" * 66)
    print(f"  device id {a.device_id}   period {a.period_ms} ms   payload "
          f"{' '.join(f'{b:02X}' for b in payload)}")
    print("  Only frame PERIODS are written. No setpoint/enable is sent;")
    print("  the motor cannot move as a result of this.\n")

    print(f"  {'target':<34} {'api':>6}  {'can id':>12}")
    for label, cls, idx in TARGETS:
        a10 = api(cls, idx)
        print(f"  {label:<34} 0x{a10:03X}  0x{can_id(a10, a.device_id):08X}")

    if a.dry_run:
        print("\n  dry run - nothing sent.")
        return 0

    # Baseline: what is on the bus before we ask for anything?
    print(f"\n--- baseline ({a.listen:.0f}s, listen-only) ---")
    before = collections.Counter()
    with UsbCanA(a.port) as bus:
        bus.configure(bitrate=a.bitrate, frame_format=FRAME_EXTENDED, mode=MODE_SILENT)
        end = time.time() + a.listen
        while time.time() < end:
            for f in bus.read(timeout=0.2):
                before[f.can_id] += 1
    for cid, n in sorted(before.items()):
        print(f"  0x{cid:08X}  n={n}")
    if not before:
        print("  (silent - is the SPARK MAX powered?)")

    # Request the frames.
    print("\n--- sending period-set requests ---")
    with UsbCanA(a.port) as bus:
        bus.configure(bitrate=a.bitrate, frame_format=FRAME_EXTENDED, mode=MODE_NORMAL)
        time.sleep(0.2)
        for label, cls, idx in TARGETS:
            cid = can_id(api(cls, idx), a.device_id)
            bus.send(cid, payload, extended=True)
            print(f"  -> 0x{cid:08X}  {label}")
            time.sleep(0.05)

        print(f"\n--- listening again ({a.listen:.0f}s) ---")
        after = collections.Counter()
        end = time.time() + a.listen
        while time.time() < end:
            for f in bus.read(timeout=0.2):
                after[f.can_id] += 1

    for cid, n in sorted(after.items()):
        tag = "  <-- NEW" if cid not in before else ""
        print(f"  0x{cid:08X}  n={n}{tag}")

    new = set(after) - set(before)
    print()
    if new:
        print(f"  {len(new)} NEW frame id(s) appeared:")
        for cid in sorted(new):
            a10 = (cid >> 6) & 0x3FF
            print(f"    0x{cid:08X}  api=0x{a10:03X} "
                  f"(class {a10 >> 4}, index {a10 & 0xF})")
        print("\n  Decode a 4-byte float32 LE from bytes[0:4] of each and spin the")
        print("  motor - velocity is RPM, position is rotations.")
    else:
        print("  No new frame ids. The v25 firmware does not expose these frames")
        print("  at either the v24 or the guessed class-46 addresses.")
        print("  -> downgrade to firmware v24 or below (REV Hardware Client).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
