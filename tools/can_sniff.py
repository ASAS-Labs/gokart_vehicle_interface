#!/usr/bin/env python3
"""
Listen-only CAN sniffer for the gokart bus.

Answers the two things we don't know yet:
  1. what bitrate the bus runs at
  2. which CAN device ID the SPARK MAX is using

Everything here runs the adapter in SILENT (listen-only) mode, so it never
transmits, never ACKs, and cannot disturb the bus or the motor controller.

Usage
-----
    ./can_sniff.py --scan                 # sweep bitrates, report which one works
    ./can_sniff.py --bitrate 1000000      # dump frames at a known bitrate
    ./can_sniff.py --bitrate 1000000 --decode   # ...and decode FRC/SPARK MAX
    ./can_sniff.py --bitrate 1000000 --raw      # no decoding, just bytes
"""

from __future__ import annotations

import argparse
import collections
import struct
import sys
import time

from usbcan import (
    CAN_BITRATE,
    FRAME_EXTENDED,
    MODE_SILENT,
    CanFrame,
    UsbCanA,
)

# --- FRC CAN identifier layout -------------------------------------------
# 29-bit extended ID:
#   [28:24] device type   [23:16] manufacturer
#   [15:10] API class     [9:6] API index      [5:0] device ID

DEVICE_TYPE = {
    0: "Broadcast", 1: "Robot Controller", 2: "Motor Controller", 3: "Relay",
    4: "Gyro", 5: "Accelerometer", 6: "Ultrasonic", 7: "Gear Tooth Sensor",
    8: "Power Distribution", 9: "Pneumatics", 10: "Miscellaneous",
    11: "IO Breakout", 31: "Firmware Update",
}

MANUFACTURER = {
    0: "Broadcast", 1: "NI", 2: "Luminary Micro", 3: "DEKA",
    4: "CTR Electronics", 5: "REV Robotics", 6: "Grapple", 7: "MindSensors",
    8: "Team Use", 9: "Kauai Labs", 10: "Copperforge",
    11: "Playing With Fusion", 12: "Studica", 13: "The Thrifty Bot",
    14: "Redux Robotics", 15: "AndyMark", 16: "Vivid Hosting",
}

# SPARK MAX periodic status frames per REV's published docs.
# NOTE: this gokart's SPARK MAX does NOT emit these. See SPARK_OBSERVED below.
SPARK_STATUS = {
    0x060: "Status 0  (applied output, faults)",
    0x061: "Status 1  (velocity, temp, voltage, current)",
    0x062: "Status 2  (position)",
    0x063: "Status 3  (analog sensor)",
    0x064: "Status 4  (alternate encoder)",
    0x065: "Status 5  (duty cycle encoder pos)",
    0x066: "Status 6  (duty cycle encoder vel)",
    0x067: "Status 7  (IAccum)",
}

# What this vehicle's SPARK MAX actually puts on the bus (measured 2026-07-30).
# The API ids do not match the published table above, so the layouts below were
# derived empirically: the motor was driven by the ESP32 over a known duty-cycle
# command and each candidate field correlated against it.
#
#   0x2E0 @ 50 Hz - confirmed: applied output tracks commanded duty to ~1%,
#                   voltage sags 13.07 -> 12.4 V under load, current 0 -> 19 A.
#   0x2E1 @  4 Hz - static. Payload 00 00 00 08 00 40 00 00; as u16 pairs that
#                   is 0 / 2048 / 16384 / 0 - powers of two, so probably config
#                   (limits?), not telemetry. Unconfirmed.
#   0x2F0 @  1 Hz - static float32 2760.89, unchanged across separate captures
#                   minutes apart. Unconfirmed.
#
# No velocity and no position field has been found anywhere on this bus, even
# with the motor confirmed spinning at up to 19 A. See README "Bus facts".
SPARK_OBSERVED = {
    0x2E0: "applied output, bus voltage, output current, temperature",
    0x2E1: "static, probably config (unconfirmed)",
    0x2F0: "static float32 (unconfirmed)",
}

# Frames the ESP32 puts on the bus to drive the controller.
FRC_HEARTBEAT_API = 0x061        # from device_type=1 (Robot Controller), mfr=1 (NI)
SPARK_DUTY_CYCLE_API = 0x002     # float32 setpoint, -1.0 .. +1.0


def decode_frc_id(can_id: int) -> dict:
    return {
        "device_type": (can_id >> 24) & 0x1F,
        "manufacturer": (can_id >> 16) & 0xFF,
        "api_class": (can_id >> 10) & 0x3F,
        "api_index": (can_id >> 6) & 0x0F,
        "device_id": can_id & 0x3F,
        "api_id": (can_id >> 6) & 0x3FF,
    }


def looks_like_frc(can_id: int) -> bool:
    """True if the ID plausibly belongs to an FRC-protocol device."""
    f = decode_frc_id(can_id)
    return f["device_type"] in DEVICE_TYPE and f["manufacturer"] in MANUFACTURER


def decode_spark(frame: CanFrame) -> str | None:
    """Decode a SPARK MAX periodic status payload.

    Field layouts are per REV's published status-frame documentation. Treat the
    voltage/current scaling as provisional until checked against the REV
    Hardware Client - velocity and position are the well-documented ones.
    """
    f = decode_frc_id(frame.can_id)
    d = frame.data
    api = f["api_id"]

    # --- ESP32 -> bus ----------------------------------------------------
    # Robot controller heartbeat. Without this the SPARK MAX stays disabled
    # and publishes almost nothing, which is exactly what we saw before the
    # ESP32 was connected.
    if f["device_type"] == 1 and api == FRC_HEARTBEAT_API:
        return "ROBOT HEARTBEAT (enables motor controllers)"

    if f["manufacturer"] != 5 or f["device_type"] != 2:
        return None

    if api == SPARK_DUTY_CYCLE_API and len(d) >= 4:
        return f"CMD duty cycle = {struct.unpack('<f', d[0:4])[0]:+.3f}"

    # --- measured periodic status ----------------------------------------
    if api == 0x2E0 and len(d) >= 7:
        applied = struct.unpack("<h", d[0:2])[0] / 4096.0
        raw = d[2] | (d[3] << 8) | (d[4] << 16)
        volts = (raw & 0xFFF) / 128.0
        amps = ((raw >> 12) & 0xFFF) / 32.0
        state = "ENABLED" if d[6] & 0x20 else "disabled"
        return (f"applied={applied:+.3f}  vbus={volts:5.2f}V  "
                f"current={amps:6.2f}A  temp={d[5]:3d}C  {state}")

    if api in SPARK_OBSERVED:
        return SPARK_OBSERVED[api]

    # --- REV's published layouts (not emitted by this unit) --------------
    if api == 0x061 and len(d) >= 8:
        rpm = struct.unpack("<f", d[0:4])[0]
        temp_c = d[4]
        raw = int.from_bytes(d[5:8], "little")
        voltage = (raw & 0xFFF) / 128.0
        current = ((raw >> 12) & 0xFFF) / 32.0
        return (f"velocity={rpm:9.2f} RPM  temp={temp_c:3d}C  "
                f"vbus={voltage:5.2f}V  current={current:6.2f}A")

    if api == 0x062 and len(d) >= 4:
        rot = struct.unpack("<f", d[0:4])[0]
        return f"position={rot:12.4f} rotations"

    if api == 0x060 and len(d) >= 8:
        applied = struct.unpack("<h", d[0:2])[0] / 32767.0
        return f"applied_output={applied:+.3f}"

    return SPARK_STATUS.get(api)


# --- bitrate scan ---------------------------------------------------------

def score_bitrate(port: str, bitrate: int, dwell: float) -> tuple[int, int, list[CanFrame]]:
    """Listen at one bitrate. Returns (total frames, plausible FRC frames, sample)."""
    try:
        with UsbCanA(port) as bus:
            bus.configure(
                bitrate=bitrate,
                frame_format=FRAME_EXTENDED,
                mode=MODE_SILENT,
            )
            frames: list[CanFrame] = []
            end = time.time() + dwell
            while time.time() < end:
                frames.extend(bus.read(timeout=0.3))
            frc = sum(1 for f in frames if f.extended and looks_like_frc(f.can_id))
            return len(frames), frc, frames[:5]
    except Exception as e:  # noqa: BLE001 - report and keep scanning
        print(f"    error at {bitrate}: {e}", file=sys.stderr)
        return 0, 0, []


def cmd_scan(args) -> int:
    order = [1_000_000, 500_000, 250_000, 125_000, 800_000, 100_000, 50_000, 20_000]
    print(f"Scanning for bus activity on {args.port} (listen-only, {args.dwell}s each)\n")
    print(f"  {'bitrate':>9}  {'frames':>7}  {'FRC-like':>9}   verdict")
    print(f"  {'-'*9}  {'-'*7}  {'-'*9}   {'-'*30}")

    results = []
    for br in order:
        total, frc, sample = score_bitrate(args.port, br, args.dwell)
        if total == 0:
            verdict = "silent"
        elif frc == 0:
            verdict = "traffic, but not FRC-shaped"
        elif frc >= total * 0.8:
            verdict = "*** LIKELY ***"
        else:
            verdict = "partial - probably wrong rate"
        print(f"  {br:>9}  {total:>7}  {frc:>9}   {verdict}")
        results.append((frc, total, br, sample))

    results.sort(reverse=True)
    best_frc, best_total, best_br, sample = results[0]

    print()
    if best_frc == 0:
        print("No FRC-shaped traffic found at any bitrate.")
        print("Things to check:")
        print("  - is the SPARK MAX powered?")
        print("  - CANH/CANL not swapped?")
        print("  - 120 ohm termination present at both ends of the bus?")
        print("  - adapter's own CAN wiring seated?")
        return 1

    print(f"Best match: {best_br} bps  ({best_frc}/{best_total} frames look like FRC)")
    print("\nSample frames:")
    for fr in sample:
        f = decode_frc_id(fr.can_id)
        print(f"  {fr}")
        print(f"      device_type={DEVICE_TYPE.get(f['device_type'], '?')}  "
              f"mfr={MANUFACTURER.get(f['manufacturer'], '?')}  "
              f"api=0x{f['api_id']:03X}  device_id={f['device_id']}")
    print(f"\nNext:  ./can_sniff.py --bitrate {best_br} --decode")
    return 0


# --- live dump ------------------------------------------------------------

def cmd_dump(args) -> int:
    seen: dict[int, int] = collections.defaultdict(int)
    devices: set[tuple[int, int, int]] = set()
    mode_name = "SILENT (listen-only)" if not args.active else "NORMAL (will ACK!)"
    print(f"Listening on {args.port} @ {args.bitrate} bps, mode={mode_name}")
    print("Ctrl+C to stop.\n")

    from usbcan import MODE_NORMAL
    started = time.time()
    count = 0

    try:
        with UsbCanA(args.port) as bus:
            bus.configure(
                bitrate=args.bitrate,
                frame_format=FRAME_EXTENDED,
                mode=MODE_NORMAL if args.active else MODE_SILENT,
            )
            while True:
                for fr in bus.read(timeout=0.5):
                    count += 1
                    seen[fr.can_id] += 1

                    if args.raw or not fr.extended:
                        print(f"[{time.time()-started:8.3f}] {fr}")
                        continue

                    f = decode_frc_id(fr.can_id)
                    devices.add((f["device_type"], f["manufacturer"], f["device_id"]))

                    line = f"[{time.time()-started:8.3f}] {fr}"
                    if args.decode:
                        info = decode_spark(fr)
                        if info:
                            line += f"\n{'':22}-> id={f['device_id']} {info}"
                        else:
                            line += (f"\n{'':22}-> type={DEVICE_TYPE.get(f['device_type'],'?')} "
                                     f"mfr={MANUFACTURER.get(f['manufacturer'],'?')} "
                                     f"api=0x{f['api_id']:03X} id={f['device_id']}")
                    print(line)
    except KeyboardInterrupt:
        pass

    elapsed = time.time() - started
    print(f"\n--- {count} frames in {elapsed:.1f}s ({count/max(elapsed,1e-9):.1f}/s) ---")
    if seen:
        print("\nUnique CAN IDs:")
        for cid, n in sorted(seen.items(), key=lambda kv: -kv[1]):
            f = decode_frc_id(cid)
            print(f"  0x{cid:08X}  n={n:<6}  api=0x{f['api_id']:03X}  "
                  f"device_id={f['device_id']}  "
                  f"{SPARK_STATUS.get(f['api_id'], '')}")
    if devices:
        print("\nDevices on the bus:")
        for dt, mfr, did in sorted(devices):
            print(f"  device_id={did:<3} {DEVICE_TYPE.get(dt,'?')} / {MANUFACTURER.get(mfr,'?')}")
        print("\n^ 'device_id' is the number to put in the ROS node config.")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--scan", action="store_true", help="sweep bitrates to find the bus rate")
    p.add_argument("--bitrate", type=int, default=None, choices=sorted(CAN_BITRATE))
    p.add_argument("--decode", action="store_true", help="decode FRC / SPARK MAX payloads")
    p.add_argument("--raw", action="store_true", help="no decoding, raw frames only")
    p.add_argument("--dwell", type=float, default=2.0, help="seconds per bitrate when scanning")
    p.add_argument("--active", action="store_true",
                   help="NORMAL mode instead of listen-only. This ACKs frames and "
                        "affects the bus. Do not use for sniffing.")
    args = p.parse_args()

    if args.scan:
        return cmd_scan(args)
    if args.bitrate:
        return cmd_dump(args)
    p.print_help()
    print("\nStart with:  ./can_sniff.py --scan")
    return 1


if __name__ == "__main__":
    sys.exit(main())
