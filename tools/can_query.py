#!/usr/bin/env python3
"""Interrogate a SPARK MAX over raw CAN — read-only queries.

Implements the request/response commands from REV's official
"SW SPARK Motor Controllers CAN Protocol Definitions EXTERNAL" spec, which is
NOT published on docs.revrobotics.com. Source:
https://drive.google.com/drive/folders/1NHbtK66bta3y3E9ZzLP2e2HECjd-sEGd
(from the Chief Delphi thread "Non-FRC Spark Max CAN Control", J. Amador)

CAN ID = (deviceType << 24) | (mfr << 16) | (apiClass << 10) | (apiIndex << 6) | devId
       = (2 << 24) | (5 << 16) | (api10 << 6) | devId      for a REV motor controller

Commands used here:

  Firmware Version   API class 9,  index 8  -> api 0x098, base extId 0x2052600
                     0-byte request. Responds with 6 bytes:
                       [0:4] firmware version, [4] is-debug, [5] HW rev ASCII

  Parameter Access   API class 48, index 0  -> api 0x300, base extId 0x205C000
                     "This API is or'd with the parameter ID."  So
                       api = 0x300 | paramId
                     Send 0 data bytes to READ; response carries value + type.

Both are reads. Neither commands the motor. `--set-status-periods` is the only
write and it only adjusts telemetry frame rates — it cannot produce motion.

    ./can_query.py                 # firmware version + key parameters
    ./can_query.py --param 4       # read one parameter by id
"""

from __future__ import annotations

import argparse
import struct
import sys
import time

from usbcan import FRAME_EXTENDED, MODE_NORMAL, UsbCanA

DEVICE_TYPE_MOTOR_CONTROLLER = 2
MANUFACTURER_REV = 5

API_FIRMWARE_VERSION = 0x098          # class 9,  index 8
API_PARAMETER_ACCESS = 0x300          # class 48, index 0 (or'd with param id)

# Verbatim from "SW SPARK Motor Controllers CAN Protocol Definitions EXTERNAL -
# Parameters" (id, name, default, note).
PARAMS = {
    0:   ("kCanID", "uint, default 0 — EEPROM, preserved on update"),
    1:   ("kInputMode", "READ ONLY — autodetected by firmware"),
    2:   ("kMotorType", "default BRUSHLESS(1); 0=Brushed"),
    4:   ("kSensorType", "default HALL_EFFECT(1); 0=NoSensor 2=Encoder"),
    6:   ("kIdleMode", "default IDLE_COAST(0)"),
    10:  ("kPolePairs", "default 7 — NEO; wrong value breaks speed calc"),
    47:  ("kSerialNumberLow", "READ ONLY — low 32 of 96-bit serial"),
    48:  ("kSerialNumberMid", "READ ONLY — mid 32 of 96-bit serial"),
    49:  ("kSerialNumberHigh", "READ ONLY — high 32 of 96-bit serial"),
    69:  ("kEncoderCountsPerRev", "default 4096 (= 4 x CPR)"),
    70:  ("kEncoderAverageDepth", "default 64, range 1-64"),
    71:  ("kEncoderSampleDelta", "default 200, per 500us, range 1-255"),
    136: ("kHallSensorSampleRate", "default 0.03125 s — hall velocity decode"),
    137: ("kHallSensorAverageDepth", "default 3 — hall velocity decode"),
    138: ("kNumParameters", "READ ONLY — 136 in the documented build; "
                            "differs per firmware, so a useful fingerprint"),
}

# Response layout, established empirically against this controller:
#   [0:4] value, little endian
#   [4]   type      0 = parameter not available (value reads 0xFFFFFFFF)
#                   2 = integer
#                   3 = float32
#   [5]   status    0 = OK
# The spec does not publish this enum; it was derived by checking known values
# (kCanID=1, kPolePairs=7, kHallSensorSampleRate=0x3EA00000 float).
TYPE_UNAVAILABLE = 0
TYPE_INT = 2
TYPE_FLOAT = 3
PARAM_TYPE = {0: "n/a", 2: "int", 3: "float"}


def can_id(api10: int, device_id: int) -> int:
    return ((DEVICE_TYPE_MOTOR_CONTROLLER << 24)
            | (MANUFACTURER_REV << 16)
            | (api10 << 6)
            | (device_id & 0x3F))


def request(bus, api10: int, device_id: int, timeout: float = 0.6):
    """Send a 0-byte request and return frames that came back on that same ID."""
    want = can_id(api10, device_id)
    bus._buf.clear()
    bus.ser.reset_input_buffer()
    bus.send(want, b"", extended=True)
    deadline = time.time() + timeout
    out = []
    while time.time() < deadline:
        for f in bus.read(timeout=0.15):
            if f.can_id == want and f.data:
                out.append(f)
        if out:
            break
    return out


def read_firmware(bus, device_id: int):
    print("\n--- firmware version (API 0x098) ---")
    frames = request(bus, API_FIRMWARE_VERSION, device_id)
    if not frames:
        print("  no response")
        return
    d = frames[0].data
    print(f"  raw: {' '.join(f'{b:02X}' for b in d)}")
    if len(d) >= 5:
        # [0:4] version bytes, [4] is-debug, [5] HW rev ASCII
        major, minor, fix_h, fix_l = d[0], d[1], d[2], d[3]
        print(f"  firmware : {major}.{minor}.{(fix_h << 8) | fix_l}")
        print(f"  is debug : {bool(d[4])}")
        if len(d) >= 6:
            hw = chr(d[5]) if 32 <= d[5] < 127 else f"0x{d[5]:02X}"
            print(f"  hw rev   : {hw}")


def decode_param(d: bytes):
    """-> (available, value, type_byte)."""
    if len(d) < 5:
        return False, None, None
    t = d[4]
    if t == TYPE_UNAVAILABLE:
        return False, None, t
    if t == TYPE_FLOAT:
        return True, struct.unpack("<f", d[0:4])[0], t
    return True, struct.unpack("<I", d[0:4])[0], t


def read_param(bus, pid: int, device_id: int, quiet_unavailable: bool = False):
    name, desc = PARAMS.get(pid, (f"param_{pid}", ""))
    frames = request(bus, API_PARAMETER_ACCESS | pid, device_id)
    if not frames:
        if not quiet_unavailable:
            print(f"  {pid:>4}  {name:<26} no response")
        return None
    d = frames[0].data
    ok, val, t = decode_param(d)
    if not ok:
        if not quiet_unavailable:
            print(f"  {pid:>4}  {name:<26} NOT AVAILABLE")
        return None
    shown = f"{val:g}" if t == TYPE_FLOAT else str(val)
    print(f"  {pid:>4}  {name:<26} = {shown:<14} {PARAM_TYPE.get(t, t):<6}"
          + (f"  ({desc})" if desc else ""))
    return val


def sweep(bus, device_id: int, lo: int, hi: int):
    print(f"\n--- sweeping parameter ids {lo}..{hi} (showing only available) ---")
    found = 0
    for pid in range(lo, hi + 1):
        if read_param(bus, pid, device_id, quiet_unavailable=True) is not None:
            found += 1
    print(f"\n  {found} of {hi - lo + 1} ids returned a value")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--device-id", type=int, default=1)
    p.add_argument("--param", type=int, action="append",
                   help="read a specific parameter id (repeatable)")
    p.add_argument("--sweep", nargs=2, type=int, metavar=("LO", "HI"),
                   help="enumerate a range of parameter ids")
    a = p.parse_args()

    print("=" * 60)
    print("  SPARK MAX raw-CAN interrogation (read-only)")
    print("=" * 60)
    print(f"  port {a.port}  bitrate {a.bitrate}  device id {a.device_id}")
    print("  NOTE: NORMAL mode - this transmits requests and ACKs.")
    print("        No setpoint or enable frame is sent; the motor cannot move.")

    with UsbCanA(a.port) as bus:
        bus.configure(bitrate=a.bitrate, frame_format=FRAME_EXTENDED, mode=MODE_NORMAL)
        time.sleep(0.2)

        read_firmware(bus, a.device_id)

        if a.sweep:
            sweep(bus, a.device_id, a.sweep[0], a.sweep[1])
        else:
            ids = a.param if a.param else sorted(PARAMS)
            print("\n--- configuration parameters (API 0x300 | paramId) ---")
            for pid in ids:
                read_param(bus, pid, a.device_id)

    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
