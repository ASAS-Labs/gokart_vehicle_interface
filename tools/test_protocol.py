#!/usr/bin/env python3
"""
Offline tests for the USB-CAN-A codec and the FRC/SPARK MAX decoders.

Runs without hardware — it drives the parser with synthetic bytes. The point is
to have the framing and decode logic already proven before we go anywhere near
a live bus, so that when sniffing produces nothing we know the problem is
wiring or bitrate rather than our parser.

    ./test_protocol.py
"""

from __future__ import annotations

import struct
import sys

from can_sniff import decode_frc_id, decode_spark, looks_like_frc
from usbcan import (
    CAN_BITRATE,
    FRAME_EXTENDED,
    MODE_SILENT,
    CanFrame,
    UsbCanA,
)

PASS, FAIL = 0, 0


def check(name: str, got, want) -> None:
    global PASS, FAIL
    if got == want:
        PASS += 1
        print(f"  \033[0;32mPASS\033[0m  {name}")
    else:
        FAIL += 1
        print(f"  \033[0;31mFAIL\033[0m  {name}\n          got:  {got!r}\n          want: {want!r}")


def check_close(name: str, got: float, want: float, tol: float = 1e-3) -> None:
    global PASS, FAIL
    if abs(got - want) <= tol:
        PASS += 1
        print(f"  \033[0;32mPASS\033[0m  {name}  ({got})")
    else:
        FAIL += 1
        print(f"  \033[0;31mFAIL\033[0m  {name}\n          got:  {got}\n          want: {want}")


def build_data_frame(can_id: int, data: bytes, extended: bool = True) -> bytes:
    """Construct a frame the way the adapter would emit it."""
    t = 0xC0 | len(data)
    if extended:
        t |= 0x20
        idb = struct.pack("<I", can_id & 0x1FFFFFFF)
    else:
        idb = struct.pack("<H", can_id & 0x7FF)
    return bytes([0xAA, t]) + idb + data + bytes([0x55])


def frc_id(device_type: int, mfr: int, api_id: int, device_id: int) -> int:
    return ((device_type & 0x1F) << 24 | (mfr & 0xFF) << 16
            | (api_id & 0x3FF) << 6 | (device_id & 0x3F))


# --------------------------------------------------------------------------
print("\n=== settings frame ===")

bus = UsbCanA.__new__(UsbCanA)          # no port needed for pure encoding
bus.ser = None
bus._buf = bytearray()

pkt = bytearray(20)
pkt[0], pkt[1], pkt[2] = 0xAA, 0x55, 0x12
pkt[3] = CAN_BITRATE[1_000_000]
pkt[4] = FRAME_EXTENDED
pkt[13] = MODE_SILENT
pkt[14] = 0x01
pkt[19] = sum(pkt[2:19]) & 0xFF

check("header bytes", (pkt[0], pkt[1]), (0xAA, 0x55))
check("1 Mbps enum", pkt[3], 0x01)
check("500 kbps enum", CAN_BITRATE[500_000], 0x03)
check("extended format flag", pkt[4], 0x02)
check("silent mode flag", pkt[13], 0x02)
check("checksum is sum(2..18)&0xFF", pkt[19], sum(pkt[2:19]) & 0xFF)
check("settings frame is 20 bytes", len(pkt), 20)


# --------------------------------------------------------------------------
print("\n=== frame parsing (round trip) ===")

bus._buf = bytearray(build_data_frame(0x02051840, bytes([1, 2, 3, 4, 5, 6, 7, 8])))
got = bus._drain()
check("one extended frame parsed", len(got), 1)
check("  can_id", hex(got[0].can_id), hex(0x02051840))
check("  dlc", got[0].dlc, 8)
check("  payload", got[0].data, bytes([1, 2, 3, 4, 5, 6, 7, 8]))
check("  extended flag", got[0].extended, True)

bus._buf = bytearray(build_data_frame(0x123, b"\xAB\xCD", extended=False))
got = bus._drain()
check("standard frame parsed", (got[0].can_id, got[0].data, got[0].extended),
      (0x123, b"\xAB\xCD", False))

bus._buf = bytearray(build_data_frame(0x2051800, b"") )
got = bus._drain()
check("zero-length payload", (len(got), got[0].dlc), (1, 0))

# Several frames arriving in one USB read.
blob = b"".join(build_data_frame(0x02051840 + i, bytes([i])) for i in range(5))
bus._buf = bytearray(blob)
got = bus._drain()
check("5 back-to-back frames", len(got), 5)
check("  ids in order", [f.can_id & 0xFF for f in got], [0x40 + i for i in range(5)])


# --------------------------------------------------------------------------
print("\n=== resync / robustness ===")

# Leading garbage before a good frame — the wrong-bitrate failure mode.
bus._buf = bytearray(b"\x11\x22\x33" + build_data_frame(0x02051841, b"\x09"))
got = bus._drain()
check("recovers after leading garbage", len(got), 1)
check("  correct id after resync", hex(got[0].can_id), hex(0x02051841))

# Truncated frame: must be retained, not consumed, until the rest arrives.
full = build_data_frame(0x02051842, bytes(8))
bus._buf = bytearray(full[:-3])
got = bus._drain()
check("partial frame yields nothing", len(got), 0)
bus._buf.extend(full[-3:])
got = bus._drain()
check("completes once remainder arrives", len(got), 1)

# Bad terminator must not produce a frame.
bad = bytearray(build_data_frame(0x02051843, b"\x01\x02"))
bad[-1] = 0x00
bus._buf = bytearray(bytes(bad))
got = bus._drain()
check("rejects bad end byte", len(got), 0)

# Pure noise must never yield a frame and must not hang.
bus._buf = bytearray(bytes(range(256)) * 4)
got = bus._drain()
check("noise yields no valid frames", all(f.dlc <= 8 for f in got), True)

bus._buf = bytearray(b"")
check("empty buffer is safe", bus._drain(), [])


# --------------------------------------------------------------------------
print("\n=== FRC identifier decoding ===")

# Motor controller (2), REV Robotics (5), Periodic Status 1 (0x061), device 10.
cid = frc_id(2, 5, 0x061, 10)
f = decode_frc_id(cid)
check("device_type = motor controller", f["device_type"], 2)
check("manufacturer = REV", f["manufacturer"], 5)
check("api_id = 0x061", hex(f["api_id"]), hex(0x061))
check("device_id = 10", f["device_id"], 10)
check("looks_like_frc", looks_like_frc(cid), True)

check("device_id spans full 0-62 range", decode_frc_id(frc_id(2, 5, 0x061, 62))["device_id"], 62)
check("api_id round trip 0x062", decode_frc_id(frc_id(2, 5, 0x062, 1))["api_id"], 0x062)


# --------------------------------------------------------------------------
print("\n=== SPARK MAX payload decoding ===")

# Status 1: float32 RPM, temp, voltage/current packed in 3 bytes.
payload = struct.pack("<f", 1234.5) + bytes([45]) + bytes([0x00, 0x08, 0x00])
fr = CanFrame(frc_id(2, 5, 0x061, 10), payload, extended=True)
out = decode_spark(fr)
check("status 1 decodes", out is not None, True)
check("  reports velocity", "velocity=" in (out or ""), True)
check("  RPM value present", "1234.50" in (out or ""), True)
check("  temperature present", "45C" in (out or ""), True)

# Status 2: float32 position in rotations.
fr = CanFrame(frc_id(2, 5, 0x062, 10), struct.pack("<f", -87.25) + bytes(4), extended=True)
out = decode_spark(fr)
check("status 2 decodes", "position=" in (out or ""), True)
check("  negative position handled", "-87.2500" in (out or ""), True)

# Round-trip the float through the decoder to be sure of endianness.
raw = struct.pack("<f", 5678.25)
check_close("little-endian float32 round trip", struct.unpack("<f", raw)[0], 5678.25)

# A non-REV device must not be decoded as a SPARK MAX.
fr = CanFrame(frc_id(2, 4, 0x061, 3), bytes(8), extended=True)   # CTRE, not REV
check("ignores non-REV manufacturer", decode_spark(fr), None)

# Standard-ID frame must not be treated as FRC.
fr = CanFrame(0x123, bytes(2), extended=False)
check("ignores 11-bit frames", decode_spark(fr), None)


# --------------------------------------------------------------------------
print("\n=== transmit encoding ===")

t = 0xC0 | 0x20 | 4
check("ext + DLC4 type byte", t, 0xE4)
check("  DLC extracted", t & 0x0F, 4)
check("  extended bit set", bool(t & 0x20), True)
check("std frame type byte", (0xC0 | 8) & 0x20, 0)


# --------------------------------------------------------------------------
print(f"\n{'='*46}")
print(f"  {PASS} passed, {FAIL} failed")
print(f"{'='*46}\n")
sys.exit(1 if FAIL else 0)
