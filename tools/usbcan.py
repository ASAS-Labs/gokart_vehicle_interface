#!/usr/bin/env python3
"""
Minimal driver for the Waveshare USB-CAN-A adapter.

The USB-CAN-A is NOT a SocketCAN device. It enumerates as a CH340 USB-serial
port and speaks a proprietary framed protocol, so it never appears as canX and
can-utils cannot talk to it. This module implements that protocol directly.

Protocol
--------
Host UART runs at 2 Mbps regardless of the CAN bitrate.

Settings frame (fixed 20 bytes)::

    [0]     0xAA            header
    [1]     0x55            header
    [2]     0x12            type = settings
    [3]     bitrate enum    see CAN_BITRATE
    [4]     frame format    0x01 standard (11-bit) / 0x02 extended (29-bit)
    [5:13]  filter + mask   8 bytes, 0 = accept everything
    [13]    mode            0 normal / 1 loopback / 2 silent / 3 loopback+silent
    [14]    0x01            fixed
    [15:19] 0x00 x4         reserved
    [19]    checksum        sum(bytes 2..18) & 0xFF

Data frame (variable length)::

    [0]     0xAA                    start
    [1]     0xC0 | flags            bit5 = 1 ext id, bit4 = 1 remote, bits0-3 = DLC
    [2:]    CAN id, little endian   2 bytes if standard, 4 bytes if extended
    [..]    payload                 DLC bytes
    [-1]    0x55                    end

Note the data frame carries no checksum — only the settings frame does.
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover
    raise SystemExit("pyserial missing.  pip3 install pyserial")


# Adapter's own UART rate. Not the CAN bitrate; do not change.
TTY_BAUD = 2_000_000

CAN_BITRATE = {
    1_000_000: 0x01,
    800_000: 0x02,
    500_000: 0x03,
    400_000: 0x04,
    250_000: 0x05,
    200_000: 0x06,
    125_000: 0x07,
    100_000: 0x08,
    50_000: 0x09,
    20_000: 0x0A,
    10_000: 0x0B,
    5_000: 0x0C,
}

FRAME_STANDARD = 0x01
FRAME_EXTENDED = 0x02

MODE_NORMAL = 0x00
MODE_LOOPBACK = 0x01
MODE_SILENT = 0x02          # listen-only: never ACKs, cannot disturb the bus
MODE_LOOPBACK_SILENT = 0x03

_START = 0xAA
_END = 0x55


@dataclass
class CanFrame:
    """One received CAN frame."""

    can_id: int
    data: bytes
    extended: bool
    remote: bool = False
    timestamp: float = field(default_factory=time.time)

    @property
    def dlc(self) -> int:
        return len(self.data)

    def __str__(self) -> str:
        width = 8 if self.extended else 3
        kind = "EXT" if self.extended else "STD"
        payload = " ".join(f"{b:02X}" for b in self.data) or "-"
        return f"{kind} 0x{self.can_id:0{width}X} [{self.dlc}] {payload}"


class UsbCanA:
    """Waveshare USB-CAN-A over a CH340 serial port."""

    def __init__(self, port: str = "/dev/ttyUSB0", tty_baud: int = TTY_BAUD):
        self.port = port
        self.tty_baud = tty_baud
        self.ser: serial.Serial | None = None
        self._buf = bytearray()

    # -- lifecycle ---------------------------------------------------------

    def open(self) -> None:
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.tty_baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
        )
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.ser = None

    def __enter__(self) -> "UsbCanA":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # -- configuration -----------------------------------------------------

    def configure(
        self,
        bitrate: int = 500_000,
        frame_format: int = FRAME_EXTENDED,
        mode: int = MODE_NORMAL,
        filter_id: int = 0,
        mask_id: int = 0,
    ) -> None:
        """Send the 20-byte settings frame.

        The adapter never acknowledges this, so success here only means the
        bytes were written. A wrong bitrate shows up later as silence or as
        garbage frames, not as an error.
        """
        if bitrate not in CAN_BITRATE:
            raise ValueError(
                f"unsupported bitrate {bitrate}; choose from "
                f"{sorted(CAN_BITRATE)}"
            )
        if self.ser is None:
            raise RuntimeError("port not open")

        pkt = bytearray(20)
        pkt[0] = _START
        pkt[1] = 0x55
        pkt[2] = 0x12
        pkt[3] = CAN_BITRATE[bitrate]
        pkt[4] = frame_format
        pkt[5:9] = struct.pack("<I", filter_id)
        pkt[9:13] = struct.pack("<I", mask_id)
        pkt[13] = mode
        pkt[14] = 0x01
        # pkt[15:19] stay zero
        pkt[19] = sum(pkt[2:19]) & 0xFF

        self.ser.write(bytes(pkt))
        self.ser.flush()
        # The adapter needs a moment before it starts forwarding traffic.
        time.sleep(0.2)
        self.ser.reset_input_buffer()
        self._buf.clear()

    # -- transmit ----------------------------------------------------------

    def send(self, can_id: int, data: bytes, extended: bool = True) -> None:
        if self.ser is None:
            raise RuntimeError("port not open")
        if len(data) > 8:
            raise ValueError("CAN payload is at most 8 bytes")

        type_byte = 0xC0 | len(data)
        if extended:
            type_byte |= 0x20
            id_bytes = struct.pack("<I", can_id & 0x1FFFFFFF)
        else:
            id_bytes = struct.pack("<H", can_id & 0x7FF)

        self.ser.write(bytes([_START, type_byte]) + id_bytes + data + bytes([_END]))
        self.ser.flush()

    # -- receive -----------------------------------------------------------

    def read(self, timeout: float = 1.0) -> list[CanFrame]:
        """Read for up to `timeout` seconds and return whatever parsed."""
        if self.ser is None:
            raise RuntimeError("port not open")

        deadline = time.time() + timeout
        frames: list[CanFrame] = []
        while time.time() < deadline:
            chunk = self.ser.read(4096)
            if chunk:
                self._buf.extend(chunk)
                frames.extend(self._drain())
            elif frames:
                break
        return frames

    def _drain(self) -> list[CanFrame]:
        """Pull every complete frame out of the buffer.

        Resynchronises by discarding bytes until a plausible start byte, which
        matters when the configured bitrate is wrong and the adapter emits
        partial garbage.
        """
        out: list[CanFrame] = []
        while True:
            start = self._buf.find(_START)
            if start < 0:
                self._buf.clear()
                return out
            if start:
                del self._buf[:start]
            if len(self._buf) < 2:
                return out

            t = self._buf[1]
            if (t & 0xC0) != 0xC0:
                # Not a data frame header - drop this start byte and resync.
                del self._buf[0]
                continue

            dlc = t & 0x0F
            extended = bool(t & 0x20)
            remote = bool(t & 0x10)
            id_len = 4 if extended else 2
            total = 2 + id_len + dlc + 1

            if dlc > 8:
                del self._buf[0]
                continue
            if len(self._buf) < total:
                return out
            if self._buf[total - 1] != _END:
                del self._buf[0]
                continue

            raw_id = bytes(self._buf[2:2 + id_len])
            can_id = (
                struct.unpack("<I", raw_id)[0]
                if extended
                else struct.unpack("<H", raw_id)[0]
            )
            payload = bytes(self._buf[2 + id_len:2 + id_len + dlc])
            out.append(CanFrame(can_id, payload, extended, remote))
            del self._buf[:total]
