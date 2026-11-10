"""Serial link to the ESP32 actuation gateway.

Deliberately free of ROS imports so it can be exercised from a plain script on
the bench. The ROS node in vehicle_interface.py owns policy; this owns bytes.

PROTOCOL v2 (see gokart_session_log/15_esp32_link_setup.md for v1)
-----------------------------------------------------------------
NMEA-style: '$' + body + '*' + XOR of every byte between, as 2 hex chars, + CRLF.
ASCII rather than binary because when the ESP32 shares UART0 with its console,
ESP_LOG text interleaves on the same line; a '$'-prefixed frame survives that,
a binary one would not.

  Jetson -> ESP32
    $C,<seq>,<mode>,<steer>,<throttle>,<brake>,<flags>*XX
      seq       uint8, wraps. Echoed in $T -> round-trip latency and drop count
      mode      0 = steer field is DUTY (-0.95..0.95)
                1 = steer field is TIRE ANGLE in radians      <-- v2
      steer     duty or radians per mode
      throttle  0..1 normalised                               <-- v2, new
      brake     0..1 normalised                               <-- v2, now honoured
      flags     bit0 ARM, bit1 request AUTO,
                bit2 grant BRAKE authority, bit3 grant THROTTLE authority
    $X*XX       clear a latched fault

  ESP32 -> Jetson
    $T,<seq>,<mode>,<angle>,<duty>,<axis>,<throttle>,<flags>,<fault>,<crc>,
       <steer_adc>,<brake_adc>,<brake_cmd>,<brake_fault>*XX

THE COMMAND FRAME IS THE HEARTBEAT. Send it every cycle whether or not anything
changed; the ESP32 faults to a safe state if it goes quiet for 200 ms. There is
no separate keepalive to forget.
"""
from __future__ import annotations

import re
import threading
import time

import subprocess
import serial

MODE_DUTY = 0
MODE_ANGLE = 1

FLAG_ARM = 0x01
FLAG_AUTO = 0x02
FLAG_BRAKE_AUTH = 0x04
FLAG_THROTTLE_AUTH = 0x08

JMODE_MANUAL, JMODE_AUTO, JMODE_FAULT = 0, 1, 2
MODE_NAME = {0: 'MANUAL', 1: 'AUTO', 2: 'FAULT'}
# jetson_link.h:55-63. 7 (ESTOP) was MISSING here, so the one fault an
# operator deliberately causes logged as "None" -- added 2026-10-27 after it
# cost a live misdiagnosis.
FAULT_NAME = {0: 'none', 1: 'timeout', 2: 'checksum', 3: 'pad-lost',
              4: 'adc', 5: 'can', 6: 'brake', 7: 'ESTOP'}

# Matches v1 (10 field) and v2 (13 field) telemetry alike; extra fields are
# tolerated so a firmware ahead of this file does not break the link.
_TELEM = re.compile(r'\$T,([^*]*)\*([0-9A-Fa-f]{2})')

MAX_DUTY = 0.95


def xor_checksum(body: str) -> int:
    c = 0
    for ch in body.encode():
        c ^= ch
    return c


def frame(body: str) -> bytes:
    return f"${body}*{xor_checksum(body):02X}\r\n".encode()


class Telemetry:
    """Last known ESP32 state. Fields are None until first received."""

    __slots__ = ('seq', 'mode', 'angle_deg', 'duty', 'axis', 'pad_throttle',
                 'flags', 'fault', 'crc_errors', 'steer_adc', 'brake_adc',
                 'brake_cmd', 'brake_fault', 'cruise_v', 'dac_v', 'stamp')

    def __init__(self):
        for f in self.__slots__:
            setattr(self, f, None)
        self.stamp = 0.0

    @property
    def pad_active(self) -> bool:
        return bool(self.flags) and bool(self.flags & 0x01)

    @property
    def armed(self) -> bool:
        return bool(self.flags) and bool(self.flags & 0x02)

    def __str__(self):
        if self.mode is None:
            return "(no telemetry)"
        ang = 'nan' if self.angle_deg is None else f"{self.angle_deg:+.1f}"
        return (f"{MODE_NAME.get(self.mode, '?'):<6} angle={ang:>7} "
                f"duty={self.duty:+.3f} pad={'Y' if self.pad_active else 'n'} "
                f"fault={FAULT_NAME.get(self.fault, '?')}")


class Esp32Link:
    """Framed serial link. Reader runs in its own thread; writes are caller-side.

    The port is opened ONCE and held. On the shared-console wiring (CP2102 on
    /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0) every open() pulses the auto-reset line and reboots the ESP32,
    so anything that reconnects on error would reboot the actuation gateway
    mid-drive. Reconnection is therefore deliberately NOT automatic.
    """

    def __init__(self, port: str = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0', baud: int = 115200):
        self.port_name = port
        self.baud = baud
        self.ser: serial.Serial | None = None
        self.telem = Telemetry()
        self.seq = 0
        self.rx_good = 0
        self.rx_bad = 0
        self.tx_count = 0
        self._buf = ''
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # -- lifecycle ---------------------------------------------------------
    def open(self) -> None:
        # Clear hupcl before opening. With hupcl set (the DEFAULT, and it
        # RESETS TO DEFAULT ON EVERY REBOOT) the tty drops DTR on close, which
        # resets the ESP32. On 2026-09-15, after a Jetson reboot, the interface
        # opened this port and received NOTHING for 30 s -- every heartbeat
        # logged "angle=None adc=None" -- while a plain listener that ran
        # `stty -hupcl` first got 669 $T frames in 14 s from the same board.
        #
        # HONEST CAVEAT: that listener also left the ESP32 freshly booted, so
        # the clean boot may have been what actually fixed it. Clearing hupcl
        # here is harmless either way and removes one variable; if the silent
        # port recurs, this is NOT proven to be the cause.
        try:
            subprocess.run(['stty', '-F', self.port_name, '-hupcl'],
                           capture_output=True, timeout=5)
        except Exception:
            pass
        s = serial.Serial()
        s.port = self.port_name
        s.baudrate = self.baud
        s.timeout = 0.02
        # Held deasserted so sharing UART0 does not hold the ESP32 in reset.
        s.dtr = False
        s.rts = False
        s.open()
        self.ser = s
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    # -- receive -----------------------------------------------------------
    def _reader(self) -> None:
        while not self._stop.is_set():
            try:
                # NEVER read(N) for a fixed N here. pyserial blocks until N bytes
                # arrive or the port timeout expires, and a $T frame is ~45 bytes
                # at 50 Hz -- so read(512) accumulated for ~230 ms before parsing
                # anything. Telemetry then updated in BURSTS, and fresh(0.3) went
                # false between them: `engaged` dropped, the ARM flag toggled, and
                # the ESP32 fell out of AUTO several times a second. Measured
                # 2026-09-08 while trying to hold a commanded angle.
                #
                # This is the same defect written up in 14_spark_max_control.md
                # section 3.5 for usbcan.py, where it ran a control loop at 19 Hz
                # instead of 500. Drain what has ACTUALLY arrived.
                n = self.ser.in_waiting
                chunk = self.ser.read(n) if n else self.ser.read(1)
            except Exception:
                break
            if not chunk:
                continue
            self._buf += chunk.decode('utf-8', 'replace')
            while '\n' in self._buf:
                line, self._buf = self._buf.split('\n', 1)
                self._parse(line)
            if len(self._buf) > 4096:      # runaway guard on a noisy line
                self._buf = ''

    def _parse(self, line: str) -> None:
        m = _TELEM.search(line)
        if not m:
            return                          # ESP_LOG text sharing the line
        body, want = m.group(1), int(m.group(2), 16)
        if xor_checksum('T,' + body) != want:
            self.rx_bad += 1
            return
        f = body.split(',')
        if len(f) < 9:
            self.rx_bad += 1
            return
        try:
            t = self.telem
            t.seq = int(f[0])
            t.mode = int(f[1])
            a = float(f[2])
            t.angle_deg = None if a != a else a      # NaN -> None
            t.duty = float(f[3])
            t.axis = int(f[4])
            t.pad_throttle = int(f[5])
            t.flags = int(f[6])
            t.fault = int(f[7])
            t.crc_errors = int(f[8])
            t.steer_adc = int(f[9]) if len(f) > 9 else None
            t.brake_adc = int(f[10]) if len(f) > 10 else None
            t.brake_cmd = int(f[11]) if len(f) > 11 else None
            t.brake_fault = bool(int(f[12])) if len(f) > 12 else None
            t.cruise_v = float(f[13]) if len(f) > 13 else None
            # Field 15, added 2026-10-01: the ACTUAL DAC voltage. Field 6 used
            # to be the pad throttle and read 0 while Autoware drove; it is now
            # the effective value, and this is the physical quantity item 17
            # grades against the measured 1.14-1.66 V band.
            t.dac_v = float(f[14]) if len(f) > 14 else None
        except (ValueError, IndexError):
            self.rx_bad += 1
            return
        with self._lock:
            self.telem.stamp = time.time()
            self.rx_good += 1

    def state(self) -> tuple[Telemetry, float]:
        with self._lock:
            return self.telem, self.telem.stamp

    def fresh(self, max_age: float = 0.2) -> bool:
        _, stamp = self.state()
        return stamp > 0 and (time.time() - stamp) < max_age

    # -- transmit ----------------------------------------------------------
    def send_command(self, steer: float, throttle: float = 0.0,
                     brake: float = 0.0, *, mode: int = MODE_ANGLE,
                     arm: bool = False, auto: bool = False,
                     brake_auth: bool = False,
                     throttle_auth: bool = False) -> None:
        """One $C frame. Call every cycle -- this frame IS the heartbeat."""
        if self.ser is None:
            raise RuntimeError('link not open')

        if mode == MODE_DUTY:
            steer = max(-MAX_DUTY, min(MAX_DUTY, steer))
        throttle = max(0.0, min(1.0, throttle))
        brake = max(0.0, min(1.0, brake))

        flags = ((FLAG_ARM if arm else 0) |
                 (FLAG_AUTO if auto else 0) |
                 (FLAG_BRAKE_AUTH if brake_auth else 0) |
                 (FLAG_THROTTLE_AUTH if throttle_auth else 0))

        body = (f"C,{self.seq},{mode},{steer:.4f},"
                f"{throttle:.3f},{brake:.3f},{flags}")
        self.ser.write(frame(body))
        self.seq = (self.seq + 1) & 0xFF
        self.tx_count += 1

    def send_clear(self) -> None:
        """Ask the ESP32 to clear a LATCHED fault: the '$X' frame.

        The firmware only honours this when the pad is centred, connected and
        the steering angle reads valid -- see jetson_link_arbitrate(). Sending
        it is therefore a request, not a command, and it cannot clear a fault
        whose cause is still present.

        Until 2026-09-08 nothing on the ROS side ever sent this, so a latched
        fault could only be cleared by power-cycling the ESP32.
        """
        if self.ser is None:
            return
        self.ser.write(frame('X'))
        self.tx_count += 1

    def send_safe(self) -> None:
        """Zero everything, disarmed. Used on shutdown and on any doubt."""
        self.send_command(0.0, 0.0, 0.0, mode=MODE_DUTY,
                          arm=False, auto=False)

    def clear_fault(self) -> None:
        if self.ser is not None:
            self.ser.write(frame('X'))
