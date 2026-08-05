#!/usr/bin/env python3
"""ROS 2 node: publish SPARK MAX steering encoder telemetry from CAN.

Purpose: record steering position/velocity into the same rosbag as the LiDAR,
while the vehicle is driven by the ESP32 over Bluetooth.

**This node never commands the motor.** It puts the USB-CAN adapter in
listen-only (SILENT) mode for the whole run, so it cannot transmit a setpoint,
a heartbeat, or an ACK, and cannot interfere with the ESP32 driving the bus.

The one exception is startup: the v25 firmware ships the periodic status frames
with period 0 (disabled) and that does NOT survive a power cycle, so they must
be armed once per boot. Arming requires transmitting, so the node briefly enters
NORMAL mode, sends the period-set frames, then drops to SILENT for the rest of
its life. Pass --no-arm to skip that entirely (use it once the ESP32 arms them
itself, or if another process already has).

Topics
------
    /gokart/steering/joint_states   sensor_msgs/JointState
              position[0] = RAW ENCODER UNITS (not rotations, not degrees).
                            ~23 units per degree of steering shaft; a
                            lock-to-lock sweep spans ~3690. Uncalibrated.
              velocity[0] = motor RPM. Status 1 is FROZEN on this firmware,
                            so this is always 0.0 -- do not use it.
              effort[0]   = applied output. /4096 is approximate (reads 1.013
                            where the ESP32 clamps at 0.95).
    /gokart/can/bus_voltage         std_msgs/Float32   volts
    /gokart/can/output_current      std_msgs/Float32   amps
    /gokart/can/temperature         std_msgs/Float32   deg C

Record alongside the LiDAR:

    ros2 bag record -s mcap --max-cache-size 536870912 -o <dir> \\
      /ouster/points /ouster/imu /tf_static \\
      /gokart/steering/joint_states /gokart/can/bus_voltage \\
      /gokart/can/output_current /gokart/can/temperature
"""

from __future__ import annotations

import argparse
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy                                     # noqa: E402
from rclpy.node import Node                      # noqa: E402
from rclpy.qos import (QoSProfile, ReliabilityPolicy,   # noqa: E402
                       HistoryPolicy, DurabilityPolicy)
from sensor_msgs.msg import JointState           # noqa: E402
from std_msgs.msg import Float32                 # noqa: E402

from usbcan import (FRAME_EXTENDED, MODE_NORMAL,  # noqa: E402
                    MODE_SILENT, UsbCanA)

DEVICE_TYPE_MOTOR_CONTROLLER = 2
MANUFACTURER_REV = 5
API_STATUS_BASE_CLASS = 46          # v25 firmware — see README "SOLVED"
STATUS_COUNT = 7

APPLIED_OUTPUT_SCALE = 4096.0       # measured on this controller (v24 uses 32764)
VOLTAGE_SCALE = 128.0
CURRENT_SCALE = 32.0


def can_id(api_class: int, api_index: int, device_id: int) -> int:
    return ((DEVICE_TYPE_MOTOR_CONTROLLER << 24)
            | (MANUFACTURER_REV << 16)
            | (api_class << 10)
            | (api_index << 6)
            | (device_id & 0x3F))


class CanEncoderNode(Node):
    def __init__(self, port: str, bitrate: int, device_id: int, arm: bool,
                 silent: bool = False):
        super().__init__("can_encoder")
        self._port, self._bitrate, self._dev, self._arm = port, bitrate, device_id, arm
        self._silent = silent

        self.id_status0 = can_id(API_STATUS_BASE_CLASS, 0, device_id)
        self.id_status1 = can_id(API_STATUS_BASE_CLASS, 1, device_id)
        self.id_status2 = can_id(API_STATUS_BASE_CLASS, 2, device_id)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=50,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub_joint = self.create_publisher(
            JointState, "/gokart/steering/joint_states", qos)
        self.pub_volt = self.create_publisher(Float32, "/gokart/can/bus_voltage", qos)
        self.pub_curr = self.create_publisher(Float32, "/gokart/can/output_current", qos)
        self.pub_temp = self.create_publisher(Float32, "/gokart/can/temperature", qos)

        # NOTE ON UNITS — position is RAW ENCODER UNITS, not motor rotations.
        # A lock-to-lock sweep spans ~3690 units, so with a +-80 deg shaft limit
        # that is ~23 units per degree of steering shaft (~184.6 units per motor
        # revolution through the 1:45 gearbox). Values quantise to ~5.714.
        # Publishing raw and uncalibrated on purpose: the scale rests on an
        # unverified lock-to-lock assumption, so converting here would bake a
        # guess into the recorded data. Convert downstream once calibrated.
        self.position = 0.0     # raw encoder units (see above)
        self.velocity = 0.0     # motor RPM — Status 1 is frozen on this
                                # firmware, so this stays 0.0. Do not trust it.
        self.effort = 0.0       # applied output. Scale /4096 is approximate:
                                # it reads up to 1.013 where the ESP32 clamps at
                                # 0.95, so the true divisor is ~6% larger.
        self.n_frames = 0
        self._fatal = False
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.create_timer(1.0, self._report)

    # -- CAN reader ------------------------------------------------------
    def _reader(self):
        try:
            bus = UsbCanA(self._port)
            bus.open()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"cannot open {self._port}: {e}")
            if "Permission denied" in str(e):
                self.get_logger().error(
                    "This shell lacks the 'dialout' group. Either reconnect your "
                    "SSH session, run 'newgrp dialout', or use "
                    "./run_can_encoder.sh which handles it.")
            # Do NOT keep spinning: without the port this node can never do
            # anything, and a stream of 'no CAN status frames' warnings buries
            # the real error above it.
            self._fatal = True
            return

        try:
            if self._arm:
                bus.configure(bitrate=self._bitrate,
                              frame_format=FRAME_EXTENDED, mode=MODE_NORMAL)
                # If nothing has been ACKing, the controller is retransmitting
                # Status 0 at ~6500/s and the bus is saturated. Our period-set
                # frames have HIGHER ids than 0x...B801, so they are LOWER
                # priority and lose arbitration outright. Now that we are in
                # NORMAL mode we ACK, which stops the retransmission -- but the
                # backlog needs a moment to drain before the writes will land.
                self.get_logger().info("quelling retransmit backlog before arming")
                t_end = time.time() + 1.5
                while time.time() < t_end:
                    bus.read(timeout=0.1)

                armed = False
                for attempt in range(1, 6):
                    for idx in range(STATUS_COUNT):
                        bus.send(can_id(API_STATUS_BASE_CLASS, idx, self._dev),
                                 struct.pack("<H", 20), extended=True)
                        time.sleep(0.03)
                    # verify: Status 2 (position) is the one we actually need
                    seen = set()
                    t_end = time.time() + 1.0
                    while time.time() < t_end:
                        for f in bus.read(timeout=0.1):
                            seen.add(f.can_id)
                    if self.id_status2 in seen:
                        self.get_logger().info(
                            f"status frames armed (attempt {attempt}); "
                            f"Status 2 present")
                        armed = True
                        break
                    self.get_logger().warn(
                        f"attempt {attempt}: Status 2 not yet transmitting, retrying")
                if not armed:
                    self.get_logger().error(
                        "Status 2 (position) never appeared — position will stay 0. "
                        "Power-cycle the SPARK MAX and retry.")

            if self._silent:
                bus.configure(bitrate=self._bitrate,
                              frame_format=FRAME_EXTENDED, mode=MODE_SILENT)
                self.get_logger().warn(
                    "listen-only: if nothing else on the bus ACKs, the SPARK MAX "
                    "will retransmit Status 0 forever and Status 1/2 will never "
                    "arrive. Only use --silent when the ESP32 is driving the bus.")
            else:
                bus.configure(bitrate=self._bitrate,
                              frame_format=FRAME_EXTENDED, mode=MODE_NORMAL)
                self.get_logger().info(
                    "ACK-only mode: acknowledges frames, sends no setpoint or "
                    "heartbeat. The motor cannot move because of this node.")

            while not self._stop.is_set():
                try:
                    for f in bus.read(timeout=0.1):
                        self._handle(f)
                except Exception as e:  # noqa: BLE001
                    self.get_logger().warn(f"CAN read error, continuing: {e}")
                    time.sleep(0.1)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"CAN reader stopped: {e}")
        finally:
            try:
                bus.close()
            except Exception:  # noqa: BLE001
                pass

    def _handle(self, f):
        d = bytes(f.data)
        if f.can_id == self.id_status0 and len(d) >= 7:
            self.effort = struct.unpack("<h", d[0:2])[0] / APPLIED_OUTPUT_SCALE
            raw = d[2] | (d[3] << 8) | (d[4] << 16)
            self._publish_scalar(self.pub_volt, (raw & 0xFFF) / VOLTAGE_SCALE)
            self._publish_scalar(self.pub_curr, ((raw >> 12) & 0xFFF) / CURRENT_SCALE)
            self._publish_scalar(self.pub_temp, float(d[5]))
            self.n_frames += 1
        elif f.can_id == self.id_status1 and len(d) >= 4:
            self.velocity = struct.unpack("<f", d[0:4])[0]
            self.n_frames += 1
        elif f.can_id == self.id_status2 and len(d) >= 4:
            self.position = struct.unpack("<f", d[0:4])[0]
            self.n_frames += 1
            self._publish_joint()          # position is the timing reference

    def _publish_joint(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = ["steering"]
        m.position = [float(self.position)]
        m.velocity = [float(self.velocity)]
        m.effort = [float(self.effort)]
        self.pub_joint.publish(m)

    @staticmethod
    def _publish_scalar(pub, value):
        m = Float32()
        m.data = float(value)
        pub.publish(m)

    def _report(self):
        if self._fatal:
            self.get_logger().error("fatal: CAN port unavailable — shutting down")
            raise SystemExit(1)
        if self.n_frames == 0:
            self.get_logger().warn(
                "no CAN status frames — is the SPARK MAX powered? "
                "were the frame periods armed this boot?")
        else:
            self.get_logger().info(
                f"pos={self.position:9.3f} rev  vel={self.velocity:8.2f} rpm  "
                f"duty={self.effort:+.3f}  ({self.n_frames} frames/s)")
        self.n_frames = 0

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        super().destroy_node()


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    p.add_argument("--device-id", type=int, default=1)
    p.add_argument("--silent", action="store_true",
                   help="listen-only. Requires another node (the ESP32) on the "
                        "bus to ACK, otherwise Status 1/2 never arrive.")
    p.add_argument("--no-arm", action="store_true",
                   help="skip the startup period-set (stay listen-only throughout)")
    a = p.parse_args()

    rclpy.init()
    node = CanEncoderNode(a.port, a.bitrate, a.device_id,
                          arm=not a.no_arm, silent=a.silent)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
