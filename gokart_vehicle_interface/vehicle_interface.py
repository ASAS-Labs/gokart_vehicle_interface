#!/usr/bin/env python3
"""Autoware <-> ESP32 vehicle interface for the go-kart.

Replaces vehicle_interface_stub.py, which fabricated vehicle status from NDT
pose and commanded nothing.

SUBSCRIBES (Autoware -> vehicle)
    /control/command/control_cmd   autoware_control_msgs/Control
    /control/command/gear_cmd      autoware_vehicle_msgs/GearCommand
    /filter/velocity               geometry_msgs/Vector3Stamped   (Xsens INS)
    /imu/data                      sensor_msgs/Imu                (Xsens)

PUBLISHES (vehicle -> Autoware), 50 Hz
    /vehicle/status/velocity_status  VelocityReport
    /vehicle/status/steering_status  SteeringReport
    /vehicle/status/control_mode     ControlModeReport
    /vehicle/status/gear_status      GearReport

SERVES
    /control/control_mode_request    autoware_vehicle_msgs/srv/ControlModeCommand

  ^ That service is not optional. operation_mode_transition_manager is a CLIENT
    of it, and without a server Autoware will never grant AUTONOMOUS no matter
    how correct everything else is. The old stub just asserted AUTONOMOUS
    unconditionally, which is why it was never a route to real autonomy.

AUTHORITY STAGING
    Steering, then brake, then throttle -- ordered by which actuator can ADD
    energy. Throttle is last because if it ever sticks on, the brake is the only
    mitigation, so brake authority must be proven first. Gated by parameters
    below; all three default OFF.
"""
from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import Imu
from autoware_control_msgs.msg import Control
from std_msgs.msg import Float32, Int32
from autoware_vehicle_msgs.msg import (
    VelocityReport, SteeringReport, ControlModeReport, GearReport, GearCommand,
)
from autoware_vehicle_msgs.srv import ControlModeCommand

from .esp32_link import (
    Esp32Link, MODE_ANGLE, MODE_DUTY, JMODE_AUTO, JMODE_FAULT, FAULT_NAME,
)


class GokartVehicleInterface(Node):

    def __init__(self):
        super().__init__('gokart_vehicle_interface')

        # ---- parameters -------------------------------------------------
        self.declare_parameter('port', '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('command_timeout', 0.5)

        # PLACEHOLDER geometry -- swap when the kart is measured.
        # vehicle_info.param.yaml is still byte-identical to Autoware's sample
        # Lexus, so every one of these is wrong for this vehicle.
        self.declare_parameter('steering_ratio', 1.0)      # shaft deg -> tire deg
        # D-37. PER-SIDE ratios. The linkage is asymmetric: 4.457:1 left and
        # 4.983:1 right, measured 2026-09-15 (VEH-09). A single mean of 4.72 is
        # ~5.6% wrong on each side, which at full lock is 6 deg of SHAFT error --
        # enough to drive into an end stop on one side and fall short on the
        # other. Sign convention is POSITIVE = LEFT throughout.
        self.declare_parameter('steering_ratio_left', 4.457)
        self.declare_parameter('steering_ratio_right', 4.983)
        # Steering is ASYMMETRIC on this vehicle -- it reaches further one way
        # than the other. Autoware's vehicle_info has only ONE max_steer_angle,
        # so a single symmetric clamp would let it command an angle the kart
        # physically cannot reach on the shorter side. Clamp each side.
        # Both default to the old symmetric value until T06/T07 measure them.
        self.declare_parameter('max_tire_angle', 0.70)     # rad, Lexus value
        self.declare_parameter('max_tire_angle_left', 0.70)   # PLACEHOLDER: measure T06
        self.declare_parameter('max_tire_angle_right', 0.70)  # PLACEHOLDER: measure T07
        self.declare_parameter('steer_sign', 1.0)          # flip if inverted
        # D-31. We have NO WHEEL ENCODER, so speed comes from the Xsens INS,
        # and at standstill that is pure GNSS noise: measured 2026-09-15 with
        # the kart parked, /filter/velocity horizontal components wandered
        # +/-0.10 m/s and the projection onto heading gave -0.004 .. -0.154
        # (median -0.073). Reporting that as motion is not just untidy, it
        # BLOCKS LOCALIZATION: pose_initializer refuses to set an initial pose
        # unless the vehicle has been stopped for stop_check_duration (3 s),
        # so every RViz "2D Pose Estimate" click was rejected with
        #   success=False, code=1, 'The vehicle is not stopped.'
        # and NDT could never start.
        # Below this threshold we cannot distinguish creep from noise, so
        # reporting exactly 0 is the honest answer. 0.15 m/s is 0.34 mph --
        # far below the 1 mph we drive and the 3 mph cap.
        self.declare_parameter('velocity_deadband', 0.15)   # m/s
        # D-32. If /filter/velocity STOPS, the last value must NOT be
        # republished forever. On 2026-09-15 the MTi's INS dropped out of
        # GNSS-fusion mode (filter_mode 0, which happens when the vehicle sits
        # still -- it cannot observe heading or velocity without motion) and
        # /filter/velocity, /filter/twist, /filter/positionlla and /gnss_pose
        # all went to 0 Hz while /imu/data and /filter/quaternion kept running.
        # We then published a FROZEN -0.2096 m/s at 50 Hz, identical across 501
        # samples. A stale velocity is worse than none: the EKF fuses it, the
        # planner believes it, and pose_initializer refuses to initialise
        # because the vehicle "is not stopped" forever.
        self.declare_parameter('velocity_timeout', 0.5)     # s

        # Authority gates. All OFF by default -- opt in per stage.
        self.declare_parameter('enable_steering', False)
        self.declare_parameter('enable_brake', False)
        self.declare_parameter('enable_throttle', False)

        # ---- LONGITUDINAL VOLTAGE MODEL, rebuilt 2026-11-29 (session 4) ----
        #
        # WHAT WAS WRONG. The map was `throttle = target_v / max_speed` with
        # max_speed 4.0, composed with the firmware's throttle->DAC curve
        # (blink_example_main.c:throttle_to_voltage). That put every command
        # below ~2.5 m/s underneath the voltage that moves a 300 lb kart:
        #
        #     cmd 1.8 m/s -> throttle 0.45 -> 1.279 V -> does not move
        #     cmd 2.0 m/s -> throttle 0.50 -> 1.313 V -> does not move
        #
        # and we ran a 2.0 m/s cap for an entire field day. Five hacks had
        # been stacked on top of it to compensate -- min_move_throttle, a
        # latch, a release ceiling, a kick, a kick retry -- and all five are
        # now DELETED. They were compensating for a wrong model instead of
        # fixing it, and they interacted: see section 54 of the session log.
        #
        # THE MODEL. Measured, R20261129 runs 4-6, steady dac_v vs speed:
        #     1.230 V -> 0.000 m/s   (held 349 s in run5 -- BELOW breakaway)
        #     1.260 V -> 0.574 m/s
        #     1.438 V -> 1.339 m/s
        # Through the two moving points: slope 4.30 (m/s)/V, zero-speed
        # intercept 1.1265 V. So the command we want is
        #
        #     volts(v) = volts_zero_speed + v / mps_per_volt
        #
        # clamped to [volts_min_move, volts_ceiling], and the INVERSE of the
        # firmware curve turns those volts into a throttle fraction. The whole
        # 0..1 throttle range is then meaningful instead of only its top 37.5%.
        #
        # WHAT THE OPERATOR MUST KNOW: 1.66 V is the firmware's cruise ceiling
        # (CRUISE_MAX_V), and 4.30 * (1.66 - 1.1265) = 2.29 m/s. THE KART
        # CANNOT DO 3 m/s. A 3 m/s request saturates at about 2.3. max_speed
        # is set to the measured ceiling so the command scale stops lying
        # about what the vehicle can do.
        #
        # THIS RESTS ON THREE POINTS. A proper sweep is still owed
        # (throttle_volts.py, 1.25..1.60 V, 10 s ramp, 60 s hold). When it
        # exists, only the four numbers below change -- no logic does.
        self.declare_parameter('max_speed', 2.3)            # m/s at the ceiling (MEASURED, 3 pts)
        self.declare_parameter('volts_zero_speed', 1.1265)  # V, the fit's intercept
        self.declare_parameter('mps_per_volt', 4.30)        # (m/s)/V, the fit's slope
        self.declare_parameter('volts_ceiling', 1.66)       # V, firmware CRUISE_MAX_V
        self.declare_parameter('volts_min_move', 1.26)      # V, lowest that sustained motion
        self.declare_parameter('brake_gain', 0.5)          # per m/s^2 of decel

        # D-22. THE ESC WILL NOT FOLLOW A THROTTLE STEP. Measured 2026-09-08:
        # 0.02 throttle steps (~0.09 V at the DAC) held 2.2 s each produced NO
        # wheel motion at all, up to 0.30 throttle. A CONTINUOUS ramp through the
        # same voltages turned the wheel at 1.21 V. Without a limiter here,
        # Autoware's longitudinal output reaches the DAC as steps and is silently
        # ignored -- which would present as "the kart will not accelerate under
        # autonomy" and be blamed on the DAC or the ESC.
        #
        # 0.40 units/s is ~0.28 V/s in the linear region (0.693 V per throttle
        # unit above 0.25). The ramps that DID work were 0.22 V/s; a step is
        # effectively infinite. Full throttle from rest takes ~2.5 s, which on a
        # 7 mph vehicle is unhurried rather than sluggish.
        self.declare_parameter('max_throttle_rate', 0.40)   # throttle units/s

        # D-20. THE ESC MUST SEE A BRAKE PRESS BEFORE IT WILL ACCEPT THROTTLE.
        # Operator, 2026-09-08: press the brake once to arm, release, then
        # throttle works; while the brake is HELD the acceleration signal is cut.
        # Neither the firmware nor this node modelled it, so after a power cycle
        # the Jetson could command throttle and get NOTHING -- a failure that
        # looks exactly like a dead DAC or a broken I2C link.
        #
        # DO NOT REMOVE THIS AS A STRAY BRAKE COMMAND. It is load-bearing.
        # THE VEHICLE CANNOT CREEP -- see _longitudinal().

        # DECELERATION AUTHORITY, added 2026-11-29 after R20261129-run2.
        # The interface had exactly two brake paths -- commanded stop
        # (target_v <= 0.005) and gross overspeed (err < -0.5) -- and between
        # them it COASTED. Measured in the bag: Autoware ramped its command
        # 3.195 -> 2.699 -> 0.934 -> 0.104 m/s over four seconds with an
        # obstacle ahead, and brake_cmd stayed 0.0 the whole way. The kart
        # freewheeled past the stop point and only stopped on the operator's
        # pad E-STOP. See the comment block in _longitudinal().
        #
        # brake_prepos exists because of the dead stroke (section 20): 0.82-1.06 s
        # from a retracted pot before the brake bites = 1.89 m at 4 mph. A brake
        # that ramps up from zero spends that budget doing nothing, so the
        # first command jumps straight to a value that has taken up the slack.
        self.declare_parameter('brake_decel_min_speed', 0.5)   # m/s, below this the INS is not trustworthy
        # 0.05 until 2026-11-29 (session 4). MEASURED in run7:
        #   `BRAKING: cmd 0.59 m/s vs actual 0.51, command decel -0.50 -> brake
        #    0.30 (trigger: overspeed)`
        # 0.05 brakes the kart for being 0.08 m/s fast at half a metre per
        # second, which during a launch means the brake fights the throttle.
        # The INS is worth about +/-0.17 m/s at low speed, so anything under
        # that is noise, not overspeed.
        self.declare_parameter('brake_decel_err', 0.30)        # m/s faster than asked -> brake
        self.declare_parameter('brake_cmd_decel', 0.5)         # m/s^2 of COMMAND collapse -> brake
        self.declare_parameter('brake_prepos', 0.30)           # 0..1, takes up the dead stroke
        self.declare_parameter('brake_decel_gain', 0.6)        # per m/s of error, on top of prepos
        # HOLD. Both triggers are sampled at 10 Hz off a noisy command, so they
        # flicker: benched against R20261129-run2 the raw rule gave
        # brake/0/brake/0 at 0.3. On an actuator with 0.82-1.06 s of dead
        # stroke, chatter is the WORST case -- the slack is released and
        # retaken and the pads never arrive. Once a trigger fires, hold the
        # brake for this long past the LAST trigger. A genuine stop command
        # clears it early via the stop branch above.
        self.declare_parameter('brake_hold_s', 1.0)

        # ---- LAUNCH ASSIST, rebuilt 2026-11-29 (session 4) ----------------
        # The voltage model above removes the need for a floor, a latch and a
        # release ceiling: a small speed request now produces a small but REAL
        # voltage instead of nearly none, so there is no dead zone to fall
        # back into and nothing to oscillate about.
        #
        # ONE thing the model cannot capture: STATIC friction is larger than
        # kinetic. 1.230 V held for 349 s in run5 never broke the kart loose,
        # yet 1.260 V sustained 0.574 m/s once it was rolling. So the single
        # surviving assist is "hold at least launch_volts while the planner is
        # asking to move and we are not moving yet".
        #
        # 1.40 V is the operator's own measurement, 2026-11-29: "we need
        # around 1.3 or 1.4 V for the vehicle to move; 1.4 is when it will
        # start to move". It is deliberately above the 1.26 V sustain value.
        #
        # WIDE HYSTERESIS, so this cannot pulse the way the old floor did:
        # it ARMS only below launch_arm_speed (genuinely stopped) and RELEASES
        # only above launch_release_speed (clearly rolling, and above the
        # +/-0.17 m/s the INS is worth at low speed). Between the two it holds
        # whatever state it is in. launch_assist_max_s only bounds how long we
        # will push a kart that is not responding at all -- chocked wheel,
        # dragging brake, ESC never armed -- before backing off and SAYING SO,
        # instead of sitting at 1.40 V in silence.
        self.declare_parameter('launch_volts', 1.40)          # V, breakaway
        self.declare_parameter('launch_arm_speed', 0.15)      # m/s, below this: arm
        self.declare_parameter('launch_release_speed', 0.60)  # m/s, above this: release
        self.declare_parameter('launch_assist_max_s', 4.0)    # s, then give up and warn
        self.declare_parameter('throttle_arm_brake_s', 1.5)
        self.declare_parameter('throttle_arm_release_s', 0.5)

        self.port = self.get_parameter('port').value
        self.rate = float(self.get_parameter('rate_hz').value)
        self.cmd_timeout = float(self.get_parameter('command_timeout').value)

        # ---- state -------------------------------------------------------
        self.last_cmd: Control | None = None
        self.last_cmd_time = 0.0
        self.gear = GearReport.DRIVE
        self.requested_mode = ControlModeReport.MANUAL
        self.velocity = 0.0          # m/s, signed, along heading
        self.yaw_rate = 0.0
        self.heading = None          # from IMU orientation, for signing
        self.throttle_out = 0.0      # rate-limited, what actually goes on the wire
        self.throttle_armed = False  # has the ESC seen its brake press?
        self._assist_t0 = None       # monotonic start of the current launch
                                     # assist episode, None when not assisting
        self._assist_gave_up = False # assist ran past launch_assist_max_s
        self._prev_target_v = None   # for d(target_v)/dt -- see _longitudinal()
        self._prev_target_t = None
        self._braking = False        # for a single log line per episode
        self._brake_until = 0.0      # monotonic deadline -- see brake_hold_s
        self.arm_started = None      # wall time the arming sequence began
        self.last_tick = None
        self._vel_warned = False

        self._vel_stale_warned = False
        self.last_velocity_time = 0.0
        # ---- serial link ---------------------------------------------------
        self.link = Esp32Link(self.port, int(self.get_parameter('baud').value))
        try:
            self.link.open()
            self.get_logger().info(f'ESP32 link open on {self.port}')
        except Exception as e:
            self.get_logger().error(f'cannot open {self.port}: {e}')
            raise

        # ---- QoS ------------------------------------------------------------
        # Status topics: component_state_monitor requires RELIABLE / VOLATILE
        # depth 1, and warns below 5 Hz, errors below 1 Hz. We publish at 50.
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        # vehicle_cmd_gate publishes TRANSIENT_LOCAL depth 1.
        cmd_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )

        # ---- interfaces -----------------------------------------------------
        self.create_subscription(Control, '/control/command/control_cmd',
                                 self.on_control_cmd, cmd_qos)
        self.create_subscription(GearCommand, '/control/command/gear_cmd',
                                 self.on_gear_cmd, cmd_qos)
        self.create_subscription(Vector3Stamped, '/filter/velocity',
                                 self.on_velocity, sensor_qos)
        self.create_subscription(Imu, '/imu/data', self.on_imu, sensor_qos)

        self.pub_vel = self.create_publisher(
            VelocityReport, '/vehicle/status/velocity_status', status_qos)
        self.pub_steer = self.create_publisher(
            SteeringReport, '/vehicle/status/steering_status', status_qos)
        self.pub_mode = self.create_publisher(
            ControlModeReport, '/vehicle/status/control_mode', status_qos)
        # RAW SHAFT DEBUG, added 2026-10-01 for the D-37 regression.
        # /vehicle/status/steering_status carries the TIRE angle, which this node
        # derives from the shaft by dividing by the per-side ratio -- while the
        # command path multiplies by that same ratio. So checking the reported
        # tire angle against the commanded one CANNOT detect a ratio fault: the
        # two errors cancel and it agrees by construction. D-37 was exactly that
        # class of bug (commanded 22.5 deg of tire, tire reached 4.96) and it was
        # invisible from ROS for the same reason.
        #
        # The shaft is the independent witness. At +10 deg of tire the shaft must
        # sit near +44.6 deg (x4.457 left); if the ratio is being skipped it
        # parks at +10. Those are 331 vs 74 ADC counts from centre -- not a
        # judgement call.
        self.pub_shaft = self.create_publisher(
            Float32, '/vehicle/debug/steer_shaft_deg', 10)
        self.pub_adc = self.create_publisher(
            Int32, '/vehicle/debug/steer_adc', 10)
        # Item 16 needs the brake pot over ROS for the same reason item 15
        # needed the shaft: the interface owns /dev/ttyUSB2, so $T cannot be
        # read alongside it, and a value derived from the command is circular.
        self.pub_brake_raw = self.create_publisher(
            Int32, '/vehicle/debug/brake_adc', 10)
        self.pub_brake_cmd = self.create_publisher(
            Float32, '/vehicle/debug/brake_cmd', 10)
        # The DAC voltage the ESC actually sees. Item 17 grades against the
        # measured 1.14-1.66 V band, and until 2026-10-01 nothing carried it.
        self.pub_dac = self.create_publisher(
            Float32, '/vehicle/debug/dac_v', 10)

        self.pub_gear = self.create_publisher(
            GearReport, '/vehicle/status/gear_status', status_qos)

        self.srv_mode = self.create_service(
            ControlModeCommand, '/control/control_mode_request',
            self.on_control_mode_request)

        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            'vehicle interface up. authority: '
            f"steer={self.get_parameter('enable_steering').value} "
            f"brake={self.get_parameter('enable_brake').value} "
            f"throttle={self.get_parameter('enable_throttle').value}")

    # ---- subscriptions ------------------------------------------------------
    def on_control_cmd(self, msg: Control) -> None:
        # The gate publishes TRANSIENT_LOCAL depth 1, so on connect we receive
        # one LATCHED command that may be arbitrarily old. Acting on it would
        # mean obeying a stale setpoint at startup.
        age = self._stamp_age(msg.stamp)
        if age is not None and age > self.cmd_timeout:
            self.get_logger().warn(
                f'ignoring stale latched control_cmd ({age:.1f}s old)',
                throttle_duration_sec=5.0)
            return
        self.last_cmd = msg
        self.last_cmd_time = time.time()

    def on_gear_cmd(self, msg: GearCommand) -> None:
        self.gear = msg.command

    def on_velocity(self, msg: Vector3Stamped) -> None:
        """Xsens INS velocity, ENU. Project onto heading to get a SIGNED speed.

        Never use hypot()/norm here. The Ouster is mounted 180 deg from the
        direction of travel, and an unsigned speed told the EKF the kart was
        moving forward while it moved backward -- the bug that cost a day and
        took NVTL from 1.77 to 3.11 once fixed.
        """
        # NOTE vz is deliberately ignored, not just unused: at standstill on
        # 2026-09-15 it read a steady -0.327 m/s, i.e. the INS claiming the
        # kart sinks at 33 cm/s. GNSS vertical velocity is far noisier than
        # horizontal and we do not need it -- but never fold it into a norm.
        vx, vy = msg.vector.x, msg.vector.y
        if self.heading is None:
            self.velocity = math.hypot(vx, vy)   # unsigned until heading known
            if not self._vel_warned:
                self.get_logger().warn(
                    'no IMU heading yet -- velocity is UNSIGNED, do not drive')
                self._vel_warned = True
            return
        v = vx * math.cos(self.heading) + vy * math.sin(self.heading)
        # D-31 deadband -- see the parameter declaration for why.
        dead = float(self.get_parameter('velocity_deadband').value)
        self.velocity = 0.0 if abs(v) < dead else v
        self.last_velocity_time = time.time()      # D-32 staleness watchdog

    def _velocity_or_zero(self) -> float:
        """D-32. Report 0 and warn if the INS velocity stream has gone quiet.

        Never repeat the last reading: see the velocity_timeout declaration.
        """
        age = time.time() - self.last_velocity_time
        if age > float(self.get_parameter('velocity_timeout').value):
            if not self._vel_stale_warned:
                self.get_logger().warn(
                    f'/filter/velocity stale for {age:.1f}s -- reporting 0. '
                    'The Xsens INS leaves GNSS-fusion mode when stationary '
                    '(filter_mode 0); DRIVE A FEW METRES to bring it back.')
                self._vel_stale_warned = True
            return 0.0
        self._vel_stale_warned = False
        return float(self.velocity)

    def on_imu(self, msg: Imu) -> None:
        self.yaw_rate = msg.angular_velocity.z
        q = msg.orientation
        self.heading = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    # ---- service ------------------------------------------------------------
    def on_control_mode_request(self, req, resp):
        """operation_mode_transition_manager calls this to engage autonomy."""
        want = req.mode
        if want == ControlModeCommand.Request.AUTONOMOUS:
            ok, why = self._can_engage()
            if not ok:
                self.get_logger().warn(f'AUTONOMOUS refused: {why}')
                resp.success = False
                return resp
            self.requested_mode = ControlModeReport.AUTONOMOUS
            self.get_logger().info('AUTONOMOUS granted')
        else:
            # Requesting MANUAL is also the RESET gesture. A latched ESP32 fault
            # could previously only be cleared by power-cycling the board --
            # nothing on this side ever sent the '$X' frame. Recovery is now two
            # DELIBERATE steps: ask for MANUAL to clear, then ask for AUTONOMOUS
            # to engage. It is never cleared silently as a side effect of asking
            # for autonomy, and the firmware still refuses unless the pad is
            # centred, connected and the angle reads valid -- so a fault whose
            # cause is still present cannot be cleared away.
            t, _ = self.link.state()
            if t.fault:
                self.get_logger().warn(
                    f'clearing latched ESP32 fault '
                    f'({FAULT_NAME.get(t.fault, t.fault)}) on MANUAL request')
                for _ in range(5):
                    self.link.send_clear()
            self.requested_mode = ControlModeReport.MANUAL
            self.get_logger().info('MANUAL')
        resp.success = True
        return resp

    def _can_engage(self) -> tuple[bool, str]:
        if not self.get_parameter('enable_steering').value:
            return False, 'steering authority disabled (enable_steering:=false)'
        if not self.link.fresh(0.3):
            return False, 'no fresh ESP32 telemetry'
        t, _ = self.link.state()
        if t.fault:
            return False, f'ESP32 latched fault: {FAULT_NAME.get(t.fault)}'
        if not t.pad_active:
            # Say WHAT we saw, not just that it failed. flags=None means no
            # telemetry has been parsed at all; flags=0 means the ESP32 is
            # talking but reports the pad as absent (its own 100 ms staleness
            # check), which is a Bluetooth problem, not a wiring one.
            return False, (f'Xbox pad not connected (safety override). '
                           f'flags={t.flags} mode={t.mode} fault={t.fault} '
                           f'axis={t.axis} seq={t.seq}')
        if self.heading is None:
            return False, 'no IMU heading -- velocity sign unknown'
        return True, ''

    # ---- main loop ----------------------------------------------------------
    def tick(self) -> None:
        t, _ = self.link.state()
        # Heartbeat log so the pad/link state is visible without stealing the
        # serial port from this node -- every other tool that opens ttyUSB2
        # reboots the ESP32 and drops the pad.
        self.get_logger().info(
            f'link: pad={"Y" if t.pad_active else "n"} flags={t.flags} '
            f'mode={t.mode} fault={t.fault} axis={t.axis} '
            f'centred={"Y" if (t.axis is not None and abs(t.axis) <= 60) else "n"} '
            f'angle={t.angle_deg} adc={t.steer_adc}',
            throttle_duration_sec=2.0)
        fresh_link = self.link.fresh(0.3)

        # ESP32 owns the real arbitration; we mirror it. If it dropped out of
        # AUTO -- pad deflected, fault latched -- our request is void.
        if t.mode is not None and t.mode != JMODE_AUTO:
            if self.requested_mode == ControlModeReport.AUTONOMOUS and \
                    t.mode == JMODE_FAULT:
                self.get_logger().error(
                    f'ESP32 FAULT ({FAULT_NAME.get(t.fault)}) -- dropping to MANUAL')
                self.requested_mode = ControlModeReport.MANUAL

        engaged = (self.requested_mode == ControlModeReport.AUTONOMOUS
                   and fresh_link)

        cmd_fresh = (self.last_cmd is not None and
                     (time.time() - self.last_cmd_time) < self.cmd_timeout)

        steer_cmd = 0.0
        throttle_cmd = 0.0
        brake_cmd = 0.0
        # D-54, fixed 2026-09-30. steer_shaft was assigned ONLY inside the
        # `engaged and cmd_fresh` branch below but is read unconditionally when
        # the frame is built, so every other path raised
        #   NameError: local variable 'steer_shaft' referenced before assignment
        # and the serial write was abandoned. THE $C FRAME IS THE HEARTBEAT, so
        # the ESP32 received NOTHING -- not a command, not a keepalive -- from
        # this node in any state except fully engaged with a fresh control_cmd.
        # Introduced alongside the D-37 tire->shaft conversion on 2026-09-15 and
        # live ever since; $T came back with seq=0 the whole time, which is the
        # symptom anyone could have read off the wire.
        #
        # It logged 'serial write failed' at ERROR every cycle and was still
        # missed, because all four /vehicle/status/* topics kept publishing at a
        # clean 50 Hz -- Autoware's side looked perfect while the actuator side
        # was deaf.
        steer_shaft = 0.0

        if engaged and cmd_fresh:
            lat = self.last_cmd.lateral
            lon = self.last_cmd.longitudinal

            sign = float(self.get_parameter('steer_sign').value)
            # + is LEFT. Clamp each direction against its own measured limit.
            lim_l = float(self.get_parameter('max_tire_angle_left').value)
            lim_r = float(self.get_parameter('max_tire_angle_right').value)
            want = sign * lat.steering_tire_angle
            steer_cmd = min(want, lim_l) if want >= 0.0 else max(want, -lim_r)
            # D-37. CONVERT TIRE -> SHAFT BEFORE SENDING.
            # The ESP32 closes its loop on the measured SHAFT angle:
            #     target_deg = cmd_rad * 180/pi;  err = target_deg - angle_deg
            # with NO ratio anywhere in the firmware. Sending a tire angle
            # therefore drove the SHAFT to that number: commanded 22.5 deg of
            # tire, the shaft went to 21.5 deg and the tire reached only
            # 4.96 deg -- a fifth of what was asked (measured 2026-09-15,
            # jacked). Path tracking would have failed on the ground with no
            # error reported anywhere.
            steer_shaft = steer_cmd * self._ratio_for(steer_cmd)
            if abs(want - steer_cmd) > 1e-3:
                self.get_logger().warn(
                    f'steering clamped: wanted {math.degrees(want):+.1f} deg, '
                    f'limit {math.degrees(lim_l if want >= 0 else -lim_r):+.1f} deg',
                    throttle_duration_sec=2.0)

            throttle_cmd, brake_cmd = self._longitudinal(lon)
        elif engaged and not cmd_fresh:
            # Engaged but Autoware went quiet: coast and brake gently rather
            # than hold the last setpoint.
            brake_cmd = 0.3
            self.get_logger().warn('control_cmd stale while engaged',
                                   throttle_duration_sec=2.0)

        throttle_enabled = bool(self.get_parameter('enable_throttle').value)

        # ---- D-20 ARMING --------------------------------------------------
        # The ESC needs one brake press before it will accept throttle. Do it
        # once on entering AUTO with throttle authority, and command NO throttle
        # until it is done -- while the brake is applied the throttle signal is
        # cut anyway, so commanding both would achieve nothing.
        if not (engaged and throttle_enabled):
            self.throttle_armed = False        # re-arm on every re-engage
            self.arm_started = None
        elif not self.throttle_armed:
            hold = float(self.get_parameter('throttle_arm_brake_s').value)
            rel = float(self.get_parameter('throttle_arm_release_s').value)
            if self.arm_started is None:
                self.arm_started = time.time()
                self.get_logger().info(
                    'arming throttle: brake pulse (the ESC will not accept '
                    'throttle until it has seen one)')
            el = time.time() - self.arm_started
            if el < hold:
                brake_cmd, throttle_cmd = 1.0, 0.0
            elif el < hold + rel:
                brake_cmd, throttle_cmd = 0.0, 0.0
            else:
                self.throttle_armed = True
                self.get_logger().info('throttle ARMED')

        # ---- D-22 RATE LIMIT ----------------------------------------------
        now = time.time()
        dt = (now - self.last_tick) if self.last_tick else (1.0 / self.rate)
        self.last_tick = now
        dt = min(max(dt, 1e-3), 0.2)
        step = float(self.get_parameter('max_throttle_rate').value) * dt
        want = throttle_cmd if (throttle_enabled and self.throttle_armed) else 0.0
        # Ramp UP at the limited rate. Ramp DOWN immediately: slowing must never
        # be rate limited, only speeding up.
        if want > self.throttle_out:
            self.throttle_out = min(want, self.throttle_out + step)
        else:
            self.throttle_out = want

        try:
            self.link.send_command(
                steer_shaft,
                self.throttle_out,
                brake_cmd if self.get_parameter('enable_brake').value else 0.0,
                mode=MODE_ANGLE,
                arm=engaged,
                auto=engaged,
                brake_auth=bool(self.get_parameter('enable_brake').value),
                throttle_auth=bool(self.get_parameter('enable_throttle').value),
            )
        except Exception as e:
            self.get_logger().error(f'serial write failed: {e}',
                                    throttle_duration_sec=2.0)

        self._publish_status(t)

    def _longitudinal(self, lon) -> tuple[float, float]:
        """Map Autoware's longitudinal command to throttle/brake in 0..1.

        Throttle comes from the MEASURED inverse plant model (see
        _throttle_for_speed and the vehicle_interface.param.yaml header):
        3 points, 2026-11-29, slope 4.30 (m/s)/V about a 1.1265 V intercept.
        The firmware ceiling of 1.66 V makes 2.29 m/s the top speed, so
        max_speed is 2.3 and a 3 m/s request saturates.

        Still open loop: nothing here corrects on measured speed. A closed
        loop on /filter/velocity wants a proper voltage sweep first; the model
        rests on only three points and one of them is a zero.
        """
        max_speed = float(self.get_parameter('max_speed').value)
        target_v = lon.velocity
        accel = lon.acceleration if lon.is_defined_acceleration else 0.0

        # STOP vs CRAWL, corrected 2026-10-27.
        # This threshold was 0.05 m/s, which is ABOVE what Autoware commands
        # during a start from rest: the trajectory is SPATIAL, so its velocity
        # at the ego is ~0.001 m/s and the controller faithfully emits ~0.026.
        # The interface read that as "commanded stop" and applied brake 0.2 --
        # so an engaged, correctly-planned vehicle was being BRAKED, never
        # moved, never advanced along the trajectory, and never saw a larger
        # command. Measured 2026-10-27: velocity 0.0126..0.0261, accel 0 (the
        # PID leaves is_defined_acceleration False, so accel reads 0.0 here).
        # A genuine stop command drives velocity to ~0 exactly, so 0.005 still
        # catches it while leaving room for a legitimate crawl request.
        if target_v <= 0.005 and accel <= 0.0:          # entry unchanged
            # Commanded stop. Brake proportional to requested deceleration.
            #
            # FIXED 2026-12-11 (D-76, R20261210-run2b).  This used `accel`,
            # which is 0.0 whenever is_defined_acceleration is False -- and
            # Autoware's PID leaves it False on EVERY message (166/166 in the
            # planner stop at t=85.5-90.5).  So every planner stop braked at the
            # 0.2 floor (brake_cmd 204/1023) however hard the planner asked: it
            # asked for -3.37 m/s2 and the kart managed -0.18 m/s2; at rest the
            # same 0.2 let it roll BACKWARDS at up to 0.45 m/s.
            # The PID fills `acceleration` even with the flag False (-3.37
            # stopping, -1.5 stopped), so a STOP reads the raw field.  Floor is
            # brake_prepos (0.30), not 0.2: below the pre-position the pads
            # have not even reached the disc (dead stroke, section 20).
            stop_acc = min(0.0, float(lon.acceleration))
            brake = min(1.0, abs(stop_acc) * float(self.get_parameter('brake_gain').value))
            self._assist_t0 = None           # a real stop ends any assist
            self._assist_gave_up = False
            self._braking = False
            self._brake_until = 0.0
            return 0.0, max(brake, float(self.get_parameter('brake_prepos').value))

        err = target_v - self.velocity
        throttle, throttle_v = self._throttle_for_speed(target_v)

        # ---- DECELERATION AUTHORITY, added 2026-11-29 ----------------------
        # This replaces a single `if err < -0.5` overspeed branch whose gain
        # (0.2) could not stop this vehicle, and which never fired at all in
        # the case that mattered.
        #
        # MEASURED, R20261129-run2 t+16..t+20, obstacle_stop active:
        #    t   speed  cmd_v   dac_v  brake_cmd
        #   16   1.389  3.195   1.520     0.0
        #   17   1.241  2.699   1.439     0.0
        #   18   0.997  0.934   0.000     0.0
        #   19   0.277  0.104   0.000     0.0
        # Note cmd_v is ABOVE speed until t+18: the throttle map is ~60%
        # optimistic (section 44), so the kart is always slower than commanded.
        # An "am I faster than asked" test therefore stays silent through the
        # entire approach. The signal that is unambiguous is the COMMAND
        # COLLAPSING: -0.496 then -1.765 m/s^2. That is the planner saying stop.
        #
        # So there are two triggers, and either one is enough:
        #   (a) the command is falling faster than brake_cmd_decel, or
        #   (b) we are genuinely moving and going faster than asked.
        #
        # (b) is gated on brake_decel_min_speed because self.velocity comes
        # from /filter/velocity and the Xsens drops out of GNSS fusion when
        # stationary -- a steady -0.17 m/s was observed on a motionless kart
        # on 2026-11-29. Below 0.5 m/s that bias is the same size as the
        # signal, and the kart stops by coasting in under a metre anyway.
        #
        # NEITHER trigger fires while the launch floor is latched. During a
        # start from rest the INS bias could otherwise read as overspeed and
        # brake the vehicle -- which is the 63-second AB2 deadlock, rebuilt.
        now_m = time.monotonic()
        cmd_decel = 0.0
        if self._prev_target_t is not None:
            dt_c = now_m - self._prev_target_t
            if 1e-3 < dt_c < 1.0:
                cmd_decel = (self._prev_target_v - target_v) / dt_c
        self._prev_target_v, self._prev_target_t = target_v, now_m

        decel_err = self.velocity - target_v
        moving = self.velocity > float(self.get_parameter('brake_decel_min_speed').value)
        trig_cmd = cmd_decel > float(self.get_parameter('brake_cmd_decel').value)
        trig_err = moving and decel_err > float(self.get_parameter('brake_decel_err').value)

        if trig_cmd or trig_err:
            self._brake_until = now_m + float(self.get_parameter('brake_hold_s').value)

        # GATING. An earlier version read `and not self._launch_latched`,
        # which inhibited braking whenever the launch floor was latched -- and
        # the floor WAS latched during the lurch, so the brake was blocked at
        # exactly the moment it was needed. The floor is gone now, but the
        # same hazard applies to the launch assist, so keep the gate narrow:
        # the only real risk is the INS bias at standstill (a steady
        # -0.17 m/s on a motionless kart). Once genuinely moving, braking is
        # always allowed; at rest it is inhibited only while assisting.
        allow_brake = (self.velocity
                       > float(self.get_parameter('brake_decel_min_speed').value)
                       or self._assist_t0 is None)
        if now_m < self._brake_until and allow_brake:
            brake = (float(self.get_parameter('brake_prepos').value)
                     + float(self.get_parameter('brake_decel_gain').value)
                     * max(0.0, decel_err))
            brake = min(1.0, brake)
            if not self._braking:
                self._braking = True
                self.get_logger().info(
                    f'BRAKING: cmd {target_v:.2f} m/s vs actual '
                    f'{self.velocity:.2f}, command decel {cmd_decel:.2f} m/s2 '
                    f'-> brake {brake:.2f} (trigger: '
                    f'{"cmd-collapse" if trig_cmd else "overspeed"})')
            return 0.0, brake
        if self._braking:
            self._braking = False
            self.get_logger().info(
                f'brake released: cmd {target_v:.2f} m/s, actual '
                f'{self.velocity:.2f}', throttle_duration_sec=2.0)

        # ---- LAUNCH ASSIST -------------------------------------------------
        # All that is left of the old floor / latch / ceiling / kick stack.
        # See the parameter block in __init__ for why, and section 54 of the
        # session log for what each of those five hacks was compensating for.
        #
        # THE VEHICLE STILL CANNOT CREEP, and that is now a physical statement
        # rather than a software one: volts_min_move (1.26 V) is about
        # 0.57 m/s, so a request slower than that is honoured as 0.57 m/s.
        # A request to STOP is different in kind and already returned above.
        lv = float(self.get_parameter('launch_volts').value)
        arm = float(self.get_parameter('launch_arm_speed').value)
        rel = float(self.get_parameter('launch_release_speed').value)
        max_s = float(self.get_parameter('launch_assist_max_s').value)

        if throttle_v >= lv:
            # The model already asks for breakaway voltage or more. Nothing to
            # add, and nothing to hold on to.
            if self._assist_t0 is not None:
                self.get_logger().info(
                    f'launch assist off: planner now asks {target_v:.2f} m/s '
                    f'= {throttle_v:.3f} V, at or above the {lv:.2f} V assist')
            self._assist_t0 = None
            self._assist_gave_up = False
            return throttle, 0.0

        if self._assist_t0 is None:
            if self.velocity >= arm or self._assist_gave_up:
                # Rolling slowly under the model's own voltage. Leave it alone;
                # arming here is what made the old floor pulse.
                #
                # _assist_gave_up is the re-arm interlock. The give-up branch
                # below now CLEARS _assist_t0 (so brake authority comes back,
                # see the allow_brake gate above), which on its own would let
                # this branch re-arm on the very next cycle and hold 1.40 V in
                # a 4-second loop for ever. The flag is what stops that. It is
                # cleared only by a commanded stop, by the planner asking for
                # at least launch_volts, or by the kart actually rolling.
                return throttle, 0.0
            self._assist_t0 = now_m
            self._assist_gave_up = False
            self.get_logger().info(
                f'launch assist ON: planner wants {target_v:.2f} m/s '
                f'({throttle_v:.3f} V), holding {lv:.2f} V to break away')
        elif self.velocity >= rel:
            self.get_logger().info(
                f'launch assist released: rolling at {self.velocity:.2f} m/s, '
                f'handing back to the model at {throttle_v:.3f} V')
            self._assist_t0 = None
            self._assist_gave_up = False
            return throttle, 0.0

        if now_m - self._assist_t0 > max_s:
            if not self._assist_gave_up:
                self._assist_gave_up = True
                self.get_logger().warning(
                    f'launch assist GAVE UP: {max_s:.1f} s at {lv:.2f} V and '
                    f'still only {self.velocity:.2f} m/s. Check the brake, the '
                    f'ESC arm state (D-20) and the pad before retrying.')
            # The assist is over, so stop claiming it is running. _assist_t0 is
            # read by the allow_brake gate above; leaving it set here inhibited
            # the deceleration brake for every speed below brake_decel_min_speed
            # (0.5 m/s) for the rest of the run. Re-arming is prevented by
            # _assist_gave_up, not by this timestamp.
            self._assist_t0 = None
            return throttle, 0.0

        return self._volts_to_throttle(lv), 0.0

    # ---- the firmware's throttle<->DAC curve, both directions -------------
    # blink_example_main.c:throttle_to_voltage, motor_start_voltage 1.14,
    # speed_cap_voltage 1.66, trigger_start_fraction 0.25. Kept here so the
    # volts in our log are the volts on the wire.

    @staticmethod
    def _throttle_to_volts(throttle: float) -> float:
        ms, sc, tsf = 1.14, 1.66, 0.25
        if throttle <= tsf:
            return (throttle / tsf) * ms
        return ms + ((throttle - tsf) / (1.0 - tsf)) * (sc - ms)

    @staticmethod
    def _volts_to_throttle(volts: float) -> float:
        """Inverse of _throttle_to_volts, clamped to 0..1."""
        ms, sc, tsf = 1.14, 1.66, 0.25
        if volts <= 0.0:
            return 0.0
        if volts <= ms:
            return max(0.0, min(tsf, (volts / ms) * tsf))
        return max(0.0, min(1.0, tsf + ((volts - ms) / (sc - ms)) * (1.0 - tsf)))

    def _throttle_for_speed(self, target_v: float) -> tuple[float, float]:
        """Commanded speed -> (throttle 0..1, the DAC volts it should produce).

        The measured inverse plant model. See the parameter block in __init__
        for the three points it is fitted to and what is still owed.
        """
        v0 = float(self.get_parameter('volts_zero_speed').value)
        k = max(0.1, float(self.get_parameter('mps_per_volt').value))
        vmin = float(self.get_parameter('volts_min_move').value)
        vmax = float(self.get_parameter('volts_ceiling').value)
        volts = v0 + max(0.0, target_v) / k
        volts = max(vmin, min(vmax, volts))
        return self._volts_to_throttle(volts), volts

    def _publish_status(self, t) -> None:
        now = self.get_clock().now().to_msg()

        v = VelocityReport()
        v.header.stamp = now
        v.header.frame_id = 'base_link'      # required by Autoware
        v.longitudinal_velocity = self._velocity_or_zero()   # D-32
        v.lateral_velocity = 0.0
        v.heading_rate = float(self.yaw_rate)
        self.pub_vel.publish(v)

        s = SteeringReport()
        s.stamp = now
        s.steering_tire_angle = float(self._measured_tire_angle(t))
        self.pub_steer.publish(s)

        m = ControlModeReport()
        m.stamp = now
        if t.mode == JMODE_AUTO and self.requested_mode == ControlModeReport.AUTONOMOUS:
            m.mode = ControlModeReport.AUTONOMOUS
        elif t.mode == JMODE_FAULT:
            m.mode = ControlModeReport.DISENGAGED
        else:
            m.mode = ControlModeReport.MANUAL
        self.pub_mode.publish(m)

        g = GearReport()
        g.stamp = now
        g.report = self.gear
        if t.angle_deg is not None:
            m = Float32(); m.data = float(t.angle_deg); self.pub_shaft.publish(m)
        if t.steer_adc is not None:
            m = Int32(); m.data = int(t.steer_adc); self.pub_adc.publish(m)
        # The telemetry attribute is brake_adc, not brake_raw. getattr with a
        # default would have silently published nothing at all.
        if t.brake_adc is not None:
            m = Int32(); m.data = int(t.brake_adc); self.pub_brake_raw.publish(m)
        if t.brake_cmd is not None:
            m = Float32(); m.data = float(t.brake_cmd); self.pub_brake_cmd.publish(m)
        if getattr(t, 'dac_v', None) is not None:
            m = Float32(); m.data = float(t.dac_v); self.pub_dac.publish(m)

        self.pub_gear.publish(g)

    def _ratio_for(self, signed_angle: float) -> float:
        """Shaft-per-tire ratio for the side being asked for. POSITIVE = LEFT.

        Falls back to the symmetric steering_ratio if the per-side parameters
        are left at zero, so an old config cannot silently produce a ratio of 0.
        """
        left = float(self.get_parameter('steering_ratio_left').value)
        right = float(self.get_parameter('steering_ratio_right').value)
        r = left if signed_angle >= 0.0 else right
        if r <= 1e-6:
            r = float(self.get_parameter('steering_ratio').value)
        return max(1e-6, r)

    def _measured_tire_angle(self, t) -> float:
        """Shaft angle (deg, from $T) -> tire angle (rad).

        MEASURED 2026-09-15 (VEH-09): 4.457:1 left, 4.983:1 right. Autoware's
        MPC consumes this, so the number matters on the ground.
        """
        if t.angle_deg is None:
            return 0.0
        sign = float(self.get_parameter('steer_sign').value)
        shaft = sign * math.radians(t.angle_deg)
        # D-37: divide by the ratio for the side we are actually ON.
        return shaft / self._ratio_for(shaft)

    def _stamp_age(self, stamp) -> float | None:
        try:
            secs = stamp.sec + stamp.nanosec * 1e-9
            if secs <= 0:
                return None
            now = self.get_clock().now().nanoseconds * 1e-9
            return now - secs
        except Exception:
            return None

    def shutdown(self) -> None:
        """Insist on a safe state. The ESP32 also faults on its own if we simply
        stop, but saying it explicitly is cheaper than relying on that."""
        try:
            for _ in range(10):
                self.link.send_safe()
                time.sleep(0.02)
        except Exception:
            pass
        self.link.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GokartVehicleInterface()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
