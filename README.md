# gokart_vehicle_interface

The ROS 2 vehicle interface for an autonomous electric go-kart running
[Autoware Universe](https://github.com/autowarefoundation/autoware) on ROS 2 Humble
(NVIDIA Jetson AGX Orin).

**Author:** Nishant Pushparaju

**Docs:** [autoware-buggy.pages.dev](https://autoware-buggy.pages.dev/docs/stacks/control-and-vehicle-interface/)

---

## What it is

A single Python node, `gokart_vehicle_interface`. It sits between Autoware's control output
and the kart's embedded controller. It takes Autoware's `Control` command (a tire angle and
a target speed) and turns it into steering, brake and throttle set-points. It sends them over
USB serial to an ESP32, which is the only thing that drives an actuator: steering through a
motor controller on CAN, throttle through an I2C DAC, and the brake through PWM. Going the
other way, it reads the ESP32's telemetry and the Xsens INS and publishes the
`/vehicle/status/*` topics Autoware needs. It also serves the control-mode service, without
which Autoware never grants `AUTONOMOUS`.

The Jetson never transmits on the CAN bus; to the Jetson the bus is read-only. All actuation
goes over the serial link to the ESP32, and the ESP32's own safety behaviour (gamepad
override, e-stop, command watchdog, steering end stops) keeps working if this node or the
whole Jetson goes away.

It replaced an earlier stub that made up vehicle status from the localization pose, commanded
nothing, and always reported `AUTONOMOUS`.

## Status

| What | Status |
|---|---|
| All three actuators (steering, brake, throttle) under Autoware, full autonomous A->B (58 m) | **Field-proven** (2026-10-02) |
| Command delivery over the serial link: 99.97%, about 40 ms median round trip with the wheel moving (about 25 ms idle) | Measured on the bench, wheels clear (2026-09-22) |
| Inverse plant throttle model and launch assist (written 2026-11-29) | **Demonstrated in the field** (2026-12-10, two supervised runs; start from rest in one of them) |
| Commanded-stop brake fix (D-76, 2026-12-11) | **Applied, not yet driven.** Do the wheels-up check before any drive (see [Safety](#safety)) |
| Braking deceleration and stopping distance | **Never measured** |
| `max_tire_angle_right` | A lower bound; still needs re-measuring |
| `brake_gain` | A placeholder value. Since 2026-12-11 it sets how hard every commanded stop brakes |

The full evidence and the defect register are on the docs site:
[control and the vehicle interface](https://autoware-buggy.pages.dev/docs/stacks/control-and-vehicle-interface/#what-is-not-proven)
and [known issues](https://autoware-buggy.pages.dev/docs/reference/known-issues/).

## Architecture

```mermaid
flowchart LR
  subgraph AW["Autoware Universe (Jetson)"]
    CTRL["trajectory_follower<br/>MPC + PID"]
    GATE["vehicle_cmd_gate"]
    OMT["operation_mode_transition_manager"]
    CTRL --> GATE
  end
  INS["Xsens INS<br/>/filter/velocity, /imu/data"]
  subgraph VI["gokart_vehicle_interface (50 Hz)"]
    LAT["lateral<br/>per-side clamp,<br/>tire angle to shaft angle"]
    LON["longitudinal<br/>stop / brake / launch assist /<br/>voltage model / rate limit"]
    STAT["status publisher"]
  end
  GATE -->|"/control/command/control_cmd"| LAT
  GATE -->|"/control/command/control_cmd"| LON
  OMT <-->|"/control/control_mode_request"| VI
  INS --> STAT
  LAT -->|"$C frame, 50 Hz"| ESP
  LON -->|"$C frame, 50 Hz"| ESP
  subgraph ESPB["ESP32 (only actuator owner)"]
    ESP["MANUAL / AUTO / FAULT<br/>gamepad always wins<br/>200 ms watchdog, e-stop"]
    ESP --> STEER["CAN: steering motor controller"]
    ESP --> THR["I2C DAC: throttle"]
    ESP --> BRK["PWM: brake actuator"]
  end
  ESP -->|"$T telemetry, ~50 Hz"| STAT
  STAT -->|"/vehicle/status/*"| AW
```

The status path and the command path are independent. The four `/vehicle/status/*` topics
can publish a clean 50 Hz while nothing reaches the actuators. Check the ESP32 side too (the
echoed `seq` in `$T`, or the debug topics below).

## Interfaces

### Subscribed

| Topic | Type | QoS | Use |
|---|---|---|---|
| `/control/command/control_cmd` | `autoware_control_msgs/msg/Control` | RELIABLE, TRANSIENT_LOCAL, depth 1 | `lateral.steering_tire_angle`, `longitudinal.velocity`, `longitudinal.acceleration`. A latched command older than `command_timeout` is ignored |
| `/control/command/gear_cmd` | `autoware_vehicle_msgs/msg/GearCommand` | RELIABLE, TRANSIENT_LOCAL, depth 1 | Stored and echoed back as `GearReport`; it does not actuate anything |
| `/filter/velocity` | `geometry_msgs/msg/Vector3Stamped` | BEST_EFFORT, depth 10 | ENU velocity, projected onto the IMU heading to give a **signed** speed (`vz` ignored) |
| `/imu/data` | `sensor_msgs/msg/Imu` | BEST_EFFORT, depth 10 | Yaw rate, and the heading used to sign the velocity |

### Published

| Topic | Type | Rate | Content |
|---|---|---|---|
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | `rate_hz` | Signed longitudinal speed, `frame_id: base_link`, `heading_rate` from the IMU. Reported as 0 inside `velocity_deadband` and when `/filter/velocity` is stale |
| `/vehicle/status/steering_status` | `autoware_vehicle_msgs/msg/SteeringReport` | `rate_hz` | Measured tire angle: the shaft angle from `$T` divided by the per-side ratio |
| `/vehicle/status/control_mode` | `autoware_vehicle_msgs/msg/ControlModeReport` | `rate_hz` | `AUTONOMOUS` (1) only when the ESP32 is in AUTO **and** autonomy was granted; `DISENGAGED` (5) when the ESP32 is in FAULT; otherwise `MANUAL` (4) |
| `/vehicle/status/gear_status` | `autoware_vehicle_msgs/msg/GearReport` | `rate_hz` | Echo of the last `GearCommand` (default `DRIVE`). Do not trust it |
| `/vehicle/debug/steer_shaft_deg` | `std_msgs/msg/Float32` | `rate_hz`, once `$T` is seen | Steering shaft angle from the ESP32, degrees. An independent check on the tire-to-shaft ratio |
| `/vehicle/debug/steer_adc` | `std_msgs/msg/Int32` | `rate_hz`, once `$T` is seen | Raw steering potentiometer counts |
| `/vehicle/debug/brake_adc` | `std_msgs/msg/Int32` | `rate_hz`, once `$T` is seen | Raw brake potentiometer counts |
| `/vehicle/debug/brake_cmd` | `std_msgs/msg/Float32` | `rate_hz`, once `$T` is seen | The brake command the ESP32 actually applies, in counts (0-1023) |
| `/vehicle/debug/dac_v` | `std_msgs/msg/Float32` | `rate_hz`, once `$T` is seen | The throttle DAC voltage on the wire |

Status topics use RELIABLE / VOLATILE / depth 1, which is what Autoware's
`component_state_monitor` expects. Debug topics use the default depth-10 profile.

### Served

| Service | Type | Caller |
|---|---|---|
| `/control/control_mode_request` | `autoware_vehicle_msgs/srv/ControlModeCommand` | `operation_mode_transition_manager` |

The node grants `AUTONOMOUS` only if all of these hold. Otherwise it logs
`AUTONOMOUS refused: <reason>`:

- `enable_steering` is true;
- `$T` telemetry arrived in the last 0.3 s;
- the ESP32 reports no latched fault;
- the ESP32 reports the gamepad connected;
- an IMU heading has been received, so the velocity sign is known.

A `MANUAL` request is also the reset gesture. If the ESP32 has a latched fault, the node sends
the `$X` clear frame five times. The firmware still refuses unless the pad is centred and
connected and the steering angle reads valid. The host cannot clear an operator e-stop on its
own: the operator must first hold both shoulder buttons (see [Safety](#safety)).

## Parameters

### `config/vehicle_interface.param.yaml`

The launch file loads this file, so for these keys the YAML value is what runs. "Code
default" is the `declare_parameter` value, which is used only if the YAML is not loaded.

| Key | YAML | Code default | Meaning |
|---|---|---|---|
| `baud` | 115200 | 115200 | Serial baud rate to the ESP32 |
| `rate_hz` | 50.0 | 50.0 | Main loop rate. One `$C` frame and one set of status messages per tick |
| `command_timeout` | 0.5 | 0.5 | s. A `control_cmd` older than this is stale: while engaged the node commands throttle 0 and brake 0.3 |
| `steering_ratio` | 4.72 | 1.0 | Symmetric shaft:tire ratio. Fallback only, used if a per-side ratio is zero |
| `steering_ratio_left` | 4.457 | 4.457 | Shaft degrees per tire degree, left. Measured 2026-09-15 |
| `steering_ratio_right` | 4.983 | 4.983 | Shaft degrees per tire degree, right. Measured 2026-09-15 |
| `max_tire_angle` | 0.2927 | 0.70 | rad. Declared but **not read**: the per-side limits below are what clamp |
| `steer_sign` | 1.0 | 1.0 | +1 means a positive command steers left (REP-103). Verified on the vehicle 2026-09-08 |
| `velocity_deadband` | 0.15 | 0.15 | m/s. Below this, speed is reported as exactly 0. Parked INS noise otherwise blocks pose initialisation |
| `max_tire_angle_left` | 0.3928 | 0.70 | rad (22.50 deg). Left clamp, measured from two full-lock circles |
| `max_tire_angle_right` | 0.2927 | 0.70 | rad (16.77 deg). Right clamp, a deliberate **lower bound**. Re-measure |
| `max_speed` | 2.3 | 2.3 | m/s. Derived ceiling of the throttle model. Read but **has no effect**: the real ceiling is `volts_ceiling` |
| `volts_zero_speed` | 1.1265 | 1.1265 | V. Intercept of the measured speed-vs-DAC-voltage fit |
| `mps_per_volt` | 4.30 | 4.30 | (m/s)/V. Slope of the same fit |
| `volts_ceiling` | 1.66 | 1.66 | V. The firmware's cruise ceiling; caps the throttle voltage |
| `volts_min_move` | 1.26 | 1.26 | V. Lowest voltage that kept the kart rolling (about 0.57 m/s) |
| `brake_gain` | 0.5 | 0.5 | Brake per m/s² of commanded deceleration in a commanded stop. **Placeholder** |

The linkage is asymmetric: 4.457:1 left and 4.983:1 right, giving 22.5 deg of left lock and
about 17 deg of right lock. That is why there are per-side ratios and clamps. Autoware's
`vehicle_info` takes only one symmetric `max_steer_angle`.

### Set in the launch file or by code default only

| Key | Default | Meaning |
|---|---|---|
| `port` | launch arg `port` | Serial device of the ESP32 (see [Run](#run)) |
| `enable_steering` / `enable_brake` / `enable_throttle` | `false` | Authority gates, one per actuator. See [Safety](#safety) |
| `velocity_timeout` | 0.5 s | If `/filter/velocity` goes quiet for this long, report 0 and warn. The last value is never repeated |
| `max_throttle_rate` | 0.40 /s | Throttle ramp-up limit. The motor controller ignores steps. Ramp-down is immediate |
| `throttle_arm_brake_s` | 1.5 s | Brake pulse on engage. The motor controller needs one brake press before it accepts throttle |
| `throttle_arm_release_s` | 0.5 s | Release time after that pulse, before throttle is allowed |
| `brake_prepos` | 0.30 | Lowest brake value used when braking. It takes up the brake's dead stroke |
| `brake_decel_gain` | 0.6 | Extra brake per m/s of overspeed, on top of `brake_prepos` |
| `brake_cmd_decel` | 0.5 m/s² | Braking trigger: the speed command falling faster than this |
| `brake_decel_err` | 0.30 m/s | Braking trigger: going this much faster than commanded... |
| `brake_decel_min_speed` | 0.5 m/s | ...but only above this speed, where the INS can be trusted |
| `brake_hold_s` | 1.0 s | Keep braking this long after the last trigger (prevents chatter) |
| `launch_volts` | 1.40 V | Breakaway voltage held to start from rest |
| `launch_arm_speed` | 0.15 m/s | Launch assist arms only below this speed |
| `launch_release_speed` | 0.60 m/s | Launch assist releases above this speed |
| `launch_assist_max_s` | 4.0 s | Give up and warn if the kart has not moved by then |

## How the command is built

**Lateral.** Each side is clamped to its own limit (`steer_sign × steering_tire_angle`, positive
is left). The result is multiplied by that side's ratio, because the ESP32 closes its loop on
the **shaft** angle and has no ratio of its own. That shaft angle is sent in radians. The
reported tire angle runs the same chain backwards from the measured shaft angle.

**Longitudinal** (`_longitudinal()`), in priority order:

1. **Commanded stop** (target ≤ 0.005 m/s, and no positive acceleration flagged as defined):
   throttle 0. Brake is
   `max(brake_prepos, min(1, |min(0, longitudinal.acceleration)| × brake_gain))`. This reads the
   raw acceleration field, because Autoware's PID leaves `is_defined_acceleration` false. Changed
   2026-12-11 (D-76): applied, not yet driven.
2. **Deceleration brake:** either the command is collapsing faster than `brake_cmd_decel`, or
   the kart is moving and is more than `brake_decel_err` over the command. Then brake is
   `min(1, brake_prepos + brake_decel_gain × overspeed)`, held for `brake_hold_s`. Below
   `brake_decel_min_speed` this brake is held off while the launch assist is running, so INS
   noise at rest cannot fight a start.
3. **Throttle from a measured inverse plant model:**
   `volts = volts_zero_speed + v / mps_per_volt`, clamped to `[volts_min_move, volts_ceiling]`.
   The firmware's throttle-to-voltage curve is then inverted to get a 0-1 throttle. This is
   open loop: nothing corrects on measured speed.
4. **Launch assist:** from rest, hold at least `launch_volts` until the kart passes
   `launch_release_speed`. Give up with a warning after `launch_assist_max_s`.

After that come the arming brake pulse on each engage with throttle authority, and then the
ramp-up rate limit. If Autoware stops sending commands while engaged, the node applies brake
0.3 instead of holding the last set-point.

## Serial protocol (ESP32 link)

`esp32_link.py` has no ROS imports, so it can be used from a plain script on the bench.

- **Link:** UART at 115200 baud, ASCII, NMEA-style frames:
  `$` + body + `*` + XOR checksum of the body as two hex digits + CRLF. It is ASCII because the
  link shares the ESP32's console UART, so log text arrives on the same line. A `$`-prefixed
  frame can still be found inside that noise.
- **Jetson -> ESP32, `$C`, every tick (50 Hz):**
  `$C,<seq>,<mode>,<steer>,<throttle>,<brake>,<flags>*XX`
  - `seq`: uint8, wraps; the ESP32 echoes it back.
  - `mode`: 0 means `steer` is a duty (clamped to ±0.95); 1 means `steer` is an angle in
    radians. The node always sends 1, except in the safe frame.
  - `throttle` and `brake`: 0..1.
  - `flags` (decimal): bit0 ARM, bit1 request AUTO, bit2 grant brake authority,
    bit3 grant throttle authority.
- **The command frame is the heartbeat.** It is sent every tick in every state. If it stops for
  200 ms, the ESP32 faults out of AUTO by itself.
- **`$X`** asks the ESP32 to clear a latched fault. It is a request, not a command.
- **ESP32 -> Jetson, `$T`, ~50 Hz:** `seq, mode, angle, duty, axis, throttle, flags, fault, crc,
  steer_adc, brake_adc, brake_cmd, brake_fault, cruise_v, dac_v`. The parser needs at least 9
  fields and ignores any extra ones, so newer firmware does not break it. Telemetry `flags`:
  bit0 pad active, bit1 ARM as last received, bit2 ramping. `mode`: 0 MANUAL, 1 AUTO, 2 FAULT.
- **Fault codes:** 0 none, 1 timeout, 2 checksum, 3 pad-lost, 4 adc, 5 can, 6 brake,
  7 ESTOP.
- **Port handling:** the port is opened **once**, with DTR and RTS deasserted, after
  `stty -hupcl`. On this wiring every open of the port pulses the ESP32's auto-reset line, so
  the node deliberately **does not reconnect automatically**. A reconnect would reboot the
  actuation controller mid-drive.
- **Shutdown:** ten zeroed, disarmed `$C` frames 20 ms apart, then close.

Full firmware side, including the arbitration and timeouts:
[embedded firmware and CAN](https://autoware-buggy.pages.dev/docs/stacks/embedded-firmware-and-can/#the-host-link-protocol).

## Build

Requirements: ROS 2 Humble, plus an Autoware workspace that provides
`autoware_control_msgs`, `autoware_vehicle_msgs` and `tier4_vehicle_msgs`, and `pyserial`
(`sudo apt install python3-serial`). The node also calls `stty`. The user running it needs
read/write access to the serial device (usually the `dialout` group).

```bash
cd <ws>/src
git clone https://github.com/ASAS-Labs/gokart_vehicle_interface.git
cd <ws>
source /opt/ros/humble/setup.bash
source <autoware_ws>/install/setup.bash
colcon build --packages-select gokart_vehicle_interface --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch gokart_vehicle_interface vehicle_interface.launch.xml \
  port:=/dev/serial/by-id/<your-cp2102> \
  enable_steering:=true enable_brake:=true enable_throttle:=true
```

| Launch arg | Default | Meaning |
|---|---|---|
| `port` | a `/dev/serial/by-id/...` path for the project's CP2102 adapter | ESP32 serial device. Use your own stable `by-id` path, not `/dev/ttyUSB*` |
| `enable_steering` | `false` | Steering authority. Required to engage at all |
| `enable_brake` | `false` | Brake authority |
| `enable_throttle` | `false` | Throttle authority |
| `vehicle_id` | `$VEHICLE_ID` or `default` | Declared for Autoware compatibility; not used by the node |

The startup log line is the check that the gates are what you meant:

```text
vehicle interface up. authority: steer=True brake=True throttle=True
```

On the project vehicle, Autoware runs with `launch_vehicle:=true launch_vehicle_interface:=false`,
and this node runs in its own terminal. `launch_vehicle` must stay true because it runs
`robot_state_publisher`. The launch file is also written to drop into a vehicle launch package.

Engaging takes **two** AD-API calls, and the first alone moves nothing:

```bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"
ros2 service call /api/operation_mode/enable_autoware_control \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}"
ros2 topic echo /vehicle/status/control_mode --once   # 1 = AUTONOMOUS, 4 = MANUAL, 5 = DISENGAGED
```

Do not open the ESP32 serial port with another tool while this node runs. Each open resets the
ESP32. Use the debug topics instead.

## Safety

This node drives a real vehicle. Read the project's
[safety rules](https://autoware-buggy.pages.dev/docs/safety/safety-rules/) before powering
anything that can move.

- **The e-stop is the gamepad's X button.** It is handled in the ESP32 firmware over
  Bluetooth and bypasses the Jetson entirely. It latches: steering 0, throttle 0, brake
  applied, fault 7. To clear it: release the sticks so they read centred, hold both shoulder
  buttons for one second, then request `MANUAL` (mode 4; mode 0 is `NO_COMMAND`) through this
  node, and confirm the node's `link:` log line reads `fault=0` before re-engaging:

  ```bash
  ros2 service call /control/control_mode_request \
    autoware_vehicle_msgs/srv/ControlModeCommand "{mode: 4}"
  ```

  The host cannot clear an e-stop on its own. The pad must stay connected and in a hand the
  whole time; the ESP32 refuses AUTO without it.
- **Authority is granted per actuator** in a fixed order: steering, then brake, then throttle.
  The order follows which actuator can *add* energy. All three default to `false`, and the
  ESP32 must also be in AUTO before a command reaches an actuator.
- **Speed caps are set upstream** in Autoware (its velocity limit), not in this node.
  The throttle model's derived ceiling is about 2.29 m/s at the 1.66 V DAC limit
  (`volts_ceiling`; `max_speed: 2.3` records it but changes nothing), not a measured top speed. The 1.0 m/s cap used for the 2026-12-10 tests with people
  was a choice. The kart cannot creep: a request below about 0.57 m/s is honoured at about
  0.57 m/s.
- **The brake model is partly placeholder.** `brake_gain` 0.5 is not tuned. Braking
  deceleration and stopping distance have **never been measured**. The brake has a dead stroke
  of about 0.8-1.1 s from fully retracted, and `brake_prepos` exists to take it up.
- **Not yet driven:** the commanded-stop brake fix (D-76, applied 2026-12-11). **Wheels-up check
  first:** with the vehicle on stands and engaged, `/vehicle/debug/brake_cmd` should read about
  767 while holding at rest, not 204 (the old 0.2 floor).
- **Command loss:** if Autoware goes quiet, this node brakes at 0.3. If this node dies or the
  cable is pulled, the ESP32 watchdog drops out of AUTO within 200 ms and the brake follows the
  gamepad trigger (released if untouched). The steering reaches zero duty about 500 ms after the
  last command (measured on the CAN bus, n=20, 2026-09-22).

## Limitations and known issues

- **Open-loop throttle.** The voltage model rests on three measured points. Nothing closes the
  loop on measured speed, and a proper voltage sweep is still owed.
- **No wheel encoder.** Speed comes from the Xsens INS. When the kart is parked, the INS leaves
  GNSS fusion and `/filter/velocity` stops. The node then reports 0 and warns; drive a few metres
  to recover.
- **D-68: no reverse.** `GearReport` just echoes `GearCommand`. A negative target velocity
  takes the commanded-stop branch, so the kart brakes while Autoware may believe it is
  reversing.
- **D-80:** at a low speed cap (such as 1.0 m/s, which sits inside the throttle dead zone), the
  launch assist can time out after 4 s and the kart waits braked. That comes from the chosen
  test speed, not a vehicle fault.
- **D-43 (firmware side):** on command loss, the steering drives harder (about 3.5x the duty)
  for about a quarter second, then ramps to a stop.
- **Steering geometry:** `max_tire_angle_right` is a lower bound. The steering zero (the
  firmware's centre constant compared with the measured centre) is an open item.
- **No automatic serial reconnect** (by design, see above). If the link drops, restart the node.
- `max_tire_angle` and `vehicle_id` are declared but unused, and `max_speed` is read but has no
  effect. `steering_ratio` is a fallback only. `tier4_vehicle_msgs` is declared in `package.xml`
  but not imported, and `pyserial` is required by `setup.py` but not declared in `package.xml`,
  so `rosdep` will not install it.
- The package has no automated tests.

Full register: [known issues](https://autoware-buggy.pages.dev/docs/reference/known-issues/#vehicle-interface).

## Repository layout

```text
gokart_vehicle_interface/
  vehicle_interface.py       ROS 2 node: policy, models, topics, service
  esp32_link.py              serial framing, reader thread, telemetry (no ROS imports)
launch/vehicle_interface.launch.xml
config/vehicle_interface.param.yaml
resource/gokart_vehicle_interface   ament index marker
package.xml, setup.py, setup.cfg
```

## Related

- `ASAS-Labs/Autoware-Buggy`: the main project repository (Autoware configuration, tools, docs
  source); private for now
- Docs site: [autoware-buggy.pages.dev](https://autoware-buggy.pages.dev/), especially
  [control and the vehicle interface](https://autoware-buggy.pages.dev/docs/stacks/control-and-vehicle-interface/),
  [embedded firmware and CAN](https://autoware-buggy.pages.dev/docs/stacks/embedded-firmware-and-can/),
  [parameters](https://autoware-buggy.pages.dev/docs/reference/parameters/),
  [topics and frames](https://autoware-buggy.pages.dev/docs/reference/topics-and-frames/) and
  [autonomous A->B](https://autoware-buggy.pages.dev/docs/operations/autonomous-a-to-b/)

## Licence

Apache License 2.0, as declared in `package.xml` and `setup.py`. The full text is in
[`LICENSE`](LICENSE).

## Author

Nishant Pushparaju. Designed, built and tested by the author as part of the Autoware-Buggy
project.
