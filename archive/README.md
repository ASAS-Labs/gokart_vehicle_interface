# Archived — NOT for operational use

## `steer_oscillate.py`

Drives the REV BLDC steering motor from the Jetson over CAN (duty-cycle
setpoints + FRC heartbeat). It **works** — it was used on 2026-07-30 to prove
the Jetson→CAN→SPARK MAX→steering path, producing ~42 deg of measured shaft
travel at 0.75 duty.

It is archived deliberately. **The Jetson must not command the motor.**
Steering is driven by the ESP32 over Bluetooth; the Jetson's only role on the
CAN bus is to *read* encoder telemetry.

Kept for reference and for any future bring-up where Jetson-side actuation is
explicitly wanted. Moving it back into `tools/` is a decision, not an accident.

The operational, read-only tool is `tools/can_encoder_node.py`, which sends no
setpoint and no heartbeat and therefore cannot move the motor.
