# SPARK MAX emits undocumented API classes (0x2E/0x2F), no velocity or position on CAN

## Setup

Non-FRC project: an autonomous go-kart. **No roboRIO and no REVLib** — we drive the
bus with raw CAN frames.

| | |
|---|---|
| Motor | REV NEO Brushless V1.1 (REV-21-1650) |
| Controller | REV SPARK MAX, device ID **1** |
| Commanding node | ESP32 (ESP-IDF TWAI), sends FRC heartbeat + duty-cycle setpoint |
| Sniffer | Waveshare USB-CAN-A on a Jetson AGX Orin (listen-only) |
| Bitrate | 1 Mbps (confirmed by sweep — every other rate completely silent) |

The motor **runs correctly**: smooth commutation, 15–19 A under load, applied output
follows the joystick. Only telemetry is the problem.

## The problem

The controller emits three periodic frames, and **none of them contain velocity or
position**:

| CAN ID | API Class | API Index | Rate | Payload |
|---|---|---|---|---|
| `0x0205B801` | 0x2E (46) | 0 | 50 Hz | applied output, vbus, current, temp |
| `0x0205B841` | 0x2E (46) | 1 | 4 Hz | static `00 00 00 08 00 40 00 00` |
| `0x0205BC01` | 0x2F (47) | 0 | 1 Hz | static float32 `2760.89` |

Decoding per REV's published packet structure
(`[28:24]` type, `[23:16]` mfr, `[15:10]` API class, `[9:6]` API index, `[5:0]` device ID):

```
0x0205B801 -> type 0x02 (motor controller), mfr 0x05 (REV),
              API class 0x2E, API index 0, device ID 1
```

**API class 46/47 — not 6**, which is where the documented periodic status frames live.
Status 0/1/2 (`0x060`/`0x061`/`0x062`) never appear on the bus at all.

## The frames are not merely slow — the values never change

Recorded 30 s with the motor driven at ±0.95 duty, drawing 15–19 A. The 4 Hz and
1 Hz frames were **bit-for-bit identical from first sample to last**. Not coarsely
quantised, not drifting — zero bits changed.

A slowed frame would still carry a changing value. These carry constants.

## `0x2E0` decodes cleanly, and was validated against a known input

Reverse-engineered by correlating against the exact duty cycle our ESP32 commands:

```
[0:2] int16 LE   applied output / 4096
[2:5] uint24 LE  bits 0-11  = vbus    / 128 V
                 bits 12-23 = current / 32  A
[5]   uint8      temperature, deg C
[6]   flags      bit 0x20 = enabled (0x80 idle -> 0xA0 when heartbeat present)
[7]   always zero
```

| commanded duty | decoded applied | vbus | current |
|---|---|---|---|
| idle | 0.000 | 13.07 V | 0.00 A |
| +0.687 | +0.681 | 12.77 V | 10.2 A |
| +0.950 | +0.954 | 12.61 V | 16.3 A |
| −0.948 | −0.944 | 12.72 V | 15.7 A |

Applied output tracks the command to ~1%, battery sags under load, current rises.
Three independent physical quantities moving coherently — this is real telemetry,
just not the documented layout. Note it mixes Status 0 content (applied output) with
Status 1 content (temp, voltage, current) **but omits velocity**.

## Ruled out

- **Sniffer misparsing.** Raw bytes off the adapter, before any parsing:
  ```
  AA E8 01 B8 05 02 00 00 80 06 00 19 A0 00 55
  ▲  ▲  ▲─ CAN ID ─▲ ▲──── 8-byte payload ───▲ ▲ end
  │  └─ 0xE8 = 0xC0|0x20(ext)|0x08(dlc)
  └─ start
  ```
  ID bytes `01 B8 05 02` little-endian = `0x0205B801`. Frames are exactly 15 bytes
  and back-to-back. The same parser decodes our ESP32's own frames correctly —
  duty-cycle setpoint `0x02050081` yields a float matching our commanded value to
  three decimals, and heartbeat `0x01011840` shows `data[4] = 0x12` exactly as our
  firmware writes it. Loopback test passes 4/4.

- **Frame periods disabled in flash.** REV documents that `setPeriodicFrameRate()`
  does not persist through a power cycle, and there are no `kStatus*` entries in the
  configuration-parameter list. Defaults should be restored every boot.

- **USB override.** No USB-C cable has ever been connected to this controller.

- **Missing heartbeat.** Before the ESP32 was attached the controller published almost
  nothing and its flags byte read `0x80`; with the heartbeat present it reads `0xA0`
  and telemetry comes alive. So it is enabled.

## Questions

1. What are **API classes 0x2E (46) and 0x2F (47)**? They aren't in any REV
   documentation we can find, and no public API-class table exists.
2. Which firmware versions emit this frame map instead of the documented
   `0x060`/`0x061`/`0x062`? (Ours reports v2.5.2-era hardware; we have not yet been
   able to read the controller's firmware version.)
3. Is this frame set characteristic of a **SPARK Flex** rather than a SPARK MAX? Both
   share device type 2 / manufacturer 5, so we cannot tell them apart from the bus.
4. **How do we get velocity and position on CAN without REVLib?** Is there a raw CAN
   command to set periodic frame periods, or to request Status 1/2 on demand?
