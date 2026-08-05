# gokart_vehicle_interface

Hardware interface for the S-AM gokart: CAN bus (encoders, motor controller) and
— later — ESP32 joystick teleop. Eventually this becomes the real
`vehicle_interface` that replaces the NDT-derived stub in
[Autoware-Buggy](https://github.com/ASAS-Labs/Autoware-Buggy).

Target: **Jetson AGX Orin, JetPack 6 / L4T R36.5, Ubuntu 22.04, ROS 2 Humble.**

---

## Hardware

| | |
|---|---|
| CAN adapter | Waveshare **USB-CAN-A** (CH340, USB `1a86:7523`) |
| Motor | REV **NEO Brushless V1.1** (REV-21-1650), 42 counts/rev integrated encoder |
| Controller | REV **SPARK MAX**, reports the encoder over CAN |
| Shaft encoder | On the same bus — *not powered yet* |
| Protocol | FRC CAN (29-bit extended IDs) |

### The USB-CAN-A is not a SocketCAN device

It enumerates as a CH340 serial port and speaks a proprietary framed protocol.
It will **never** appear as `can0`, and `can-utils` / `slcand` cannot talk to it.
`tools/usbcan.py` implements that protocol directly.

<details><summary>Protocol summary</summary>

Host UART is **2 Mbps** regardless of CAN bitrate.

**Settings frame — fixed 20 bytes**

| Byte | Meaning |
|---|---|
| 0–1 | `AA 55` header |
| 2 | `0x12` = settings |
| 3 | bitrate enum (`0x01`=1 M, `0x03`=500 k, …) |
| 4 | `0x01` standard / `0x02` extended |
| 5–12 | filter + mask (0 = accept all) |
| 13 | mode: 0 normal, 1 loopback, **2 silent**, 3 loopback+silent |
| 14 | `0x01` |
| 15–18 | reserved, zero |
| 19 | checksum = `sum(bytes 2..18) & 0xFF` |

**Data frame — variable length**

| Byte | Meaning |
|---|---|
| 0 | `0xAA` start |
| 1 | `0xC0 \| flags` — bit5 extended, bit4 remote, bits0–3 DLC |
| 2… | CAN ID, little endian, 2 B (standard) or 4 B (extended) |
| … | payload, DLC bytes |
| last | `0x55` end |

No checksum on data frames — only on the settings frame.
</details>

---

## Setup

### 1. ch341 kernel driver

JetPack ships **no** `ch341` module (`CONFIG_USB_SERIAL_CH341 is not set`), so the
adapter never gets a `/dev/ttyUSB*` node. Ubuntu's `brltty` also claims USB
`1a86:7523` for braille displays and steals the device.

`kernel/ch341-oot/` builds `ch341.c` (verbatim from stable **v5.15.185**, matching
this kernel) out-of-tree and installs it next to `mttcan.ko`.

```bash
cd kernel/ch341-oot
make
sudo ./install.sh          # installs module, masks brltty, adds you to dialout
```

Then **log out and back in** (or `newgrp dialout`) for group membership.

`sudo ./uninstall.sh` reverses everything.

> Re-run `make && sudo ./install.sh` after any JetPack kernel update — an
> out-of-tree module is tied to its exact kernel version.

### 2. Python dependency

```bash
pip3 install --user pyserial
```

---

## Tools

All in `tools/`. Plain Python, no ROS — fast to iterate during bring-up.

| Tool | What it does |
|---|---|
| `usbcan.py` | The adapter protocol. Import it; not run directly. |
| `test_protocol.py` | **Offline** codec tests. No hardware needed. |
| `can_probe.py` | Hardware smoke test via adapter loopback. No CAN bus needed. |
| `can_sniff.py` | Listen-only bus sniffer + bitrate scanner + FRC/SPARK MAX decoder. |

### Recommended order

```bash
cd tools

python3 test_protocol.py         # 1. prove the codec (no hardware)
python3 can_probe.py             # 2. prove the adapter (no bus)
python3 can_sniff.py --scan      # 3. find the bus bitrate
python3 can_sniff.py --bitrate 1000000 --decode   # 4. read encoders
```

Each stage isolates one layer, so a failure points at a specific cause instead of
"CAN doesn't work".

### Safety

`can_sniff.py` and `can_probe.py` default to **silent / listen-only** mode. The
adapter does not transmit and does not ACK, so it cannot disturb the bus or the
motor controller. Only `--active` transmits, and there is no reason to use it
while sniffing.

---

## Bus facts (measured 2026-07-30)

| | |
|---|---|
| Bitrate | **1 Mbps** — every other rate scanned completely silent |
| SPARK MAX device ID | **1** |
| Devices seen | one: Motor Controller / REV Robotics |

### Bus map (all IDs seen, device ID 1)

| CAN ID | API | Rate | From | Contents |
|---|---|---|---|---|
| `0x01011840` | `0x061` | 50 Hz | ESP32 | FRC robot heartbeat — **enables the controller** |
| `0x02050081` | `0x002` | 50 Hz | ESP32 | duty-cycle setpoint, float32 LE, −1..+1 |
| `0x0205B801` | `0x2E0` | 50 Hz | SPARK MAX | applied output, vbus, current, temp |
| `0x0205B841` | `0x2E1` | 4 Hz | SPARK MAX | static — probably config, unconfirmed |
| `0x0205BC01` | `0x2F0` | 1 Hz | SPARK MAX | static float32 2760.89, unconfirmed |

The API ids do **not** match REV's published `0x060`–`0x067` periodic status
table, so `0x2E0` was reverse-engineered by driving the motor with a known
duty-cycle command and correlating each candidate field:

```
0x2E0  [0:2] int16 LE  applied output / 4096      (tracks command to ~1%)
       [2:5] uint24 LE bits 0-11  = vbus    / 128 V
                       bits 12-23 = current / 32  A
       [5]   uint8     temperature, degrees C
       [6]   flags     bit 0x20 = enabled (0x80 idle -> 0xA0 driving)
       [7]   always zero
```

Validation: idle reads `applied=0.000 vbus=13.07V current=0.00A`; under load
`applied` follows the joystick to ~1%, vbus sags to 12.4 V and current reaches
19 A. All three move together and in the right direction.

### No encoder feedback on the bus

**There is no velocity or position field anywhere.** This was checked with the
motor confirmed spinning under load (±0.95 duty, up to 19 A): `0x2E1` and
`0x2F0` stayed bit-for-bit identical throughout, and `0x2E0` carries no field
that behaves like speed.

That blocks the `VelocityReport` step — there is currently no wheel-speed source
to give Autoware.

### SOLVED — the v25 frame map, and how to turn the frames on

Periodic status moved from **API class 6** (v24) to **API class 46** (v25+).
Index still equals the status number. The frames were not missing — their
**periods were 0 (disabled)**, and writing a period switches them on:

| Frame | API | CAN ID (dev 1) | Contents |
|---|---|---|---|
| Status 0 | `0x2E0` | `0x0205B801` | applied output `int16/4096`, vbus, current, temp |
| Status 1 | `0x2E1` | `0x0205B841` | **velocity — float32 LE `[0:4]`, RPM** |
| Status 2 | `0x2E2` | `0x0205B881` | **position — float32 LE `[0:4]`, rotations** |
| Status 3 | `0x2E3` | `0x0205B8C1` | analog sensor |
| Status 4 | `0x2E4` | `0x0205B901` | alternate encoder (zeros — none fitted) |
| Status 5 | `0x2E5` | `0x0205B941` | duty-cycle encoder (zeros — none fitted) |
| Status 6 | `0x2E6` | `0x0205B981` | — |
| class 47.0 | `0x2F0` | `0x0205BC01` | static float32 2760.9, 1 Hz, unidentified |

**To enable:** send 2 bytes (uint16 LE, milliseconds) to the frame's own CAN ID.

```bash
python3 tools/can_enable_status.py          # sets all of the above to 20 ms
```

> **This does NOT persist across a power cycle.** It must be re-sent on every
> boot — put it in the ESP32's startup, or run the tool before each session.

Confirmed on hardware: with the motor stationary, Status 1 reads exactly
`0.0` RPM and Status 2 a small constant position. Before the period was set,
neither frame existed on the bus at all.

### Firmware fingerprint

`kNumParameters` (param id 138) reads **227** on this controller; the documented
v24-era build has **136**. Parameter Access (`API 0x300 | paramId`) works, and
IDs 0-154 still map to the documented table — `kCanID=1`, `kMotorType=1`
(BRUSHLESS), `kPolePairs=7`, `kInputDeadband=0.05`, `kCurrentChop=115`,
`kMotorKv=480` all read their documented values. IDs 155-226 are new in this
firmware. `kSensorType` (4) and the serial-number params (47-49) return
"not available".

`tools/can_query.py --sweep 0 226` enumerates them; 182 of 227 return a value.

### ROOT CAUSE: firmware v25+ changed every frame ID constant

> "You MUST downgrade your SPARK MAX firmware to Version 24 or below using the
> REV Hardware Client. The sketch will NOT work on Version 25 and above, as they
> have changed all the constants for Frame IDs."
> — reader report on the Chief Delphi thread *Non-FRC Spark Max CAN Control*

That accounts for everything observed here. REV's official spec
(`SW SPARK Motor Controllers CAN Protocol Definitions EXTERNAL`, obtained from
the Drive folder attached to that thread — it is **not** on docs.revrobotics.com)
documents periodic status at **API class 6**:

| Frame | CAN ID (v24) | Contents |
|---|---|---|
| Status 0 | `0x2051800` | applied output `int16 / 32764`, faults, sticky faults |
| Status 1 | `0x2051840` | **velocity — float32 LE, RPM** |
| Status 2 | `0x2051880` | **position — float32 LE, rotations** |

This vehicle's controller emits **class 46/47**, and its applied-output scale is
`/4096`, not `/32764`. So both the identifiers *and* at least one payload scale
changed between generations — consistent with the report above. Nothing is
faulty; the hardware is simply newer than every available specification.

Two other things worth taking from the reference sketch:

- **Use the non-RIO heartbeat**, `0x2052C80` (class 11, index 2) with 8 bytes of
  `0xFF`. Our ESP32 currently emulates the *roboRIO* heartbeat (`0x01011840`),
  which works but is not the documented path for non-FRC use.
- **Frame periods are settable over CAN**: send 2 bytes (uint16 LE milliseconds)
  to a status frame's own ID. That is `set_status_frame_period()` in the sketch,
  and it needs no REVLib.

Useful commands recovered from the spec, both reachable over raw CAN:

| Command | API | CAN ID | Use |
|---|---|---|---|
| Firmware Version | `0x098` | `0x2052600` | 0-byte request — **identifies the firmware without a laptop** |
| Parameter Access | `0x300` \| paramId | `0x205C000` | read/write config (`kMotorType` 2, `kSensorType` 4) |

`tools/can_query.py` implements both. `tools/can_enable_status.py` attempts the
period-set at both class-6 and class-46 addresses.

### Ruled out earlier

REV documents Status 1 (velocity,
20 ms) and Status 2 (position, 20 ms) as on by default, and `setPeriodicFrameRate()`
settings *do not persist through a power cycle* — there are also no `kStatus*`
entries in the SPARK MAX configuration-parameter list. So the frames cannot be
"stuck disabled in flash"; a power cycle would restore the defaults. Whatever is
wrong is more fundamental than a leftover config toggle.

Note also that the API classes seen here (46/47) are not REV's documented
periodic-status class (6), and REV does not publish an API-class table, so this
cannot be resolved from documentation. The device may be a SPARK Flex rather
than a SPARK MAX (identical device type + manufacturer on CAN — indistinguishable
from the bus), or running a firmware generation with a different frame map.

Next step is the REV Hardware Client over **USB-C to the controller** (Windows,
macOS 15+, or Ubuntu 24.04+ — will NOT run on the Jetson's 22.04):

| Check | Where | Meaning |
|---|---|---|
| Firmware version, SPARK MAX vs Flex | Summary page | identifies the frame map |
| `kMotorType` = BRUSHLESS, `kSensorType` = HALL_EFFECT | Basic/Advanced tab | `NO_SENSOR` alone would explain zero velocity |
| velocity/position while spinning | Telemetry tab + Run button | **decisive** |

If the encoder reads in Telemetry but not on CAN, the problem is purely which
frames get emitted. If it reads zero there too, the controller is not reading its
encoder at all and no CAN work will help.

The separate shaft encoder (currently unpowered) remains the better long-term
source regardless: SPARK MAX velocity is motor-shaft RPM, pre-gearbox and
open-loop w.r.t. wheel slip.

### Why the heartbeat matters

Before the ESP32 was connected the controller published almost nothing and its
flags byte read `0x80`. With the heartbeat present it reads `0xA0` and the
telemetry fields come alive. A SPARK MAX stays disabled without a robot
heartbeat — so any bring-up that omits it will look like a dead bus.

### The bus needs a second ACKing node

With the adapter in silent mode the SPARK MAX is the **only** node, so nothing
asserts the ACK bit. It therefore retransmits the same frame forever — measured
at 5656 frames/s of a single ID (`0x0205B801`), near the 1 Mbps ceiling. That is
an artefact, not telemetry.

Real periodic status frames only appear once something ACKs, i.e.
`can_sniff.py --bitrate 1000000 --decode --active`. ACKing is passive with
respect to motion: the adapter sends no setpoint frames, and a SPARK MAX keeps
its output disabled until it receives explicit commands.

> While the bus sits un-ACKed the SPARK MAX is accumulating transmit errors.
> Don't leave it powered in this state longer than needed.

### FRC CAN identifier layout (29-bit)

Per REV's published packet structure:

```
[28:24] device type   [23:16] manufacturer
[15:10] API class     [9:6] API index      [5:0] device ID
```

Motor controller = `2`, REV Robotics = `5`. Device ID must be unique per bus;
out of the box a SPARK MAX is `0` and REV recommends changing it to 1-62.
**This vehicle's controller is already set to 1**, so no CAN ID change is needed.
It can only be changed over USB-C in the REV Hardware Client (Basic tab), and
must be committed with **Persist Parameters** (formerly "Burn Flash") before
disconnecting or it is lost.

Decoding this vehicle's status frame with that layout:

```
0x0205B801  ->  type 0x02 (motor controller)   mfr 0x05 (REV)
                API class 0x2E (46)            API index 0
                device ID 1
```

### SPARK MAX periodic status frames

| API ID | Rate | Contents |
|---|---|---|
| `0x060` | 10 ms | applied output, faults |
| `0x061` | 20 ms | **velocity — float32 LE, RPM**, temp, voltage, current |
| `0x062` | 20 ms | **position — float32 LE, rotations** |

Velocity and position layouts are well documented. The voltage/current
bit-packing in status 1 is provisional — verify against the REV Hardware Client
before relying on it.

> Velocity is **motor shaft RPM, before the gearbox**. Converting to vehicle
> speed needs the gear ratio and wheel radius, and is still open-loop w.r.t.
> wheel slip. The (currently unpowered) shaft encoder is the better source.

---

## Status

- [x] ch341 out-of-tree driver builds, vermagic verified against running kernel
- [x] USB-CAN-A protocol implemented
- [x] Offline codec tests — 43/43
- [x] `install.sh` run on the Jetson (needed a brltty fix — see below)
- [x] Adapter loopback verified — 4/4, extended and standard
- [x] Bus bitrate identified — 1 Mbps
- [x] SPARK MAX device ID identified — 1
- [x] Bus fully mapped — 5 IDs, ESP32 + SPARK MAX, see "Bus facts"
- [x] `0x2E0` decoded — applied output, vbus, current, temp
- [ ] **Velocity/position — not published by this controller.** Blocker.
- [ ] ROS 2 node publishing `VelocityReport`
- [ ] ESP32 joystick teleop
