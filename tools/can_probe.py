#!/usr/bin/env python3
"""
Hardware smoke test for the Waveshare USB-CAN-A.

Checks the adapter itself, in order, so a failure tells you which layer broke:

  1. ch341 driver loaded and /dev/ttyUSB* exists
  2. port opens at 2 Mbps (permissions / dialout)
  3. settings frame accepted
  4. LOOPBACK: adapter echoes our own frames back

Step 4 needs no CAN bus, no termination and no powered devices — the adapter
loops internally. If it passes, the adapter and driver are good and any later
silence is a bus/wiring/bitrate problem, not the adapter.

    ./can_probe.py
    ./can_probe.py --port /dev/ttyUSB1
"""

from __future__ import annotations

import argparse
import glob
import os
import subprocess
import sys
import time

GREEN, RED, YELLOW, BLUE, RESET = "\033[0;32m", "\033[0;31m", "\033[1;33m", "\033[0;34m", "\033[0m"


def ok(m):   print(f"  {GREEN}[ok]{RESET}   {m}")
def bad(m):  print(f"  {RED}[!!]{RESET}   {m}")
def warn(m): print(f"  {YELLOW}[!]{RESET}    {m}")
def info(m): print(f"  {BLUE}[..]{RESET}   {m}")


def step_driver() -> bool:
    print("\n--- 1. driver + device node ---")
    try:
        lsusb = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=5).stdout
    except Exception:
        lsusb = ""
    if "1a86:7523" in lsusb:
        ok("adapter present on USB (1a86:7523)")
    else:
        bad("adapter NOT on USB - check cable/hub")
        return False

    mods = open("/proc/modules").read()
    if "ch341" in mods:
        ok("ch341 module loaded")
    else:
        bad("ch341 NOT loaded - run kernel/ch341-oot/install.sh")
        return False

    ports = sorted(glob.glob("/dev/ttyUSB*"))
    if ports:
        ok(f"device node(s): {', '.join(ports)}")
        return True

    bad("no /dev/ttyUSB* - the adapter is enumerated but nothing is bound to it")

    # Which interface, and does it have a driver?
    unbound = []
    for d in glob.glob("/sys/bus/usb/devices/*/"):
        try:
            if open(os.path.join(d, "idVendor")).read().strip() != "1a86":
                continue
        except OSError:
            continue
        for i in glob.glob(os.path.join(d, "*:*/")):
            drv = os.path.join(i, "driver")
            name = os.path.basename(os.path.realpath(drv)) if os.path.exists(drv) else "NONE"
            iface = os.path.basename(i.rstrip("/"))
            warn(f"interface {iface} driver is '{name}'")
            if name == "NONE":
                unbound.append(iface)

    # By far the most common cause on Ubuntu: brltty claims 1a86:7523 for
    # braille displays via 85-brltty.rules -> ENV{SYSTEMD_WANTS}=brltty-udev.
    # It takes the device over libusb, so the interface shows NONE (not
    # 'usbfs'), which makes this look like a driver problem when it isn't.
    brltty_active = False
    try:
        brltty_active = subprocess.run(
            ["systemctl", "is-active", "--quiet", "brltty-udev.service"],
            timeout=5).returncode == 0
    except Exception:  # noqa: BLE001
        pass

    if brltty_active:
        bad("brltty-udev.service is ACTIVE - it has claimed this adapter")
        warn("replugging will NOT help; brltty re-claims it every time. Run:")
        warn("  sudo systemctl stop brltty-udev.service")
        warn("  sudo systemctl mask brltty-udev.service brltty.service")
        warn("then unplug/replug, or re-run kernel/ch341-oot/install.sh")
    elif unbound:
        warn("no obvious claimant. Try forcing a rebind:")
        warn(f"  echo -n '{unbound[0]}' | sudo tee /sys/bus/usb/drivers/ch341/bind")
    return False


def step_open(port: str):
    print("\n--- 2. open port ---")
    if not os.path.exists(port):
        bad(f"{port} does not exist")
        return None
    if not os.access(port, os.R_OK | os.W_OK):
        bad(f"no read/write permission on {port}")
        warn("you are probably not in 'dialout' yet - log out and back in,")
        warn("or run: newgrp dialout")
        return None

    from usbcan import UsbCanA
    try:
        bus = UsbCanA(port)
        bus.open()
        ok(f"{port} open at 2000000 baud")
        return bus
    except Exception as e:  # noqa: BLE001
        bad(f"open failed: {e}")
        return None


def step_configure(bus, bitrate: int, mode: int, label: str) -> bool:
    print(f"\n--- 3. configure ({label}) ---")
    from usbcan import FRAME_EXTENDED
    try:
        bus.configure(bitrate=bitrate, frame_format=FRAME_EXTENDED, mode=mode)
        ok(f"settings frame written ({bitrate} bps, extended ids)")
        warn("the adapter never ACKs settings - this only means bytes went out")
        return True
    except Exception as e:  # noqa: BLE001
        bad(f"configure failed: {e}")
        return False


def step_loopback(bus, bitrate: int) -> bool:
    print("\n--- 4. loopback (no bus needed) ---")
    info("adapter echoes transmitted frames internally")

    from usbcan import FRAME_EXTENDED, FRAME_STANDARD, MODE_LOOPBACK

    # Settings byte[4] selects standard OR extended - it is not a bitmask, so
    # the adapter only echoes the format it is currently configured for.
    # Reconfigure per group rather than testing both under one setting.
    groups = [
        (FRAME_EXTENDED, "extended (29-bit)", [
            (0x02051840, bytes([0xDE, 0xAD, 0xBE, 0xEF]), True, "extended, 4 bytes"),
            (0x02051841, bytes(range(8)),                 True, "extended, 8 bytes"),
            (0x02051842, b"",                             True, "extended, 0 bytes"),
        ]),
        (FRAME_STANDARD, "standard (11-bit)", [
            (0x123, b"\xAA\xBB", False, "standard, 2 bytes"),
        ]),
    ]

    total = sum(len(cases) for _, _, cases in groups)
    passed = 0

    for fmt, fmt_label, cases in groups:
        info(f"reconfiguring for {fmt_label}")
        try:
            bus.configure(bitrate=bitrate, frame_format=fmt, mode=MODE_LOOPBACK)
        except Exception as e:  # noqa: BLE001
            bad(f"{fmt_label}: reconfigure failed: {e}")
            continue

        for can_id, data, ext, label in cases:
            bus._buf.clear()
            bus.ser.reset_input_buffer()
            try:
                bus.send(can_id, data, extended=ext)
            except Exception as e:  # noqa: BLE001
                bad(f"{label}: send failed: {e}")
                continue

            time.sleep(0.05)
            echoes = bus.read(timeout=0.5)
            match = [f for f in echoes if f.can_id == can_id and f.data == data]
            if match:
                ok(f"{label}: echoed correctly  ({match[0]})")
                passed += 1
            elif echoes:
                bad(f"{label}: got {len(echoes)} frame(s) but none matched")
                for f in echoes[:3]:
                    warn(f"  saw {f}")
            else:
                bad(f"{label}: no echo")

    print()
    if passed == total:
        ok(f"loopback {passed}/{total} - adapter and driver are healthy")
        return True
    if passed:
        warn(f"loopback {passed}/{total} - partially working")
        return False
    bad(f"loopback 0/{total} - adapter not responding")
    warn("if steps 1-3 passed, suspect the adapter itself or a bad USB cable")
    return False


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default=None, help="default: first /dev/ttyUSB*")
    p.add_argument("--bitrate", type=int, default=1_000_000)
    args = p.parse_args()

    print("=" * 52)
    print("  Waveshare USB-CAN-A probe")
    print("=" * 52)

    if not step_driver():
        print(f"\n{RED}FAILED at driver/device-node stage.{RESET}\n")
        return 1

    port = args.port or sorted(glob.glob("/dev/ttyUSB*"))[0]
    bus = step_open(port)
    if bus is None:
        print(f"\n{RED}FAILED to open {port}.{RESET}\n")
        return 1

    try:
        from usbcan import MODE_LOOPBACK
        if not step_configure(bus, args.bitrate, MODE_LOOPBACK, "loopback"):
            return 1
        healthy = step_loopback(bus, args.bitrate)
    finally:
        bus.close()

    print("\n" + "=" * 52)
    if healthy:
        print(f"  {GREEN}ADAPTER OK{RESET} - next: ./can_sniff.py --scan")
    else:
        print(f"  {RED}ADAPTER PROBLEM{RESET} - see failures above")
    print("=" * 52 + "\n")
    return 0 if healthy else 1


if __name__ == "__main__":
    sys.exit(main())
