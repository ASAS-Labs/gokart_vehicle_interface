#!/bin/bash
# Install the out-of-tree ch341 driver and clear the way for the Waveshare
# USB-CAN-A (CH340, 1a86:7523) on JetPack 6 / L4T R36.5.
#
#   sudo ./install.sh
#
# Reversible: see uninstall.sh

set -euo pipefail

KREL="$(uname -r)"
DEST="/lib/modules/${KREL}/updates"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VID_PID="1a86:7523"

ok()   { echo -e "  \033[0;32m[ok]\033[0m   $1"; }
info() { echo -e "  \033[0;34m[..]\033[0m   $1"; }
warn() { echo -e "  \033[1;33m[!!]\033[0m   $1"; }
die()  { echo -e "  \033[0;31m[!!]\033[0m   $1" >&2; exit 1; }

[ "$(id -u)" -eq 0 ] || die "must run as root:  sudo $0"

# The invoking user, not root — needed for the dialout group.
REAL_USER="${SUDO_USER:-$(logname 2>/dev/null || echo root)}"

echo "=== ch341 install for kernel ${KREL} ==="

# --- 1. module present and compatible -------------------------------------
[ -f "${HERE}/ch341.ko" ] || die "ch341.ko not built. Run 'make' in ${HERE} first."

BUILT_VM="$(modinfo "${HERE}/ch341.ko" | awk '/^vermagic/{$1="";print}' | xargs)"
LIVE_VM="$(modinfo mttcan 2>/dev/null | awk '/^vermagic/{$1="";print}' | xargs)"
if [ -n "$LIVE_VM" ] && [ "$BUILT_VM" != "$LIVE_VM" ]; then
    die "vermagic mismatch — rebuild required.
       built:  ${BUILT_VM}
       kernel: ${LIVE_VM}"
fi
ok "module vermagic matches running kernel"

# --- 2. stop brltty stealing the device -----------------------------------
# /usr/lib/udev/rules.d/85-brltty.rules:293 matches ENV{PRODUCT}=="1a86/7523/*"
# and does ENV{SYSTEMD_WANTS}+="brltty-udev.service", which claims the device
# before ch341 can bind it. Masking that unit is the only reliable fix: the
# match is on the kernel-supplied ENV{PRODUCT}, so no later udev rule can
# preempt it, and 85- sorts ahead of anything we install in /etc anyway.
#
# NOTE: capture into a variable rather than piping into `grep -q`. Under
# `set -o pipefail` (line 9), grep -q exits on first match, systemctl dies of
# SIGPIPE, and the pipeline returns 141 — a silent false negative that made
# this whole block get skipped.
BRLTTY_UNITS="$(systemctl list-unit-files 2>/dev/null || true)"
if grep -q '^brltty' <<<"$BRLTTY_UNITS"; then
    systemctl stop    brltty-udev.service 2>/dev/null || true
    systemctl mask    brltty-udev.service 2>/dev/null || true
    systemctl stop    brltty.service      2>/dev/null || true
    systemctl disable brltty.service      2>/dev/null || true
    systemctl mask    brltty.service      2>/dev/null || true
    pkill -x brltty 2>/dev/null || true
    ok "brltty stopped and masked"
else
    ok "brltty not installed — nothing to mask"
fi

# Give the tty to the dialout group and provide a stable /dev/usbcan symlink.
# (This cannot stop brltty — see above — it only sets ownership once ch341 has
# won the device.)
cat > /etc/udev/rules.d/99-usb-can-a.rules <<'EOF'
# Waveshare USB-CAN-A (CH340). Ownership + stable name for the ch341 tty.
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", GROUP="dialout", MODE="0660", SYMLINK+="usbcan"
EOF
ok "udev rule installed (/etc/udev/rules.d/99-usb-can-a.rules)"

# --- 3. install the module -------------------------------------------------
install -d "$DEST"
install -m 0644 "${HERE}/ch341.ko" "${DEST}/ch341.ko"
ok "installed ${DEST}/ch341.ko"

depmod -a
ok "depmod refreshed"

# Load at boot.
echo "ch341" > /etc/modules-load.d/ch341.conf
ok "ch341 will load at boot"

# --- 4. dialout membership -------------------------------------------------
if id -nG "$REAL_USER" | tr ' ' '\n' | grep -qx dialout; then
    ok "${REAL_USER} already in dialout"
else
    usermod -aG dialout "$REAL_USER"
    warn "${REAL_USER} added to dialout — LOG OUT AND BACK IN (or run: newgrp dialout)"
fi

# --- 5. load it now --------------------------------------------------------
udevadm control --reload-rules
udevadm trigger
modprobe usbserial 2>/dev/null || true
if modprobe ch341; then
    ok "ch341 loaded"
else
    die "modprobe ch341 failed — check 'dmesg | tail'"
fi

# --- 6. verify -------------------------------------------------------------
echo
echo "=== verification ==="
if lsusb | grep -qi "$VID_PID"; then
    ok "adapter present on USB"
else
    warn "adapter NOT seen by lsusb — check the cable"
fi

# Re-enumerate so the freshly loaded driver binds an already-plugged device.
for d in /sys/bus/usb/devices/*/; do
    [ "$(cat "$d/idVendor" 2>/dev/null)" = "1a86" ] || continue
    n="$(basename "$d")"
    echo "$n" > /sys/bus/usb/drivers/usb/unbind 2>/dev/null || true
    sleep 1
    echo "$n" > /sys/bus/usb/drivers/usb/bind   2>/dev/null || true
done
sleep 2

if ls /dev/ttyUSB* >/dev/null 2>&1; then
    echo
    ok "SUCCESS — $(ls /dev/ttyUSB*)"
    ls -l /dev/ttyUSB*
else
    echo
    warn "no /dev/ttyUSB* yet. Unplug and replug the adapter, then re-check:"
    warn "  ls -l /dev/ttyUSB*"
fi
echo
