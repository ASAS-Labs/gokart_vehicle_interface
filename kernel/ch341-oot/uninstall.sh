#!/bin/bash
# Reverse install.sh.
#   sudo ./uninstall.sh

set -uo pipefail
KREL="$(uname -r)"
[ "$(id -u)" -eq 0 ] || { echo "must run as root: sudo $0" >&2; exit 1; }

modprobe -r ch341 2>/dev/null && echo "  ch341 unloaded"
rm -f "/lib/modules/${KREL}/updates/ch341.ko" && echo "  module removed"
rm -f /etc/modules-load.d/ch341.conf
rm -f /etc/udev/rules.d/99-usb-can-a.rules
depmod -a
udevadm control --reload-rules
systemctl unmask brltty-udev.service 2>/dev/null && echo "  brltty-udev unmasked"
systemctl unmask brltty.service      2>/dev/null && echo "  brltty unmasked"
echo "  done (dialout membership left in place)"
