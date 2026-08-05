#!/bin/bash
# Launch the CAN steering encoder node with the right environment.
#
# Handles the two things that bite:
#   1. dialout group -- if the login session predates `usermod -aG dialout`,
#      /dev/ttyUSB0 is Permission denied. Re-execs under `sg dialout`.
#   2. ROS environment -- `sg` starts a fresh shell that does NOT inherit the
#      ROS setup, so it must be sourced INSIDE the subshell or rclpy fails to
#      import with "librcl_action.so: cannot open shared object file".
#
#   ./run_can_encoder.sh [--no-arm] [--silent] [--device-id N]

# NOTE: no `set -u` — ROS's setup.bash references unbound variables
# (AMENT_TRACE_SETUP_FILES) and dies under nounset.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -e /dev/ttyUSB0 ]; then
    echo "ERROR: /dev/ttyUSB0 does not exist."
    echo "  lsusb | grep 1a86     -> adapter on USB?"
    echo "  lsmod | grep ch341    -> driver loaded?"
    echo "  If the adapter is present but no tty, brltty may have claimed it:"
    echo "    sudo systemctl mask brltty-udev.service brltty.service"
    exit 1
fi

# Re-exec under the dialout group if this process does not have it.
if ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    if getent group dialout | grep -q "\b$(id -un)\b"; then
        echo "note: this shell lacks the dialout group (login predates usermod)."
        echo "      re-running under 'sg dialout'. Reconnect your SSH session"
        echo "      to fix it permanently."
        exec sg dialout -c "'$HERE/$(basename "${BASH_SOURCE[0]}")' $*"
    else
        echo "ERROR: $(id -un) is not in the dialout group at all."
        echo "  sudo usermod -aG dialout $(id -un)   then log out and back in"
        exit 1
    fi
fi

source /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

cd "$HERE"
exec python3 -u can_encoder_node.py "$@"
