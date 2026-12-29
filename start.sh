#!/usr/bin/env bash
# Starts the joystick node and pos_pid. Arguments go to pos_pid, e.g. -p ns:=cf3
# Needs a sourced ROS 2 environment. JOY_DEV selects the joystick.
dev="${JOY_DEV:-/dev/input/js0}"
[ -e "$dev" ] || { echo "no joystick at $dev" >&2; exit 1; }
ros2 run joy_linux joy_linux_node --ros-args -p dev:="$dev" -p autorepeat_rate:=20.0 &
trap 'kill $! 2>/dev/null' EXIT
python3 "$(dirname "$0")/pos_pid.py" --ros-args "$@"
