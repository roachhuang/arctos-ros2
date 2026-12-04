#!/bin/bash
# Launch the real Arctos arm: ros2_control over CAN, MoveIt, RViz and the Alexa interface.
#
# Usage: realbot.sh [launch args...]
#   realbot.sh                      everything
#   realbot.sh use_remote:=false    without the task server / Alexa interface
#   realbot.sh use_rviz:=false      headless
#
# Ctrl-C stops the launch normally, so the hardware interface can stop the servos.
# Before launching: servos powered, arm in its zero pose (encoders zero at power-up).

WS="$(cd "$(dirname "$(readlink -f "$0")")" && while [ "$PWD" != / ] && [ ! -d install ]; do cd ..; done; pwd)"
source /opt/ros/jazzy/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
    source "$WS/install/setup.bash"
else
    echo "Workspace install/ not found (looked up from $0). Build it first." >&2
    exit 1
fi

if ! ip link show can0 2>/dev/null | grep -q "state UP"; then
    echo "can0 is not up. Bring it up first:" >&2
    echo "  sudo ip link set can0 up type can bitrate 500000" >&2
    exit 1
fi

echo "Launching real robot..."
exec ros2 launch arctos_bringup real_robot.launch.py is_sim:=false "$@"
