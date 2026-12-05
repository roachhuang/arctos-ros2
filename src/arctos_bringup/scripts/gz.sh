#!/bin/bash
# Launch the simulated Arctos arm: Gazebo Sim, ros2_control, MoveIt and RViz.
#
# Usage: gz.sh [launch args...]
#   gz.sh                    Gazebo GUI, MoveIt and RViz
#   gz.sh headless:=true     Gazebo server only (no Gazebo window)
#   gz.sh use_rviz:=false    without RViz
#
# Ctrl-C stops the launch normally.

WS="$(cd "$(dirname "$(readlink -f "$0")")" && while [ "$PWD" != / ] && [ ! -d install ]; do cd ..; done; pwd)"
source /opt/ros/jazzy/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
    source "$WS/install/setup.bash"
else
    echo "Workspace install/ not found (looked up from $0). Build it first." >&2
    exit 1
fi

echo "Launching Gazebo simulation..."
exec ros2 launch arctos_bringup sim_robot.launch.py "$@"
