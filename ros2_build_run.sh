#!/bin/bash
# One-command build + run for the mobile manipulator (WSL2 / ROS 2 Jazzy).
# Usage (from Windows PowerShell):
#   wsl -d Ubuntu-24.04 bash "/mnt/c/Users/Kunj Mistry/Desktop/studies/IOT and robotics/endterm/iot robotics endterm github/ros2_build_run.sh"
# Add 'no-run' as first arg to only sync+build (skip launching the GUI).
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"
WIN_SRC="$ROOT/src"
WS="$HOME/ros2_ws"

mkdir -p "$WS/src"
# Sync the two packages from the Windows clone into the WSL workspace.
if command -v rsync >/dev/null 2>&1; then
  rsync -a --delete "$WIN_SRC/mobile_manipulator" "$WIN_SRC/mobile_manipulator_moveit_config" "$WS/src/"
else
  rm -rf "$WS/src/mobile_manipulator" "$WS/src/mobile_manipulator_moveit_config"
  cp -r "$WIN_SRC/mobile_manipulator" "$WIN_SRC/mobile_manipulator_moveit_config" "$WS/src/"
fi

source /opt/ros/jazzy/setup.bash
cd "$WS"
colcon build --packages-select mobile_manipulator mobile_manipulator_moveit_config
source install/setup.bash

if [ "${1:-}" = "no-run" ]; then
  echo "Build complete (not launched)."
  exit 0
fi

# WSLg software rendering: prevents blank Gazebo/RViz windows when the
# paravirtualised GPU does not composite (no /dev/dri).
export LIBGL_ALWAYS_SOFTWARE=1

exec ros2 launch mobile_manipulator mission.launch.yaml
