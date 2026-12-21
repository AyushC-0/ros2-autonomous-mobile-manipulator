#!/bin/bash
# One-command build + run for the mobile manipulator (WSL2 / ROS 2 Jazzy).
# Usage (from Windows PowerShell):
#   wsl -d Ubuntu-24.04 bash "/mnt/c/Users/Kunj Mistry/Desktop/studies/IOT and robotics/endterm/iot robotics endterm github/ros2_build_run.sh"
# Add 'no-run' as first arg to only build (skip launching the GUI).
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"
WS="${WS:-$HOME/ros2_ws}"

# build.sh owns the workspace layout: symlinked sources, --symlink-install and
# URDF/SDF validation. Copying sources in here used to replace those symlinks.
bash "$ROOT/build.sh"
source "$WS/install/setup.bash"

if [ "${1:-}" = "no-run" ]; then
  echo "Build complete (not launched)."
  exit 0
fi

# WSLg software rendering: prevents blank Gazebo/RViz windows when the
# paravirtualised GPU does not composite (no /dev/dri).
export LIBGL_ALWAYS_SOFTWARE=1

exec ros2 launch mobile_manipulator mission.launch.yaml
