#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
root=$(cd "$(dirname "$0")" && pwd)
workspace=${WS:-$HOME/ros2_ws}
mkdir -p "$workspace/src"
for package in mobile_manipulator mobile_manipulator_moveit_config; do
    dest="$workspace/src/$package"
    if [[ ! -e "$dest" ]]; then
        ln -s "$root/src/$package" "$dest"
    fi
    [[ "$dest" -ef "$root/src/$package" ]] || { echo "Conflicting package $dest"; exit 1; }
done
cd "$workspace"
colcon build --symlink-install --packages-select mobile_manipulator mobile_manipulator_moveit_config
source install/setup.bash
xacro "$root/src/mobile_manipulator/description/mobile_manipulator.urdf.xacro" > build/mobile_manipulator.urdf
check_urdf build/mobile_manipulator.urdf
gz sdf -k "$root/src/mobile_manipulator/worlds/indoor.sdf"
