#!/bin/bash
# Run independent, freshly spawned worlds. Keep the measurements for each run.
set -eo pipefail
source "${WS:-$HOME/ros2_ws}/install/setup.bash"
cd "$(dirname "$0")"
mkdir -p evidence
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-81}
stop_world() {
    kill -INT -- "-$pid" 2>/dev/null || true
    for signal in TERM KILL; do
        for _ in {1..12}; do
            kill -0 -- "-$pid" 2>/dev/null || break 2
            sleep 1
        done
        kill -"$signal" -- "-$pid" 2>/dev/null || true
    done
    wait "$pid" || true
}

for ((i=1; i<=${1:-3}; i++)); do
    export GZ_PARTITION="endterm_${BASHPID}_$i"
    log=$(mktemp)
    dest="evidence/run-$i.log"
    setsid ros2 launch mobile_manipulator mission.launch.yaml gui:=false rviz:=false >"$log" 2>&1 &
    pid=$!
    trap 'stop_world; cp "$log" "$dest"' EXIT
    for ((s=0; s<360; s++)); do
        if grep -Eq 'mission_controller\]: (Complete|Failed)|process has died' "$log"; then break; fi
        kill -0 "$pid" || break
        sleep 1
    done
    grep 'mission_controller.*INFO' "$log" || true
    grep -q 'mission_controller\]: Complete' "$log"
    cp "$log" "$dest"
    trap stop_world EXIT
    gz model -m mobile_manipulator -p >>"$dest" 2>&1
    gz model -m cube -p >>"$dest" 2>&1
    python3 - "$dest" <<'PY'
import math, sys
poses = open(sys.argv[1]).read().split('RPY (rad) ]:')[-2:]
def xyz(row):
    return list(map(float, row.strip(' []').split()))
base, angles = map(xyz, poses[0].strip().splitlines()[:2])
cube = xyz(poses[1].strip().splitlines()[0])
print('Home', base, 'yaw', angles[2], 'cube', cube)
assert math.hypot(*base[:2]) <= 0.20 and abs(angles[2]) <= math.radians(10)
assert abs(cube[0]-4) < 0.22 and abs(cube[1]-1.5) < 0.22 and abs(cube[2]-0.54) < 0.015
PY
    stop_world
    trap - EXIT
    sleep 5
done
