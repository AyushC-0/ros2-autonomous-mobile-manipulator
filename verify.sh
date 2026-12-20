#!/bin/bash
# Run independent, freshly spawned worlds. Keep the measurements for each run.
set -eo pipefail
source "${WS:-$HOME/ros2_ws}/install/setup.bash"
cd "$(dirname "$0")"
evidence_dir=${EVIDENCE_DIR:-evidence}
mkdir -p "$evidence_dir"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-81}
set_paused() {
    local value=$1 attempt stats
    # Gazebo can apply a request even when its reply times out.
    for attempt in 1 2 3; do
        gz service -s /world/indoor/control --reqtype gz.msgs.WorldControl \
            --reptype gz.msgs.Boolean --timeout 6000 --req "pause: $value" || true
        sleep 1
        stats=$(timeout 6 gz topic -t /stats -e -n 1) || continue
        [[ $stats == *sim_time* ]] || continue
        if [[ $stats == *'paused: true'* ]]; then
            if [[ $value == true ]]; then return 0; fi
        elif [[ $value == false ]]; then
            return 0
        fi
    done
    echo "Unable to confirm pause: $value" >&2
    return 1
}

wait_stage() {
    local stage=$1 n
    for ((n=0; n<600; n++)); do
        if grep -Fq "mission_controller]: $stage" "$log"; then break; fi
        if grep -Eq 'mission_controller\]: Failed|process has died' "$log"; then return 1; fi
        kill -0 "$pid" || return 1
        sleep 0.35
    done
    if ((n == 600)); then echo "Timed out waiting for $stage"; return 1; fi
}

pause_at() {
    local stage=$1
    wait_stage "$stage"
    sleep 0.8
    set_paused true
    echo "Paused during $stage"
    sleep 10
    set_paused false
    echo "Resumed during $stage"
}

reset_world() {
    wait_stage 'Navigate to 0.880'
    set_paused true
    gz service -s /world/indoor/control --reqtype gz.msgs.WorldControl \
        --reptype gz.msgs.Boolean --timeout 6000 --req 'reset: {all: true}' || true
    # Wait for a new controller. The old ROS processes can exit with errors
    # because the reset removed the robot while navigation was active.
    for ((n=0; n<180; n++)); do
        if grep -q 'Gazebo reset detected' "$log" &&
            [[ $(grep -c 'mission_controller]: Initialize' "$log") == 2 ]]; then
            echo 'Fresh mission started after paused reset'
            return 0
        fi
        kill -0 "$pid" || return 1
        sleep 1
    done
    echo 'No fresh mission after reset' >&2
    return 1
}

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
    dest="$evidence_dir/run-$i.log"
    if [[ ${2:-} == --pause ]]; then dest="$evidence_dir/pause-$i.log"; fi
    if [[ ${2:-} == --reset ]]; then dest="$evidence_dir/reset-$i.log"; fi
    setsid ros2 launch mobile_manipulator mission.launch.yaml gui:=false rviz:=false >"$log" 2>&1 &
    pid=$!
    trap 'stop_world; cp "$log" "$dest" 2>/dev/null || true; rm -f "$log"' EXIT
    first=1
    if [[ ${2:-} == --reset ]]; then
        reset_world
        first=$(grep -n 'mission_controller]: Initialize' "$log" | tail -1 | cut -d: -f1)
    fi
    if [[ ${2:-} == --pause ]]; then
        pause_at 'Navigate to 0.880'
        pause_at 'Pickup at'
        pause_at 'Align for delivery'
        pause_at 'Navigate to delivery'
        pause_at 'Release'
    fi
    for ((s=0; s<360; s++)); do
        if tail -n +"$first" "$log" | grep -E 'mission_controller\]: (Complete|Failed)|process has died' >/dev/null; then break; fi
        kill -0 "$pid" || break
        sleep 1
    done
    grep 'mission_controller.*INFO' "$log" || true
    tail -n +"$first" "$log" | grep 'mission_controller\]: Complete' >/dev/null
    cp "$log" "$dest"
    rm -f "$log"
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
