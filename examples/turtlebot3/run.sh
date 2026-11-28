#!/bin/bash
set -eo pipefail

if [[ $# -lt 2 || $# -gt 3 || ( "$1" != ros && "$1" != raio ) ||
      ( $# == 3 && "$3" != --gui ) ]]; then
    echo "Usage: $0 {ros|raio} OUTPUT_DIRECTORY [--gui]" >&2
    exit 2
fi

root=$(cd -- "$(dirname -- "$0")" && pwd)
mode=$1
out=$(realpath -m -- "$2")
headless=True
if [[ ${3:-} == --gui ]]; then
    headless=False
fi
source /opt/ros/jazzy/setup.bash
if [[ "$mode" == raio ]]; then
    source "${RAIO_VENV:-$root/.venv}/bin/activate"
fi
mkdir "$out"
python3 "$root/prepare-overlay.py" "$out/overlay" "$mode"
export AMENT_PREFIX_PATH="$out/overlay:${AMENT_PREFIX_PATH:-}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=${NAV2_ROS_DOMAIN_ID:-106}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_PARTITION="raio-nav2-${out##*/}"
python3 "$root/prepare-params.py" "$out/params.yaml"
setsid ros2 launch nav2_bringup tb3_simulation_launch.py "headless:=$headless" use_rviz:=False autostart:=False \
    use_composition:=False "params_file:=$out/params.yaml" \
    > "$out/launch.log" 2>&1 &
launcher=$!
smoother_pid=
cleanup() {
    kill -INT -- "-$launcher" 2>/dev/null || true
    if [[ -n "$smoother_pid" ]]; then
        kill -INT -- "-$smoother_pid" 2>/dev/null || true
    fi
    local pid
    for pid in "$launcher" ${smoother_pid:+"$smoother_pid"}; do
        for _ in {1..40}; do
            if ! kill -0 "$pid" 2>/dev/null; then
                break
            fi
            sleep 0.25
        done
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
if [[ "$mode" == raio ]]; then
    setsid python3 "$root/smoother.py" > "$out/smoother.log" 2>&1 &
    smoother_pid=$!
fi
timeout --kill-after=10 260 python3 "$root/mission.py" "$mode" "$root/route.json" "$out/mission.json" \
    > "$out/mission.log" 2>&1
echo "TurtleBot3 completed both goals. Results are in $out/mission.json"
