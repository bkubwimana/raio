#!/bin/bash
set -eo pipefail

if [[ $# != 3 ]]; then
    echo "Usage: $0 MAPPER_LIBRARY DATASET OUTPUT_DIRECTORY" >&2
    exit 2
fi

root=$(cd -- "$(dirname -- "$0")" && pwd)
common=("$1" "$2")
out=$3
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${NVBLOX_ROS_DOMAIN_ID:-98}
mkdir "$out"
worker=
trap 'if [[ -n "$worker" ]]; then kill -KILL "$worker" 2>/dev/null || true; wait "$worker" || true; fi' EXIT

run_one() {
    local name=$1 runtime=${1%%-*}
    local folder=$out/$name
    mkdir "$folder"
    if [[ "$runtime" == ros ]]; then
        python3 "$root/replay.py" ros-worker "${common[@]}" "$folder" > "$folder/worker.log" 2>&1 &
        worker=$!
        timeout --kill-after=10 100 python3 "$root/replay.py" ros-client "${common[@]}" "$folder" > "$folder/run.log" 2>&1
        wait "$worker"
        worker=
    else
        timeout --kill-after=10 100 python3 "$root/replay.py" "$runtime" "${common[@]}" "$folder" > "$folder/run.log" 2>&1
    fi
}

for run in direct-1 ros-1 raio-1 raio-2 ros-2 ros-3 raio-3 raio-4 ros-4 direct-2; do
    run_one "$run"
done
