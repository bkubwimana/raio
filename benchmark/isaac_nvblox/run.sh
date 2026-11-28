#!/bin/bash
set -eo pipefail

if [[ $# != 1 || ! -r "$1" || ! -f "$1" ]]; then
    echo "Usage: $0 3DMATCH_ARCHIVE" >&2
    exit 2
fi

source_dir=$(cd -- "$(dirname -- "$0")" && pwd)
results_dir="$source_dir/../results"
source /opt/ros/lyrical/setup.bash
export LD_LIBRARY_PATH="/usr/local/cuda/lib64:/opt/nvidia/vpi4/lib/$(gcc -print-multiarch):${LD_LIBRARY_PATH:-}"

mkdir -p "$results_dir"
run_dir=$(mktemp -d "$results_dir/nvblox.XXXXXXXX")
echo "Nvblox results directory is $run_dir"
bash "$source_dir/prepare-inputs.sh" "$1" "$run_dir/inputs"
dataset="$run_dir/inputs/sun3d-mit_76_studyroom-76-1studyroom2"

python3 -m venv --system-site-packages "$run_dir/venv"
source "$run_dir/venv/bin/activate"
python3 -m pip install raio-py==0.2.0

cmake -S "$source_dir" -B "$run_dir/build" -DCMAKE_BUILD_TYPE=Release \
    -DCUDAToolkit_ROOT=/usr/local/cuda -DNVBLOX_CORE="$run_dir/inputs/core-headers"
cmake --build "$run_dir/build" --parallel 2
bash "$source_dir/paired-run.sh" "$run_dir/build/libraio_nvblox.so" \
    "$dataset" "$run_dir/paired"
python3 "$source_dir/report.py" "$run_dir/paired" > "$run_dir/summary.json"
echo "Nvblox summary is $run_dir/summary.json"
