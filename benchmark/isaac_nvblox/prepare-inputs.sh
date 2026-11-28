#!/bin/bash
set -euo pipefail

if [[ $# != 2 && $# != 3 ]]; then
    echo "Usage: $0 3DMATCH_ARCHIVE [NVBLOX_CORE_ARCHIVE] OUTPUT_DIRECTORY" >&2
    exit 2
fi

output=${3:-$2}
core_commit=5bd2d73da901ce0ba279c997a4c1f9f632b9309c
scene=sun3d-mit_76_studyroom-76-1studyroom2
mkdir "$output"
mkdir "$output/core-headers"
core_archive=$2
if [[ $# == 2 ]]; then
    core_archive="$output/nvblox-core.tar.gz"
    curl -fL "https://codeload.github.com/nvidia-isaac/nvblox/tar.gz/$core_commit" \
        -o "$core_archive"
fi
tar -xzf "$core_archive" -C "$output/core-headers" --strip-components=1 \
    "nvblox-$core_commit/nvblox/include" \
    "nvblox-$core_commit/nvblox/datasets/include" \
    "nvblox-$core_commit/executables/include"

{
    printf '%s/camera-intrinsics.txt\n' "$scene"
    for ((frame=0; frame<60; frame++)); do
        for file in color.png depth.png pose.txt; do
            printf '%s/seq-01/frame-%06d.%s\n' "$scene" "$frame" "$file"
        done
    done
} > "$output/dataset-selection.txt"
tar -xzf "$1" -C "$output" -T "$output/dataset-selection.txt"
