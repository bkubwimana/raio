#!/bin/bash
set -euo pipefail

if [[ $# != 3 ]]; then
    echo "Usage: $0 3DMATCH_ARCHIVE NVBLOX_CORE_ARCHIVE OUTPUT_DIRECTORY" >&2
    exit 2
fi

core_commit=5bd2d73da901ce0ba279c997a4c1f9f632b9309c
scene=sun3d-mit_76_studyroom-76-1studyroom2
mkdir "$3"
mkdir "$3/core-headers"
tar -xzf "$2" -C "$3/core-headers" --strip-components=1 \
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
} > "$3/dataset-selection.txt"
tar -xzf "$1" -C "$3" -T "$3/dataset-selection.txt"
