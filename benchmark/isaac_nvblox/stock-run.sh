#!/bin/bash
set -eo pipefail

if [[ $# != 1 ]]; then
    echo "Usage: $0 DATASET" >&2
    exit 2
fi

source /opt/ros/lyrical/setup.bash
export LD_LIBRARY_PATH="/usr/local/cuda/lib64:/opt/nvidia/vpi4/lib/$(gcc -print-multiarch):${LD_LIBRARY_PATH:-}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${NVBLOX_ROS_DOMAIN_ID:-97}
exec ros2 run nvblox_ros fuser_node \
    --ros-args -p "dataset_path:=$1" -p dataset_type:=3dmatch \
    -p number_of_frames_to_integrate:=60 -p voxel_size:=0.05
