#!/bin/bash
set -e

packages=(
    ros-lyrical-nvblox-ros ros-lyrical-rmw-fastrtps-cpp
    ros-lyrical-ros2run ros-lyrical-std-msgs ros-lyrical-rclpy
    cmake curl g++ libeigen3-dev libgoogle-glog-dev libgflags-dev python3-venv
)

# Keep the OpenCV version supplied by the Isaac ROS environment.
if opencv_version=$(dpkg-query -W -f='${Version}' libopencv-dev 2>/dev/null) &&
    [[ -n "$opencv_version" ]]; then
    packages+=("libopencv-dev=$opencv_version")
fi

apt-get update
apt-get install -y --no-install-recommends "${packages[@]}"
