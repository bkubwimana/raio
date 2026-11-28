# Nvblox mapping benchmark

Nvblox integrates 60 recorded RGB-D frames and camera poses into a map. Each
frame updates geometry, color, a mesh, and a 2D distance field for obstacle
clearance. The voxel size is 5 cm. The experiment uses the
[Isaac ROS 5.1 Nvblox package](https://nvidia-isaac-ros.github.io/v/release-5.1/repositories_and_packages/isaac_ros_nvblox/index.html).

Two local processes exchange a frame index and a completion reply. The worker
loads the RGB-D data locally and calls the same NVIDIA C++ mapper under ROS 2
and Raio. The reply follows CUDA completion. A direct-call control measures
the mapper without messaging. Initialization and final mesh export are outside
the timing window. See [AGX Orin results](../results/isaac_nvblox/README.md).

## Reproduce

Use a Jetson AGX Orin with the Isaac ROS 5.1 development environment and
ROS 2 Lyrical. Install the NVIDIA package and build dependencies inside the
environment.

```bash
apt-get update
apt-get install --no-install-recommends \
  ros-lyrical-nvblox-ros ros-lyrical-rmw-fastrtps-cpp \
  ros-lyrical-ros2run ros-lyrical-std-msgs ros-lyrical-rclpy \
  cmake g++ libeigen3-dev libgoogle-glog-dev libgflags-dev python3-venv
source /opt/ros/lyrical/setup.bash
export LD_LIBRARY_PATH="/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}"
```

Run the following commands from the repository root inside the environment.
Set `dataset_archive` to the local copy of the study room archive from the
[pinned NVIDIA dataset](https://huggingface.co/datasets/nvidia/nvblox/blob/b00d02dc64cffa70c4202f5fc52d9c9d00ae5d80/sun3d-mit_76_studyroom-76-1studyroom2.tar.gz).
The extraction keeps the first 60 frames of the MIT study room sequence.
Use a fresh output directory for each repetition.

```bash
source_dir="$PWD/benchmark/isaac_nvblox"
run_dir=$(mktemp -d "$PWD/benchmark/results/nvblox.XXXXXXXX")
dataset_archive=/path/to/sun3d-mit_76_studyroom-76-1studyroom2.tar.gz
core_commit=5bd2d73da901ce0ba279c997a4c1f9f632b9309c
curl -fL "https://codeload.github.com/nvidia-isaac/nvblox/tar.gz/$core_commit" \
  -o "$run_dir/nvblox-core.tar.gz"
bash "$source_dir/prepare-inputs.sh" "$dataset_archive" \
  "$run_dir/nvblox-core.tar.gz" "$run_dir/inputs"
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
```

The NVIDIA fuser example can also be run from the same terminal.
Press Ctrl+C after it prints its integration statistics.

```bash
bash "$source_dir/stock-run.sh" "$dataset"
```
