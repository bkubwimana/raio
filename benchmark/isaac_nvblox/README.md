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
[`draw_graph.py`](draw_graph.py) draws the Raio graph from the replay's node definitions.

## Reproduce

Use a Jetson AGX Orin with the Isaac ROS 5.1 development environment and
ROS 2 Lyrical. Install the dependencies with [`provision.sh`](provision.sh)
inside that environment. Download the study room archive from the
[pinned NVIDIA dataset](https://huggingface.co/datasets/nvidia/nvblox/blob/b00d02dc64cffa70c4202f5fc52d9c9d00ae5d80/sun3d-mit_76_studyroom-76-1studyroom2.tar.gz).

```bash
bash benchmark/isaac_nvblox/run.sh /path/to/study-room.tar.gz
```

[`run.sh`](run.sh) prints the path to the measurements, meshes, and summary
under `benchmark/results/`. To run the NVIDIA fuser example, pass the
extracted study room directory under `inputs/` to
[`stock-run.sh`](stock-run.sh) from a terminal.
Press Ctrl+C after the fuser prints its integration statistics.
