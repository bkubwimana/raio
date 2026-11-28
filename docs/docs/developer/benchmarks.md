---
sidebar_position: 4
---

# Benchmarks

The repository has a benchmark that compares Raio with other middleware.

## Setup

The benchmark measures **latency**: the time to send an array from one node to another and multiply it, for a range of array sizes. It compares rclpy (ROS 2), Ray, Rosia, and Raio. The setup is that of the [Rosia benchmark](https://github.com/rosia-project/rosia-py/tree/main/benchmark).

## Running

The benchmark runs in Docker:

```bash
docker compose -f benchmark/docker-compose.yml up --build
```

Results are saved to `benchmark/results/`.

## Results

Results are not published here yet.

## Nvblox 3D mapping

On a Jetson AGX Orin, ROS 2 and Raio called the same Isaac ROS 5.1 Nvblox
mapper. The worker loaded 60 recorded RGB-D frames and camera poses locally.
The client sent a frame index and timed the round trip until the worker
finished integrating that frame on the GPU.

### Node graph

![Nvblox replay nodes in Raio. The client sends a frame index. The worker sends readiness and completion replies.](./assets/nvblox-raio.svg)

The worker's `ready` signal starts the replay. The timing covers the
`frame` request and `reply`. The ROS 2 replay uses the same two roles,
with `nvblox/frame` and `nvblox/reply` as ROS 2 topics.

Each series used four alternating runs per runtime. Values are medians of
the run medians in milliseconds.

| Series  | Runtime | Round trip (ms) | Outside the mapper (ms) |
| ------- | ------- | --------------: | ----------------------: |
| Initial | ROS 2   |           65.75 |                    1.54 |
| Initial | Raio    |           64.13 |                    0.50 |
| Repeat  | ROS 2   |           64.70 |                    1.64 |
| Repeat  | Raio    |           63.67 |                    0.54 |

Raio saved about 1 ms in the request and reply path in both series.
Time inside the shared mapper varied across runs. Every run produced
a mesh with 33,289 vertices and 47,304 triangles.

[Reproduce the benchmark](https://github.com/raio-robotics/raio/blob/main/benchmark/isaac_nvblox/README.md) · [Detailed measurements](https://github.com/raio-robotics/raio/blob/main/benchmark/results/isaac_nvblox/README.md)
