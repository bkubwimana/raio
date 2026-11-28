# Nvblox on Jetson AGX Orin

The board used its normal CPU and GPU frequency policy. The runtime versions
were ROS 2 Lyrical with `rmw_fastrtps_cpp` 9.4.10, Isaac ROS Nvblox
`5.1.0-0noble.20261116021426000`, and Raio 0.2.0. The
[benchmark README](../../isaac_nvblox/README.md) gives setup and replay commands.

The stock Isaac ROS `fuser_node` example fused all 60 frames at 15.2 frames/s.
Its mean file-loading and per-frame mapping timers were 37.8 and 28.7 ms.
The repeat completed all 60 frames at 16.5 frames/s. The example also
publishes visualization topics.

In the matched replay, both runtimes called the same mapper. The worker
read each frame locally and sent its reply after CUDA completion. Time
outside the mapper is the difference between the client's round-trip timer
and the worker's integration timer. It includes messaging, scheduling, and
client bookkeeping. Final mesh export followed timing.

Each series consisted of four runs per runtime with alternating order
and two direct-call controls. Each run measured 60 frames. The table
reports medians of per-run percentiles, in milliseconds.

| Series | Path | Round-trip p50 | Round-trip p95 | Mapper p50 | Outside mapper p50 |
| --- | --- | ---: | ---: | ---: | ---: |
| Initial | ROS 2 | 65.75 | 78.95 | 64.29 | 1.54 |
| Initial | Raio | 64.13 | 78.89 | 63.50 | 0.50 |
| Initial | Direct | 62.85 | 77.20 | 62.84 | 0.01 |
| Repeat | ROS 2 | 64.70 | 79.97 | 62.96 | 1.64 |
| Repeat | Raio | 63.67 | 77.15 | 63.08 | 0.54 |
| Repeat | Direct | 64.14 | 78.84 | 64.13 | 0.01 |

Raio reduced median time outside the mapper by about 1 ms in each series.
In two repeat pairs its total round-trip median was higher. Those runs
spent 2.93 and 4.47 ms longer at the median inside the shared mapper.
The mapper timing varied across run pairs.

The output check compares vertex positions and triangle geometry at the
precision of the exported mesh. All runs produced 33,289 vertices
and 47,304 triangles, with over 99.5% of triangles matching the direct
reference within their series. The direct repeats showed similar variation.

See the per-run summaries for the [initial](jetson-agx-orin-initial.json) and
[repeat](jetson-agx-orin-repeat.json) series.
