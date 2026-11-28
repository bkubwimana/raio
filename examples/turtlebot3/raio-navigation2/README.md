# Raio Navigation2

`raio-navigation2` compiles the AMCL localizer and NavFn global planner from [Navigation2 1.3.14](https://github.com/ros-navigation/navigation2/tree/1.3.14) into standalone Raio nodes—no ROS 2 runtime needed. It also wraps the upstream grid inflation methods and open-loop velocity smoother so their inputs and outputs can be verified directly against stock Nav2.

The [CMake build](CMakeLists.txt) downloads and checksums the upstream archive, then strips ROS logging and plugin registration from the compiled copies while leaving the numerical code untouched. At runtime, the AMCL adapter initializes from a trinary map and consumes time-aligned odometry and LiDAR scans, and the NavFn adapter runs the upstream Dijkstra planner over a byte costmap.

To build a local wheel on Linux (requires CMake 3.24+ and C/C++ compilers):

```bash
python3 -m pip wheel --no-deps .
```

The resulting wheel bundles the upstream notices, relevant source files, and the LGPL 2.1 license for AMCL components. Gazebo transport, map loading, path following, and obstacle stopping live in the parent [TurtleBot3 example](../README.md); MPPI control, dynamic costmap layers, and Nav2's navigation servers remain outside this package.

## Component validation

- **Costmap inflation**: [`inflation_reference.py`](validation/inflation_reference.py) captures reference grids from the stock Nav2 costmap executable using [`inflation-reference.yaml`](validation/inflation-reference.yaml), and [`costmap_replay.py`](costmap_replay.py) replays those exact byte grids through Raio.
- **Velocity smoother**: [`smoother_reference.py`](validation/smoother_reference.py) records the stock Nav2 smoother using TurtleBot3 parameters and a controlled clock, and [`smoother_replay.py`](smoother_replay.py) checks every output frame plus silence after the final timeout stop.

Both replay scripts accept `--diagram <path>` to export the exact Raio node graph they execute.
