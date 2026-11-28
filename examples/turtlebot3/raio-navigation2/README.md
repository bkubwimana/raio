# Raio Navigation2

`raio-navigation2` compiles the AMCL localizer and NavFn global planner from [Navigation2 1.3.14](https://github.com/ros-navigation/navigation2/tree/1.3.14) into standalone Raio nodes—no ROS 2 runtime needed. It also wraps the upstream grid inflation methods and open-loop velocity smoother so their inputs and outputs can be verified directly against stock Nav2.

The [CMake build](CMakeLists.txt) downloads and checksums the upstream archive, then strips ROS logging and plugin registration from the compiled copies while leaving the numerical code untouched. At runtime, the AMCL adapter initializes from a trinary map and consumes time-aligned odometry and LiDAR scans, and the NavFn adapter runs the upstream Dijkstra planner over a byte costmap.

To build a local wheel on Linux (requires CMake 3.24+ and C/C++ compilers):

```bash
python3 -m pip wheel --no-deps .
```

The resulting wheel bundles the upstream notices, relevant source files, and the LGPL 2.1 license for AMCL components. The [TurtleBot3 example](../README.md) runs the Nav2 NavigateToPose tree
using the upstream planner, MPPI controller, motion checks, costmaps and
recovery behaviors. The component replays below validate individual inputs
and outputs.

## Component validation

- **Costmap inflation**: [`inflation_reference.py`](validation/inflation_reference.py) captures reference grids from the stock Nav2 costmap executable using [`inflation-reference.yaml`](validation/inflation-reference.yaml), and [`costmap_replay.py`](costmap_replay.py) replays those exact byte grids through Raio.
- **Velocity smoother**: [`smoother_reference.py`](validation/smoother_reference.py) records the stock Nav2 smoother using TurtleBot3 parameters and a controlled clock, and [`smoother_replay.py`](smoother_replay.py) checks every output frame plus silence after the final timeout stop.

Both replay scripts accept `--diagram <path>` to export the exact Raio node graph they execute.

## Stock TurtleBot3 costmaps

The global map uses Nav2's static, obstacle, and inflation layers. The
rolling local map uses Nav2's voxel and inflation layers. Both use the
upstream layered costmap update loop. The Raio observation node accepts an
already transformed point cloud, sensor origin, and robot pose.

[The stock capture script](validation/observation_reference.py) records the
four point-cloud and robot-pose fixtures. [The Raio replay](observation_replay.py)
checks the origins, cost values, and voxel columns against those captures.
The replay's diagram flag renders the same nodes that execute the fixture.


## MPPI optimizer replay

The Raio MPPI node runs the stock Nav2 optimizer and the eight critics enabled
in the TurtleBot3 configuration. The replay uses byte costmaps captured from
stock Nav2 and supplies the same pose, measured velocity, prepared plan and
goal to each implementation. Use `--compose-local-costmap` to rebuild the
rolling costmaps from the recorded transformed point clouds. In the live example, the controller uses Nav2's PathHandler and the
time-aligned map and odometry transforms before calling the optimizer.

[Replay and graph generator](mppi_replay.py) · [Stock reference driver](validation/mppi/reference.cpp)
