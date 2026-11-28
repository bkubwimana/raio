# Raio Navigation2

Compile and run the AMCL localizer and NavFn global planner from
Navigation2 1.3.14 without a ROS 2 runtime. The package also exposes
the upstream grid inflation methods and open-loop velocity smoother
as Raio nodes with independently tested inputs and outputs.

The [CMake build](CMakeLists.txt) verifies the upstream archive checksum
and removes the ROS logging and plugin registration from build copies.
The numerical code is upstream. The adapter initializes AMCL from a
trinary map and sends it time-aligned odometry and LiDAR scans. The
NavFn adapter invokes the upstream Dijkstra planner on a byte costmap.

Build a local wheel on Linux with CMake 3.24 or later and C and C++
compilers.

    python3 -m pip wheel --no-deps .

The wheel contains the upstream notices, relevant source files, and
the LGPL 2.1 license for AMCL components. See the
[Navigation2 source release](https://github.com/ros-navigation/navigation2/tree/1.3.14).

The TurtleBot3 example supplies Gazebo transport, map loading, path
following, and collision stopping. The ROS 2 reference also uses
MPPI, Nav2's costmap layers, and its navigation servers. Those components
remain outside the current package.

## Component validation

[Inflation capture](validation/inflation_reference.py) records the stock
Nav2 costmap executable using [the fixture parameters](validation/inflation-reference.yaml).
[Inflation replay](costmap_replay.py) runs the same byte grids through Raio.

[Smoother capture](validation/smoother_reference.py) records the stock
Nav2 smoother with the TurtleBot3 parameters and a controlled simulation
clock. [Smoother replay](smoother_replay.py) checks every output and the
absence of publication after the final stop. Both replay scripts support
the diagram flag and use the same graph for execution and rendering.
