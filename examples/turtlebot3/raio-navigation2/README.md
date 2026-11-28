# Raio Navigation2

Compile and run the AMCL localizer and NavFn global planner from
Navigation2 1.3.14 without a ROS 2 runtime. The package exposes the
AMCL and NavFn C++ cores through Python and provides a Raio node for AMCL.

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
