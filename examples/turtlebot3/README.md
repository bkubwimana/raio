# TurtleBot3 navigation with Raio

A TurtleBot3 Waffle drives to two goals in Gazebo Harmonic. Both runners use
[the same route](route.json), world, robot description, and saved map.
The Raio application runs the stock Nav2 NavigateToPose tree and navigation
algorithms. The reference runs Nav2 on ROS 2 Jazzy.

## Run

In a ROS 2 Jazzy environment, run [provision.sh](provision.sh) as root
to install the simulator, Nav2 packages, and the Raio virtual environment.
Building the native package requires CMake 3.24+ and C and C++ compilers.

```bash
examples/turtlebot3/.venv/bin/python -m pip install examples/turtlebot3/raio-navigation2
bash examples/turtlebot3/run.sh raio-nav2-full /tmp/turtlebot3-raio --gui
bash examples/turtlebot3/run.sh ros /tmp/turtlebot3-ros --gui
```

Use a fresh directory per run. Omit `--gui` for headless simulation. The
Raio application uses Gazebo Transport and TF2's standalone time buffer.
Its navigation logic and motor commands execute in Raio nodes.

[The paired runner](paired.sh) runs three headless trials per stack.
[The summary script](validation/summarize_runs.py) validates goal success
and calculates the timing medians. Build with
`CMAKE_ARGS=-DRAIO_MPPI_AVX2=ON` on AVX2 and FMA-capable x86 for the same
MPPI build flags used in the measurements.

[The live Raio graph](live_nav2.py) can be exported with its `--diagram`
flag. It includes the tree's plan, follow, clear-costmap, spin, wait, and
backup branches. Waypoint following, route-server navigation, and docking
are outside the NavigateToPose example.

The `raio` and `raio-nav2` modes keep the smaller A* and AMCL/NavFn examples.
Their paths use the example's own follower and obstacle guard.
