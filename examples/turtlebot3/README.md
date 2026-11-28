# TurtleBot3 navigation with Raio

This example drives a TurtleBot3 Waffle to two goals in Gazebo Harmonic. Raio talks directly to Gazebo Transport for wheel odometry and LiDAR, localizes from a known starting pose, plans an A* route on a saved map, and halts forward motion if LiDAR sees a close obstacle. A matching ROS 2 Jazzy + Nav2 runner is included for side-by-side comparison.

## Run

Start in a [ROS 2 Jazzy environment](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/) and run [`provision.sh`](provision.sh) as root to install Gazebo, the TurtleBot3 simulation assets, Nav2 packages, and a `.venv` with `raio-py`. Although it reuses the installed Gazebo assets and Python bindings, the Raio run itself starts no ROS 2 nodes.

From the repository root, pass a fresh output directory for each run:

```bash
bash examples/turtlebot3/run.sh raio /tmp/turtlebot3-raio --gui
bash examples/turtlebot3/run.sh ros /tmp/turtlebot3-ros --gui
```

Omit `--gui` on headless hosts. Both modes load [`route.json`](route.json), write goal timings and the recorded trajectory to `<output>/mission.json`, and shut down Gazebo once both goals are reached. See [`native.py`](native.py) for the Raio node wiring and [`navigation.py`](navigation.py) for A* planning and path following.

## Run with upstream AMCL and NavFn

The optional [Raio Navigation2 package](raio-navigation2/README.md) compiles Nav2's upstream AMCL localizer and NavFn planner via CMake so they run natively as Raio nodes. Install it into the provisioned virtual environment (requires CMake 3.24+ and C/C++ compilers) and launch with `raio-nav2`:

```bash
examples/turtlebot3/.venv/bin/python -m pip install examples/turtlebot3/raio-navigation2
bash examples/turtlebot3/run.sh raio-nav2 /tmp/turtlebot3-raio-nav2 --gui
```

In this mode, AMCL handles scan-to-map localization and NavFn computes the global plan, while Raio's path follower and LiDAR obstacle guard drive the robot.
