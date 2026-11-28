# TurtleBot3 navigation with Raio

A TurtleBot3 Waffle drives to two goals in Gazebo Harmonic. Raio reads wheel
odometry and LiDAR directly from Gazebo, localizes from a known starting
pose, plans on a saved map, follows the path, and stops forward motion
if its LiDAR detects a close obstacle. The separate reference run uses
ROS 2 Jazzy and Nav2.

## Run

Use a [ROS 2 Jazzy environment](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
and run [provision.sh](provision.sh) as root to install Gazebo, the shared
simulation assets, and the Python dependencies. The Raio run uses the
Gazebo assets and bindings from this installation and starts no ROS 2 nodes.

From the repository root, use a new output directory per run.

    bash examples/turtlebot3/run.sh raio /tmp/turtlebot3-raio --gui
    bash examples/turtlebot3/run.sh ros /tmp/turtlebot3-ros --gui

Omit the GUI flag on a headless host. Both runs load [route.json](route.json)
and write goal results and a trajectory to the output directory's
mission.json. Gazebo exits when the route finishes. See [native.py](native.py)
for the Raio graph and [navigation.py](navigation.py) for A* and path following.

## Run with upstream AMCL and NavFn

The [Raio Navigation2 package](raio-navigation2/README.md) builds the
upstream localization and planning cores with CMake. Install it in
the virtual environment created by the example's provisioning script.

    examples/turtlebot3/.venv/bin/python -m pip install examples/turtlebot3/raio-navigation2
    bash examples/turtlebot3/run.sh raio-nav2 /tmp/turtlebot3-raio-nav2 --gui

This mode uses AMCL for scan-to-map localization and NavFn for global
planning. It uses the example's Raio path follower and LiDAR obstacle guard.
