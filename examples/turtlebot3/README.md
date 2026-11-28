# TurtleBot3 navigation with Raio

Drive a TurtleBot3 Waffle to two goals in Gazebo. The ROS 2 Jazzy path uses
Nav2's velocity smoother. The Raio path runs the smoothing step in a Raio
node that applies speed and acceleration limits before sending commands to
Nav2's collision monitor. Both paths use Nav2 for localization, planning,
and path following.

## Run

Use a [ROS 2 Jazzy environment](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
with a display for the Gazebo GUI. Run [`provision.sh`](provision.sh) in
that environment to install the packages and create the Raio virtual
environment.

```bash
bash examples/turtlebot3/run.sh raio benchmark/results/turtlebot3-raio --gui
```

Pass `ros` as the first argument to use the Nav2 smoother. Omit `--gui`
for a headless run. Use a fresh output directory for each run.
[`run.sh`](run.sh) writes the result for each goal, the recorded path,
and the identity of the velocity publisher to `mission.json`. The Gazebo
window closes when the route finishes.

Both paths use the same two goals in [`route.json`](route.json), Cyclone DDS
over loopback, and a 500 ms Nav2 action acknowledgment timeout. The launch
waits for Gazebo's generated world file and starts localization before
navigation.
