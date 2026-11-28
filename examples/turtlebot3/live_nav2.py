"""Run the stock Nav2 NavigateToPose tree and algorithms on Raio and Gazebo."""

import argparse
from ctypes import c_float
import json
from math import atan2, cos, dist, hypot, isfinite, remainder, sin, tau
from pathlib import Path
from threading import Lock
from time import monotonic, perf_counter, time
from types import SimpleNamespace
from xml.etree import ElementTree

import raio
import yaml

from navigation import Grid
from raio_navigation2 import Amcl
from raio_navigation2.live import BehaviorTree, CollisionMonitor, Event, LiveNav2, Recovery, Stage
from raio_navigation2.observation import ObservationCostmap
from raio_navigation2.smoother import VelocitySmoother

NS = 1_000_000_000
ZERO = (0.0, 0.0, 0.0)


def stamp(message):
    return message.sec * NS + message.nsec


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(parent, child):
    x, y, angle = parent
    a, b, yaw = child
    c, s = cos(angle), sin(angle)
    return x + c * a - s * b, y + s * a + c * b, remainder(angle + yaw, tau)


def inverse(pose):
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return -c * x - s * y, s * x - c * y, -yaw


def lidar_mount(robot_description):
    joints = {
        joint.find("child").attrib["link"]: joint
        for joint in ElementTree.parse(robot_description).getroot().findall("joint")
    }
    frame, offset, height = "base_scan", ZERO, 0.0
    while frame != "base_footprint":
        joint = joints[frame]
        origin = joint.find("origin")
        x, y, z = map(float, origin.attrib["xyz"].split())
        roll, pitch, yaw = map(float, origin.attrib["rpy"].split())
        if joint.attrib["type"] != "fixed" or roll or pitch:
            raise ValueError(f"Expected a planar fixed joint in the LiDAR mount: {frame}")
        offset, height = compose((x, y, yaw), offset), height + z
        frame = joint.find("parent").attrib["link"]
    return offset, height


def transform_scan(reading, frame_from_scan, height, *, include_maximum=False):
    ranges, angle_min, angle_increment, range_min, range_max = reading
    x, y, yaw = frame_from_scan
    return tuple(
        (x + distance * cos(yaw + angle_min + i * angle_increment),
         y + distance * sin(yaw + angle_min + i * angle_increment), height)
        for i, distance in enumerate(ranges)
        if isfinite(distance) and range_min <= distance
        and (distance < range_max or (include_maximum and distance == range_max))
    )


def make_nodes(route, parameters, map_file, output, sensor_mount):
    grid = Grid(map_file)
    map_spec = (grid.occupancy, grid.width, grid.height, grid.resolution, grid.origin)
    to_occupancy_grid = {255: 0, 1: 100, 0: -1}
    static_cells = tuple(to_occupancy_grid[cell] for cell in grid.occupancy)
    laser_xy_yaw, laser_height = sensor_mount
    bt = parameters["bt_navigator"]["ros__parameters"]
    controller = parameters["controller_server"]["ros__parameters"]
    local_config = parameters["local_costmap"]["local_costmap"]["ros__parameters"]
    global_config = parameters["global_costmap"]["global_costmap"]["ros__parameters"]
    collision = parameters["collision_monitor"]["ros__parameters"]
    polygon = collision["FootprintApproach"]
    speed_params = parameters["velocity_smoother"]["ros__parameters"]
    local_size = tuple(round(local_config[axis] / local_config["resolution"])
                       for axis in ("width", "height"))
    global_size = grid.width, grid.height

    class GazeboTransport(raio.Node):
        sensors = raio.OutputPort[tuple]()
        motor = raio.InputPort[tuple]()

        @raio.task
        async def tick(self):
            from gz.msgs10.clock_pb2 import Clock
            from gz.msgs10.laserscan_pb2 import LaserScan
            from gz.msgs10.odometry_pb2 import Odometry
            from gz.msgs10.twist_pb2 import Twist
            from gz.transport13 import Node
            from geometry_msgs.msg import TransformStamped
            from tf2_py import BufferCore, TransformException

            # Use TF2's data buffer and interpolation directly. Gazebo callbacks
            # provide its timestamps, and the Raio reactor owns the execution.
            frames = BufferCore(SimpleNamespace(nanoseconds=10 * NS))
            bus = Node()
            publisher = bus.advertise("/cmd_vel", Twist)
            lock = Lock()
            latest_pose = latest_scan = latest_speed = None
            clock_ns = 0
            previous_scan = None
            deadline = monotonic() + 20
            sequence = 0

            def receive_clock(message):
                nonlocal clock_ns
                with lock:
                    clock_ns = stamp(message.sim)

            def receive_odom(msg):
                nonlocal latest_pose, latest_speed
                p, q = msg.pose.position, msg.pose.orientation
                transform = TransformStamped()
                transform.header.frame_id, transform.child_frame_id = "odom", "base_footprint"
                transform.header.stamp.sec = msg.header.stamp.sec
                transform.header.stamp.nanosec = msg.header.stamp.nsec
                out = transform.transform
                out.translation.x, out.translation.y, out.translation.z = p.x, p.y, p.z
                out.rotation.x, out.rotation.y, out.rotation.z, out.rotation.w = q.x, q.y, q.z, q.w
                with lock:
                    frames.set_transform(transform, "gazebo")
                    latest_pose = p.x, p.y, yaw(q)
                    t = msg.twist
                    latest_speed = t.linear.x, t.linear.y, t.angular.z

            def receive_scan(msg):
                nonlocal latest_scan
                float32 = lambda value: c_float(value).value
                reading = (tuple(map(float32, msg.ranges)), float32(msg.angle_min),
                           float32(msg.angle_step), float32(msg.range_min), float32(msg.range_max))
                with lock:
                    latest_scan = stamp(msg.header.stamp), reading

            subscriptions = (
                (Clock, "/world/default/clock", receive_clock),
                (Odometry, "/odom", receive_odom),
                (LaserScan, "/scan", receive_scan),
            )
            subscribed = []
            try:
                for message, topic, callback in subscriptions:
                    if not bus.subscribe(message, topic, callback):
                        raise RuntimeError(f"Unable to subscribe to Gazebo {topic}")
                    subscribed.append(topic)
                while True:
                    await raio.wait(raio.Time(bt["bt_loop_duration"] * 1_000_000))
                    with lock:
                        now = clock_ns
                        pose = latest_pose
                        speed = latest_speed
                        if latest_scan is not None:
                            at, reading = latest_scan
                            if previous_scan is None or previous_scan[0] != at:
                                try:
                                    stamped = frames.lookup_transform_core(
                                        "odom", "base_footprint", SimpleNamespace(nanoseconds=at),
                                    )
                                except TransformException:
                                    pass
                                else:
                                    p, q = stamped.transform.translation, stamped.transform.rotation
                                    previous_scan = at, (p.x, p.y, yaw(q)), reading
                        scan = previous_scan
                    if pose is None or scan is None or not now:
                        if monotonic() > deadline:
                            raise RuntimeError("No synchronized clock, scan, and odometry from Gazebo")
                        continue
                    self.sensors.set((sequence, now, pose, speed, scan))
                    returned, command, finished = await self.motor
                    if returned != sequence:
                        raise RuntimeError(f"Out-of-order motor response {returned}, expected {sequence}")
                    sequence += 1
                    if command is not None:
                        msg = Twist()
                        msg.linear.x, msg.linear.y, msg.angular.z = command
                        publisher.publish(msg)
                    if finished:
                        break
            finally:
                publisher.publish(Twist())
                for topic in reversed(subscribed):
                    bus.unsubscribe(topic)

    class Nav2AMCL(raio.Node):
        sensors = raio.InputPort[tuple]()
        localized = raio.OutputPort[tuple]()

        @raio.task
        async def update(self):
            previous = None
            with Amcl(*map_spec, route["initial"], laser_xy_yaw) as amcl:
                async for sequence, now, pose, speed, scan in self.sensors:
                    at, scan_odom, reading = scan
                    if at != previous:
                        amcl.observe(scan_odom, reading)
                        previous = at
                    localized = amcl.pose(pose)
                    transform = compose(localized, inverse(pose))
                    self.localized.set((sequence, now, pose, speed, scan, localized, transform))

    class Nav2LayeredCostmaps(raio.Node):
        localized = raio.InputPort[tuple]()
        maps = raio.OutputPort[tuple]()
        clear = raio.InputPort[tuple]()

        @raio.task
        async def update(self):
            local_period = round(NS / local_config["update_frequency"])
            global_period = round(NS / global_config["update_frequency"])
            local_next = global_next = 0
            local_map = global_map = published_local = None
            publish_period = round(NS / local_config["publish_frequency"])
            publish_next = 0
            with ObservationCostmap(True, local_config.get("track_unknown_space", False),
                                    *local_size, local_config["resolution"], 0.0, 0.0,
                                    composed=True) as local, ObservationCostmap(
                                        False, global_config["track_unknown_space"], *global_size,
                                        global_config["resolution"], *grid.origin,
                                        composed=True, static_map=static_cells,
                                    ) as global_grid:
                async for sample in self.localized:
                    _, now, pose, _, scan, localized, transform = sample
                    _, scan_pose, reading = scan
                    odom_laser = compose(scan_pose, laser_xy_yaw)
                    if now >= local_next:
                        points = transform_scan(reading, odom_laser, laser_height)
                        origin, costs, _ = local.update(pose, (*odom_laser[:2], laser_height), points)
                        local_map = costs, local_size, origin
                        local_next = now + local_period
                        if now >= publish_next:
                            published_local = local_map
                            publish_next = now + publish_period
                    if now >= global_next:
                        map_laser = compose(transform, odom_laser)
                        points = transform_scan(reading, map_laser, laser_height)
                        origin, costs, _ = global_grid.update(
                            localized, (*map_laser[:2], laser_height), points,
                        )
                        global_map = costs, global_size, origin
                        global_next = now + global_period
                    self.maps.set((*sample, local_map, global_map, published_local))
                    clear_local, clear_global, finished = await self.clear
                    if clear_local:
                        local.clear()
                        local_next = 0
                    if clear_global:
                        global_grid.clear()
                        global_next = 0
                    if finished:
                        break

    class Nav2BehaviorTreeAndActionServers(raio.Node):
        maps = raio.InputPort[tuple]()
        command = raio.OutputPort[tuple]()
        clear = raio.OutputPort[tuple]()

        @raio.task
        async def navigate(self):
            execution = NavigateToPose(route, parameters, output)
            try:
                with BehaviorTree(execution.dispatch) as tree:
                    async for sample in self.maps:
                        sequence, now, pose, _, scan, _, _, _, _, _ = sample
                        twist, finished = execution.tick(sample, tree)
                        self.clear.set((*execution.clears, finished))
                        self.command.set((sequence, now, pose, scan, twist, finished))
                        if finished:
                            break
            finally:
                execution.close()

    class Nav2VelocitySmoother(raio.Node):
        command = raio.InputPort[tuple]()
        smoothed = raio.OutputPort[tuple]()

        @raio.task
        async def smooth(self):
            interval = 1 / speed_params["smoothing_frequency"]
            next_tick = 0.0
            with VelocitySmoother(
                speed_params["smoothing_frequency"], round(NS * speed_params["velocity_timeout"]),
                speed_params["min_velocity"], speed_params["max_velocity"],
                speed_params["max_accel"], speed_params["max_decel"],
                speed_params["deadband_velocity"], speed_params["scale_velocities"],
            ) as smoother:
                async for sequence, now, pose, scan, command, finished in self.command:
                    if command is not None:
                        smoother.set_command(now, command)
                    wall = monotonic()
                    output = None
                    if wall >= next_tick or finished:
                        output = smoother.tick(now)
                        next_tick = max(next_tick + interval, wall + 0.001)
                    self.smoothed.set((sequence, now, pose, scan, output, finished))

    class Nav2CollisionMonitor(raio.Node):
        smoothed = raio.InputPort[tuple]()
        motor = raio.OutputPort[tuple]()

        @raio.task
        async def filter(self):
            with CollisionMonitor(
                local_config["robot_radius"], local_config.get("footprint_padding", 0.01),
                polygon["min_points"], polygon["time_before_collision"],
                polygon["simulation_time_step"],
            ) as monitor:
                async for sequence, now, pose, scan, command, finished in self.smoothed:
                    safe = None
                    if command is not None:
                        at, scan_pose, reading = scan
                        valid = now - at <= collision["source_timeout"] * NS
                        relative = compose(inverse(pose), compose(scan_pose, laser_xy_yaw))
                        points = transform_scan(reading, relative, laser_height, include_maximum=True)
                        action, safe = monitor.update(command, tuple(p[:2] for p in points), valid)
                        if action and sequence % 50 == 0:
                            print(f"Collision monitor action {action} at {now / NS:.2f} s", flush=True)
                    self.motor.set((sequence, safe, finished))

    gz, amcl, maps, navigator, smoother, monitor = (
        GazeboTransport(), Nav2AMCL(), Nav2LayeredCostmaps(), Nav2BehaviorTreeAndActionServers(),
        Nav2VelocitySmoother(), Nav2CollisionMonitor(),
    )
    for source, target in ((gz.sensors, amcl.sensors), (amcl.localized, maps.localized),
                           (maps.maps, navigator.maps), (navigator.clear, maps.clear),
                           (navigator.command, smoother.command),
                           (smoother.smoothed, monitor.smoothed), (monitor.motor, gz.motor)):
        raio.connect(source, target, physical=True)
    return gz, amcl, maps, navigator, smoother, monitor


class NavigateToPose:
    def __init__(self, route, parameters, output):
        self.nav = LiveNav2(parameters)
        self.goals = route["goals"]
        self.output = output
        self.grid_resolution = self.nav.costmap_config(False)["resolution"]
        self.local_resolution = self.nav.costmap_config(True)["resolution"]
        behavior_params = parameters["behavior_server"]["ros__parameters"]
        self.recovery = Recovery(behavior_params, self.nav.costmap_config(True))
        self.recovery_period = 1 / behavior_params["cycle_frequency"]
        self.next_recovery = 0.0
        self.clears = False, False
        self.interval = 1 / parameters["controller_server"]["ros__parameters"]["controller_frequency"]
        self.next_follow = 0.0
        self.plan = ()
        self.path_changed = False
        self.results = []
        self.active = False
        self.command = None
        self.init_at = None
        self.sample = None
        self.started_at = None
        self.path = []
        self.scan_count = 0
        self.last_scan = None
        self.odom_distance = 0.0
        self.last_odom = None
        self.follow_calls = 0
        self.commands = 0

    def close(self):
        self.recovery.close()
        self.nav.close()

    def dispatch(self, stage, event, length, recovery_speed):
        _, now, pose, speed, _, localized, transform, local, global_grid, published_local = self.sample
        if stage is Stage.PLAN:
            if event is Event.HALT:
                return 0, 0
            costs, size, origin = global_grid
            code, plan = self.nav.plan(
                costs, size, origin, self.grid_resolution, localized, self.goals[len(self.results)],
            )
            if code:
                print(f"NavFn failed at {now / NS:.2f} s with code {code}", flush=True)
                return -1, {-1: 200, -2: 203, -3: 204, -4: 206, -5: 208}[code]
            self.plan, self.path_changed = plan, True
            return 1, 0
        if stage is Stage.FOLLOW:
            if event is Event.HALT:
                self.command = ZERO
                self.nav.reset()
                return 0, 0
            costs, size, origin = local
            wall = monotonic()
            if self.path_changed or event is Event.START:
                self.nav.set_path(self.plan, event is Event.START, now, size)
                self.path_changed = False
            if wall < self.next_follow and event is not Event.START:
                return 0, 0
            self.next_follow = (wall + self.interval if event is Event.START else
                                max(self.next_follow + self.interval, wall + 0.001))
            code, command = self.nav.follow(now, pose, transform, speed, costs, size, origin)
            self.follow_calls += 1
            if code:
                self.command = ZERO
                self.nav.reset()
                if code == 2:
                    return 1, 0
                print(f"FollowPath failed at {now / NS:.2f} s with code {code}", flush=True)
                return -1, {1: 106, 3: 105, 4: 103, 5: 102}[code]
            self.command = command
            return 0, 0
        if stage in (Stage.CLEAR_LOCAL, Stage.CLEAR_GLOBAL):
            if event is Event.START:
                self.clears = stage is Stage.CLEAR_LOCAL, stage is Stage.CLEAR_GLOBAL
                return 0, 0
            return 1, 0
        if event is Event.HALT:
            self.command = ZERO
            return 0, 0
        wall = monotonic()
        if event is Event.POLL and wall < self.next_recovery:
            return 0, 0
        self.next_recovery = wall + self.recovery_period
        status, error, command = self.recovery.step(
            stage, event is Event.START, length, recovery_speed, 10.0, now / NS,
            pose, published_local, self.local_resolution,
        )
        self.command = command
        return status, error

    def tick(self, sample, tree):
        self.sample = sample
        _, now, odom, _, scan, pose, _, _, _, _ = sample
        self.command = None
        self.clears = False, False
        if self.init_at is None:
            self.init_at = now
        if now - self.init_at < NS:
            return None, False
        if not self.active:
            self.started_at = perf_counter(), now, time()
            self.path, self.scan_count, self.follow_calls, self.commands = [], 0, 0, 0
            self.active, self.odom_distance = True, 0.0
            self.last_scan, self.last_odom = None, None
        self.path.append([pose[0], pose[1]])
        if self.last_odom is not None:
            self.odom_distance += dist(self.last_odom[:2], odom[:2])
        self.last_odom = odom
        if scan[0] != self.last_scan:
            self.scan_count += 1
            self.last_scan = scan[0]
        status = tree.tick(len(self.results) + 1)
        self.commands += self.command is not None
        if not status:
            return self.command, False
        wall_start, sim_start, epoch = self.started_at
        goal = self.goals[len(self.results)]
        result = {
            "goal": goal, "status": 4 if status > 0 else 6,
            "wall_s": perf_counter() - wall_start, "sim_s": (now - sim_start) / NS,
            "wall_started_epoch": epoch, "wall_finished_epoch": time(),
            "scan_count": self.scan_count, "controller_calls": self.follow_calls,
            "command_count": self.commands, "odom_distance_m": self.odom_distance,
            "feedback_path_m": self.path,
        }
        self.results.append(result)
        self.output.write_text(json.dumps({"mode": "raio", "results": self.results}, indent=2) + "\n")
        print({key: value for key, value in result.items() if key != "feedback_path_m"}, flush=True)
        if status < 0:
            raise RuntimeError(f"Stock Nav2 tree failed the goal {goal}")
        self.active = False
        return ZERO, len(self.results) == len(self.goals)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", type=Path)
    parser.add_argument("map", type=Path)
    parser.add_argument("parameters", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--diagram", type=Path)
    parser.add_argument("--robot-description", required=True, type=Path)
    args = parser.parse_args()
    nodes = make_nodes(json.loads(args.route.read_text()), yaml.safe_load(args.parameters.read_text()),
                       args.map, args.output, lidar_mount(args.robot_description))
    if args.diagram:
        raio.diagram(args.diagram, *nodes)
    else:
        raio.run(*nodes)
        if not args.output.is_file():
            raise RuntimeError("The navigation run produced no mission result")


if __name__ == "__main__":
    main()
