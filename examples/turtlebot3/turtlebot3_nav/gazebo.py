"""Bridge Gazebo Transport sensors and wheel commands to the Raio graph."""

from ctypes import c_float
from threading import Lock
from time import monotonic
from types import SimpleNamespace

import raio

from .frames import NS, quaternion_yaw, stamp_ns


def float32(value):
    return c_float(value).value


def gazebo_transport(period_ms):
    period = raio.Time(period_ms * 1_000_000)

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
                    clock_ns = stamp_ns(message.sim)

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
                    latest_pose = p.x, p.y, quaternion_yaw(q)
                    t = msg.twist
                    latest_speed = t.linear.x, t.linear.y, t.angular.z

            def receive_scan(msg):
                nonlocal latest_scan
                reading = (tuple(map(float32, msg.ranges)), float32(msg.angle_min),
                           float32(msg.angle_step), float32(msg.range_min), float32(msg.range_max))
                with lock:
                    latest_scan = stamp_ns(msg.header.stamp), reading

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
                    await raio.wait(period)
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
                                    previous_scan = at, (p.x, p.y, quaternion_yaw(q)), reading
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

    return GazeboTransport()
