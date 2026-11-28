"""Run the TurtleBot3 open-loop velocity limits in a Raio node."""

from pathlib import Path


def constrained(previous, requested, low, high, accel, decel, hz):
    target = min(max(requested, low), high)
    accelerating = abs(target) >= abs(previous) and previous * target >= 0
    step = (accel if accelerating else -decel) / hz
    return previous + min(max(target - previous, -step), step)


def make_nodes(raio):
    import yaml
    from ament_index_python.packages import get_package_share_directory

    params_file = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
    config = yaml.safe_load(params_file.read_text())["velocity_smoother"]["ros__parameters"]
    if config["feedback"] != "OPEN_LOOP" or config["scale_velocities"]:
        raise ValueError("This replay uses the TurtleBot3 open-loop, unscaled smoother")
    frequency = config["smoothing_frequency"]
    interval = raio.Time(int(1e9 / frequency))
    timeout_ns = int(config["velocity_timeout"] * 1e9)
    limits = list(zip(
        config["min_velocity"], config["max_velocity"], config["max_accel"], config["max_decel"],
        strict=True,
    ))
    stopped = (0.0, 0.0, 0.0)

    class VelocityBoundary(raio.Node):
        command = raio.OutputPort[tuple]()
        smooth = raio.InputPort[tuple]()

        @raio.task
        async def relay(self):
            print("Starting the Raio velocity boundary", flush=True)
            import rclpy
            from geometry_msgs.msg import Twist
            from rclpy.parameter import Parameter

            rclpy.init()
            node = rclpy.create_node(
                "raio_velocity_boundary", parameter_overrides=[Parameter("use_sim_time", value=True)]
            )
            latest = ()
            received_ns = None

            def receive(message):
                nonlocal latest, received_ns
                latest = message.linear.x, message.linear.y, message.angular.z
                received_ns = node.get_clock().now().nanoseconds

            try:
                node.create_subscription(Twist, "cmd_vel_nav", receive, 10)
                publisher = node.create_publisher(Twist, "cmd_vel_smoothed", 10)
                print("Raio velocity boundary is publishing cmd_vel_smoothed", flush=True)
                while rclpy.ok():
                    await raio.wait(interval)
                    for _ in range(8):
                        rclpy.spin_once(node, timeout_sec=0)
                    now = node.get_clock().now().nanoseconds
                    age = None if received_ns is None else now - received_ns
                    self.command.set((latest, age))
                    value = await self.smooth
                    if value:
                        message = Twist()
                        message.linear.x, message.linear.y, message.angular.z = value
                        publisher.publish(message)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()

    class VelocitySmoother(raio.Node):
        command = raio.InputPort[tuple]()
        smooth = raio.OutputPort[tuple]()

        @raio.task
        async def apply(self):
            print("Starting the Raio velocity smoother", flush=True)
            previous = stopped
            async for requested, age in self.command:
                if age is None or (age > timeout_ns and previous == stopped):
                    self.smooth.set(())
                    continue
                if age > timeout_ns:
                    requested = stopped
                previous = tuple(
                    constrained(p, r, *axis, frequency)
                    for p, r, axis in zip(previous, requested, limits, strict=True)
                )
                output = tuple(
                    0.0 if abs(value) < deadband else value
                    for value, deadband in zip(previous, config["deadband_velocity"], strict=True)
                )
                self.smooth.set(output)

    boundary, smoother = VelocityBoundary(), VelocitySmoother()
    raio.connect(boundary.command, smoother.command, physical=True)
    raio.connect(smoother.smooth, boundary.smooth, physical=True)
    return boundary, smoother


if __name__ == "__main__":
    import raio

    raio.run(*make_nodes(raio))
