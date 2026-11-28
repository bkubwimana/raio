"""Drive the same GPU mapper from a ROS 2 or Raio request/response pair."""

import argparse
import ctypes
import json
import os
from contextlib import contextmanager
from pathlib import Path
from time import monotonic, perf_counter_ns


FRAME_COUNT = 60
FINISH = -1


@contextmanager
def mapper(library, dataset, output):
    lib = ctypes.CDLL(str(library))
    lib.open_fuser.argtypes = [ctypes.c_char_p]
    lib.open_fuser.restype = ctypes.c_void_p
    lib.integrate.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.finish_fuser.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.close_fuser.argtypes = [ctypes.c_void_p]
    lib.close_fuser.restype = None

    handle = lib.open_fuser(os.fsencode(dataset))
    if not handle:
        raise RuntimeError("Could not initialize the mapper")
    next_frame = 0

    def integrate(index):
        nonlocal next_frame
        start = perf_counter_ns()
        if index == FINISH and next_frame == FRAME_COUNT:
            status = lib.finish_fuser(handle, os.fsencode(output / "mesh.ply"))
        elif index == next_frame and next_frame < FRAME_COUNT:
            status = lib.integrate(handle, index)
            next_frame += 1
        else:
            raise ValueError(f"Received frame {index}, expected {next_frame}")
        if status:
            raise RuntimeError(f"Mapper failed processing frame {index}: {status}")
        return index, perf_counter_ns() - start

    try:
        yield integrate
    finally:
        lib.close_fuser(handle)


def record(samples, start, index, reply):
    elapsed = perf_counter_ns() - start
    received, native = reply
    if received != index:
        raise ValueError(f"Received reply for frame {received}, expected {index}")
    if index != FINISH:
        samples.append({"index": index, "native_ns": native, "round_trip_ns": elapsed})


def save(output, samples):
    (output / "samples.json").write_text(json.dumps(samples, indent=2) + "\n")


def direct(args):
    samples = []
    with mapper(args.library, args.dataset, args.output) as integrate:
        for index in [*range(FRAME_COUNT), FINISH]:
            start = perf_counter_ns()
            record(samples, start, index, integrate(index))
    save(args.output, samples)


def run_ros(args):
    import rclpy
    from rclpy.duration import Duration
    from std_msgs.msg import Int32, Int64MultiArray

    rclpy.init()
    node = rclpy.create_node(f"nvblox_{args.role.replace('-', '_')}")
    try:
        if args.role == "ros-worker":
            with mapper(args.library, args.dataset, args.output) as integrate:
                replies = node.create_publisher(Int64MultiArray, "nvblox/reply", 10)
                finished = False

                def handle(msg):
                    nonlocal finished
                    replies.publish(Int64MultiArray(data=integrate(msg.data)))
                    finished = msg.data == FINISH

                node.create_subscription(Int32, "nvblox/frame", handle, 10)
                while not finished:
                    rclpy.spin_once(node, timeout_sec=0.25)
                replies.wait_for_all_acked(Duration(seconds=5))
            return
        pending = []
        requests = node.create_publisher(Int32, "nvblox/frame", 10)
        replies = node.create_subscription(
            Int64MultiArray, "nvblox/reply", lambda msg: pending.append(msg.data), 10
        )

        def wait_for(predicate):
            deadline = monotonic() + 20
            while not predicate():
                if monotonic() > deadline:
                    raise TimeoutError("Timed out waiting for the ROS mapper")
                rclpy.spin_once(node, timeout_sec=0.02)

        wait_for(lambda: requests.get_subscription_count() and replies.get_publisher_count())
        samples = []
        for index in [*range(FRAME_COUNT), FINISH]:
            start = perf_counter_ns()
            requests.publish(Int32(data=index))
            wait_for(lambda: pending)
            record(samples, start, index, pending.pop())
        save(args.output, samples)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def make_raio_nodes(library=None, dataset=None, output=None):
    import raio

    class FusionClient(raio.Node):
        ready = raio.InputPort[bool]()
        frame = raio.OutputPort[int]()
        reply = raio.InputPort[tuple]()

        @raio.task
        async def replay(self):
            await self.ready
            samples = []
            for index in [*range(FRAME_COUNT), FINISH]:
                await raio.wait(raio.Time(100_000))
                start = perf_counter_ns()
                self.frame.set(index)
                record(samples, start, index, await self.reply)
            save(output, samples)

    class FusionWorker(raio.Node):
        ready = raio.OutputPort[bool]()
        frame = raio.InputPort[int]()
        reply = raio.OutputPort[tuple]()

        @raio.task
        async def fuse(self):
            with mapper(library, dataset, output) as integrate:
                await raio.wait(raio.Time(100_000))
                self.ready.set(True)
                async for index in self.frame:
                    self.reply.set(integrate(index))

    client, worker = FusionClient(), FusionWorker()
    raio.connect(worker.ready, client.ready, physical=True)
    raio.connect(client.frame, worker.frame, physical=True)
    raio.connect(worker.reply, client.reply, physical=True)
    return client, worker


def run_raio(args):
    import raio

    raio.run(*make_raio_nodes(args.library, args.dataset, args.output))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=["direct", "ros-worker", "ros-client", "raio"])
    parser.add_argument("library", type=Path)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.role == "raio":
        run_raio(args)
    elif args.role == "direct":
        direct(args)
    else:
        run_ros(args)


if __name__ == "__main__":
    main()
