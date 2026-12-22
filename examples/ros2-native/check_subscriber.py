#!/usr/bin/env python3
"""Verify DDS delivery from the live MechaLab bridge, on an isolated ROS graph."""
import argparse
import io
import math
import select
from pathlib import Path
import subprocess
import sys
import time

from bridge import check_environment, records

TOPIC = "/mechalab_sim"
MIN_MATCHED = 95


def stop(process):
    if process is not None and process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def run(binary, project=None):
    check_environment()
    import rclpy
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

    operands = [str(project.resolve(strict=True))] if project is not None else []
    reference = subprocess.run(
        [binary, "--fast", *operands], stdout=subprocess.PIPE, check=True, timeout=25
    )
    expected = {stamp: (names, positions) for names, stamp, positions in records(
        io.BytesIO(reference.stdout)
    )}
    final_time = max(expected)
    clock_times, joint_times = [], []
    errors = []

    def clock_ns(stamp):
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            errors.append("invalid ROS time")
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_clock(message):
        stamp = clock_ns(message.clock)
        if stamp not in expected or (clock_times and stamp <= clock_times[-1]):
            errors.append(f"unexpected clock timestamp: {stamp}")
        clock_times.append(stamp)

    def on_joint(message):
        stamp = clock_ns(message.header.stamp)
        if joint_times and stamp <= joint_times[-1]:
            errors.append(f"unordered joint timestamp: {stamp}")
        joint_times.append(stamp)
        names, positions = expected.get(stamp, ([], []))
        if (not names or list(message.name) != names
                or len(message.position) != len(positions)
                or any(not math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-10)
                       for a, b in zip(message.position, positions))
                or len(message.velocity) or len(message.effort)):
            errors.append(f"joint state disagrees with native solver at {stamp}")

    node = None
    native = publisher = None
    try:
        rclpy.init(args=[])
        node = Node("subscriber_check", namespace=TOPIC)
        node.create_subscription(Clock, "clock", on_clock, 32)
        node.create_subscription(JointState, "joint_states", on_joint, 32)
        publisher = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name("bridge.py")), "--wait-for-subscriber"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        )
        # Starting the solver only after discovery prevents short simulations
        # from spending most of their duration waiting for DDS participants.
        discovery_end = time.monotonic() + 16
        ready = False
        while time.monotonic() < discovery_end and publisher.poll() is None and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.10)
            if select.select([publisher.stdout], [], [], 0)[0]:
                ready = publisher.stdout.readline() == b"MECHALAB_ROS_READY\n"
                break
        if not ready:
            raise RuntimeError("the bridge did not discover both ROS subscribers")
        try:
            native = subprocess.Popen([binary, *operands], stdout=publisher.stdin)
        finally:
            publisher.stdin.close()
        deadline = time.monotonic() + 18
        while time.monotonic() < deadline and not errors and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.10)
            if final_time in clock_times and final_time in joint_times:
                break
            if publisher.poll() not in (None, 0):
                break
        if errors:
            raise RuntimeError(errors[0])
        matched = set(clock_times) & set(joint_times)
        if len(matched) < MIN_MATCHED or final_time not in matched:
            raise RuntimeError(
                f"only {len(matched)} paired DDS samples; "
                f"clock={len(clock_times)}, joints={len(joint_times)}, "
                f"final_timestamp_received={final_time in matched}"
            )
        if publisher.wait(timeout=5) or native.wait(timeout=5):
            raise RuntimeError("the bridge or native producer exited unsuccessfully")
        print(f"ROS 2 received {len(matched)} clock/joint pairs matching Rapier; "
              f"last stamp {final_time / 1e9:.2f} s.")
    finally:
        stop(publisher)
        stop(native)
        if publisher is not None:
            publisher.stdin.close()
            publisher.stdout.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("native_sim_stream", type=Path, help="built native Rust example")
    cli.add_argument("--project", type=Path, help="optional saved assembly with its sidecar")
    opts = cli.parse_args()
    try:
        run(str(opts.native_sim_stream.resolve(strict=True)), opts.project)
    except (ImportError, OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"Subscriber check failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
