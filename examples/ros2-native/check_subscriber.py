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

from bridge import WORLD_FRAME, check_environment, telemetry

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


def run(binary, project=None, check_tf=False, assert_rover=False, visuals=None):
    check_environment()
    import rclpy
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    if check_tf:
        from rclpy.time import Time
        from tf2_msgs.msg import TFMessage
        from tf2_ros import Buffer

    mesh_revision, mesh_specs = None, []
    if visuals is not None:
        from visualization_msgs.msg import Marker, MarkerArray
        from visuals import load_visual_scene
        mesh_revision, mesh_specs = load_visual_scene(visuals)
    operands = [str(project.resolve(strict=True))] if project is not None else []
    if check_tf:
        operands.insert(0, "--body-poses")
    reference = subprocess.run(
        [binary, "--fast", *operands], stdout=subprocess.PIPE, check=True, timeout=25
    )
    expected = {stamp: (names, positions, frames, poses)
                for names, stamp, positions, frames, poses in telemetry(
                    io.BytesIO(reference.stdout), check_tf, mesh_revision
                )}
    final_time = max(expected)
    clock_times, joint_times, tf_times, mesh_times = [], [], [], []
    errors = []
    frame_buffer = None

    def close_translation(a, b):
        return math.dist(a, b) <= 1e-8

    def close_rotation(a, b):
        # Both quaternion signs encode the same orientation.
        return min(math.dist(a, b), math.dist(a, [-v for v in b])) <= 1e-7

    def translation(transform):
        t = transform.transform.translation
        return [t.x, t.y, t.z]

    def rotation(transform):
        q = transform.transform.rotation
        return [q.x, q.y, q.z, q.w]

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
        names, positions, _, _ = expected.get(stamp, ([], [], [], []))
        if (not names or list(message.name) != names
                or len(message.position) != len(positions)
                or any(not math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-10)
                       for a, b in zip(message.position, positions))
                or len(message.velocity) or len(message.effort)):
            errors.append(f"joint state disagrees with native solver at {stamp}")

    def on_tf(message):
        if not message.transforms:
            errors.append("empty TF message")
            return
        stamp = clock_ns(message.transforms[0].header.stamp)
        _, _, frames, poses = expected.get(stamp, ([], [], [], []))
        if (not frames or len(message.transforms) != len(frames)
                or (tf_times and stamp <= tf_times[-1])):
            errors.append(f"unexpected TF frame count or time at {stamp}")
            return
        seen = set()
        native = {body["frame"]: pose for body, pose in zip(frames, poses)}
        for transform in message.transforms:
            frame = transform.child_frame_id
            if (frame in seen or frame not in native or transform.header.frame_id != WORLD_FRAME
                    or clock_ns(transform.header.stamp) != stamp
                    or not close_translation(translation(transform), native[frame][0])
                    or not close_rotation(rotation(transform), native[frame][1])):
                errors.append(f"TF disagrees with native body {frame} at {stamp}")
                return
            seen.add(frame)
            frame_buffer.set_transform(transform, "mechalab-subscription-check")
        tf_times.append(stamp)

    def on_meshes(message):
        if len(message.markers) != len(mesh_specs):
            errors.append("wrong number of CAD mesh markers")
            return
        stamp = clock_ns(message.markers[0].header.stamp)
        if stamp not in expected or (mesh_times and stamp <= mesh_times[-1]):
            errors.append(f"unexpected CAD marker stamp {stamp}")
            return
        for index, (marker, spec) in enumerate(zip(message.markers, mesh_specs)):
            pose, scale = marker.pose, marker.scale
            if (marker.id != index or marker.type != Marker.MESH_RESOURCE or marker.action != Marker.ADD
                    or marker.header.frame_id != spec["frame"] or clock_ns(marker.header.stamp) != stamp
                    or marker.mesh_resource != spec["uri"] or not marker.frame_locked
                    or (pose.position.x, pose.position.y, pose.position.z) != (0., 0., 0.)
                    or (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
                    != (0., 0., 0., 1.) or (scale.x, scale.y, scale.z) != (1., 1., 1.)):
                errors.append(f"unexpected CAD marker {index} at {stamp}")
                return
        mesh_times.append(stamp)

    def verify_rover(stamps):
        _, _, frames, poses = expected[final_time]
        named = {body["name"].casefold(): (body["frame"], pose)
                 for body, pose in zip(frames, poses)}
        chassis, (base_xyz, _) = named["chassis"]
        time_final = Time(nanoseconds=final_time)
        time_start = Time(nanoseconds=min(stamps))
        start = frame_buffer.lookup_transform(WORLD_FRAME, chassis, time_start)
        end = frame_buffer.lookup_transform(WORLD_FRAME, chassis, time_final)
        drop = translation(start)[2] - translation(end)[2]
        if drop <= 0.01 or not close_translation(translation(end), base_xyz):
            raise RuntimeError("the saved test rover did not settle in its TF frame")
        for name in ("front wheel", "rear wheel"):
            frame, (wheel_xyz, _) = named[name]
            relative = frame_buffer.lookup_transform(chassis, frame, time_final)
            if not math.isclose(math.hypot(*translation(relative)), math.dist(base_xyz, wheel_xyz),
                                abs_tol=1e-8):
                raise RuntimeError(f"{name} is not connected to chassis at the final time")
        print(f"TF2 resolved both wheels relative to the chassis; chassis settled {drop:.3f} m.")

    node = None
    native = publisher = None
    try:
        rclpy.init(args=[])
        if check_tf:
            frame_buffer = Buffer()
        node = Node("subscriber_check", namespace=TOPIC)
        node.create_subscription(Clock, "clock", on_clock, 32)
        node.create_subscription(JointState, "joint_states", on_joint, 32)
        if check_tf:
            node.create_subscription(TFMessage, "tf", on_tf, 32)
        flags = ["--publish-tf"] if check_tf else []
        if mesh_specs:
            node.create_subscription(MarkerArray, "cad_meshes", on_meshes, 32)
            flags.extend(["--visuals", str(visuals)])
        publisher = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name("bridge.py")), "--wait-for-subscriber", *flags],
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
            raise RuntimeError("the bridge did not discover all required ROS subscribers")
        try:
            native = subprocess.Popen([binary, *operands], stdout=publisher.stdin)
        finally:
            publisher.stdin.close()
        deadline = time.monotonic() + 18
        while time.monotonic() < deadline and not errors and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.10)
            if (final_time in clock_times and final_time in joint_times
                    and (not check_tf or final_time in tf_times)
                    and (not mesh_specs or final_time in mesh_times)):
                break
            if publisher.poll() not in (None, 0):
                break
        if errors:
            raise RuntimeError(errors[0])
        matched = set(clock_times) & set(joint_times)
        if check_tf:
            matched &= set(tf_times)
        if mesh_specs:
            matched &= set(mesh_times)
        if len(matched) < MIN_MATCHED or final_time not in matched:
            raise RuntimeError(
                f"only {len(matched)} paired DDS samples; "
                f"clock={len(clock_times)}, joints={len(joint_times)}, tf={len(tf_times)}, "
                f"final_timestamp_received={final_time in matched}"
            )
        if publisher.wait(timeout=5) or native.wait(timeout=5):
            raise RuntimeError("the bridge or native producer exited unsuccessfully")
        if assert_rover:
            verify_rover(matched)
        fields = ("clock/joint/TF/CAD marker sets" if mesh_specs else
                  "clock/joint/TF sets" if check_tf else "clock/joint pairs")
        print(f"ROS 2 received {len(matched)} {fields} matching Rapier; "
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
    cli.add_argument("--tf", action="store_true", help="also verify body frames over TF")
    cli.add_argument("--assert-rover", action="store_true", help="verify chassis and wheel motion on the inert rover fixture")
    cli.add_argument("--visuals", type=Path, help="also verify markers for a native_body_meshes export")
    opts = cli.parse_args()
    if opts.visuals is not None and (not opts.tf or opts.project is None):
        cli.error("--visuals requires --tf and --project")
    if opts.assert_rover and (not opts.tf or opts.project is None):
        cli.error("--assert-rover requires --tf and --project")
    try:
        run(str(opts.native_sim_stream.resolve(strict=True)), opts.project, opts.tf, opts.assert_rover, opts.visuals)
    except (ImportError, OSError, ValueError, RuntimeError, KeyError, subprocess.SubprocessError) as error:
        print(f"Subscriber check failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
