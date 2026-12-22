#!/usr/bin/env python3
"""Publish a bounded MechaLab Rapier stream to local, simulation-only ROS 2 topics."""
import argparse
import json
import math
import os
import re
import sys
import time

MAX_LINE = 32_768
SCHEMA = "mechalab.native-sim-stream.v1"
PERIOD_NS = 50_000_000
STEPS = 12
SAMPLES = 100
WORLD_FRAME = "mechalab_world"


def read_record(stream):
    line = stream.readline(MAX_LINE + 1)
    if not line or len(line) > MAX_LINE or not line.endswith(b"\n"):
        raise ValueError("missing, truncated, or oversized simulation record")
    record = json.loads(line)
    if not isinstance(record, dict):
        raise ValueError("simulation record is not an object")
    return record


def vector(value, length):
    return (isinstance(value, list) and len(value) == length
            and all(type(v) in (float, int) and math.isfinite(v) for v in value))


def body_frames(header, required):
    frames = header.get("body_frames")
    if "body_frames" not in header and not required:
        return []
    if not isinstance(frames, list) or not 1 <= len(frames) <= 24:
        raise ValueError("native stream has no valid body frame descriptors")
    used = set()
    for body in frames:
        if not isinstance(body, dict):
            raise ValueError("invalid body descriptor")
        name, frame, body_id = body.get("name"), body.get("frame"), body.get("body_id")
        if (not isinstance(name, str) or len(name.encode()) > 160
                or not isinstance(frame, str) or frame in used):
            raise ValueError("invalid or duplicate body frame")
        if body_id is None:
            valid = re.fullmatch(r"mechalab_demo_body_[0-9]{1,2}", frame)
        else:
            valid = (isinstance(body_id, str)
                     and re.fullmatch(r"[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}", body_id)
                     and frame == "mechalab_body_" + body_id.replace("-", ""))
        if not valid:
            raise ValueError("body frame must match its saved ID or demo index")
        used.add(frame)
    return frames


def validated_poses(item, frames):
    if not frames and "body_poses" not in item:
        return []
    poses = item.get("body_poses")
    if not frames or not isinstance(poses, list) or len(poses) != len(frames):
        raise ValueError("wrong number of body poses")
    result = []
    for pose in poses:
        if not isinstance(pose, dict):
            raise ValueError("invalid body pose")
        position, rotation = pose.get("translation_m"), pose.get("rotation_xyzw")
        if (not vector(position, 3) or any(abs(v) > 45.0 for v in position)
                or not vector(rotation, 4)
                or not math.isclose(math.hypot(*rotation), 1.0, abs_tol=1e-6)):
            raise ValueError("body pose must have bounded translation and a unit quaternion")
        result.append((position, rotation))
    return result


def telemetry(stream, require_body_poses=False):
    header = read_record(stream)
    joints = header.get("joints")
    if (header.get("type") != "header" or header.get("schema") != SCHEMA
            or header.get("engine") != "rapier3d-f64"
            or header.get("step_ns") != 4_166_667
            or header.get("sample_period_ns") != PERIOD_NS
            or header.get("sample_count") != SAMPLES
            or not isinstance(joints, list) or not 1 <= len(joints) <= 48):
        raise ValueError("unsupported native simulation header")
    names = []
    for joint in joints:
        if not isinstance(joint, dict):
            raise ValueError("invalid joint descriptor")
        name = joint.get("name")
        if (not isinstance(name, str) or not name.strip() or len(name.encode()) > 160
                or any(ord(ch) < 32 or 127 <= ord(ch) <= 159 for ch in name)
                or joint.get("unit") not in ("rad", "m") or name in names):
            raise ValueError("invalid or duplicated joint name/unit")
        names.append(name)
    frames = body_frames(header, require_body_poses)
    for number in range(1, SAMPLES + 1):
        item = read_record(stream)
        position = item.get("position")
        if (item.get("type") != "sample" or type(item.get("tick")) is not int
                or item["tick"] != number * STEPS
                or type(item.get("sim_time_ns")) is not int
                or item["sim_time_ns"] != number * PERIOD_NS
                or not isinstance(position, list) or len(position) != len(names)
                or any(type(p) not in (int, float) or not math.isfinite(p) for p in position)
                or type(item.get("active_contact_pairs")) is not int
                or not 0 <= item["active_contact_pairs"] <= 300):
            raise ValueError(f"invalid simulation sample at index {number}")
        yield names, item["sim_time_ns"], [float(p) for p in position], frames, validated_poses(item, frames)
    if stream.read(1):
        raise ValueError("unexpected trailing stream data")


def records(stream):
    for names, stamp, positions, _, _ in telemetry(stream):
        yield names, stamp, positions


def check_environment():
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if (not re.fullmatch(r"[0-9]{1,3}", domain) or not 1 <= int(domain) <= 232
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.environ.get("ROS_STATIC_PEERS") or os.environ.get("ROS_DISCOVERY_SERVER")):
        raise ValueError("set a dedicated non-default ROS_DOMAIN_ID and LOCALHOST discovery, without remote peers")


def publish(stream, wait_for_subscriber=False, publish_tf=False):
    check_environment()
    import rclpy
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

    if publish_tf:
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage

    # Fixed isolated topic names; there are no actuator topics or subscribers.
    rclpy.init(args=[])
    node = None
    try:
        node = Node("native_bridge", namespace="/mechalab_sim")
        clock_pub = node.create_publisher(Clock, "clock", 10)
        joint_pub = node.create_publisher(JointState, "joint_states", 10)
        tf_pub = node.create_publisher(TFMessage, "tf", 10) if publish_tf else None
        if wait_for_subscriber:
            expected_pubs = [clock_pub, joint_pub] + ([tf_pub] if tf_pub is not None else [])
            deadline = time.monotonic() + 12
            while not all(pub.get_subscription_count() for pub in expected_pubs):
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise ValueError("no subscribers discovered for every required simulation topic")
                rclpy.spin_once(node, timeout_sec=0.10)
            print("MECHALAB_ROS_READY", flush=True)
        for names, sim_ns, position, frames, poses in telemetry(stream, publish_tf):
            if not rclpy.ok():
                break
            clock = Clock()
            clock.clock.sec, clock.clock.nanosec = divmod(sim_ns, 1_000_000_000)
            joints = JointState()
            joints.header.stamp = clock.clock
            joints.name = names
            joints.position = position
            clock_pub.publish(clock)
            joint_pub.publish(joints)
            if tf_pub is not None:
                transforms = []
                for frame, (translation, rotation) in zip(frames, poses):
                    transform = TransformStamped()
                    transform.header.stamp = clock.clock
                    transform.header.frame_id = WORLD_FRAME
                    transform.child_frame_id = frame["frame"]
                    t, q = transform.transform.translation, transform.transform.rotation
                    t.x, t.y, t.z = map(float, translation)
                    q.x, q.y, q.z, q.w = map(float, rotation)
                    transforms.append(transform)
                tf_pub.publish(TFMessage(transforms=transforms))
            rclpy.spin_once(node, timeout_sec=0)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--check", action="store_true", help="validate stdin without importing ROS")
    cli.add_argument("--wait-for-subscriber", action="store_true",
                     help="wait for all required topics to be discovered, then print MECHALAB_ROS_READY")
    cli.add_argument("--publish-tf", action="store_true",
                     help="publish native body transforms on the isolated simulation TF topic")
    opts = cli.parse_args()
    try:
        if opts.check:
            for count, _ in enumerate(telemetry(sys.stdin.buffer, opts.publish_tf), 1):
                pass
            print(f"Validated {count} native physics samples.")
        else:
            publish(sys.stdin.buffer, opts.wait_for_subscriber, opts.publish_tf)
    except (ImportError, ValueError, OSError, OverflowError, KeyboardInterrupt) as error:
        print(f"MechaLab ROS 2 bridge: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
