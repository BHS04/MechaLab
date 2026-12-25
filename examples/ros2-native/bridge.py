#!/usr/bin/env python3
"""Publish a bounded MechaLab Rapier stream to local, simulation-only ROS 2 topics."""
import argparse
import hashlib
import json
import math
import os
import re
import sys
import time
import uuid
from typing import NamedTuple
import xml.etree.ElementTree as ET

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


class UrdfBinding(NamedTuple):
    revision: str
    units: dict
    settings_sha256: str | None
    masses: dict | None


def load_urdf_binding(path):
    """Read a revision-annotated CLI export, without ROS or external resources."""
    with open(path, "rb") as source:
        data = source.read(1_048_577)
    if len(data) > 1_048_576 or b"<!DOCTYPE" in data.upper() or b"<!ENTITY" in data.upper():
        raise ValueError("oversized or unsupported URDF")
    digests = re.findall(rb"<!-- mechalab_manifest_sha256: ([0-9a-f]{64}) -->", data)
    if len(digests) != 1:
        raise ValueError("URDF needs the exact saved-revision annotation from the CLI exporter")
    try:
        robot = ET.fromstring(data)
    except ET.ParseError as error:
        raise ValueError("invalid URDF XML") from error
    if robot.tag != "robot":
        raise ValueError("invalid URDF root")
    names, units = set(), {}
    for joint in robot.findall("joint"):
        name, kind = joint.get("name"), joint.get("type")
        if not name or name in names:
            raise ValueError("missing or duplicate URDF joint name")
        names.add(name)
        if kind == "fixed":
            continue
        if kind not in ("revolute", "continuous", "prismatic") or not re.fullmatch(r"joint_[0-9a-f]{32}", name):
            raise ValueError("unsupported movable URDF joint identity or type")
        units[name] = "m" if kind == "prismatic" else "rad"
    if not 1 <= len(units) <= 48:
        raise ValueError("URDF needs 1–48 movable joints")
    settings_digests = re.findall(rb"<!-- mechalab_physics_settings_sha256: ([0-9a-f]{64}) -->", data)
    physics = bool(robot.findall(".//collision") or robot.findall(".//inertial"))
    if not physics:
        if settings_digests:
            raise ValueError("settings marker on a non-physics URDF")
        return UrdfBinding(digests[0].decode("ascii"), units, None, None)
    if len(settings_digests) != 1:
        raise ValueError("physics URDF needs its saved settings binding; re-export with the current MechaLab")
    masses = {}
    for link in robot.findall("link"):
        name = link.get("name", "")
        inertials = link.findall("inertial")
        match = re.fullmatch(r"body_([0-9a-f]{32})", name)
        if not match:
            if inertials:
                raise ValueError("inertia on an intermediate URDF link")
            continue
        body_id = str(uuid.UUID(hex=match.group(1)))
        if body_id in masses or len(inertials) > 1:
            raise ValueError("duplicate URDF body or inertial")
        mass = None
        if inertials:
            element = inertials[0].find("mass")
            if element is None or not link.findall("collision"):
                raise ValueError("moving URDF body needs a mass and collision")
            try:
                mass = float(element.get("value", ""))
            except ValueError as error:
                raise ValueError("invalid URDF mass") from error
            if not .025 <= mass <= 250:
                raise ValueError("unsupported URDF moving mass")
        masses[body_id] = mass
    if not 1 <= len(masses) <= 24 or not any(m is not None for m in masses.values()):
        raise ValueError("invalid physics URDF body table")
    return UrdfBinding(digests[0].decode("ascii"), units, settings_digests[0].decode("ascii"), masses)


def stream_settings(header):
    """Check the actual normalized settings bytes, not just an asserted hash."""
    has_hash = "physics_settings_sha256" in header
    has_json = "physics_settings_json" in header
    if not has_hash and not has_json:
        return None, None
    digest, encoded = header.get("physics_settings_sha256"), header.get("physics_settings_json")
    if (not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest)
            or not isinstance(encoded, str) or len(encoded.encode("utf-8")) > 16_384
            or hashlib.sha256(encoded.encode("utf-8")).hexdigest() != digest):
        raise ValueError("native physics settings digest mismatch")
    settings = json.loads(encoded)
    flags = ("convex_hulls", "fixed_mesh_contacts", "moving_compounds", "approximate_decomposition", "orthogonal_cells")
    versions = {1: (), 2: flags[:1], 3: flags[:2], 4: flags[:3],
                5: flags[:4], 6: flags[:3] + (flags[4],)}
    if (not isinstance(settings, dict) or type(settings.get("version")) is not int
            or settings["version"] not in versions
            or settings.get("source_sha256") != header.get("manifest_sha256")
            or not isinstance(settings.get("source_sha256"), str)
            or not re.fullmatch(r"[0-9a-f]{64}", settings["source_sha256"])
            or type(settings.get("floor")) is not bool
            or type(settings.get("friction")) not in (int, float)
            or not 0 <= settings["friction"] <= 2
            or not isinstance(settings.get("bodies"), list)
            or not 1 <= len(settings["bodies"]) <= 24):
        raise ValueError("invalid native physics settings")
    active = versions[settings["version"]]
    if set(settings) != {"version", "source_sha256", "floor", "friction", "bodies"} | set(active) or any(settings[f] is not True for f in active):
        raise ValueError("invalid native collision mode")
    masses = {}
    for row in settings["bodies"]:
        if not isinstance(row, dict) or set(row) != {"body_id", "mass_kg"}:
            raise ValueError("invalid native body mass row")
        key, mass = row["body_id"], row["mass_kg"]
        if (not isinstance(key, str) or not re.fullmatch(r"[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}", key)
                or key in masses or (mass is not None and (type(mass) not in (int,float) or not .025 <= mass <= 250))):
            raise ValueError("invalid native body identity or mass")
        masses[key] = mass
    if not any(m is not None for m in masses.values()):
        raise ValueError("native settings have no moving body")
    return digest, (settings["version"], masses)


def telemetry(stream, require_body_poses=False, expected_manifest=None, urdf_binding=None):
    header = read_record(stream)
    if expected_manifest is not None and header.get("manifest_sha256") != expected_manifest:
        raise ValueError("CAD visual export does not match the simulated saved revision")
    settings_digest, actual_settings = stream_settings(header)
    identity = header.get("joint_identity")
    if urdf_binding is not None:
        revision, expected_units, required_settings, expected_masses = urdf_binding
        if identity != "urdf_uuid_v1" or header.get("manifest_sha256") != revision:
            raise ValueError("URDF and measured stream do not bind to the same saved revision and identity mode")
        if required_settings is not None:
            if settings_digest != required_settings or actual_settings is None or actual_settings[0] != 1:
                raise ValueError("physics URDF and stream do not match the same saved simulation settings")
            actual_masses = actual_settings[1]
            if actual_masses.keys() != expected_masses.keys() or any(
                    (mass is None) != (expected_masses[key] is None)
                    or (mass is not None and not math.isclose(mass, expected_masses[key], rel_tol=1e-9, abs_tol=1e-12))
                    for key, mass in actual_masses.items()):
                raise ValueError("physics URDF and stream do not match the same saved simulation settings")
    elif identity is not None:
        raise ValueError("UUID joint stream requires --urdf with a matching CLI export")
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
    if urdf_binding is not None and {j["name"]: j["unit"] for j in joints} != expected_units:
        raise ValueError("URDF joint IDs or SI units do not match the measured stream")
    frames = body_frames(header, require_body_poses)
    if actual_settings is not None and frames and {f["body_id"] for f in frames} != set(actual_settings[1]):
        raise ValueError("body frames do not match saved physics settings")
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


def publish(stream, wait_for_subscriber=False, publish_tf=False, visuals=None, urdf_binding=None):
    check_environment()
    if urdf_binding is not None and (publish_tf or visuals is not None):
        raise ValueError("URDF mode must not publish native TF or CAD markers")
    import rclpy
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

    if publish_tf:
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage

    revision, meshes = None, []
    if visuals is not None:
        from visualization_msgs.msg import Marker, MarkerArray
        from visuals import load_visual_scene
        revision, meshes = load_visual_scene(visuals)

    # Fixed isolated topic names; there are no actuator topics or subscribers.
    rclpy.init(args=[])
    node = None
    try:
        node = Node("native_bridge", namespace="/mechalab_sim")
        clock_pub = node.create_publisher(Clock, "clock", 10)
        joint_pub = node.create_publisher(JointState, "joint_states", 10)
        tf_pub = node.create_publisher(TFMessage, "tf", 10) if publish_tf else None
        mesh_pub = node.create_publisher(MarkerArray, "cad_meshes", 10) if meshes else None
        if wait_for_subscriber:
            expected_pubs = [clock_pub, joint_pub] + ([tf_pub] if tf_pub is not None else [])
            if mesh_pub is not None:
                expected_pubs.append(mesh_pub)
            deadline = time.monotonic() + 12
            while not all(pub.get_subscription_count() for pub in expected_pubs):
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise ValueError("no subscribers discovered for every required simulation topic")
                rclpy.spin_once(node, timeout_sec=0.10)
            print("MECHALAB_ROS_READY", flush=True)
        for names, sim_ns, position, frames, poses in telemetry(stream, publish_tf, revision, urdf_binding):
            if mesh_pub is not None and not {m["frame"] for m in meshes}.issubset(
                    {frame["frame"] for frame in frames}):
                raise ValueError("a CAD mesh refers to an absent simulated body frame")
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
            if mesh_pub is not None:
                markers = []
                for index, entry in enumerate(meshes):
                    marker = Marker()
                    marker.header.stamp = clock.clock
                    marker.header.frame_id = entry["frame"]
                    marker.ns, marker.id = "mechalab_saved_cad", index
                    marker.type, marker.action = Marker.MESH_RESOURCE, Marker.ADD
                    marker.pose.orientation.w = 1.0
                    marker.mesh_resource = entry["uri"]
                    marker.mesh_use_embedded_materials = False
                    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = map(float, entry["rgba"])
                    marker.frame_locked = True
                    markers.append(marker)
                mesh_pub.publish(MarkerArray(markers=markers))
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
    cli.add_argument("--visuals", help="serve the exported local CAD meshes as ROS markers (requires --publish-tf)")
    cli.add_argument("--urdf", help="bind UUID JointState names to an exact-revision CLI URDF")
    opts = cli.parse_args()
    if opts.urdf and (opts.publish_tf or opts.visuals):
        cli.error("--urdf is separate from native TF and markers")
    if opts.visuals and (not opts.publish_tf or opts.check):
        cli.error("--visuals requires --publish-tf and is a ROS publisher option")
    try:
        binding = load_urdf_binding(opts.urdf) if opts.urdf else None
        if opts.check:
            for count, _ in enumerate(telemetry(sys.stdin.buffer, opts.publish_tf, urdf_binding=binding), 1):
                pass
            print(f"Validated {count} native physics samples.")
        else:
            publish(sys.stdin.buffer, opts.wait_for_subscriber, opts.publish_tf, opts.visuals, binding)
    except (ImportError, ValueError, OSError, OverflowError, KeyboardInterrupt) as error:
        print(f"MechaLab ROS 2 bridge: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
