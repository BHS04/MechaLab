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
    body_ids: frozenset
    edges: tuple


def validate_urdf_tree(robot):
    """Validate the exact MechaLab rooted body/carrier layout, not just joint names."""
    links = [link.get("name") for link in robot.findall("link")]
    body_names = {name for name in links if name and re.fullmatch(r"body_[0-9a-f]{32}", name)}
    carriers = {name for name in links if name and re.fullmatch(r"joint_frame_[0-9a-f]{32}", name)}
    if (len(set(links)) != len(links) or not 2 <= len(body_names) <= 24
            or set(links) != body_names | carriers | {"mecha_world"}
            or len(carriers) != len(body_names) - 1):
        raise ValueError("invalid URDF body/carrier links")
    trees, children, names, root = {}, set(), set(), None
    units, edges = {}, []
    for joint in robot.findall("joint"):
        name, kind = joint.get("name"), joint.get("type")
        def one(tag):
            items = joint.findall(tag)
            if len(items) != 1:
                raise ValueError(f"URDF joint requires exactly one {tag}")
            return items[0]
        parent, child = one("parent").get("link"), one("child").get("link")
        if (not name or name in names or parent not in links or child not in links
                or child in children or parent == child or joint.find("mimic") is not None):
            raise ValueError("invalid or duplicate URDF joint edge")
        names.add(name)
        children.add(child)
        trees.setdefault(parent, []).append(child)
        origin = one("origin")
        xyz, rpy = ([float(v) for v in origin.get(key, "").split()] for key in ("xyz", "rpy"))
        if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(v) for v in xyz + rpy):
            raise ValueError("invalid URDF joint origin")
        axis_sign = 0.
        if name == "root_pose":
            if kind != "fixed" or parent != "mecha_world" or child not in body_names:
                raise ValueError("invalid URDF root pose")
            root = child
        elif re.fullmatch(r"body_offset_[0-9a-f]{32}", name):
            if kind != "fixed" or parent != "joint_frame_" + name[12:] or child not in body_names:
                raise ValueError("invalid URDF body offset")
        elif re.fullmatch(r"joint_[0-9a-f]{32}", name):
            if parent not in body_names or child != "joint_frame_" + name[6:]:
                raise ValueError("invalid URDF joint carrier")
            if kind not in ("fixed", "revolute", "continuous", "prismatic"):
                raise ValueError("unsupported movable URDF joint type")
            if kind != "fixed":
                axis = [float(v) for v in one("axis").get("xyz", "").split()]
                if axis not in ([0., 0., 1.], [0., 0., -1.]):
                    raise ValueError("unsupported URDF joint axis")
                limit = one("limit")
                if any(not math.isfinite(v) or v <= 0 for v in
                       (float(limit.get(k, "nan")) for k in ("effort", "velocity"))):
                    raise ValueError("invalid URDF effort or velocity limits")
                if kind != "continuous":
                    lo, hi = (float(limit.get(k, "nan")) for k in ("lower", "upper"))
                    if not math.isfinite(lo) or not math.isfinite(hi) or not lo <= 0 <= hi:
                        raise ValueError("invalid URDF travel limits")
                units[name] = "m" if kind == "prismatic" else "rad"
                axis_sign = axis[2]
        else:
            raise ValueError("unexpected URDF joint name")
        edges.append((parent, child, name, kind, tuple(xyz), tuple(rpy), axis_sign))
    if (root is None or set(links) - children != {"mecha_world"}
            or any(len(trees.get(carrier, [])) != 1 for carrier in carriers)):
        raise ValueError("invalid URDF root or carrier topology")
    seen, pending = set(), ["mecha_world"]
    while pending:
        name = pending.pop()
        if name in seen:
            raise ValueError("cyclic URDF tree")
        seen.add(name)
        pending.extend(trees.get(name, []))
    if seen != set(links) or not units:
        raise ValueError("disconnected URDF tree or no movable joint")
    return units, frozenset(str(uuid.UUID(hex=name[5:])) for name in body_names), str(uuid.UUID(hex=root[5:])), tuple(edges)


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
    units, body_ids, root_id, edges = validate_urdf_tree(robot)
    settings_digests = re.findall(rb"<!-- mechalab_physics_settings_sha256: ([0-9a-f]{64}) -->", data)
    physics = bool(robot.findall(".//collision") or robot.findall(".//inertial"))
    if not physics:
        if settings_digests:
            raise ValueError("settings marker on a non-physics URDF")
        return UrdfBinding(digests[0].decode("ascii"), units, None, None, body_ids, edges)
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
    if masses.keys() != body_ids or {key for key, value in masses.items() if value is None} != {root_id}:
        raise ValueError("invalid physics URDF body table")
    return UrdfBinding(digests[0].decode("ascii"), units, settings_digests[0].decode("ascii"), masses, body_ids, edges)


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
    floor_motors = header.get("engine") == "rapier3d-f64-articulated-floor-motors-v1"
    motors = floor_motors or header.get("engine") == "rapier3d-f64-articulated-motors-v1"
    floor_profile = floor_motors or header.get("engine") == "rapier3d-f64-articulated-floor-v1"
    articulated = floor_profile or motors or header.get("engine") == "rapier3d-f64-articulated-passive-v1"
    if motors and header.get("motor_effort_measurement") != "unavailable":
        raise ValueError("articulated motor effort measurement must be unavailable")
    if not motors and "motor_effort_measurement" in header:
        raise ValueError("unexpected articulated motor measurement metadata")
    if articulated and (urdf_binding is None or urdf_binding.settings_sha256 is None
                        or actual_settings is None or actual_settings[0] != 1
                        or json.loads(header["physics_settings_json"])["floor"] != floor_profile):
        raise ValueError("articulated stream needs matching box physics settings and floor profile")
    if urdf_binding is not None:
        revision, expected_units, required_settings, expected_masses, expected_bodies, _ = urdf_binding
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
            or header.get("engine") not in ("rapier3d-f64", "rapier3d-f64-articulated-passive-v1", "rapier3d-f64-articulated-motors-v1", "rapier3d-f64-articulated-floor-v1", "rapier3d-f64-articulated-floor-motors-v1")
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
    drive_joint = header.get("drive_joint")
    if floor_motors:
        if not isinstance(drive_joint,str) or not any(j["name"] == drive_joint and j["unit"] == "m" for j in joints):
            raise ValueError("invalid selected articulated floor motor joint")
    elif "drive_joint" in header:
        raise ValueError("unexpected articulated floor motor selection")
    frames = body_frames(header, require_body_poses or articulated)
    if urdf_binding is not None and frames and {f["body_id"] for f in frames} != expected_bodies:
        raise ValueError("URDF and measured stream body IDs do not match")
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
                or not 0 <= item["active_contact_pairs"] <= 300
                or (articulated and not floor_profile and item["active_contact_pairs"] != 0)):
            raise ValueError(f"invalid simulation sample at index {number}")
        if floor_profile:
            contacts = item.get("floor_contacts")
            expected = {key for key,mass in actual_settings[1].items() if mass is not None}
            if not isinstance(contacts,list) or len(contacts) != len(expected):
                raise ValueError("invalid floor contact observation count")
            seen, active = set(), 0
            keys = {"body_id","gap_m","vertical_com_velocity_m_s","active_pair",
                    "solver_normal_impulse_n_s","interval_normal_impulse_n_s"}
            if floor_motors:
                keys |= {"horizontal_com_velocity_m_s","solver_tangent_impulse_sum_n_s","interval_tangent_impulse_sum_n_s"}
            for contact in contacts:
                if not isinstance(contact,dict) or set(contact) != keys:
                    raise ValueError("invalid floor contact observation")
                key = contact["body_id"]
                if not isinstance(key,str) or key not in expected or key in seen:
                    raise ValueError("invalid floor contact body identity")
                seen.add(key)
                numeric = keys - {"body_id","active_pair","horizontal_com_velocity_m_s"}
                if floor_motors:
                    velocity = contact["horizontal_com_velocity_m_s"]
                    if not isinstance(velocity,list) or len(velocity) != 2 or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>60 for v in velocity):
                        raise ValueError("invalid floor horizontal velocity")
                if (type(contact["active_pair"]) is not bool
                        or any(type(contact[k]) not in (int,float) or not math.isfinite(contact[k]) for k in numeric)
                        or abs(contact["vertical_com_velocity_m_s"]) > 60
                        or contact["interval_normal_impulse_n_s"] < 0
                        or not 0 <= contact["solver_normal_impulse_n_s"] <= contact["interval_normal_impulse_n_s"] + 1e-12
                        or (not contact["active_pair"] and contact["solver_normal_impulse_n_s"] != 0)):
                    raise ValueError("invalid floor contact values")
                if floor_motors and (contact["interval_tangent_impulse_sum_n_s"] < 0
                        or not 0 <= contact["solver_tangent_impulse_sum_n_s"] <= contact["interval_tangent_impulse_sum_n_s"] + 1e-12
                        or (not contact["active_pair"] and contact["solver_tangent_impulse_sum_n_s"] != 0)):
                    raise ValueError("invalid floor tangent impulse observation")
                active += contact["active_pair"]
            if active != item["active_contact_pairs"]:
                raise ValueError("floor pair count differs from observations")
        elif "floor_contacts" in item:
            raise ValueError("unexpected floor contact observations")
        if motors:
            commands = item.get("motor_commands")
            if (not isinstance(commands,list) or len(commands) != len(names)
                    or not (0 if floor_motors else 1) <= sum(c is not None for c in commands) <= 8):
                raise ValueError("invalid articulated motor commands")
            for command, joint in zip(commands,joints):
                if floor_motors and (command is not None) != (number > 20 and joint["name"] == drive_joint):
                    raise ValueError("wrong articulated floor motor command schedule")
                if command is None:
                    continue
                maxima = (math.pi, 1000., 200., 100.) if joint["unit"] == "rad" else (10., 10000., 1000., 1000.)
                keys = ("target","stiffness","damping","max_effort")
                if (not isinstance(command,dict) or set(command) != set(keys)
                        or any(type(command[k]) not in (int,float) or not math.isfinite(command[k])
                               for k in keys)
                        or abs(command["target"]) > maxima[0]
                        or any(not .001 <= command[k] <= maximum for k,maximum in zip(keys[1:],maxima[1:]))):
                    raise ValueError("invalid articulated motor command limits")
        elif "motor_commands" in item:
            raise ValueError("unexpected articulated motor commands")
        yield names, item["sim_time_ns"], [float(p) for p in position], frames, validated_poses(item, frames)
    if stream.read(1):
        raise ValueError("unexpected trailing stream data")


def qmul(a, b):
    x, y, z, w = a
    u, v, t, r = b
    return (w*u + x*r + y*t - z*v, w*v - x*t + y*r + z*u,
            w*t + x*v - y*u + z*r, w*r - x*u - y*v - z*t)


def qrotate(q, p):
    return qmul(qmul(q, (*p, 0.)), (-q[0], -q[1], -q[2], q[3]))[:3]


def rpy_quat(rpy):
    r, p, y = (v / 2 for v in rpy)
    return qmul(qmul((0., 0., math.sin(y), math.cos(y)),
                     (0., math.sin(p), 0., math.cos(p))),
                (math.sin(r), 0., 0., math.cos(r)))


def validate_pose_replay(samples, binding, limits):
    """Compare the complete measured trace to the URDF tree before replay."""
    edges = {}
    for edge in binding.edges:
        edges.setdefault(edge[0], []).append(edge)
    pos_error, angle_error = 0., 0.
    for names, stamp, positions, frames, poses in samples:
        coords = dict(zip(names, positions))
        world, pending = {"mecha_world": ((0., 0., 0.), (0., 0., 0., 1.))}, ["mecha_world"]
        while pending:
            parent = pending.pop()
            p, q = world[parent]
            for _, child, name, kind, xyz, rpy, axis in edges.get(parent, []):
                rot = qmul(q, rpy_quat(rpy))
                point = tuple(a+b for a,b in zip(p, qrotate(q, xyz)))
                if kind == "prismatic":
                    point = tuple(a+b for a,b in zip(point, qrotate(rot, (0., 0., axis*coords[name]))))
                elif kind != "fixed":
                    angle = axis * coords[name] / 2
                    rot = qmul(rot, (0., 0., math.sin(angle), math.cos(angle)))
                world[child] = point, rot
                pending.append(child)
        for frame, (position, rotation) in zip(frames, poses):
            p, q = world["body_" + frame["body_id"].replace("-", "")]
            pos_error = max(pos_error, math.dist(p, position))
            dot = abs(sum(a*b for a,b in zip(q, rotation))) / (math.hypot(*q) * math.hypot(*rotation))
            angle_error = max(angle_error, 2 * math.acos(min(1., dot)))
        if pos_error > limits[0] or angle_error > limits[1]:
            raise ValueError(f"URDF pose mismatch at {stamp} ns: {pos_error:.6g} m, {angle_error:.6g} rad")
    return pos_error, angle_error


def paced_replay(samples, monotonic=time.monotonic, sleep=time.sleep):
    start = monotonic()
    for sample in samples:
        delay = start + sample[1] / 1e9 - monotonic()
        if delay > 0:
            sleep(delay)
        yield sample


def records(stream):
    for names, stamp, positions, _, _ in telemetry(stream):
        yield names, stamp, positions


def check_environment():
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if (not re.fullmatch(r"[0-9]{1,3}", domain) or not 1 <= int(domain) <= 232
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.environ.get("ROS_STATIC_PEERS") or os.environ.get("ROS_DISCOVERY_SERVER")):
        raise ValueError("set a dedicated non-default ROS_DOMAIN_ID and LOCALHOST discovery, without remote peers")


def publish(stream, wait_for_subscriber=False, publish_tf=False, visuals=None, urdf_binding=None, replay=None):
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
        samples = paced_replay(replay) if replay is not None else telemetry(stream, publish_tf, revision, urdf_binding)
        for names, sim_ns, position, frames, poses in samples:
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
    cli.add_argument("--replay", action="store_true", help="prevalidate all stdin samples before ROS publication, then pace at simulation time")
    cli.add_argument("--pose-tolerances", nargs=2, type=float, metavar=("METERS", "RADIANS"),
                     help="explicit maximum FK residuals for --check or --replay with --urdf")
    opts = cli.parse_args()
    if opts.urdf and (opts.publish_tf or opts.visuals):
        cli.error("--urdf is separate from native TF and markers")
    if opts.visuals and (not opts.publish_tf or opts.check):
        cli.error("--visuals requires --publish-tf and is a ROS publisher option")
    if opts.replay and (opts.check or not opts.urdf or not opts.pose_tolerances):
        cli.error("--replay requires --urdf and --pose-tolerances, without --check")
    if opts.pose_tolerances and (not opts.urdf or not (opts.check or opts.replay)
                                 or not all(math.isfinite(v) and v > 0 for v in opts.pose_tolerances)):
        cli.error("--pose-tolerances requires --urdf and --check or --replay with positive finite values")
    try:
        binding = load_urdf_binding(opts.urdf) if opts.urdf else None
        replay = None
        if opts.pose_tolerances:
            replay = list(telemetry(sys.stdin.buffer, require_body_poses=True, urdf_binding=binding))
            p, a = validate_pose_replay(replay, binding, opts.pose_tolerances)
            print(f"Verified {len(replay)} URDF poses; max residual {p:.6g} m, {a:.6g} rad.", file=sys.stderr)
        if opts.check:
            samples = replay if replay is not None else telemetry(sys.stdin.buffer, opts.publish_tf, urdf_binding=binding)
            for count, _ in enumerate(samples, 1):
                pass
            print(f"Validated {count} native physics samples.")
        else:
            publish(sys.stdin.buffer, opts.wait_for_subscriber, opts.publish_tf, opts.visuals, binding, replay)
    except (ImportError, ValueError, OSError, OverflowError, KeyboardInterrupt) as error:
        print(f"MechaLab ROS 2 bridge: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
