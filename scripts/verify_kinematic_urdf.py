#!/usr/bin/env python3
"""Independently verify an exported MechaLab kinematic-only URDF at zero.

Checks the XML link tree, body UUID mapping and body world poses against the
saved manifest. Uses the standard library only; not a ROS simulator test.
"""
import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def matvec(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def compose(a, b):
    ar, at = a
    br, bt = b
    return matmul(ar, br), [x + y for x, y in zip(at, matvec(ar, bt))]


IDENTITY = ([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], [0., 0., 0.])


def quaternion_matrix(q):
    norm = math.sqrt(sum(v * v for v in q))
    x, y, z, w = [v / norm for v in q]
    return [
        [1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1 - 2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x+y*y)],
    ]


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify(project_path, urdf_path):
    doc = json.loads(Path(project_path).read_text())
    robot = ET.parse(urdf_path).getroot()
    require(robot.tag == "robot", "Not a robot XML element")
    links = [e.attrib["name"] for e in robot.findall("link")]
    require(len(set(links)) == len(links), "Duplicate link name")
    require(len(links) == 1 + len(doc["bodies"]) + len(doc["joints"]), "Unexpected link count")
    children = {}
    names = set()
    edges = {}
    joints_by_name = {}
    for joint in robot.findall("joint"):
        name, kind = joint.attrib["name"], joint.attrib["type"]
        require(name not in names, "Duplicate joint name")
        names.add(name)
        joints_by_name[name] = joint
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        require(parent in links and child in links and child not in children, "Invalid parent or child")
        children[child] = parent
        origin = joint.find("origin")
        xyz = list(map(float, origin.attrib["xyz"].split()))
        rpy = list(map(float, origin.attrib["rpy"].split()))
        require(len(xyz) == len(rpy) == 3 and all(map(math.isfinite, xyz+rpy)), "Invalid origin")
        require(kind in {"fixed", "revolute", "continuous", "prismatic"}, "Unsupported joint")
        if kind != "fixed":
            axis = list(map(float, joint.find("axis").attrib["xyz"].split()))
            require(axis in ([0., 0., 1.], [0., 0., -1.]), "Unexpected axis")
            limit = joint.find("limit").attrib
            require(float(limit["effort"]) > 0 and float(limit["velocity"]) > 0, "Missing positive limits")
            if kind != "continuous":
                require(float(limit["lower"]) <= 0 <= float(limit["upper"]), "Zero outside authored limits")
        edges.setdefault(parent, []).append((child, (rpy_matrix(*rpy), xyz)))
    require(set(links)-set(children) == {"mecha_world"}, "Wrong root or disconnected tree")
    world = {"mecha_world": IDENTITY}
    pending = ["mecha_world"]
    while pending:
        parent = pending.pop()
        for child, transform in edges.get(parent, []):
            require(child not in world, "Cycle")
            world[child] = compose(world[parent], transform)
            pending.append(child)
    require(len(world) == len(links), "Disconnected link")
    for authored in doc["joints"]:
        suffix = authored["id"].replace("-", "")
        joint = joints_by_name["joint_" + suffix]
        carrier = "joint_frame_" + suffix
        body_a = "body_" + authored["body_a_id"].replace("-", "")
        body_b = "body_" + authored["body_b_id"].replace("-", "")
        parent = joint.find("parent").attrib["link"]
        require(parent in (body_a, body_b), "Joint parent does not match authored endpoint")
        require(joint.find("child").attrib["link"] == carrier, "Incorrect intermediate frame")
        offset = joints_by_name["body_offset_" + suffix]
        require(offset.attrib["type"] == "fixed" and offset.find("parent").attrib["link"] == carrier, "Missing body-frame offset")
        require(offset.find("child").attrib["link"] == (body_b if parent == body_a else body_a), "Wrong child body")
        expected_kind = "continuous" if authored["kind"] == "revolute" and authored.get("limits") is None else authored["kind"]
        require(joint.attrib["type"] == expected_kind, "Incorrect authored joint type")
        if expected_kind != "fixed":
            expected_axis = [0., 0., 1. if parent == body_a else -1.]
            require(list(map(float, joint.find("axis").attrib["xyz"].split())) == expected_axis, "Wrong joint direction")
            if authored.get("limits") is not None:
                limit = joint.find("limit").attrib
                require(float(limit["lower"]) == authored["limits"]["minimum"] and float(limit["upper"]) == authored["limits"]["maximum"], "Travel limits changed")
    components = {c["id"]: c for c in doc["components"]}
    max_position_error = max_matrix_error = 0.
    for body in doc["bodies"]:
        link = "body_" + body["id"].replace("-", "")
        chain = []
        component_id = body["component_id"]
        while component_id is not None:
            component = components[component_id]
            transform = component["transform"]
            require(transform["scale"] == [1., 1., 1.], "Nonrigid component")
            chain.append((quaternion_matrix(transform["rotation_xyzw"]), transform["position_m"]))
            component_id = component.get("parent_component_id")
        expected = IDENTITY
        for transform in reversed(chain):
            expected = compose(expected, transform)
        (er, et), (ar, at) = expected, world[link]
        max_position_error = max(max_position_error, math.dist(et, at))
        max_matrix_error = max(max_matrix_error, max(abs(er[i][j]-ar[i][j]) for i in range(3) for j in range(3)))
    require(max_position_error <= 1e-5 and max_matrix_error <= 1e-5, "Exported zero pose differs from authored pose")
    print(f"Verified {len(doc['bodies'])} body frames, {len(doc['joints'])} authored joints, {len(links)} URDF links; max position error {max_position_error:.3e} m, rotation matrix error {max_matrix_error:.3e}.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project")
    parser.add_argument("urdf")
    args = parser.parse_args()
    verify(args.project, args.urdf)
