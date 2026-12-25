#!/usr/bin/env python3
"""Compare measured native poses with independent URDF FK, not motor targets.

This checks local simulation/URDF consistency; it is not a ROS runtime test.
"""
import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from verify_kinematic_urdf import (
    IDENTITY, compose, quaternion_matrix, require, rpy_matrix,
)

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples/ros2-native"))
from bridge import load_urdf_binding, telemetry


def read_tree(path):
    robot = ET.parse(path).getroot()
    links = [e.attrib["name"] for e in robot.findall("link")]
    require(len(set(links)) == len(links), "Duplicate link")
    edges, children = {}, set()
    for joint in robot.findall("joint"):
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        require(parent in links and child in links and child not in children, "Invalid link tree")
        children.add(child)
        origin = joint.find("origin")
        xyz = list(map(float, origin.attrib["xyz"].split()))
        rpy = list(map(float, origin.attrib["rpy"].split()))
        require(len(xyz) == len(rpy) == 3 and all(map(math.isfinite, xyz + rpy)), "Invalid origin")
        kind = joint.attrib["type"]
        axis = None
        if kind != "fixed":
            axis = list(map(float, joint.find("axis").attrib["xyz"].split()))
            require(axis in ([0., 0., 1.], [0., 0., -1.]), "Unsupported axis")
            require(kind in ("revolute", "continuous", "prismatic"), "Unsupported joint")
        edges.setdefault(parent, []).append((child, (rpy_matrix(*rpy), xyz),
                                              joint.attrib["name"], kind, axis))
    require(set(links) - children == {"mecha_world"}, "Wrong URDF root")
    return links, edges


def forward(links, edges, positions):
    world = {"mecha_world": IDENTITY}
    pending = ["mecha_world"]
    used = set()
    while pending:
        parent = pending.pop()
        for child, origin, name, kind, axis in edges.get(parent, []):
            require(child not in world, "Cycle")
            movement = IDENTITY
            if kind != "fixed":
                value = positions[name]
                used.add(name)
                if kind == "prismatic":
                    movement = IDENTITY[0], [a * value for a in axis]
                else:
                    movement = rpy_matrix(0., 0., axis[2] * value), IDENTITY[1]
            world[child] = compose(compose(world[parent], origin), movement)
            pending.append(child)
    require(len(world) == len(links) and used == set(positions), "Incomplete joint tree")
    return world


def compare(urdf, stream, position_limit, angle_limit, require_motion=False):
    binding = load_urdf_binding(urdf)
    links, edges = read_tree(urdf)
    expected_bodies = {name for name in links if name.startswith("body_")}
    position_error = angle_error = 0.
    coordinate_range = {}
    for count, (names, stamp, positions, frames, poses) in enumerate(
            telemetry(stream, require_body_poses=True, urdf_binding=binding), 1):
        world = forward(links, edges, dict(zip(names, positions)))
        body_links = ["body_" + f["body_id"].replace("-", "") if f["body_id"] else ""
                      for f in frames]
        require(set(body_links) == expected_bodies and len(body_links) == len(expected_bodies),
                "URDF/native body IDs do not match")
        for name, p in zip(names, positions):
            lo, hi = coordinate_range.get(name, (p, p))
            coordinate_range[name] = min(lo, p), max(hi, p)
        for link, (translation, rotation) in zip(body_links, poses):
            matrix, point = world[link]
            native = quaternion_matrix(rotation)
            position_error = max(position_error, math.dist(point, translation))
            # trace(R_expected^T R_native) gives the shortest angular difference.
            cosine = (sum(matrix[i][j] * native[i][j] for i in range(3) for j in range(3)) - 1.) / 2.
            angle_error = max(angle_error, math.acos(max(-1., min(1., cosine))))
    print(f"{count} matched samples; max position residual {position_error:.6g} m, angular residual {angle_error:.6g} rad.")
    for name, (lo, hi) in coordinate_range.items():
        unit = binding[1][name]
        print(f"{name}: measured range [{lo:.6g}, {hi:.6g}] {unit}")
        if require_motion:
            require(hi - lo > (0.01 if unit == "rad" else 0.001), "Insufficient measured joint motion")
    require(position_error <= position_limit and angle_error <= angle_limit,
            "Measured poses exceed URDF FK comparison tolerances")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("urdf")
    cli.add_argument("stream")
    cli.add_argument("--position-limit-m", type=float, default=0.001)
    cli.add_argument("--angle-limit-rad", type=float, default=0.01)
    cli.add_argument("--require-motion", action="store_true")
    args = cli.parse_args()
    require(all(math.isfinite(v) and v > 0 for v in (args.position_limit_m, args.angle_limit_rad)),
            "Tolerances must be positive finite values")
    try:
        with open(args.stream, "rb") as stream:
            compare(args.urdf, stream, args.position_limit_m, args.angle_limit_rad, args.require_motion)
    except (ValueError, OSError, ET.ParseError, KeyError) as error:
        cli.exit(2, f"URDF motion check: {error}\n")
