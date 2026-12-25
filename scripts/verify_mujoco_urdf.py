#!/usr/bin/env python3
"""Import MechaLab's box-physics URDF in MuJoCo 3.3.7 and replay measured poses.

The temporary XML derivative disables visual loading and static-body fusion.
The source URDF is never changed. This verifies import/FK, not integration,
contact equivalence, actuator control, or ROS/RViz.
"""
import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples/ros2-native"))
from bridge import load_urdf_binding, telemetry


def require(condition, message):
    if not condition:
        raise ValueError(message)


def values(element, attribute):
    return [float(v) for v in element.attrib[attribute].split()]


def compare(urdf, trace, position_limit, angle_limit):
    import mujoco
    import numpy as np
    require(mujoco.__version__ == "3.3.7", "Use the pinned MuJoCo 3.3.7 runtime")
    binding = load_urdf_binding(urdf)
    require(binding.masses is not None, "Box-physics URDF required")
    robot = ET.parse(urdf).getroot()
    require(robot.find("mujoco") is None, "Expected unmodified MechaLab export")
    # No visual URI resolution or local-file access from the external engine.
    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
    ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler",
                  {"fusestatic": "false", "discardvisual": "true"})
    model = mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"))
    data = mujoco.MjData(model)
    bodies = {name: model.body(name).id for name in
              ("body_" + key.replace("-", "") for key in binding.body_ids)}
    require(model.nq == model.nv == model.njnt == len(binding.units),
            "Unexpected external joint count or coordinate dimensions")
    addresses = {}
    for name, unit in binding.units.items():
        joint = model.joint(name).id
        kind = mujoco.mjtJoint.mjJNT_SLIDE if unit == "m" else mujoco.mjtJoint.mjJNT_HINGE
        require(model.jnt_type[joint] == kind, "External joint type mismatch")
        addresses[name] = model.jnt_qposadr[joint]
    require(set(addresses.values()) == set(range(model.nq)), "Non-unique external joint coordinates")

    def close(a, b, label):
        require(np.allclose(a, b, rtol=1e-7, atol=1e-11), f"Imported {label} differs from export")

    def rotation(q):
        result = np.empty(9)
        mujoco.mju_quat2Mat(result, np.asarray(q, dtype=float))
        return result.reshape(3, 3)

    checked_boxes = checked_inertias = 0
    for link in robot.findall("link"):
        name = link.attrib["name"]
        if name not in bodies:
            continue
        body = bodies[name]
        collision = link.find("collision")
        geom_ids = np.flatnonzero(model.geom_bodyid == body)
        if collision is None:
            require(len(geom_ids) == 0, "Unexpected collision geometry")
        else:
            require(len(geom_ids) == 1, "Expected exactly one box collision")
            geom = geom_ids[0]
            require(model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_BOX, "Imported geometry is not a box")
            close(model.geom_size[geom] * 2, values(collision.find("geometry/box"), "size"), "box dimensions")
            close(model.geom_pos[geom], values(collision.find("origin"), "xyz"), "box center")
            close(rotation(model.geom_quat[geom]), np.eye(3), "box orientation")
            checked_boxes += 1
        inertial = link.find("inertial")
        if inertial is not None:
            close(model.body_mass[body], float(inertial.find("mass").attrib["value"]), "mass")
            close(model.body_ipos[body], values(inertial.find("origin"), "xyz"), "center of mass")
            # MuJoCo may reorder principal moments and rotate the inertia frame.
            r = rotation(model.body_iquat[body])
            actual = r @ np.diag(model.body_inertia[body]) @ r.T
            tensor = inertial.find("inertia").attrib
            expected = [[float(tensor["i" + "".join(sorted(a+b))]) for b in "xyz"] for a in "xyz"]
            close(actual, expected, "body-frame inertia tensor")
            checked_inertias += 1
    require(checked_inertias == sum(m is not None for m in binding.masses.values()),
            "Not all moving-body inertias were checked")
    # Fixed root may get inferred static mass from the importer; it has no DOF.
    position_error = angle_error = 0.
    count = 0
    with open(trace, "rb") as source:
        for count, (names, stamp, positions, frames, poses) in enumerate(
                telemetry(source, require_body_poses=True, urdf_binding=binding), 1):
            for name, position in zip(names, positions):
                data.qpos[addresses[name]] = position
            mujoco.mj_forward(model, data)
            for frame, (point, quat) in zip(frames, poses):
                name = "body_" + frame["body_id"].replace("-", "")
                body = bodies[name]
                position_error = max(position_error, math.dist(data.xpos[body], point))
                native_quat = np.asarray([quat[3], *quat[:3]])
                dot = abs(float(np.dot(data.xquat[body], native_quat / np.linalg.norm(native_quat))))
                angle_error = max(angle_error, 2 * math.acos(min(1., dot)))
    require(count == 100, "Incomplete measured replay")
    print(f"MuJoCo {mujoco.__version__}: {checked_boxes} collision boxes, "
          f"{checked_inertias} moving-body inertias, {count} measured FK samples.")
    print(f"Max pose residual: {position_error:.6g} m, {angle_error:.6g} rad.")
    require(position_error <= position_limit and angle_error <= angle_limit,
            "MuJoCo measured poses exceed comparison tolerances")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf")
    parser.add_argument("trace")
    parser.add_argument("--position-limit-m", type=float, required=True)
    parser.add_argument("--angle-limit-rad", type=float, required=True)
    args = parser.parse_args()
    try:
        require(all(math.isfinite(v) and v > 0 for v in
                    (args.position_limit_m, args.angle_limit_rad)), "Positive finite tolerances required")
        compare(args.urdf, args.trace, args.position_limit_m, args.angle_limit_rad)
    except (ImportError, ValueError, OSError, KeyError, ET.ParseError) as error:
        parser.exit(2, f"MuJoCo URDF check: {error}\n")
