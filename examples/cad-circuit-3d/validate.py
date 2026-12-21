#!/usr/bin/env python3
"""Export the pinned saved CAD fixture to URDF and run offline MuJoCo dynamics."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


MANIFEST = "053a5493057ccfa54913d76330421958c1b6b06e8a28e5935787ddb6fdf28ed1"
PREFIX = "4d4c524f-5645-4000-8000-0000000000"
DT = 1 / 240
TICKS = 480


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_small(path, limit):
    with path.open("rb") as file:
        raw = file.read(limit + 1)
    require(len(raw) <= limit, f"{path.name} exceeds the demo input limit")
    return raw


def xyz(values):
    return " ".join(f"{float(v):.15g}" for v in values)


def child(node, tag, **attrs):
    return ET.SubElement(node, tag, {key: str(value) for key, value in attrs.items()})


def read_circuit(path):
    raw = read_small(path, 4096)
    value = json.loads(raw)
    bounds = {
        "source_v": (0.5, 12), "driver_series_ohm": (0.05, 10),
        "winding_ohm": (0.5, 10), "winding_h": (0.001, 0.1),
        "motor_constant_si": (0.01, 0.12), "shaft_drag_nm_per_rad_s": (0.0, 0.02),
    }
    require(isinstance(value, dict) and value.get("schema") == "mechalab.demo-series-dc.v1"
            and set(value) == {"schema", *bounds}, "expected the bounded series DC circuit schema")
    for key, (lo, hi) in bounds.items():
        v = value[key]
        require(type(v) in (float, int) and lo <= v <= hi, f"circuit value out of range: {key}")
    return value, digest(raw)


def motor_tick(c, current, speed, supply):
    # Closed-form RL step at the measured speed, held for one rigid-body tick.
    resistance = c["winding_ohm"] + c["driver_series_ohm"]
    emf = c["motor_constant_si"] * speed
    endpoint = (supply - emf) / resistance
    next_current = current + (endpoint - current) * -math.expm1(-resistance * DT / c["winding_h"])
    torque = c["motor_constant_si"] * next_current - c["shaft_drag_nm_per_rad_s"] * speed
    return next_current, torque, emf, supply - next_current * c["driver_series_ohm"]


def read_cad(path):
    raw = read_small(path, 65536)
    require(digest(raw) == MANIFEST, "expected the pinned MechaLab saved rover manifest, not a generic CAD assembly")
    cad = json.loads(raw)
    def rows(kind):
        return {item["id"]: item for item in cad[kind]}
    components, bodies = rows("components"), rows("bodies")
    frames, joints, assets = rows("reference_frames"), rows("joints"), rows("geometry_assets")
    chassis_body = bodies[PREFIX + "14"]
    chassis = components[chassis_body["component_id"]]
    bindings = {}
    for name, body_id, joint_id in (("front", "15", "28"), ("rear", "16", "29")):
        body = bodies[PREFIX + body_id]
        wheel = components[body["component_id"]]
        joint = joints[PREFIX + joint_id]
        a, b = frames[joint["frame_a_id"]], frames[joint["frame_b_id"]]
        require(joint["body_a_id"] == chassis_body["id"] and joint["body_b_id"] == body["id"]
                and joint["kind"] == "revolute" and joint["limits"] is None,
                f"unsupported {name} axle")
        require(a["body_id"] == chassis_body["id"] and b["body_id"] == body["id"]
                and a["transform"]["position_m"] == wheel["transform"]["position_m"]
                and b["transform"]["position_m"] == [0, 0, 0],
                f"unmatched {name} axle frames")
        # Transform each frame's local +Z to the published URDF spin axis +Y.
        for frame in (a, b):
            x, y, z, w = frame["transform"]["rotation_xyzw"]
            axis = [2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y)]
            require(all(abs(v-t) < 1e-10 for v, t in zip(axis, [0, 1, 0])),
                    f"unsupported {name} spin axis")
        bindings[name] = {"offset": a["transform"]["position_m"], "body_id": body["id"],
                          "component_id": wheel["id"], "joint_id": joint["id"]}
    def read_obj(component_id, expected):
        asset = assets[components[component_id]["geometry_asset_id"]]
        require(asset["source_file_name"] == expected, "unexpected fixture geometry filename")
        # Use content-addressed saved sources, not arbitrary referenced filenames or unverified files.
        key = asset["source_sha256"]
        require(re.fullmatch(r"[0-9a-f]{64}", key) is not None, "invalid asset digest")
        source = path.with_name(path.name + ".assets") / "sha256" / key[:2] / key
        data = read_small(source, 65536)
        require(len(data) == asset["source_byte_length"] and digest(data) == key,
                f"source identity mismatch: {expected}")
        return data
    chassis_obj = read_obj(chassis["id"], "chassis.obj")
    wheel_obj = read_obj(bindings["rear"]["component_id"], "wheel.obj")
    require(wheel_obj == read_obj(bindings["front"]["component_id"], "wheel.obj"), "wheels must share geometry")
    return chassis["transform"]["position_m"], bindings, chassis_obj, wheel_obj


def bounds(source):
    points = [tuple(map(float, line.split()[1:])) for line in source.decode().splitlines()
              if line.startswith("v ")]
    return [(min(axis), max(axis)) for axis in zip(*points)]


def build_urdf(chassis_obj, wheel_obj, bindings):
    cb = bounds(chassis_obj)
    wb = bounds(wheel_obj)
    dims = [hi - lo for lo, hi in cb]
    length = wb[1][1] - wb[1][0]
    radius = (wb[0][1] - wb[0][0]) / 2
    robot = ET.Element("robot", name="mechalab_inert_rover")
    child(child(robot, "mujoco"), "compiler", fusestatic="false", discardvisual="true")
    for name, mass, mesh in (("chassis", 2.0, "chassis.obj"), ("front", .25, "wheel.obj"),
                             ("rear", .25, "wheel.obj")):
        link = child(robot, "link", name=name)
        inertial = child(link, "inertial")
        child(inertial, "mass", value=mass)
        collision = child(link, "collision")
        if name == "chassis":
            a, b, c = dims
            inertia = [mass*(b*b+c*c)/12, mass*(a*a+c*c)/12, mass*(a*a+b*b)/12]
            child(child(collision, "geometry"), "box", size=xyz(dims))
        else:
            across = mass*(3*radius*radius+length*length)/12
            inertia = [across, mass*radius*radius/2, across]
            child(collision, "origin", rpy=f"{math.pi/2} 0 0")
            child(child(collision, "geometry"), "cylinder", radius=radius, length=length)
        child(inertial, "inertia", ixx=inertia[0], iyy=inertia[1], izz=inertia[2],
              ixy=0, ixz=0, iyz=0)
        child(child(child(link, "visual"), "geometry"), "mesh", filename=mesh)
    for name, bind in bindings.items():
        joint = child(robot, "joint", name=name + "_axle", type="continuous")
        child(joint, "parent", link="chassis")
        child(joint, "child", link=name)
        child(joint, "origin", xyz=xyz(bind["offset"]))
        child(joint, "axis", xyz="0 1 0")
    # The rigid-body experiment deliberately does not validate adjacent CAD interference.
    potential_interference = {}
    for name, bind in bindings.items():
        shifted = [(lo+d, hi+d) for (lo,hi),d in zip(wb,bind["offset"])]
        potential_interference[name] = all(min(a[1],b[1]) >= max(a[0],b[0]) for a,b in zip(cb,shifted))
    return robot, potential_interference


def setup(output, chassis_obj, wheel_obj, bindings, position):
    robot, potential_interference = build_urdf(chassis_obj, wheel_obj, bindings)
    for name, data in [("chassis.obj", chassis_obj), ("wheel.obj", wheel_obj)]:
        (output / name).write_bytes(data)
    urdf = output / "rover.urdf"
    ET.indent(robot)
    ET.ElementTree(robot).write(urdf, encoding="utf-8", xml_declaration=True)
    loaded = mujoco.MjModel.from_xml_path(str(urdf))
    require(loaded.njnt == 2 and loaded.nbody == 4, "URDF did not load as one chassis and two axles")
    native = output / "rover.mjcf"
    mujoco.mj_saveLastXML(str(native), loaded)
    xml = ET.parse(native)
    model = xml.getroot()
    world = model.find("worldbody")
    chassis = world.find("./body[@name='chassis']")
    require(chassis is not None, "compiled URDF lost the chassis")
    chassis.set("pos", xyz(position))
    chassis.insert(0, ET.Element("freejoint", name="free_chassis"))
    option = model.find("option")
    if option is None:
        option = child(model, "option")
    option.set("timestep", f"{DT:.17g}")
    option.set("gravity", "0 0 -9.81")
    option.set("iterations", "100")
    child(world, "geom", name="floor", type="plane", size="5 5 0.1", friction="0.9 0.005 0.0001")
    child(child(model, "actuator"), "motor", name="rear_motor", joint="rear_axle", gear="1")
    xml.write(native, encoding="utf-8", xml_declaration=True)
    compiled = mujoco.MjModel.from_xml_path(str(native))
    require(compiled.nq == 9 and compiled.nv == 8 and compiled.nu == 1,
            "expected a free 6-DoF chassis, two axles and one simulated motor")
    return native, potential_interference


def run(model_path, circuit, polarity, traction=True, lateral=False):
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    chassis = model.body("chassis").id
    rear = model.joint("rear_axle").dofadr[0]
    qpos = {name: model.joint(name).qposadr[0] for name in ("front_axle", "rear_axle")}
    if not traction:
        model.geom_friction[:] = 0
    # Verify free settling rather than starting on a planted trajectory.
    for _ in range(240):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    initial = data.subtree_com[chassis].copy()
    settled_z = float(data.xpos[chassis,2])
    supply = polarity * circuit["source_v"]
    current = 0.0
    contact_ticks = 0
    trace = []
    for tick in range(TICKS):
        speed = float(data.qvel[rear])
        current, torque, emf, terminal = motor_tick(circuit, current, speed, supply)
        data.ctrl[0] = torque
        if lateral:
            data.xfrc_applied[chassis,1] = 0.4 if 96 <= tick < 144 else 0
        mujoco.mj_step(model, data)
        contact_ticks += int(data.ncon > 0)
        if tick % 24 == 0 or tick == TICKS - 1:
            trace.append({"tick": tick+1, "shaft_speed_rad_s": speed, "current_a": current,
                          "shaft_torque_nm": torque, "back_emf_v": emf, "motor_terminal_v": terminal,
                          "joint_angle_rad": {name: float(data.qpos[index]) for name, index in qpos.items()}})
    mujoco.mj_forward(model, data)
    result = {"travel_xyz_m": (data.subtree_com[chassis] - initial).tolist(),
              "settled_chassis_z_m": settled_z, "final_up_dot": float(data.xmat[chassis,8]),
              "ticks_with_contacts": contact_ticks, "trace": trace}
    require(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(), "non-finite physics state")
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("project", type=Path)
    cli.add_argument("circuit", type=Path)
    cli.add_argument("output", type=Path, help="new directory, separate from the saved project")
    args = cli.parse_args()
    before = read_small(args.project, 65536)
    position, bindings, chassis, wheels = read_cad(args.project)
    circuit, circuit_sha = read_circuit(args.circuit)
    args.output.mkdir()
    model, potential_interference = setup(args.output, chassis, wheels, bindings, position)
    cases = {
        "forward": run(model, circuit, 1), "reverse": run(model, circuit, -1),
        "no_traction": run(model, circuit, 1, traction=False),
        "lateral_unpowered": run(model, circuit, 0, traction=False, lateral=True),
    }
    require(cases["forward"] == run(model, circuit, 1), "same-run replay differs")
    x = lambda name: cases[name]["travel_xyz_m"][0]
    require(x("forward") > .05 and x("reverse") < -.05, "drive did not reverse on the free 3-D chassis")
    require(abs(x("no_traction")) < .1 * min(x("forward"), -x("reverse")), "traction control did not isolate drive motion")
    require(abs(cases["lateral_unpowered"]["travel_xyz_m"][1]) > .015, "lateral control did not move in 3-D")
    require(all(c["ticks_with_contacts"] > TICKS//2 and c["final_up_dot"] > .8
                and c["settled_chassis_z_m"] < position[2] - .02 for c in cases.values()),
            "fixture did not settle and remain supported by the floor")
    samples = cases["forward"]["trace"]
    require(abs(samples[-1]["back_emf_v"]) > .05 and samples[-1]["current_a"] < max(s["current_a"] for s in samples) - .05,
            "speed feedback did not measurably reduce current")
    require(before == read_small(args.project, 65536), "the source manifest changed during validation")
    report = {"schema": "mechalab.cad-circuit-3d.v1", "engine": f"MuJoCo {mujoco.__version__}",
              "project_sha256": digest(before), "circuit_sha256": circuit_sha, "step_s": DT,
              "axle_bindings": bindings, "cases": cases, "exact_same_process_replay": True,
              "adjacent_cad_aabb_overlap": potential_interference,
              "scope": "Pinned CAD fixture and assumed box/cylinder inertia; synthetic series R-L motor circuit; adjacent self-collision and real hardware are not validated. No ROS nodes or hardware controls."}
    (args.output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps({name: value["travel_xyz_m"] for name,value in cases.items()}, indent=2))


if __name__ == "__main__":
    main()
