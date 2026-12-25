#!/usr/bin/env python3
"""Compare actual independent integration of a reviewed passive bench pendulum.

The native stream must be generated without --exercise, with exact saved
box settings and no floor. Both solvers start at rest, advance 240 Hz with
gravity and no contacts or motors. A fine-step analytic RK4 reference is
computed from the independently verified exported mass, COM and inertia.
Unlike pose replay, neither integrator receives measured coordinates.
"""
import argparse
import json
import math
import io
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from verify_mujoco_urdf import load_urdf_binding, telemetry, require, values
from verify_box_physics_urdf import verify_physics


def run(project, settings, bundle, trace, max_error):
    import mujoco
    import numpy as np

    require(mujoco.__version__ == "3.3.7", "Use the pinned MuJoCo 3.3.7 runtime")
    verify_physics(project, settings, bundle)
    config = json.loads(settings.read_bytes())
    require(config["version"] == 1 and config["floor"] is False, "Expected passive box scene without floor")
    manifest = json.loads((bundle / "visual-urdf.json").read_bytes())
    urdf = bundle / "share" / manifest["package"] / "model.urdf"
    binding = load_urdf_binding(urdf)
    require(len(binding.body_ids) == 2 and len(binding.units) == 1, "Expected two-body pendulum")
    name, unit = next(iter(binding.units.items()))
    require(unit == "rad", "Expected a rotary joint")
    robot = ET.parse(urdf).getroot()
    joint = next(j for j in robot.findall("joint") if j.attrib["name"] == name)
    require(joint.attrib["type"] == "continuous", "Pendulum must be unlimited")
    inertial, = robot.findall(".//inertial")
    cx, cy, cz = values(inertial.find("origin"), "xyz")
    require(cx > 0 and abs(cy) < 1e-12 and abs(cz) < 1e-12, "Expected COM along horizontal positive X")
    mass = float(inertial.find("mass").attrib["value"])
    inertia = float(inertial.find("inertia").attrib["iyy"]) + mass * cx * cx
    acceleration = mass * 9.81 * cx / inertia

    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
    ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler",
                  {"fusestatic": "false", "discardvisual": "true"})
    model = mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"))
    data = mujoco.MjData(model)
    model.opt.timestep = 1 / 240
    model.opt.gravity[:] = [0., 0., -9.81]
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
    # The sole connected body pair has contact disabled in native Rapier.
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    mujoco.mj_forward(model, data)
    require(model.nq == model.nv == model.njnt == 1 and model.nu == 0
            and np.allclose(data.qpos, 0) and np.allclose(data.qvel, 0),
            "External scene is not an unpowered pendulum initially at rest")
    require(math.isclose(data.qM[0], inertia, rel_tol=1e-8)
            and math.isclose(-data.qfrc_bias[0] / inertia, acceleration, rel_tol=1e-8),
            "External zero-pose torque or pivot inertia differs from analytic model")

    def rk4(q, v, dt):
        def f(x):
            return acceleration * math.cos(x)
        k1, l1 = v, f(q)
        k2, l2 = v + dt*l1/2, f(q + dt*k1/2)
        k3, l3 = v + dt*l2/2, f(q + dt*k2/2)
        k4, l4 = v + dt*l3, f(q + dt*k3)
        return (q + dt*(k1+2*k2+2*k3+k4)/6,
                v + dt*(l1+2*l2+2*l3+l4)/6)

    def difference(a,b):
        return abs(math.atan2(math.sin(a-b), math.cos(a-b)))

    native_err, external_err, between, ref_drift = [], [], [], []
    q = v = q2 = v2 = 0.
    with trace.open("rb") as source:
        raw = source.read(3_310_000)
        require(not source.read(1), "Oversized passive trace")
    rows = raw.splitlines()
    engine = json.loads(rows[0]).get("engine") if rows else None
    require(engine in ("rapier3d-f64", "rapier3d-f64-articulated-passive-v1"), "Expected a passive engine profile")
    require(len(rows) == 101 and all(json.loads(row).get("active_contact_pairs") == 0
                                    for row in rows[1:]), "Passive trace contains contacts or missing samples")
    with io.BytesIO(raw) as source:
        for names, stamp, positions, _, _ in telemetry(source, require_body_poses=True, urdf_binding=binding):
            require(names == [name], "Wrong measured joint identity")
            for _ in range(12):
                mujoco.mj_step(model, data)
            require(math.isclose(data.time, stamp / 1e9, abs_tol=1e-10),
                    "External integration time differs from measured timestamp")
            for _ in range(120):
                q, v = rk4(q,v,1/2400)
            for _ in range(240):
                q2, v2 = rk4(q2,v2,1/4800)
            native_err.append(difference(positions[0],q2))
            external_err.append(difference(float(data.qpos[0]),q2))
            between.append(difference(positions[0],float(data.qpos[0])))
            ref_drift.append(difference(q,q2))
    require(len(native_err) == 100 and max(ref_drift) < 1e-6, "Incomplete or unconverged reference")
    print(f"Passive independently integrated 100 samples ({engine}); RK4 refinement <= {max(ref_drift):.6g} rad.")
    print(f"0.5 s maximum error vs analytic: native {max(native_err[:10]):.6g}, "
          f"MuJoCo {max(external_err[:10]):.6g} rad.")
    print(f"5 s maximum error vs analytic: native {max(native_err):.6g}, "
          f"MuJoCo {max(external_err):.6g} rad; inter-engine {max(between):.6g} rad.")
    require(max(native_err[:10]) <= max_error and max(external_err) <= max_error,
            "Short native motion or external analytic comparison out of tolerance")
    require(max(native_err) <= max_error and max(between) <= max_error,
            "Five-second native trajectory NOT qualified at requested tolerance")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", type=Path)
    parser.add_argument("settings", type=Path)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--max-error-rad", required=True, type=float)
    args = parser.parse_args()
    try:
        require(math.isfinite(args.max_error_rad) and args.max_error_rad > 0, "Positive finite tolerance required")
        run(args.project,args.settings,args.bundle,args.trace,args.max_error_rad)
    except (ImportError, ValueError, OSError, KeyError, TypeError, ET.ParseError) as error:
        parser.exit(2, f"Passive dynamics audit: {error}\n")
