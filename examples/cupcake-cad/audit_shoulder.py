"""Regenerate a simulation-only profile from the pinned CupCake FreeCAD generator."""
import hashlib
import json
import math
import runpy
import sys
from pathlib import Path

import FreeCAD as App

SOURCE_COMMIT = "42d131e3a05d25b23fd12513682059561c4d0f73"
SOURCE_SHA256 = "7f3ea5c9d1b2a32fda44cf7ba1c840e597e988115ede81302a1dc0fa388aceba"


def audit(source: Path) -> dict:
    if hashlib.sha256(source.read_bytes()).hexdigest() != SOURCE_SHA256:
        raise ValueError("Not the pinned CupCake CAD generator; review geometry before rebinding.")
    cad = runpy.run_path(str(source))
    fixed = {"body": cad["build_body_and_fixed_head"](), "base": cad["build_reverse_t_leg"]()}
    z = cad["LEG_BASE_H"] + cad["LEG_STEM_H"] + 2 + cad["TORSO_H"] - 14
    body_gap, base_bound = math.inf, math.inf
    minima = dict.fromkeys(fixed, math.inf)
    dynamics = []
    for side, sign in (("LEFT", -1), ("RIGHT", 1)):
        original = cad["build_movable_arm"](side)
        for shape in [original, *fixed.values()]:
            if not shape.isValid() or len(shape.Solids) != 1 or shape.Volume <= 0:
                raise ValueError("Invalid or missing nominal solid")
        solid = original.Solids[0]
        bounds = solid.BoundBox
        center = solid.CenterOfMass
        radius_mm = math.hypot(max(abs(bounds.YMin), abs(bounds.YMax)),
                               max(abs(bounds.ZMin-z), abs(bounds.ZMax-z)))
        # Spin around X preserves X; a YZ corner bounds every point's orbit.
        body_gap = min(body_gap, bounds.XMin - fixed["body"].BoundBox.XMax if sign > 0
                       else fixed["body"].BoundBox.XMin - bounds.XMax)
        base_bound = min(base_bound, z - radius_mm - fixed["base"].BoundBox.ZMax)
        if not math.isclose(center.y, 0., abs_tol=1e-8):
            raise ValueError("Model expects the centroid to hang directly below the X axis")
        lever = z - center.z
        inertia_per_mass = solid.MatrixOfInertia.A11 / solid.Volume + lever**2
        dynamics.append((lever/1000., inertia_per_mass/1e6))
        for deg in range(-65, 66):
            posed = original.copy()
            posed.rotate(App.Vector(sign * cad["TORSO_W"]/2, 0, z), App.Vector(sign, 0, 0), deg)
            for name, obstacle in fixed.items():
                gap = posed.distToShape(obstacle)[0]
                if gap <= 1e-6:
                    raise ValueError(f"Contact at {side} {deg}° with {name}; profile not clear")
                minima[name] = min(minima[name], gap)
    if not all(math.isclose(a, b, rel_tol=1e-9) for a, b in zip(*dynamics)):
        raise ValueError("Shoulders differ; cannot share one symmetric dynamics profile")
    # Round bounds down at 0.001 mm and leave a small numerical margin.
    bound = lambda v: math.floor((v - 1e-6) * 1000) / 1000
    if min(body_gap, base_bound) < 0.001:
        raise ValueError("Insufficient bounding-plane separation")
    return {
        "source_commit": SOURCE_COMMIT,
        "source_sha256": SOURCE_SHA256,
        "pivot_z_mm": z,
        "com_lever_m": round(dynamics[0][0], 12),
        "inertia_per_kg_m2": round(dynamics[0][1], 12),
        "body_bound_mm": bound(body_gap),
        "base_bound_mm": bound(base_bound),
        "body_sample_min_mm": round(minima["body"], 6),
        "base_sample_min_mm": round(minima["base"], 6),
        "poses_checked": 262,
    }


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("Usage: audit_shoulder.py PATH_TO_cupcake_robot_cad.py OUTPUT.json")
    result = audit(Path(sys.argv[1]))
    Path(sys.argv[2]).write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
