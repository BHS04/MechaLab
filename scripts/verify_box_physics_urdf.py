#!/usr/bin/env python3
"""Independent proof of explicit saved box collision and COM inertia export.

Checks actual canonical mesh extrema, separate saved mass settings, link IDs,
URDF box/COM/inertia and positive moments. Not an external solver equivalence
test or a physical calibration.
"""
import argparse
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from verify_visual_urdf import sha, require, verify_bundle


def close(a, b):
    return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12)


def vector(actual, expected):
    return len(actual) == len(expected) and all(close(a, b) for a, b in zip(actual, expected))


def verify_physics(project, settings_path, folder):
    verify_bundle(project, folder, allow_physics=True)
    doc = json.loads(project.read_bytes())
    settings = json.loads(settings_path.read_bytes())
    manifest = json.loads((folder / "visual-urdf.json").read_bytes())
    physics = manifest["physics"]
    expected_settings = {k: v for k, v in settings.items() if v is not None}
    mass_by_id = {b["body_id"]: b for b in settings["bodies"]}
    expected_settings["bodies"] = [mass_by_id[b["id"]] for b in doc["bodies"]]
    canonical_json = physics["settings_json"]
    digest = sha(canonical_json.encode())
    require(json.loads(canonical_json) == physics["settings"] and physics["settings_sha256"] == digest,
            "Settings binding digest mismatch")
    require(settings["version"] == 1 and physics["model"] == "native_uniform_box_proxy_v1"
            and physics["settings"] == expected_settings and physics["external_solver_equivalence"] is False
            and settings["source_sha256"] == sha(project.read_bytes()), "Incorrect settings binding")
    masses = {entry["body_id"]: entry["mass_kg"] for entry in settings["bodies"]}
    require(len(masses) == len(settings["bodies"]) and set(masses) == {b["id"] for b in doc["bodies"]}, "Mass table identity mismatch")
    urdf = folder / "share" / manifest["package"] / "model.urdf"
    require(f"<!-- mechalab_physics_settings_sha256: {digest} -->".encode() in urdf.read_bytes(),
            "URDF settings marker mismatch")
    links = {link.attrib["name"]: link for link in ET.parse(urdf).getroot().findall("link")}
    components = {c["id"]: c for c in doc["components"]}
    assets = {a["id"]: a for a in doc["geometry_assets"] + doc.get("generated_geometry_assets", [])}
    expected_collision = set()
    expected_inertial = set()
    entries = {b["body_id"]: b for b in physics["bodies"]}
    count = 0
    for body in doc["bodies"]:
        body_id = body["id"]
        component = components[body["component_id"]]
        link_name = "body_" + body_id.replace("-", "")
        link = links[link_name]
        mass = masses[body_id]
        require((mass is None) == body["grounded"], "Grounding mismatch")
        if component.get("geometry_asset_id") is None:
            require(body["grounded"] and not link.findall("collision") and not link.findall("inertial"), "Meshless body has physics")
            continue
        expected_collision.add(link_name)
        asset = assets[component["geometry_asset_id"]]
        digest = asset["mesh_sha256"]
        data = (Path(str(project) + ".assets") / "sha256" / digest[:2] / digest).read_bytes()
        vertices = [v for v in struct.iter_unpack("<fff", data[24:24+asset["vertex_count"]*12])]
        lo = [min(v[i] for v in vertices) for i in range(3)]
        hi = [max(v[i] for v in vertices) for i in range(3)]
        center = [(a+b)/2 for a,b in zip(lo,hi)]
        size = [b-a for a,b in zip(lo,hi)]
        entry = entries[body_id]
        require(vector(entry["center_m"], center) and vector(entry["size_m"],size), "Wrong manifest bounds")
        coll = link.findall("collision")
        require(len(coll) == 1, "Missing/duplicate collision")
        require(vector(list(map(float,coll[0].find("origin").attrib["xyz"].split())),center)
                and coll[0].find("origin").attrib["rpy"] == "0 0 0", "Wrong local collision origin")
        require(vector(list(map(float,coll[0].find("geometry/box").attrib["size"].split())),size), "Wrong collision dimensions")
        inertials = link.findall("inertial")
        if mass is None:
            require(not inertials and entry["inertial"] is None, "Grounded body has dynamic inertia")
            continue
        expected_inertial.add(link_name)
        require(len(inertials) == 1 and .025 <= mass <= 250, "Missing/invalid moving mass")
        inertial = inertials[0]
        origin = inertial.find("origin")
        require(vector(list(map(float,origin.attrib["xyz"].split())),center) and origin.attrib["rpy"]=="0 0 0", "Wrong center of mass")
        require(close(float(inertial.find("mass").attrib["value"]),mass), "Wrong exported mass")
        sx,sy,sz = size
        moments = [mass*(sy*sy+sz*sz)/12,mass*(sx*sx+sz*sz)/12,mass*(sx*sx+sy*sy)/12]
        tensor = inertial.find("inertia").attrib
        require(vector([float(tensor[k]) for k in ("ixx","iyy","izz")],moments)
                and all(float(tensor[k]) == 0 for k in ("ixy","ixz","iyz"))
                and all(v > 0 for v in moments), "Wrong uniform-box COM inertia")
        record = entry["inertial"]
        require(close(record["mass_kg"],mass) and vector(record["center_m"],center)
                and vector(record["inertia_diag_kg_m2"],moments), "Inconsistent inertial manifest")
        count += 1
    require({n for n,l in links.items() if l.findall("collision")} == expected_collision
            and {n for n,l in links.items() if l.findall("inertial")} == expected_inertial
            and len(entries) == len(expected_collision) == len(physics["bodies"]), "Extra or missing physics")
    print(f"Verified {len(expected_collision)} exact native box bounds and {count} moving-body mass/COM/inertia records.")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("project",type=Path)
    cli.add_argument("settings",type=Path)
    cli.add_argument("bundle",type=Path)
    a = cli.parse_args()
    try:
        verify_physics(a.project,a.settings,a.bundle)
    except (ValueError, OSError, KeyError, TypeError, ET.ParseError, struct.error) as error:
        cli.exit(2, f"Physics URDF check: {error}\n")
