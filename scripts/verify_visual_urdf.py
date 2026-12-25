#!/usr/bin/env python3
"""Independent engineering check of a local MechaLab visual URDF export.

Compare exact saved canonical mesh data to OBJ vertices/indices, check matching
body links and colors, local resource-index layout, and the kinematic zero pose.
Not a ROS resource_retriever or RViz rendering test.
"""
import argparse
import hashlib
import json
import re
import struct
from pathlib import Path
import xml.etree.ElementTree as ET

from verify_kinematic_urdf import require, verify


def sha(data):
    return hashlib.sha256(data).hexdigest()


def f32(value):
    return struct.pack("<f", float(value))


def verify_bundle(project, folder, allow_physics=False):
    raw = project.read_bytes()
    doc = json.loads(raw)
    manifest = json.loads((folder / "visual-urdf.json").read_text())
    revision = sha(raw)
    package = "mechalab_visual_" + revision
    require(manifest["schema"] == "mechalab.visual-urdf.v1" and
            manifest["manifest_sha256"] == revision and manifest["package"] == package,
            "Wrong visual bundle revision")
    share = folder / "share" / package
    marker = folder / "share/ament_index/resource_index/packages" / package
    require(marker.is_file() and not marker.is_symlink() and marker.read_bytes() == b"",
            "Missing package resource index")
    urdf = share / "model.urdf"
    xml = urdf.read_bytes()
    require(sha(xml) == manifest["urdf_sha256"] and
            b"<!-- mechalab_manifest_sha256: " + revision.encode() + b" -->" in xml,
            "URDF checksum or revision mismatch")
    robot = ET.fromstring(xml)
    if not allow_physics:
        require(not robot.findall(".//collision") and not robot.findall(".//inertial"),
                "Display geometry must not be treated as collision or inertia")
        require("physics" not in manifest, "Expected display-only bundle")
    assets = {a["id"]: a for a in doc["geometry_assets"] + doc.get("generated_geometry_assets", [])}
    components = {c["id"]: c for c in doc["components"]}
    expected = {b["id"]: (b, components[b["component_id"]]) for b in doc["bodies"]
                if components[b["component_id"]].get("geometry_asset_id") is not None}
    instances = {i["body_id"]: i for i in manifest["instances"]}
    require(len(instances) == len(manifest["instances"]) and set(instances) == set(expected),
            "Missing or duplicate body instance")
    mesh_entries = {m["asset_id"]: m for m in manifest["meshes"]}
    require(len(mesh_entries) == len(manifest["meshes"]) and
            set(mesh_entries) == {c["geometry_asset_id"] for _, c in expected.values()},
            "Missing, duplicate or extra mesh asset")
    triangles = 0
    for asset_id, entry in mesh_entries.items():
        asset = assets[asset_id]
        digest = asset["mesh_sha256"]
        require(re.fullmatch(r"[0-9a-f]{64}", digest) and entry["canonical_sha256"] == digest,
                "Wrong canonical digest")
        source = Path(str(project) + ".assets") / "sha256" / digest[:2] / digest
        encoded = source.read_bytes()
        require(sha(encoded) == digest and encoded[:8] == b"MLMESH01", "Invalid canonical source")
        vertex_count, index_count = struct.unpack_from("<QQ", encoded, 8)
        require(vertex_count == asset["vertex_count"] == entry["vertex_count"] and
                index_count == asset["index_count"] == entry["index_count"] and
                len(encoded) == 24 + vertex_count * 12 + index_count * 4, "Mesh counts changed")
        filename = "meshes/mesh_" + asset_id.replace("-", "") + ".obj"
        require(entry["file"] == filename, "Unexpected mesh path")
        obj = share / filename
        require(obj.is_file() and not obj.is_symlink(), "Mesh file absent")
        data = obj.read_bytes()
        require(sha(data) == entry["obj_sha256"], "OBJ checksum mismatch")
        vertices, indices = [], []
        for line in data.decode("ascii").splitlines():
            tag, *values = line.split()
            require(len(values) == 3 and tag in ("v", "f"), "Unexpected OBJ record")
            if tag == "v":
                vertices.extend(f32(v) for v in values)
            else:
                indices.extend(int(v) - 1 for v in values)
        require(b"".join(vertices) == encoded[24:24 + 12 * vertex_count],
                "OBJ vertex bytes differ from canonical f32 values")
        require(struct.pack("<" + "I" * len(indices), *indices) == encoded[24 + 12 * vertex_count:],
                "OBJ face index data differ from canonical indices")
    links = {link.attrib["name"]: link for link in robot.findall("link")}
    visual_links = {name for name, link in links.items() if link.findall("visual")}
    require(visual_links == {"body_" + key.replace("-", "") for key in expected}, "Visual on wrong link")
    for body_id, (_, component) in expected.items():
        instance = instances[body_id]
        asset_id = component["geometry_asset_id"]
        name = "body_" + body_id.replace("-", "")
        require(instance["link"] == name and instance["component_id"] == component["id"]
                and instance["asset_id"] == asset_id, "Incorrect body/asset identity")
        filename = mesh_entries[asset_id]["file"]
        require(filename == instance["file"], "Wrong instance path")
        visuals = links[name].findall("visual")
        require(len(visuals) == 1, "Duplicate visual")
        visual = visuals[0]
        origin = visual.find("origin")
        require(origin.attrib == {"xyz": "0 0 0", "rpy": "0 0 0"}, "Body-local origin changed")
        mesh = visual.find("geometry/mesh")
        require(mesh.attrib == {"filename": f"package://{package}/{filename}", "scale": "1 1 1"},
                "Wrong mesh URI or scale")
        rgba = (component.get("appearance") or {}).get("base_color_srgba", [.27, .61, .78, 1.])
        material = visual.find("material/color")
        require([f32(x) for x in material.attrib["rgba"].split()] == [f32(x) for x in rgba]
                == [f32(x) for x in instance["rgba"]], "Component color mismatch")
        triangles += mesh_entries[asset_id]["index_count"] // 3
    verify(project, urdf)
    print(f"Verified {len(instances)} body visuals, {len(mesh_entries)} unique meshes, {triangles} instance triangles; all vertex and index bytes match.")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("project", type=Path)
    cli.add_argument("bundle", type=Path)
    args = cli.parse_args()
    try:
        verify_bundle(args.project, args.bundle)
    except (ValueError, OSError, KeyError, TypeError, ET.ParseError, struct.error) as error:
        cli.exit(2, f"Visual URDF check: {error}\n")
