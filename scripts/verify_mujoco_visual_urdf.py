#!/usr/bin/env python3
"""Load verified MechaLab box-physics URDF visuals in pinned MuJoCo.

Resolve only the checksum-verified exported OBJ bytes, not arbitrary paths.
Compare actual compiled local triangle surfaces, colors and contact masks.
This is a headless geometry check, not a rendered screenshot or ROS test.
"""
import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from verify_box_physics_urdf import verify_physics
from verify_visual_urdf import require, sha


def verify(project, settings, bundle):
    import mujoco
    import numpy as np

    require(mujoco.__version__ == "3.3.7", "Use the pinned MuJoCo 3.3.7 runtime")
    verify_physics(project, settings, bundle)
    manifest = json.loads((bundle / "visual-urdf.json").read_bytes())
    package = manifest["package"]
    directory = bundle / "share" / package
    xml = (directory / "model.urdf").read_bytes()
    require(sha(xml) == manifest["urdf_sha256"], "URDF changed after verification")
    robot = ET.fromstring(xml)
    entries = {e["file"]: e for e in manifest["meshes"]}
    assets, surfaces = {}, {}
    for file, entry in entries.items():
        data = (directory / file).read_bytes()
        require(sha(data) == entry["obj_sha256"], "OBJ changed after verification")
        filename = Path(file).name
        require(filename not in assets, "Duplicate local mesh filename")
        assets[filename] = data
        vertices, faces = [], []
        for line in data.decode("ascii").splitlines():
            tag, *values = line.split()
            if tag == "v":
                vertices.append([float(v) for v in values])
            else:
                faces.append([int(v)-1 for v in values])
        surfaces[file] = np.asarray(vertices)[np.asarray(faces)]
    for mesh in robot.findall(".//visual/geometry/mesh"):
        uri = mesh.attrib["filename"]
        prefix = f"package://{package}/"
        require(uri.startswith(prefix) and uri[len(prefix):] in entries, "Unverified visual URI")
        mesh.set("filename", Path(uri[len(prefix):]).name)
    require(robot.find("mujoco") is None, "Unexpected MuJoCo extension")
    ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler",
                  {"fusestatic": "false", "discardvisual": "false", "strippath": "false"})
    model = mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"), assets)
    require(model.nmesh == len(assets), "Visual assets were missing or duplicated by import")

    def rotation(q):
        result = np.empty(9)
        mujoco.mju_quat2Mat(result, np.asarray(q, dtype=float))
        return result.reshape(3, 3)

    def surface_keys(triangles):
        # MuJoCo recenters/reorients mesh vertices and may reorder indices.
        # Compare unordered triangles at 0.1 micrometer resolution rather than
        # assuming the engine's internal vertex order or principal axes.
        rounded = np.rint(triangles / 1e-7).astype(np.int64)
        return sorted(tuple(sorted(tuple(int(v) for v in point) for point in triangle))
                      for triangle in rounded)

    physics_geoms = set()
    for entry in manifest["physics"]["bodies"]:
        body = model.body("body_" + entry["body_id"].replace("-", "")).id
        boxes = [int(i) for i in np.flatnonzero(model.geom_bodyid == body)
                 if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX]
        require(len(boxes) == 1, "Physics box missing after visual import")
        geom = boxes[0]
        physics_geoms.add(geom)
        require(np.allclose(model.geom_size[geom]*2, entry["size_m"], atol=1e-11, rtol=1e-7)
                and np.allclose(model.geom_pos[geom], entry["center_m"], atol=1e-11, rtol=1e-7)
                and model.geom_contype[geom] != 0 and model.geom_conaffinity[geom] != 0,
                "Visual import changed the box collision")
        inertial = entry["inertial"]
        if inertial is not None:
            r = rotation(model.body_iquat[body])
            tensor = r @ np.diag(model.body_inertia[body]) @ r.T
            require(np.isclose(model.body_mass[body], inertial["mass_kg"], rtol=1e-7, atol=1e-11)
                    and np.allclose(model.body_ipos[body], inertial["center_m"], rtol=1e-7, atol=1e-11)
                    and np.allclose(tensor, np.diag(inertial["inertia_diag_kg_m2"]), rtol=1e-7, atol=1e-11),
                    "Visual import altered the moving-body mass properties")
    used_geoms = set()
    mesh_by_file = {}
    count = 0
    for instance in manifest["instances"]:
        body = model.body(instance["link"]).id
        visual_ids = [int(i) for i in np.flatnonzero(model.geom_bodyid == body)
                      if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH]
        require(len(visual_ids) == 1, "Body missing its unique imported visual")
        geom = visual_ids[0]
        used_geoms.add(geom)
        require(model.geom_contype[geom] == model.geom_conaffinity[geom] == 0,
                "Display mesh unexpectedly participates in collision")
        require(np.allclose(model.geom_rgba[geom], instance["rgba"], rtol=0, atol=1e-7),
                "Imported per-instance color differs")
        asset = model.geom_dataid[geom]
        require(mesh_by_file.setdefault(instance["file"], asset) == asset, "Shared visual mesh duplicated")
        va, vn = model.mesh_vertadr[asset], model.mesh_vertnum[asset]
        fa, fn = model.mesh_faceadr[asset], model.mesh_facenum[asset]
        local = model.mesh_vert[va:va+vn].astype(float) @ rotation(model.geom_quat[geom]).T + model.geom_pos[geom]
        triangles = local[model.mesh_face[fa:fa+fn]]
        require(surface_keys(triangles) == surface_keys(surfaces[instance["file"]]),
                "Imported visual triangle surfaces differ in the authored body frame")
        count += len(triangles)
    require(used_geoms == {i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH},
            "Unexpected external mesh geometry")
    require(len(set(mesh_by_file.values())) == len(entries), "Distinct source meshes aliased")
    require(used_geoms | physics_geoms == set(range(model.ngeom)), "Unexpected imported geometry")
    print(f"MuJoCo {mujoco.__version__}: {len(used_geoms)} visual instances, {model.nmesh} distinct assets, "
          f"{count} body-local triangles and matching colors; all visuals non-colliding.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", type=Path)
    parser.add_argument("settings", type=Path)
    parser.add_argument("bundle", type=Path)
    args = parser.parse_args()
    try:
        verify(args.project, args.settings, args.bundle)
    except (ImportError, ValueError, OSError, KeyError, TypeError, ET.ParseError) as error:
        parser.exit(2, f"MuJoCo visual check: {error}\n")
