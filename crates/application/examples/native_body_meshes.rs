//! Export verified, body-local saved CAD meshes for the optional local ROS view.
use mecha_application::sketch_placement::resolve_rigid_component_transform;
use mecha_geometry::canonical_mesh::{MeshDecodeLimits, decode_canonical_mesh};
use serde_json::json;
use std::{
    collections::{BTreeSet, HashMap},
    fs,
    io::Write,
    path::PathBuf,
};

const LIMITS: MeshDecodeLimits = MeshDecodeLimits {
    vertices: 100_000,
    indices: 300_000,
};
const TOTAL_INDEX_LIMIT: usize = 600_000;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = std::env::args_os().skip(1).collect::<Vec<_>>();
    let [saved, output] = args.as_slice() else {
        return Err("usage: native_body_meshes PROJECT.json NEW_OUTPUT_DIR".into());
    };
    let (path, output) = (PathBuf::from(saved), PathBuf::from(output));
    let (doc, revision) = mecha_project::load_project_with_fingerprint(&path)?;
    if doc.bodies.is_empty() || doc.bodies.len() > 24 {
        return Err("the native visual path supports 1–24 rigid bodies".into());
    }
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let mut bindings = Vec::new();
    for body in &doc.bodies {
        let c = components
            .get(&body.component_id)
            .ok_or("missing body component")?;
        resolve_rigid_component_transform(&doc, c.id)?;
        match c.geometry_asset_id {
            Some(key) => bindings.push((body, *c, key)),
            None if body.grounded => (),
            None => {
                return Err(format!(
                    "moving body {:?} has no direct saved visual mesh",
                    body.name
                )
                .into());
            }
        }
    }
    if bindings.is_empty() {
        return Err("no body has a saved mesh".into());
    }
    let ids: Vec<_> = bindings
        .iter()
        .map(|(_, _, id)| *id)
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let snapshots =
        mecha_project::load_selected_mesh_snapshot(&path, &revision, &ids, 12 * 1024 * 1024)?;
    let mut files = HashMap::new();
    let mut index_count = 0;
    for (id, snapshot) in ids.into_iter().zip(snapshots) {
        let mesh = decode_canonical_mesh(&snapshot.object.bytes, LIMITS)?;
        if mesh.positions_m.len() as u64 != snapshot.vertex_count
            || mesh.indices.len() as u64 != snapshot.index_count
        {
            return Err("saved mesh metadata does not match its verified geometry".into());
        }
        index_count += mesh.indices.len();
        if index_count > TOTAL_INDEX_LIMIT {
            return Err("saved visual scene exceeds the triangle budget".into());
        }
        let mut obj = Vec::new();
        for [x, y, z] in mesh.positions_m {
            writeln!(&mut obj, "v {x} {y} {z}")?;
        }
        for face in mesh.indices.chunks_exact(3) {
            writeln!(
                &mut obj,
                "f {} {} {}",
                face[0] + 1,
                face[1] + 1,
                face[2] + 1
            )?;
        }
        files.insert(id, (format!("mesh_{}.obj", id.simple()), obj));
    }
    fs::create_dir(&output)?;
    for (name, bytes) in files.values() {
        fs::write(output.join(name), bytes)?;
    }
    let markers: Vec<_> = bindings
        .into_iter()
        .map(|(body, c, id)| {
            let (name, obj) = &files[&id];
            json!({
                "body_id": body.id,
                "component_id": c.id,
                "name": body.name,
                "frame": format!("mechalab_body_{}", body.id.simple()),
                "file": name,
                "sha256": mecha_project::sha256_hex(obj),
                "rgba": c.appearance.map_or([0.27, 0.61, 0.78, 1.0], |a| a.base_color_srgba),
            })
        })
        .collect();
    fs::write(
        output.join("visuals.json"),
        serde_json::to_vec_pretty(&json!({
            "schema": "mechalab.native-visuals.v1",
            "manifest_sha256": revision,
            "meshes": markers,
        }))?,
    )?;
    println!("Exported {} body-local CAD mesh instances.", markers.len());
    Ok(())
}
