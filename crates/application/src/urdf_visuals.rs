//! Read-only visual URDF export from an exact saved CAD revision.
//! Body-local display triangles only: no collision shape, inertia, controller,
//! hardware command, or claim of physical mesh accuracy.
use crate::urdf_export::{UrdfMotionLimits, export_kinematic_urdf};
use mecha_domain::ProjectDocument;
use mecha_geometry::canonical_mesh::{MeshDecodeLimits, decode_canonical_mesh};
use serde_json::json;
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    fmt::Write as _,
    fs,
    io::Write,
    path::{Path, PathBuf},
};
use uuid::Uuid;

const LIMITS: MeshDecodeLimits = MeshDecodeLimits {
    vertices: 100_000,
    indices: 300_000,
};
const TOTAL_INDEX_LIMIT: usize = 600_000;
const BYTE_LIMIT: u64 = 12 * 1024 * 1024;

struct MeshFile {
    name: String,
    bytes: Vec<u8>,
    source_sha256: String,
    vertices: usize,
    indices: usize,
}

/// A reviewed snapshot. Mesh files are private until the caller selects a
/// fresh output directory. The local ament resource index is data only.
pub struct VisualUrdfBundle {
    revision: String,
    package: String,
    pub body_count: usize,
    pub visual_count: usize,
    pub unique_mesh_count: usize,
    pub triangle_count: usize,
    pub collision_count: usize,
    pub inertial_count: usize,
    xml: String,
    manifest: Vec<u8>,
    meshes: BTreeMap<Uuid, MeshFile>,
}

fn mesh_file(id: Uuid, snapshot: mecha_project::VerifiedMeshSnapshot) -> Result<MeshFile, String> {
    let mesh = decode_canonical_mesh(&snapshot.object.bytes, LIMITS).map_err(|e| e.to_string())?;
    if mesh.positions_m.len() as u64 != snapshot.vertex_count
        || mesh.indices.len() as u64 != snapshot.index_count
    {
        return Err("Saved mesh metadata disagrees with decoded geometry.".into());
    }
    let mut bytes = Vec::new();
    // Decimal f32 display round-trips each canonical vertex. No scaling,
    // simplification, recentering or application of the body's world pose.
    for [x, y, z] in &mesh.positions_m {
        writeln!(bytes, "v {x} {y} {z}").map_err(|e| e.to_string())?;
    }
    for face in mesh.indices.chunks_exact(3) {
        writeln!(bytes, "f {} {} {}", face[0] + 1, face[1] + 1, face[2] + 1)
            .map_err(|e| e.to_string())?;
    }
    Ok(MeshFile {
        name: format!("mesh_{}.obj", id.simple()),
        bytes,
        source_sha256: snapshot.object.sha256,
        vertices: mesh.positions_m.len(),
        indices: mesh.indices.len(),
    })
}

/// Direct body-component meshes only. A meshless grounded datum is valid,
/// but a moving body without direct geometry is rejected. Child occurrences
/// under an assembly body are rejected, rather than silently omitted.
pub fn review_saved_visual_urdf(
    path: &Path,
    expected: Option<&ProjectDocument>,
    limits: UrdfMotionLimits,
) -> Result<VisualUrdfBundle, String> {
    let (doc, revision) =
        mecha_project::load_project_with_fingerprint(path).map_err(|e| e.to_string())?;
    if expected.is_some_and(|d| *d != doc) {
        return Err("Save or reopen the current CAD before visual export.".into());
    }
    let mut urdf = export_kinematic_urdf(&doc, limits)?;
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let children: BTreeSet<_> = doc
        .components
        .iter()
        .filter_map(|c| c.parent_component_id)
        .collect();
    let mut bindings = Vec::new();
    for body in &doc.bodies {
        let c = components
            .get(&body.component_id)
            .ok_or("Missing body component.")?;
        if children.contains(&c.id) {
            return Err(format!(
                "Body {:?} has nested occurrences; visual export requires direct body geometry.",
                body.name
            ));
        }
        match c.geometry_asset_id {
            Some(id) => bindings.push((body, *c, id)),
            None if body.grounded => (),
            None => {
                return Err(format!(
                    "Moving body {:?} needs direct saved visual geometry.",
                    body.name
                ));
            }
        }
    }
    if bindings.is_empty() {
        return Err("No body has direct saved visual geometry.".into());
    }
    let ids: Vec<_> = bindings
        .iter()
        .map(|(_, _, id)| *id)
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let snapshots = mecha_project::load_selected_mesh_snapshot(path, &revision, &ids, BYTE_LIMIT)
        .map_err(|e| e.to_string())?;
    let mut meshes = BTreeMap::new();
    let mut total = 0usize;
    for (id, snapshot) in ids.into_iter().zip(snapshots) {
        let mesh = mesh_file(id, snapshot)?;
        total = total
            .checked_add(mesh.indices)
            .filter(|n| *n <= TOTAL_INDEX_LIMIT)
            .ok_or("Visual export exceeds the total triangle budget.")?;
        meshes.insert(id, mesh);
    }
    // Full digest prevents a relocated older revision from resolving to
    // another revision's mesh directory in the same ROS environment.
    let package = format!("mechalab_visual_{revision}");
    let mut instances = Vec::new();
    let mut rendered_indices = 0usize;
    for (body, component, id) in bindings {
        let mesh = &meshes[&id];
        rendered_indices = rendered_indices
            .checked_add(mesh.indices)
            .filter(|n| *n <= TOTAL_INDEX_LIMIT)
            .ok_or("Visual instance triangle budget exceeded.")?;
        let rgba = component
            .appearance
            .map_or([0.27, 0.61, 0.78, 1.0], |a| a.base_color_srgba);
        let [r, g, b, a] = rgba;
        let frame = format!("body_{}", body.id.simple());
        let uri = format!("package://{package}/meshes/{}", mesh.name);
        let target = format!("  <link name=\"{frame}\"/>");
        let mut replacement = String::new();
        writeln!(&mut replacement,
            "  <link name=\"{frame}\">\n    <visual>\n      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n      <geometry><mesh filename=\"{uri}\" scale=\"1 1 1\"/></geometry>\n      <material name=\"material_{}\"><color rgba=\"{r} {g} {b} {a}\"/></material>\n    </visual>\n  </link>",
            body.id.simple()).unwrap();
        if urdf.xml.matches(&target).count() != 1 {
            return Err("Exported body link is missing or duplicated.".into());
        }
        urdf.xml = urdf.xml.replacen(&target, replacement.trim_end(), 1);
        instances.push(json!({
            "body_id": body.id, "component_id": component.id, "asset_id": id,
            "link": frame, "file": format!("meshes/{}", mesh.name), "rgba": rgba,
        }));
    }
    let old_comment = "<!-- MechaLab kinematic-only export. No geometry, inertia, collision or controller data. Effort and velocity are caller-supplied; not hardware ratings. -->";
    if urdf.xml.matches(old_comment).count() != 1 {
        return Err("Unexpected kinematic export header.".into());
    }
    urdf.xml = urdf.xml.replacen(old_comment,
        &format!("<!-- mechalab_manifest_sha256: {revision} -->\n<!-- MechaLab visual kinematic export. Display geometry only; no collision, inertia or controller data. -->"), 1);
    let entries: Vec<_> = meshes.iter().map(|(id, mesh)| json!({
        "asset_id": id, "file": format!("meshes/{}", mesh.name),
        "canonical_sha256": mesh.source_sha256, "obj_sha256": mecha_project::sha256_hex(&mesh.bytes),
        "vertex_count": mesh.vertices, "index_count": mesh.indices,
    })).collect();
    let manifest = serde_json::to_vec_pretty(&json!({
        "schema": "mechalab.visual-urdf.v1", "manifest_sha256": revision,
        "package": package, "urdf_sha256": mecha_project::sha256_hex(urdf.xml.as_bytes()),
        "meshes": entries, "instances": instances,
    }))
    .map_err(|e| e.to_string())?;
    Ok(VisualUrdfBundle {
        revision,
        package,
        body_count: urdf.body_count,
        visual_count: instances.len(),
        unique_mesh_count: meshes.len(),
        triangle_count: rendered_indices / 3,
        collision_count: 0,
        inertial_count: 0,
        xml: urdf.xml,
        manifest,
        meshes,
    })
}

/// Optional physics export, deliberately limited to the native box-proxy
/// collision mode and a revision-bound, explicitly saved mass table.
/// Full mesh contact, friction/floor/gravity, controller and solver behavior
/// are not translated into URDF. Grounded links have collision if available
/// but no dynamic inertia. The exported moving mass is a simulation assumption.
#[cfg(feature = "physics-3d")]
pub fn review_saved_box_physics_urdf(
    path: &Path,
    expected: Option<&ProjectDocument>,
    limits: UrdfMotionLimits,
    settings: &crate::native_assembly::AssemblySettings,
) -> Result<VisualUrdfBundle, String> {
    use crate::native_assembly::{CollisionMode, read_saved};
    let mut bundle = review_saved_visual_urdf(path, expected, limits)?;
    let original = read_saved(path, expected, 1.0)?;
    if original.saved_sha256.as_deref() != Some(bundle.revision.as_str()) {
        return Err("Saved CAD changed during physics export.".into());
    }
    let snapshot = settings.apply_to(&original)?;
    if snapshot.collision_mode() != CollisionMode::Boxes {
        return Err("Physics URDF export currently supports saved box-proxy settings only.".into());
    }
    let canonical = crate::native_assembly::AssemblySettings::from_snapshot(
        &snapshot,
        settings.floor,
        settings.friction,
    )?;
    let settings_json = canonical.binding_json()?;
    let settings_sha256 = mecha_project::sha256_hex(settings_json.as_bytes());
    let world = snapshot.start(settings.floor, settings.friction)?;
    let mut entries = Vec::new();
    for (index, body) in snapshot.bodies.iter().enumerate() {
        let id = body.id.ok_or("Missing saved body identity.")?;
        let Some(bounds) = body.input.collider else {
            if body.input.mass_kg.is_some() {
                return Err("A moving body requires a collision box.".into());
            }
            continue;
        };
        let [x, y, z] = bounds.center_m;
        let [sx, sy, sz] = bounds.half_m.map(|h| h * 2.);
        let mut addition = String::new();
        writeln!(&mut addition,
            "    <collision>\n      <origin xyz=\"{x:.17e} {y:.17e} {z:.17e}\" rpy=\"0 0 0\"/>\n      <geometry><box size=\"{sx:.17e} {sy:.17e} {sz:.17e}\"/></geometry>\n    </collision>").unwrap();
        let mut mass_record = None;
        if let Some(requested_mass) = body.input.mass_kg {
            let (mass, center, inertia) = world
                .local_mass_properties(index)
                .ok_or("Missing Rapier moving mass properties.")?;
            // A uniform axis-aligned box has diagonal COM inertia. Verify
            // this physical assumption against the actual native collider
            // properties rather than silently fabricating an inertia tensor.
            let expected_diag = [
                mass * (sy * sy + sz * sz) / 12.,
                mass * (sx * sx + sz * sz) / 12.,
                mass * (sx * sx + sy * sy) / 12.,
            ];
            let close = |a: f64, b: f64| {
                a.is_finite()
                    && b.is_finite()
                    && (a - b).abs() <= 1e-12 + 1e-9 * a.abs().max(b.abs())
            };
            if !close(mass, requested_mass)
                || !center
                    .iter()
                    .zip(bounds.center_m)
                    .all(|(&a, b)| close(a, b))
                || (0..3).any(|i| {
                    expected_diag[i] <= 0.
                        || (0..3).any(|j| {
                            !close(inertia[i][j], if i == j { expected_diag[i] } else { 0. })
                        })
                })
            {
                return Err(format!(
                    "Native mass properties for {:?} do not match a uniform collision box.",
                    body.name
                ));
            }
            let [cx, cy, cz] = center;
            let [ixx, iyy, izz] = expected_diag;
            writeln!(&mut addition,
                "    <inertial>\n      <origin xyz=\"{cx:.17e} {cy:.17e} {cz:.17e}\" rpy=\"0 0 0\"/>\n      <mass value=\"{mass:.17e}\"/>\n      <inertia ixx=\"{ixx:.17e}\" ixy=\"0\" ixz=\"0\" iyy=\"{iyy:.17e}\" iyz=\"0\" izz=\"{izz:.17e}\"/>\n    </inertial>").unwrap();
            mass_record = Some(
                json!({"mass_kg": mass, "center_m": center, "inertia_diag_kg_m2": expected_diag}),
            );
            bundle.inertial_count += 1;
        }
        let link_start = format!("  <link name=\"body_{}\">", id.simple());
        if bundle.xml.matches(&link_start).count() != 1 {
            return Err("Missing or repeated direct visual body link.".into());
        }
        bundle.xml = bundle.xml.replacen(
            &link_start,
            &format!("{link_start}\n{}", addition.trim_end()),
            1,
        );
        bundle.collision_count += 1;
        entries.push(json!({"body_id": id, "center_m": bounds.center_m, "size_m": [sx,sy,sz], "inertial": mass_record}));
    }
    if bundle.inertial_count == 0 {
        return Err("No moving body with a verified mass.".into());
    }
    bundle.xml = bundle.xml.replace(
        "MechaLab visual kinematic export. Display geometry only; no collision, inertia or controller data.",
        "MechaLab simulation-only box proxy export. Inertias follow explicit saved mass assumptions; no hardware ratings or controller data.",
    );
    let mut manifest: serde_json::Value =
        serde_json::from_slice(&bundle.manifest).map_err(|e| e.to_string())?;
    let revision_marker = format!("<!-- mechalab_manifest_sha256: {} -->", bundle.revision);
    if bundle.xml.matches(&revision_marker).count() != 1 {
        return Err("Missing visual URDF revision marker.".into());
    }
    bundle.xml = bundle.xml.replacen(
        &revision_marker,
        &format!("{revision_marker}\n<!-- mechalab_physics_settings_sha256: {settings_sha256} -->"),
        1,
    );
    manifest["urdf_sha256"] = json!(mecha_project::sha256_hex(bundle.xml.as_bytes()));
    manifest["physics"] = json!({"model": "native_uniform_box_proxy_v1", "settings": canonical, "settings_sha256": settings_sha256, "settings_json": settings_json,
        "bodies": entries, "external_solver_equivalence": false});
    bundle.manifest = serde_json::to_vec_pretty(&manifest).map_err(|e| e.to_string())?;
    Ok(bundle)
}

fn new_file(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let mut file = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)?;
    file.write_all(bytes)?;
    file.sync_all()
}

impl VisualUrdfBundle {
    pub fn revision(&self) -> &str {
        &self.revision
    }

    pub fn urdf_relative_path(&self) -> PathBuf {
        PathBuf::from("share")
            .join(&self.package)
            .join("model.urdf")
    }

    /// Never overwrite. Write completion manifest last; if I/O fails, a
    /// partial folder is explicitly not a valid bundle. No recursive deletion
    /// of anything the user may already own.
    pub fn write_new_directory(&self, source: &Path, output: &Path) -> Result<PathBuf, String> {
        let (_, revision) =
            mecha_project::load_project_with_fingerprint(source).map_err(|e| e.to_string())?;
        if revision != self.revision {
            return Err("Saved CAD changed after review; review the visual export again.".into());
        }
        fs::create_dir(output).map_err(|e| format!("Cannot create new export directory: {e}"))?;
        let write = || -> std::io::Result<PathBuf> {
            let share = output.join("share");
            let package = share.join(&self.package);
            let mesh_dir = package.join("meshes");
            fs::create_dir_all(&mesh_dir)?;
            for mesh in self.meshes.values() {
                new_file(&mesh_dir.join(&mesh.name), &mesh.bytes)?;
            }
            let urdf = package.join("model.urdf");
            new_file(&urdf, self.xml.as_bytes())?;
            let resource = share.join("ament_index/resource_index/packages");
            fs::create_dir_all(&resource)?;
            new_file(&resource.join(&self.package), b"")?;
            new_file(&output.join("visual-urdf.json"), &self.manifest)?;
            Ok(urdf)
        };
        write().map_err(|e| {
            format!("Visual export incomplete; use a fresh directory after resolving: {e}")
        })
    }
}
