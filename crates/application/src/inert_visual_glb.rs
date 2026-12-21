//! Deterministic, bounded Binary glTF 2.0 visual preview for an inert chassis
//! and its wheels. This is not a robotics, collision, mechanism, or game export.
//!
//! The caller deliberately supplies only validated chassis/wheel visual meshes
//! and local component placements. This module neither loads project/sidecar
//! files nor exports controls, joints, tool attachments, animations, textures,
//! application paths or external URIs. All coordinates use SI meters.
//!
//! MechaLab right-handed Z-up -> glTF right-handed Y-up is the proper rotation
//! C = Rx(-π/2), so C[x,y,z] = [x,z,-y]. Geometry and local node translations
//! use C, local active xyzw rotations use C R C⁻¹, and nonuniform scale has
//! its Y/Z axes exchanged. Triangle winding and hierarchy are preserved.
//!
//! Reference: Khronos glTF 2.0, coordinate convention, accessors, and GLB
//! sections: <https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html>.

use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use uuid::Uuid;

const MAX_COMPONENTS: usize = 512;
const MAX_MESHES: usize = 128;
const MAX_VERTICES: usize = 250_000;
const MAX_TRIANGLES: usize = 500_000;
const MAX_HIERARCHY_DEPTH: usize = 64;
const MAX_NAME_BYTES: usize = 256;
const MAX_GLTF_BYTES: usize = 16 * 1024 * 1024;
const QUATERNION_NORM_TOLERANCE: f64 = 1e-3;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum InertVisualRole {
    Chassis,
    Wheel,
}

impl InertVisualRole {
    const fn label(self) -> &'static str {
        match self {
            Self::Chassis => "chassis",
            Self::Wheel => "wheel",
        }
    }
}

/// Indexed definition-local triangle list, positions in meters, CCW outward
/// winding. A mesh UUID may be reused by multiple visual occurrences.
#[derive(Clone, Copy, Debug)]
pub struct InertVisualMesh<'a> {
    pub mesh_id: Uuid,
    pub positions_m: &'a [[f32; 3]],
    pub triangle_indices: &'a [u32],
}

/// An active local-to-parent placement. Scale is strictly positive and applied
/// on source-local axes before rotation; rotation is a unit xyzw quaternion.
#[derive(Clone, Copy, Debug)]
pub struct InertVisualTransform {
    pub translation_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
    pub scale: [f64; 3],
}

impl Default for InertVisualTransform {
    fn default() -> Self {
        Self {
            translation_m: [0.0; 3],
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            scale: [1.0; 3],
        }
    }
}

/// Explicit visual occurrence, not the source application's full component.
/// Chassis nodes may be visual groups; wheels must reference a mesh and be
/// leaves. The entire input is one tree rooted at a chassis node.
#[derive(Clone, Copy, Debug)]
pub struct InertVisualComponent<'a> {
    pub component_id: Uuid,
    pub parent_id: Option<Uuid>,
    pub mesh_id: Option<Uuid>,
    pub name: &'a str,
    pub role: InertVisualRole,
    pub local: InertVisualTransform,
}

#[derive(Debug, Clone, Eq, PartialEq)]
pub enum InertGlbError {
    LimitExceeded(&'static str),
    InvalidId(&'static str, Uuid),
    DuplicateId(&'static str, Uuid),
    InvalidComponent(Uuid, &'static str),
    InvalidMesh(Uuid, &'static str),
    MissingParent { component: Uuid, parent: Uuid },
    MissingMesh { component: Uuid, mesh: Uuid },
    UnusedMesh(Uuid),
    InvalidPreview(&'static str),
    Encoding(&'static str),
}

impl fmt::Display for InertGlbError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::LimitExceeded(resource) => write!(f, "inert visual limit exceeded: {resource}"),
            Self::InvalidId(kind, id) => write!(f, "invalid inert visual {kind} ID {id}"),
            Self::DuplicateId(kind, id) => write!(f, "duplicate inert visual {kind} ID {id}"),
            Self::InvalidComponent(id, reason) => {
                write!(f, "invalid inert visual component {id}: {reason}")
            }
            Self::InvalidMesh(id, reason) => write!(f, "invalid inert visual mesh {id}: {reason}"),
            Self::MissingParent { component, parent } => {
                write!(
                    f,
                    "inert visual component {component} references missing parent {parent}"
                )
            }
            Self::MissingMesh { component, mesh } => {
                write!(
                    f,
                    "inert visual component {component} references missing mesh {mesh}"
                )
            }
            Self::UnusedMesh(id) => write!(f, "inert visual input includes unused mesh {id}"),
            Self::InvalidPreview(reason) => write!(f, "invalid inert preview: {reason}"),
            Self::Encoding(reason) => write!(f, "inert GLB encoding failed: {reason}"),
        }
    }
}

impl std::error::Error for InertGlbError {}

#[derive(Clone, Copy)]
struct GltfTransform {
    translation: [f32; 3],
    rotation: [f32; 4],
    scale: [f32; 3],
}

fn positive_zero(value: f32) -> f32 {
    if value == 0.0 { 0.0 } else { value }
}

fn convert_point([x, y, z]: [f32; 3]) -> [f32; 3] {
    [x, z, -y].map(positive_zero)
}

fn transform_to_gltf(component: &InertVisualComponent<'_>) -> Result<GltfTransform, InertGlbError> {
    let invalid = |reason| InertGlbError::InvalidComponent(component.component_id, reason);
    let [x, y, z] = component.local.translation_m;
    let translation = [x, z, -y].map(|v| positive_zero(v as f32));
    if translation.iter().any(|v| !v.is_finite()) {
        return Err(invalid(
            "translation must be finite and representable as f32",
        ));
    }
    let [sx, sy, sz] = component.local.scale;
    let scale = [sx, sz, sy].map(|v| v as f32);
    if scale.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(invalid(
            "scale must be finite, positive, and representable as f32",
        ));
    }
    let [qx, qy, qz, qw] = component.local.rotation_xyzw;
    let norm = qx.hypot(qy).hypot(qz).hypot(qw);
    if !norm.is_finite() || (norm - 1.0).abs() > QUATERNION_NORM_TOLERANCE {
        return Err(invalid("rotation must be a finite unit xyzw quaternion"));
    }

    // Quaternion conjugation by this proper basis rotation is equivalent to
    // rotating its vector part by C, leaving the scalar part unchanged.
    let mut rotation = [qx, qz, -qy, qw].map(|value| positive_zero((value / norm) as f32));
    // q and -q denote the same placement. Canonicalize their numeric sign for
    // repeatable output even if two callers choose opposite representatives.
    if [rotation[3], rotation[0], rotation[1], rotation[2]]
        .into_iter()
        .find(|value| *value != 0.0)
        .is_some_and(|value| value < 0.0)
    {
        rotation = rotation.map(|value| positive_zero(-value));
    }
    Ok(GltfTransform {
        translation,
        rotation,
        scale,
    })
}

#[derive(Clone, Copy)]
struct Bounds {
    min: [f32; 3],
    max: [f32; 3],
}

impl Bounds {
    fn of(mesh: &InertVisualMesh<'_>) -> Result<Self, InertGlbError> {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for point in mesh.positions_m.iter().copied().map(convert_point) {
            for axis in 0..3 {
                let value = point[axis];
                if !value.is_finite() {
                    return Err(InertGlbError::InvalidMesh(
                        mesh.mesh_id,
                        "non-finite position",
                    ));
                }
                min[axis] = min[axis].min(value);
                max[axis] = max[axis].max(value);
            }
        }
        Ok(Self { min, max })
    }
}

struct MeshLayout {
    bounds: Bounds,
    position_offset: usize,
    position_bytes: usize,
    index_offset: usize,
    index_bytes: usize,
    index_min: u32,
    index_max: u32,
}

fn validate_and_layout_meshes(
    meshes: &BTreeMap<Uuid, &InertVisualMesh<'_>>,
) -> Result<(Vec<MeshLayout>, usize), InertGlbError> {
    let mut layouts = Vec::with_capacity(meshes.len());
    let mut position_count = 0;
    let mut triangle_count = 0;
    let mut byte_offset = 0;
    for mesh in meshes.values() {
        let invalid = |reason| InertGlbError::InvalidMesh(mesh.mesh_id, reason);
        if mesh.positions_m.len() < 3 || mesh.triangle_indices.is_empty() {
            return Err(invalid(
                "mesh must contain positions and at least one triangle",
            ));
        }
        if !mesh.triangle_indices.len().is_multiple_of(3) {
            return Err(invalid(
                "triangle list index length must be a multiple of three",
            ));
        }
        position_count = checked_add(
            position_count,
            mesh.positions_m.len(),
            MAX_VERTICES,
            "vertices",
        )?;
        triangle_count = checked_add(
            triangle_count,
            mesh.triangle_indices.len() / 3,
            MAX_TRIANGLES,
            "triangles",
        )?;
        let bounds = Bounds::of(mesh)?;
        let mut index_min = u32::MAX;
        let mut index_max = 0;
        for &[a, b, c] in mesh.triangle_indices.as_chunks::<3>().0 {
            if [a, b, c]
                .iter()
                .any(|id| (*id as usize) >= mesh.positions_m.len())
            {
                return Err(invalid("triangle references a nonexistent position"));
            }
            if a == b || a == c || b == c {
                return Err(invalid("triangle reuses a corner index"));
            }
            let [u, v, w] = [a, b, c].map(|id| mesh.positions_m[id as usize].map(f64::from));
            let v = [v[0] - u[0], v[1] - u[1], v[2] - u[2]];
            let w = [w[0] - u[0], w[1] - u[1], w[2] - u[2]];
            let cross = [
                v[1] * w[2] - v[2] * w[1],
                v[2] * w[0] - v[0] * w[2],
                v[0] * w[1] - v[1] * w[0],
            ];
            if cross == [0.0; 3] {
                return Err(invalid("triangle has zero area"));
            }
            index_min = index_min.min(a.min(b).min(c));
            index_max = index_max.max(a.max(b).max(c));
        }
        // Counts were bounded above before multiplying; both streams already
        // align to four bytes even for an odd number of triangles.
        let position_bytes = mesh.positions_m.len() * 12;
        let index_bytes = mesh.triangle_indices.len() * 4;
        let index_offset =
            checked_add(byte_offset, position_bytes, MAX_GLTF_BYTES, "binary bytes")?;
        let end_offset = checked_add(index_offset, index_bytes, MAX_GLTF_BYTES, "binary bytes")?;
        layouts.push(MeshLayout {
            bounds,
            position_offset: byte_offset,
            position_bytes,
            index_offset,
            index_bytes,
            index_min,
            index_max,
        });
        byte_offset = end_offset;
    }
    Ok((layouts, byte_offset))
}

fn checked_add(
    a: usize,
    b: usize,
    ceiling: usize,
    what: &'static str,
) -> Result<usize, InertGlbError> {
    a.checked_add(b)
        .filter(|sum| *sum <= ceiling)
        .ok_or(InertGlbError::LimitExceeded(what))
}

fn unique_id_list<'a, T>(
    entries: &'a [T],
    kind: &'static str,
    id: impl Fn(&T) -> Uuid,
) -> Result<BTreeMap<Uuid, &'a T>, InertGlbError> {
    let mut collected = BTreeMap::new();
    for entry in entries {
        let key = id(entry);
        if key.is_nil() {
            return Err(InertGlbError::InvalidId(kind, key));
        }
        if collected.insert(key, entry).is_some() {
            return Err(InertGlbError::DuplicateId(kind, key));
        }
    }
    Ok(collected)
}

struct Hierarchy {
    root: Uuid,
    children: BTreeMap<Uuid, Vec<Uuid>>,
}

fn validate_hierarchy(
    components: &BTreeMap<Uuid, &InertVisualComponent<'_>>,
    meshes: &BTreeMap<Uuid, &InertVisualMesh<'_>>,
) -> Result<Hierarchy, InertGlbError> {
    let mut root = None;
    let mut children = BTreeMap::<_, Vec<_>>::new();
    let mut referenced_meshes = BTreeSet::new();
    let mut saw_wheel = false;
    let mut saw_chassis_mesh = false;
    for (&id, component) in components {
        let invalid = |reason| InertGlbError::InvalidComponent(id, reason);
        if component.name.trim().is_empty()
            || component.name.len() > MAX_NAME_BYTES
            || component.name.chars().any(char::is_control)
        {
            return Err(invalid(
                "name must be nonempty, short, and free of control characters",
            ));
        }
        if let Some(parent) = component.parent_id {
            if parent == id {
                return Err(invalid("a component cannot parent itself"));
            }
            if !components.contains_key(&parent) {
                return Err(InertGlbError::MissingParent {
                    component: id,
                    parent,
                });
            }
            children.entry(parent).or_default().push(id);
        } else if component.role != InertVisualRole::Chassis || root.replace(id).is_some() {
            return Err(InertGlbError::InvalidPreview(
                "exactly one root chassis is required",
            ));
        }
        if let Some(mesh) = component.mesh_id {
            if !meshes.contains_key(&mesh) {
                return Err(InertGlbError::MissingMesh {
                    component: id,
                    mesh,
                });
            }
            referenced_meshes.insert(mesh);
            saw_chassis_mesh |= component.role == InertVisualRole::Chassis;
        }
        if component.role == InertVisualRole::Wheel {
            saw_wheel = true;
            if component.mesh_id.is_none() {
                return Err(invalid("wheels require a visual mesh"));
            }
        }
    }
    let root = root.ok_or(InertGlbError::InvalidPreview(
        "exactly one root chassis is required",
    ))?;
    if !saw_wheel || !saw_chassis_mesh {
        return Err(InertGlbError::InvalidPreview(
            "at least one wheel and one chassis mesh are required",
        ));
    }
    if let Some(id) = meshes.keys().find(|id| !referenced_meshes.contains(id)) {
        return Err(InertGlbError::UnusedMesh(*id));
    }

    // Every node has at most one parent, so revisiting a node or failing to
    // reach every node from the root indicates a cycle/disconnected subgroup.
    let mut visited = BTreeSet::new();
    let mut frontier = vec![(root, 1_usize)];
    while let Some((id, depth)) = frontier.pop() {
        if depth > MAX_HIERARCHY_DEPTH {
            return Err(InertGlbError::LimitExceeded("hierarchy depth"));
        }
        if !visited.insert(id) {
            return Err(InertGlbError::InvalidPreview(
                "component hierarchy contains a cycle",
            ));
        }
        let component = components[&id];
        if let Some(child_ids) = children.get(&id) {
            if component.role == InertVisualRole::Wheel {
                return Err(InertGlbError::InvalidComponent(
                    id,
                    "wheel nodes cannot have children",
                ));
            }
            frontier.extend(child_ids.iter().map(|child| (*child, depth + 1)));
        } else if component.mesh_id.is_none() {
            return Err(InertGlbError::InvalidComponent(
                id,
                "a leaf requires a visual mesh",
            ));
        }
    }
    if visited.len() != components.len() {
        return Err(InertGlbError::InvalidPreview(
            "component hierarchy contains a disconnected cycle",
        ));
    }
    Ok(Hierarchy { root, children })
}

fn indexed_ids<T>(entries: &BTreeMap<Uuid, T>) -> BTreeMap<Uuid, usize> {
    entries
        .keys()
        .copied()
        .enumerate()
        .map(|(idx, id)| (id, idx))
        .collect()
}

/// Encode a self-contained GLB 2.0 visual preview. Validation occurs before
/// allocating the binary output. Ordering by UUID means permuting the input
/// slices does not change bytes; the model never searches the filesystem.
///
/// Supplied mesh/node IDs, references, local finite TRS and indexed triangles
/// are checked. This is not a watertightness, collision, or physical-envelope
/// check. In particular, downstream clients can impose tighter world bounds,
/// hierarchy, or scene budgets than this local preview format.
pub fn encode_inert_rover_glb(
    meshes: &[InertVisualMesh<'_>],
    components: &[InertVisualComponent<'_>],
) -> Result<Vec<u8>, InertGlbError> {
    if meshes.len() > MAX_MESHES {
        return Err(InertGlbError::LimitExceeded("meshes"));
    }
    if components.len() > MAX_COMPONENTS {
        return Err(InertGlbError::LimitExceeded("components"));
    }
    let meshes = unique_id_list(meshes, "mesh", |mesh| mesh.mesh_id)?;
    let components = unique_id_list(components, "component", |component| component.component_id)?;
    let hierarchy = validate_hierarchy(&components, &meshes)?;
    let (layouts, binary_bytes) = validate_and_layout_meshes(&meshes)?;
    let mesh_indices = indexed_ids(&meshes);
    let node_indices = indexed_ids(&components);

    let mut nodes = Vec::with_capacity(components.len());
    for (&id, component) in &components {
        let GltfTransform {
            translation,
            rotation,
            scale,
        } = transform_to_gltf(component)?;
        let mut node = json!({
            "name": component.name,
            "translation": translation,
            "rotation": rotation,
            "scale": scale,
            "extras": {
                "mechaLabComponentId": id.to_string(),
                "mechaLabVisualRole": component.role.label(),
            }
        });
        if let Some(children) = hierarchy.children.get(&id) {
            node["children"] = json!(
                children
                    .iter()
                    .map(|id| node_indices[id])
                    .collect::<Vec<_>>()
            );
        }
        if let Some(mesh) = component.mesh_id {
            node["mesh"] = json!(mesh_indices[&mesh]);
        }
        nodes.push(node);
    }
    let mut mesh_objects = Vec::with_capacity(meshes.len());
    let mut accessors = Vec::<Value>::with_capacity(meshes.len() * 2);
    let mut views = Vec::<Value>::with_capacity(meshes.len() * 2);
    for ((&mesh_id, mesh), layout) in meshes.iter().zip(layouts) {
        let position = views.len();
        let index = position + 1;
        views.push(json!({
            "buffer": 0, "byteOffset": layout.position_offset, "byteLength": layout.position_bytes,
            "target": 34962,
        }));
        views.push(json!({
            "buffer": 0, "byteOffset": layout.index_offset, "byteLength": layout.index_bytes,
            "target": 34963,
        }));
        accessors.push(json!({
            "bufferView": position, "count": mesh.positions_m.len(),
            "componentType": 5126, "type": "VEC3",
            "min": layout.bounds.min, "max": layout.bounds.max,
        }));
        accessors.push(json!({
            "bufferView": index, "count": mesh.triangle_indices.len(),
            "componentType": 5125, "type": "SCALAR",
            "min": [layout.index_min], "max": [layout.index_max],
        }));
        mesh_objects.push(json!({
            "primitives": [{"attributes": {"POSITION": position}, "indices": index, "mode": 4}],
            "extras": {"mechaLabMeshId": mesh_id.to_string()},
        }));
    }
    let document = json!({
        "asset": {"version": "2.0", "generator": "MechaLab inert visual export"},
        "scene": 0,
        "scenes": [{"name": "Inert rover visual", "nodes": [node_indices[&hierarchy.root]]}],
        "nodes": nodes,
        "meshes": mesh_objects,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": binary_bytes}],
    });
    let json =
        serde_json::to_vec(&document).map_err(|_| InertGlbError::Encoding("JSON serialization"))?;
    let json_padding = (4 - json.len() % 4) % 4;
    let binary_padding = (4 - binary_bytes % 4) % 4;
    let json_length = checked_add(json.len(), json_padding, MAX_GLTF_BYTES, "JSON bytes")?;
    let binary_length = checked_add(binary_bytes, binary_padding, MAX_GLTF_BYTES, "binary bytes")?;
    // 12-byte GLB header plus two 8-byte chunk headers.
    let contents_length = checked_add(json_length, binary_length, MAX_GLTF_BYTES, "GLB bytes")?;
    let total_length = checked_add(28, contents_length, MAX_GLTF_BYTES, "GLB bytes")?;
    let mut output = Vec::new();
    output
        .try_reserve_exact(total_length)
        .map_err(|_| InertGlbError::Encoding("allocation failed"))?;
    output.extend_from_slice(b"glTF");
    output.extend_from_slice(&2_u32.to_le_bytes());
    output.extend_from_slice(&(total_length as u32).to_le_bytes());
    output.extend_from_slice(&(json_length as u32).to_le_bytes());
    output.extend_from_slice(b"JSON");
    output.extend_from_slice(&json);
    output.resize(output.len() + json_padding, b' ');
    output.extend_from_slice(&(binary_length as u32).to_le_bytes());
    output.extend_from_slice(b"BIN\0");
    for mesh in meshes.values() {
        for point in mesh.positions_m.iter().copied().map(convert_point) {
            for value in point {
                output.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in mesh.triangle_indices {
            output.extend_from_slice(&index.to_le_bytes());
        }
    }
    output.resize(output.len() + binary_padding, 0);
    debug_assert_eq!(output.len(), total_length);
    Ok(output)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(value: u128) -> Uuid {
        Uuid::from_u128(value)
    }

    const POINTS: [[f32; 3]; 3] = [[0.0, 0.0, 0.0], [1.0, 2.0, 0.0], [-1.0, 0.0, 3.0]];
    const TRIANGLES: [u32; 3] = [0, 1, 2];

    fn mesh() -> InertVisualMesh<'static> {
        InertVisualMesh {
            mesh_id: id(101),
            positions_m: &POINTS,
            triangle_indices: &TRIANGLES,
        }
    }

    fn component(
        id_value: u128,
        parent: Option<u128>,
        role: InertVisualRole,
    ) -> InertVisualComponent<'static> {
        InertVisualComponent {
            component_id: id(id_value),
            parent_id: parent.map(id),
            mesh_id: Some(id(101)),
            name: "ab车·\"\\",
            role,
            local: InertVisualTransform::default(),
        }
    }

    fn preview() -> [InertVisualComponent<'static>; 2] {
        [
            component(9, None, InertVisualRole::Chassis),
            component(2, Some(9), InertVisualRole::Wheel),
        ]
    }

    fn word(bytes: &[u8], offset: usize) -> u32 {
        u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
    }

    fn parse(bytes: &[u8]) -> (Value, &[u8]) {
        assert_eq!(&bytes[..4], b"glTF");
        assert_eq!(word(bytes, 4), 2);
        assert_eq!(word(bytes, 8) as usize, bytes.len());
        let json_length = word(bytes, 12) as usize;
        assert!(json_length.is_multiple_of(4));
        assert_eq!(&bytes[16..20], b"JSON");
        let bin_header = 20 + json_length;
        let binary_length = word(bytes, bin_header) as usize;
        assert!(binary_length.is_multiple_of(4));
        assert_eq!(&bytes[bin_header + 4..bin_header + 8], b"BIN\0");
        let after = bin_header + 8;
        assert_eq!(after + binary_length, bytes.len());
        (
            serde_json::from_slice(&bytes[20..bin_header]).unwrap(),
            &bytes[after..],
        )
    }

    #[test]
    fn emits_correct_little_endian_aligned_glb_and_position_accessor_bounds() {
        let bytes = encode_inert_rover_glb(&[mesh()], &preview()).unwrap();
        let (gltf, bin) = parse(&bytes);
        assert_eq!(gltf["buffers"][0]["byteLength"], 48);
        assert!(gltf["buffers"][0].get("uri").is_none());
        assert_eq!(gltf["accessors"][0]["min"], json!([-1.0, 0.0, -2.0]));
        assert_eq!(gltf["accessors"][0]["max"], json!([1.0, 3.0, 0.0]));
        assert_eq!(gltf["accessors"][1]["min"], json!([0]));
        assert_eq!(gltf["accessors"][1]["max"], json!([2]));
        assert_eq!(gltf["bufferViews"][1]["byteOffset"], 36);
        for (i, expected) in [[0.0, 0.0, 0.0], [1.0, 0.0, -2.0], [-1.0, 3.0, 0.0]]
            .into_iter()
            .flatten()
            .enumerate()
        {
            assert_eq!(f32::from_bits(word(bin, i * 4)), expected);
        }
        assert_eq!([word(bin, 36), word(bin, 40), word(bin, 44)], TRIANGLES);
    }

    #[test]
    fn reuses_geometry_preserves_stable_ids_and_explicit_parent_links() {
        let mut components = preview();
        components[1].local.translation_m = [1.0, 2.0, 3.0];
        components[1].local.rotation_xyzw = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        components[1].local.scale = [2.0, 3.0, 4.0];
        let bytes = encode_inert_rover_glb(&[mesh()], &components).unwrap();
        let (gltf, _) = parse(&bytes);
        assert_eq!(gltf["scenes"][0]["nodes"], json!([1]));
        assert_eq!(gltf["nodes"][1]["children"], json!([0]));
        assert_eq!(
            gltf["nodes"][0]["extras"]["mechaLabComponentId"],
            id(2).to_string()
        );
        assert_eq!(gltf["nodes"][0]["name"], components[1].name);
        assert_eq!(gltf["nodes"][0]["translation"], json!([1.0, 3.0, -2.0]));
        assert_eq!(gltf["nodes"][0]["scale"], json!([2.0, 4.0, 3.0]));
        let q = gltf["nodes"][0]["rotation"].as_array().unwrap();
        assert_eq!(q[0], 0.0);
        assert!((q[1].as_f64().unwrap() - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-7);
        assert_eq!(q[2], 0.0);
        assert_eq!(gltf["nodes"][0]["mesh"], gltf["nodes"][1]["mesh"]);
        assert_eq!(gltf["meshes"].as_array().unwrap().len(), 1);
        assert_eq!(
            gltf["meshes"][0]["extras"]["mechaLabMeshId"],
            id(101).to_string()
        );

        components[1].local.rotation_xyzw = components[1].local.rotation_xyzw.map(|v| -v);
        components.reverse();
        assert_eq!(
            encode_inert_rover_glb(&[mesh()], &components).unwrap(),
            bytes
        );
    }

    #[test]
    fn rejects_invalid_stable_ids_and_dangling_references() {
        let mut components = preview();
        components[1].component_id = components[0].component_id;
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &components),
            Err(InertGlbError::DuplicateId("component", _))
        ));
        components = preview();
        components[1].parent_id = Some(id(808));
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &components),
            Err(InertGlbError::MissingParent { .. })
        ));
        components = preview();
        components[1].mesh_id = Some(id(808));
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &components),
            Err(InertGlbError::MissingMesh { .. })
        ));
        assert!(matches!(
            encode_inert_rover_glb(&[mesh(), mesh()], &preview()),
            Err(InertGlbError::DuplicateId("mesh", _))
        ));
        let mut extra = mesh();
        extra.mesh_id = id(102);
        assert!(matches!(
            encode_inert_rover_glb(&[extra, mesh()], &preview()),
            Err(InertGlbError::UnusedMesh(_))
        ));
    }

    #[test]
    fn rejects_a_disconnected_cycle_and_a_wheel_parent() {
        let [chassis, wheel] = preview();
        let cycle_a = component(3, Some(4), InertVisualRole::Chassis);
        let cycle_b = component(4, Some(3), InertVisualRole::Chassis);
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &[chassis, wheel, cycle_a, cycle_b]),
            Err(InertGlbError::InvalidPreview(
                "component hierarchy contains a disconnected cycle"
            ))
        ));
        let bad_child = component(3, Some(2), InertVisualRole::Chassis);
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &[chassis, wheel, bad_child]),
            Err(InertGlbError::InvalidComponent(
                _,
                "wheel nodes cannot have children"
            ))
        ));
    }

    #[test]
    fn rejects_bad_geometry_and_invalid_local_transforms() {
        let invalid_triangles = [0, 1, 99];
        let invalid = InertVisualMesh {
            triangle_indices: &invalid_triangles,
            ..mesh()
        };
        assert!(matches!(
            encode_inert_rover_glb(&[invalid], &preview()),
            Err(InertGlbError::InvalidMesh(_, _))
        ));
        let collinear = [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0], [2.0, 2.0, 2.0]];
        let invalid = InertVisualMesh {
            positions_m: &collinear,
            ..mesh()
        };
        assert!(matches!(
            encode_inert_rover_glb(&[invalid], &preview()),
            Err(InertGlbError::InvalidMesh(_, "triangle has zero area"))
        ));
        let mut invalid_points = POINTS;
        invalid_points[0][2] = f32::NAN;
        let invalid = InertVisualMesh {
            positions_m: &invalid_points,
            ..mesh()
        };
        assert!(matches!(
            encode_inert_rover_glb(&[invalid], &preview()),
            Err(InertGlbError::InvalidMesh(_, "non-finite position"))
        ));
        let mut components = preview();
        components[1].local.rotation_xyzw[3] = 0.0;
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &components),
            Err(InertGlbError::InvalidComponent(_, _))
        ));
        components = preview();
        components[1].local.scale[2] = f64::MIN_POSITIVE;
        assert!(matches!(
            encode_inert_rover_glb(&[mesh()], &components),
            Err(InertGlbError::InvalidComponent(_, _))
        ));
    }

    #[test]
    fn enforces_resource_and_depth_budgets() {
        let too_many_vertices = vec![[0.0; 3]; MAX_VERTICES + 1];
        let oversized = InertVisualMesh {
            positions_m: &too_many_vertices,
            ..mesh()
        };
        assert_eq!(
            encode_inert_rover_glb(&[oversized], &preview()),
            Err(InertGlbError::LimitExceeded("vertices"))
        );
        let mut components = Vec::new();
        components.push(component(1, None, InertVisualRole::Chassis));
        for i in 2..=MAX_HIERARCHY_DEPTH as u128 {
            components.push(component(i, Some(i - 1), InertVisualRole::Chassis));
        }
        components.push(component(
            MAX_HIERARCHY_DEPTH as u128 + 1,
            Some(MAX_HIERARCHY_DEPTH as u128),
            InertVisualRole::Wheel,
        ));
        assert_eq!(
            encode_inert_rover_glb(&[mesh()], &components),
            Err(InertGlbError::LimitExceeded("hierarchy depth"))
        );
    }
}
