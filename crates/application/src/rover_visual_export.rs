//! Export a user-selected, purely visual chassis-and-wheels subset from a
//! verified saved MechaLab document. Kinematics, hardware interfaces, tools,
//! control metadata, and unselected geometry are not included.

use mecha_geometry::canonical_mesh::{MeshDecodeError, MeshDecodeLimits, decode_canonical_mesh};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::Path,
};
use thiserror::Error;
use uuid::Uuid;

use crate::inert_visual_glb::{
    InertGlbError, InertVisualComponent, InertVisualMesh, InertVisualRole, InertVisualTransform,
    encode_inert_rover_glb,
};

const MAX_MESH_BYTES: u64 = 16 * 1024 * 1024;
const MAX_SELECTED_COMPONENTS: usize = 128;
const MAX_HIERARCHY_DEPTH: usize = 64;
const MESH_LIMITS: MeshDecodeLimits = MeshDecodeLimits {
    vertices: 250_000,
    indices: 1_500_000,
};

#[derive(Clone, Debug)]
pub struct InertRoverSelection {
    pub chassis_root: Uuid,
    pub chassis_visuals: Vec<Uuid>,
    pub wheel_visuals: Vec<Uuid>,
}

#[derive(Debug, Error)]
pub enum RoverVisualExportError {
    #[error(transparent)]
    Project(#[from] mecha_project::ProjectError),
    #[error(transparent)]
    Glb(#[from] InertGlbError),
    #[error("invalid selection: {0}")]
    InvalidSelection(&'static str),
    #[error("selected component {0} does not exist in the saved project")]
    MissingComponent(Uuid),
    #[error("selected visible component {0} must reference a full mesh")]
    MissingGeometry(Uuid),
    #[error("selected component {0} is not inside the chosen chassis tree")]
    OutsideChassis(Uuid),
    #[error("mesh {asset}: {source}")]
    Mesh {
        asset: Uuid,
        source: MeshDecodeError,
    },
    #[error("mesh {0} counts do not match the project metadata")]
    MeshMetadata(Uuid),
}

pub fn export_saved_inert_rover_glb(
    path: &Path,
    selection: &InertRoverSelection,
) -> Result<Vec<u8>, RoverVisualExportError> {
    let explicit_count = selection
        .chassis_visuals
        .len()
        .saturating_add(selection.wheel_visuals.len());
    if selection.wheel_visuals.is_empty() || explicit_count > MAX_SELECTED_COMPONENTS {
        return Err(RoverVisualExportError::InvalidSelection(
            "choose one or more wheels within the visual selection budget",
        ));
    }
    let (project, version) = mecha_project::load_project_with_fingerprint(path)?;
    let components: HashMap<_, _> = project.components.iter().map(|c| (c.id, c)).collect();
    let root =
        components
            .get(&selection.chassis_root)
            .ok_or(RoverVisualExportError::MissingComponent(
                selection.chassis_root,
            ))?;
    if root.parent_component_id.is_some() {
        return Err(RoverVisualExportError::InvalidSelection(
            "choose a chassis at the project root",
        ));
    }

    let mut roles = BTreeMap::new();
    for (ids, role) in [
        (&selection.chassis_visuals, InertVisualRole::Chassis),
        (&selection.wheel_visuals, InertVisualRole::Wheel),
    ] {
        for &id in ids {
            if (id == selection.chassis_root && role == InertVisualRole::Wheel)
                || roles.insert(id, role).is_some()
            {
                return Err(RoverVisualExportError::InvalidSelection(
                    "visual IDs must be unique and the chassis root is not a wheel",
                ));
            }
            let component = components
                .get(&id)
                .ok_or(RoverVisualExportError::MissingComponent(id))?;
            if component.geometry_asset_id.is_none() {
                return Err(RoverVisualExportError::MissingGeometry(id));
            }
        }
    }
    let mut selected = BTreeSet::from([selection.chassis_root]);
    for &id in roles.keys() {
        let mut cursor = id;
        let mut reached_root = false;
        for _ in 0..=MAX_HIERARCHY_DEPTH {
            selected.insert(cursor);
            if cursor == selection.chassis_root {
                reached_root = true;
                break;
            }
            let parent = components
                .get(&cursor)
                .and_then(|node| node.parent_component_id);
            let Some(parent) = parent else { break };
            cursor = parent;
        }
        if !reached_root {
            return Err(RoverVisualExportError::OutsideChassis(id));
        }
    }
    if selected.len() > MAX_SELECTED_COMPONENTS {
        return Err(RoverVisualExportError::InvalidSelection(
            "too many selected visual parents",
        ));
    }

    let nodes = selected
        .into_iter()
        .map(|id| {
            let component = components[&id];
            InertVisualComponent {
                component_id: id,
                parent_id: component.parent_component_id,
                mesh_id: if roles.contains_key(&id) || id == selection.chassis_root {
                    component.geometry_asset_id
                } else {
                    None
                },
                name: &component.name,
                role: roles.get(&id).copied().unwrap_or(InertVisualRole::Chassis),
                local: InertVisualTransform {
                    translation_m: component.transform.position_m,
                    rotation_xyzw: component.transform.rotation_xyzw,
                    scale: component.transform.scale,
                },
            }
        })
        .collect::<Vec<_>>();
    let mesh_ids = nodes
        .iter()
        .filter_map(|node| node.mesh_id)
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect::<Vec<_>>();
    let objects =
        mecha_project::load_selected_mesh_snapshot(path, &version, &mesh_ids, MAX_MESH_BYTES)?;
    let mut decoded = Vec::with_capacity(objects.len());
    for (id, snapshot) in mesh_ids.iter().copied().zip(objects) {
        let mesh = decode_canonical_mesh(&snapshot.object.bytes, MESH_LIMITS)
            .map_err(|source| RoverVisualExportError::Mesh { asset: id, source })?;
        if mesh.positions_m.len() as u64 != snapshot.vertex_count
            || mesh.indices.len() as u64 != snapshot.index_count
        {
            return Err(RoverVisualExportError::MeshMetadata(id));
        }
        decoded.push((id, mesh));
    }
    let meshes = decoded
        .iter()
        .map(|(id, mesh)| InertVisualMesh {
            mesh_id: *id,
            positions_m: &mesh.positions_m,
            triangle_indices: &mesh.indices,
        })
        .collect::<Vec<_>>();
    Ok(encode_inert_rover_glb(&meshes, &nodes)?)
}
