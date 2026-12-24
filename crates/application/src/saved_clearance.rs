//! Conservative clearance checks for explicitly selected saved mesh occurrences.
//! A bounds overlap is only a possibility; it is never an exact collision claim.

use std::{
    collections::{BTreeSet, HashMap},
    path::Path,
};

use mecha_geometry::canonical_mesh::{MeshDecodeError, MeshDecodeLimits, decode_canonical_mesh};
use thiserror::Error;
use uuid::Uuid;

use crate::clearance::{
    BroadPhaseClearanceReport, ClearanceError, ClearancePair, ClearanceTolerance, ComponentBounds,
    MAX_CLEARANCE_COMPONENTS, MAX_CLEARANCE_PAIRS, WorldAabb, assess_broad_phase_clearance,
};
use crate::geometry_query::{AffineTransform, GeometryQueryError, build_world_transforms};

const MAX_PROJECT_COMPONENTS: usize = 8_192;
const MAX_MESH_BYTES: u64 = 32 * 1024 * 1024;
const LIMITS: MeshDecodeLimits = MeshDecodeLimits {
    vertices: 250_000,
    indices: 1_500_000,
};

#[derive(Debug, Error)]
pub enum SavedClearanceError {
    #[error(transparent)]
    Project(#[from] mecha_project::ProjectError),
    #[error(transparent)]
    Transforms(#[from] GeometryQueryError),
    #[error(transparent)]
    Clearance(#[from] ClearanceError),
    #[error("mesh {asset}: {source}")]
    Mesh {
        asset: Uuid,
        source: MeshDecodeError,
    },
    #[error("the saved project exceeds the component budget for this check")]
    ComponentBudget,
    #[error("the saved project changed after component selection; rerun the clearance check")]
    SelectionOutdated,
    #[error("selected component {0} does not refer to a verified geometry asset")]
    MissingGeometry(Uuid),
    #[error("mesh {0} counts do not match the saved asset metadata")]
    CountMismatch(Uuid),
}

pub fn assess_saved_mesh_clearance(
    path: &Path,
    pairs: &[ClearancePair],
    tolerance: ClearanceTolerance,
) -> Result<BroadPhaseClearanceReport, SavedClearanceError> {
    assess_saved_mesh_clearance_at(path, pairs, tolerance, None)
}

/// Check selected mesh occurrences at the revision used to resolve their IDs.
pub fn assess_saved_mesh_clearance_at(
    path: &Path,
    pairs: &[ClearancePair],
    tolerance: ClearanceTolerance,
    expected_fingerprint: Option<&str>,
) -> Result<BroadPhaseClearanceReport, SavedClearanceError> {
    if pairs.is_empty() {
        return Err(ClearanceError::NoPairs.into());
    }
    if pairs.len() > MAX_CLEARANCE_PAIRS {
        return Err(ClearanceError::TooManyPairs {
            actual: pairs.len(),
            limit: MAX_CLEARANCE_PAIRS,
        }
        .into());
    }
    let ids = pairs
        .iter()
        .flat_map(|pair| pair.ids())
        .collect::<BTreeSet<_>>();
    if ids.len() > MAX_CLEARANCE_COMPONENTS {
        return Err(ClearanceError::TooManyComponents {
            actual: ids.len(),
            limit: MAX_CLEARANCE_COMPONENTS,
        }
        .into());
    }
    let (project, version) = mecha_project::load_project_with_fingerprint(path)?;
    if expected_fingerprint.is_some_and(|expected| expected != version) {
        return Err(SavedClearanceError::SelectionOutdated);
    }
    if project.components.len() > MAX_PROJECT_COMPONENTS {
        return Err(SavedClearanceError::ComponentBudget);
    }
    let components: HashMap<_, _> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    let placements = build_world_transforms(&project, &components)?;
    let references = ids
        .into_iter()
        .map(|component| {
            let asset = components
                .get(&component)
                .and_then(|node| node.geometry_asset_id)
                .ok_or(SavedClearanceError::MissingGeometry(component))?;
            Ok((component, asset))
        })
        .collect::<Result<Vec<_>, SavedClearanceError>>()?;
    let assets = references
        .iter()
        .map(|&(_, asset)| asset)
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect::<Vec<_>>();
    let objects =
        mecha_project::load_selected_mesh_snapshot(path, &version, &assets, MAX_MESH_BYTES)?;
    let local_bounds = assets
        .into_iter()
        .zip(objects)
        .map(|(asset, snapshot)| {
            let mesh = decode_canonical_mesh(&snapshot.object.bytes, LIMITS)
                .map_err(|source| SavedClearanceError::Mesh { asset, source })?;
            if mesh.positions_m.len() as u64 != snapshot.vertex_count
                || mesh.indices.len() as u64 != snapshot.index_count
            {
                return Err(SavedClearanceError::CountMismatch(asset));
            }
            let (min, max) = point_bounds(mesh.positions_m.into_iter().map(|p| p.map(f64::from)));
            Ok((asset, WorldAabb::new(min, max)?))
        })
        .collect::<Result<HashMap<_, _>, SavedClearanceError>>()?;
    let bounds = references
        .into_iter()
        .map(|(component_id, asset)| {
            Ok(ComponentBounds {
                component_id,
                world_aabb: world_bounds(local_bounds[&asset], placements[&component_id])?,
            })
        })
        .collect::<Result<Vec<_>, SavedClearanceError>>()?;
    Ok(assess_broad_phase_clearance(&bounds, pairs, tolerance)?)
}

fn point_bounds(points: impl IntoIterator<Item = [f64; 3]>) -> ([f64; 3], [f64; 3]) {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for point in points {
        for axis in 0..3 {
            if !point[axis].is_finite() {
                return ([f64::NAN; 3], [f64::NAN; 3]);
            }
            min[axis] = min[axis].min(point[axis]);
            max[axis] = max[axis].max(point[axis]);
        }
    }
    (min, max)
}

pub(crate) fn world_bounds(local: WorldAabb, world: AffineTransform) -> Result<WorldAabb, ClearanceError> {
    let min = local.min_m();
    let max = local.max_m();
    let corners = (0..8).map(|mask| {
        world.transform_point(std::array::from_fn(|axis| {
            if mask & (1 << axis) == 0 {
                min[axis]
            } else {
                max[axis]
            }
        }))
    });
    let (min, max) = point_bounds(corners);
    WorldAabb::new(min, max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Component, ProjectDocument, Transform};

    #[test]
    fn rejects_a_revision_that_changed_after_selection() {
        let dir = std::env::temp_dir().join(format!("mechalab-stale-clearance-{}", Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("project.json");
        let mut doc = ProjectDocument::new("original");
        mecha_project::save_project(&path, &doc).unwrap();
        let (_, fingerprint) = mecha_project::load_project_with_fingerprint(&path).unwrap();
        doc.name = "changed".into();
        mecha_project::save_project(&path, &doc).unwrap();
        let pair = ClearancePair::new(Uuid::new_v4(), Uuid::new_v4()).unwrap();
        let result = assess_saved_mesh_clearance_at(
            &path,
            &[pair],
            ClearanceTolerance::default(),
            Some(&fingerprint),
        );
        std::fs::remove_dir_all(dir).unwrap();
        assert!(matches!(
            result,
            Err(SavedClearanceError::SelectionOutdated)
        ));
    }

    #[test]
    fn world_bounds_include_rotated_scaled_parent() {
        let q = std::f64::consts::FRAC_1_SQRT_2;
        let parent = Component::assembly(
            "Parent",
            Transform {
                position_m: [5.0, -2.0, 0.0],
                rotation_xyzw: [0.0, 0.0, q, q],
                scale: [2.0, 3.0, 1.0],
            },
        );
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(parent.id);
        child.transform.position_m = [1.0, 0.0, 0.0];
        let id = child.id;
        let mut doc = ProjectDocument::new("bounds fixture");
        doc.components.extend([parent, child]);
        let components = doc.components.iter().map(|c| (c.id, c)).collect();
        let placements = build_world_transforms(&doc, &components).unwrap();
        let bounds = world_bounds(
            WorldAabb::new([0.0; 3], [2.0, 1.0, 0.5]).unwrap(),
            placements[&id],
        )
        .unwrap();
        for (value, expected) in bounds
            .min_m()
            .into_iter()
            .chain(bounds.max_m())
            .zip([2.0, 0.0, 0.0, 5.0, 4.0, 0.5])
        {
            assert!((value - expected).abs() < 1.0e-12);
        }
    }
}
