//! Read-only measurements of the current authored CAD placement, including unsaved edits.
//! World envelopes conservatively enclose the complete source meshes, not exact B-reps.
use crate::{
    DocumentSession,
    clearance::WorldAabb,
    clearance_selection::saved_mesh_members,
    geometry_query::{AffineTransform, build_world_transforms},
    saved_clearance::world_bounds,
};
use mecha_domain::{Component, ProjectDocument};
use std::collections::HashMap;
use uuid::Uuid;

pub struct CachedMeshBounds<'a> {
    pub mesh_sha256: &'a str,
    pub min_m: [f64; 3],
    pub max_m: [f64; 3],
}

#[derive(Clone, Debug, PartialEq)]
pub struct MeasuredOccurrence {
    pub id: Uuid,
    pub name: String,
    pub origin_m: [f64; 3],
    /// Directly attached complete definition bounds before occurrence transforms.
    pub local_bounds: Option<Result<WorldAabb, String>>,
    /// Complete subtree enclosure, or a reason it cannot be established.
    pub world_envelope: Result<(WorldAabb, usize), String>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OriginDistance {
    /// B minus A in world coordinates.
    pub delta_m: [f64; 3],
    pub distance_m: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct LiveMeasurement {
    pub a: MeasuredOccurrence,
    pub b: Option<MeasuredOccurrence>,
    pub origin_distance: Option<OriginDistance>,
}

pub const MAX_MEASUREMENT_COMPONENTS: usize = 8_192;

/// Caller supplies bounds from completely decoded, verified mesh payloads;
/// the manifest digest must agree. No sidecar IO or exact interference test.
pub fn measure_live<'a>(
    session: &DocumentSession,
    a: Uuid,
    b: Option<Uuid>,
    mut lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<LiveMeasurement, String> {
    let doc = session.document();
    if doc.components.len() > MAX_MEASUREMENT_COMPONENTS {
        return Err("Project exceeds the live measurement component budget.".into());
    }
    if b == Some(a) {
        return Err("Choose distinct A and B occurrences.".into());
    }
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let placements = build_world_transforms(doc, &components).map_err(|e| e.to_string())?;
    let digests: HashMap<_, _> = doc
        .geometry_assets
        .iter()
        .map(|g| (g.id, g.mesh_sha256.as_str()))
        .chain(
            doc.generated_geometry_assets
                .iter()
                .map(|g| (g.id, g.mesh_sha256.as_str())),
        )
        .collect();
    let mut cached_bounds: HashMap<Uuid, Result<WorldAabb, String>> = HashMap::new();
    let mut local = |asset: Uuid| -> Result<WorldAabb, String> {
        cached_bounds
            .entry(asset)
            .or_insert_with(|| {
                let digest = digests.get(&asset).ok_or("Asset metadata missing.")?;
                let bounds = lookup(asset).ok_or(
                    "Full source mesh bounds not loaded. Wait for the viewport and measure again.",
                )?;
                if bounds.mesh_sha256 != *digest {
                    return Err(
                        "Mesh cache digest differs from current asset. Measure again after reload."
                            .into(),
                    );
                }
                WorldAabb::new(bounds.min_m, bounds.max_m).map_err(|e| e.to_string())
            })
            .clone()
    };
    let a = measure_one(doc, &components, &placements, a, &mut local)?;
    let b = b
        .map(|id| measure_one(doc, &components, &placements, id, &mut local))
        .transpose()?;
    let origin_distance = b.as_ref().map(|b| {
        let delta_m = std::array::from_fn(|axis| b.origin_m[axis] - a.origin_m[axis]);
        OriginDistance {
            delta_m,
            distance_m: delta_m[0].hypot(delta_m[1]).hypot(delta_m[2]),
        }
    });
    Ok(LiveMeasurement {
        a,
        b,
        origin_distance,
    })
}

fn measure_one(
    doc: &ProjectDocument,
    components: &HashMap<Uuid, &Component>,
    placements: &HashMap<Uuid, AffineTransform>,
    id: Uuid,
    local: &mut impl FnMut(Uuid) -> Result<WorldAabb, String>,
) -> Result<MeasuredOccurrence, String> {
    let c = components
        .get(&id)
        .ok_or("Selected component no longer exists.")?;
    let origin_m = placements[&id].transform_point([0.0; 3]);
    WorldAabb::new(origin_m, origin_m).map_err(|e| e.to_string())?;
    let local_bounds = c.geometry_asset_id.map(&mut *local);
    let world_envelope = (|| {
        let members = saved_mesh_members(&doc.components, id)?;
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for member in &members {
            let occurrence = components[member];
            let asset = occurrence
                .geometry_asset_id
                .ok_or("Missing geometry binding.")?;
            let bound = local(asset)
                .and_then(|bounds| {
                    world_bounds(bounds, placements[member]).map_err(|e| e.to_string())
                })
                .map_err(|error| format!("{}: {error}", occurrence.name))?;
            for i in 0..3 {
                min[i] = min[i].min(bound.min_m()[i]);
                max[i] = max[i].max(bound.max_m()[i]);
            }
        }
        Ok((
            WorldAabb::new(min, max).map_err(|e| e.to_string())?,
            members.len(),
        ))
    })();
    Ok(MeasuredOccurrence {
        id,
        name: c.name.clone(),
        origin_m,
        local_bounds,
        world_envelope,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Component, Transform};

    #[test]
    fn unsaved_nested_origins_and_delta_are_read_only() {
        let mut doc = ProjectDocument::new("Measurement");
        let mut group = Component::assembly("Group", Transform::identity());
        group.transform.position_m = [0.1, 0.2, 0.3];
        group.transform.scale = [2.0, 3.0, 1.0];
        let s = std::f64::consts::FRAC_1_SQRT_2;
        group.transform.rotation_xyzw = [0.0, 0.0, s, s];
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(group.id);
        child.transform.position_m = [0.01, 0.02, 0.03];
        let (a, b) = (group.id, child.id);
        doc.components = vec![group, child];
        let session = DocumentSession::new_unsaved(doc.clone()).unwrap();
        let report = measure_live(&session, a, Some(b), |_| None).unwrap();
        let delta = report.origin_distance.unwrap();
        for (actual, expected) in delta.delta_m.into_iter().zip([-0.06, 0.02, 0.03]) {
            assert!((actual - expected).abs() < 1e-12);
        }
        assert!((delta.distance_m - 0.07).abs() < 1e-12);
        assert!(report.a.world_envelope.is_err());
        assert!(report.b.unwrap().world_envelope.is_err());
        assert_eq!(session.document(), &doc);
        assert!(measure_live(&session, a, Some(a), |_| None).is_err());
        assert!(measure_live(&session, a, Some(Uuid::new_v4()), |_| None).is_err());
    }
}
