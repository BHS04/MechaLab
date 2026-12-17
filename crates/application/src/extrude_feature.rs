//! Creation of persistent extrusion design-intent records from validated sketch profiles.
//!
//! This module does not call the geometry kernel or mutate a project. It creates
//! a deterministic feature definition that can be committed through DocumentSession.

use mecha_domain::{ExtrudeFeature, Sketch};
use mecha_project::sha256_hex;
use serde_json::json;
use thiserror::Error;

use crate::{ProfileLoopRole, SketchProfileError, SketchProfileTolerance, analyze_sketch_profiles};

const MAX_EXTRUDE_DISTANCE_M: f64 = 1.0e12;

#[derive(Debug, Error)]
pub enum ExtrudeFeatureCreateError {
    #[error(transparent)]
    Profile(#[from] SketchProfileError),
    #[error(
        "extrusion distance must be finite, positive, and within the supported coordinate range"
    )]
    InvalidDistance,
    #[error("the sketch does not contain a valid closed material region")]
    NoMaterialRegion,
    #[error("the initial extrusion feature supports exactly one outer profile")]
    MultipleOuterRegions,
    #[error("nested material islands are not supported by the initial extrusion feature")]
    NestedIslandUnsupported,
    #[error("the profile contains an unclassified loop")]
    UnclassifiedLoop,
    #[error("the deterministic profile signature could not be serialized: {0}")]
    SignatureSerialization(#[from] serde_json::Error),
}

/// Analyze a sketch and create a persistent, not-yet-evaluated ExtrudeFeature.
///
/// The selected profile identity is stored as ordered sketch entity UUIDs plus
/// a SHA-256 signature over loop role, nesting, traversal order, and edge
/// orientation. No BREP is fabricated and no sketch/project state is mutated.
pub fn create_extrude_feature(
    sketch: &Sketch,
    name: impl Into<String>,
    distance_m: f64,
    tolerance: SketchProfileTolerance,
) -> Result<ExtrudeFeature, ExtrudeFeatureCreateError> {
    if !distance_m.is_finite() || distance_m <= 1.0e-12 || distance_m > MAX_EXTRUDE_DISTANCE_M {
        return Err(ExtrudeFeatureCreateError::InvalidDistance);
    }

    let analysis = analyze_sketch_profiles(sketch, tolerance)?;
    if !analysis.has_valid_region_topology() {
        return Err(ExtrudeFeatureCreateError::NoMaterialRegion);
    }

    let outer_count = analysis
        .loops
        .iter()
        .filter(|profile_loop| profile_loop.role == ProfileLoopRole::OuterBoundary)
        .count();
    if outer_count == 0 {
        return Err(ExtrudeFeatureCreateError::NoMaterialRegion);
    }
    if outer_count != 1 {
        return Err(ExtrudeFeatureCreateError::MultipleOuterRegions);
    }
    if analysis
        .loops
        .iter()
        .any(|profile_loop| profile_loop.role == ProfileLoopRole::Island)
    {
        return Err(ExtrudeFeatureCreateError::NestedIslandUnsupported);
    }
    if analysis
        .loops
        .iter()
        .any(|profile_loop| profile_loop.role == ProfileLoopRole::Unclassified)
    {
        return Err(ExtrudeFeatureCreateError::UnclassifiedLoop);
    }

    let profile_entity_ids = analysis
        .loops
        .iter()
        .flat_map(|profile_loop| profile_loop.edges.iter().map(|edge| edge.entity_id))
        .collect::<Vec<_>>();
    let signature_payload = json!({
        "contract": "mechalab-extrude-profile-v1",
        "loops": analysis.loops.iter().map(|profile_loop| {
            let role = match profile_loop.role {
                ProfileLoopRole::OuterBoundary => "outer_boundary",
                ProfileLoopRole::Hole => "hole",
                ProfileLoopRole::Island => "island",
                ProfileLoopRole::Unclassified => "unclassified",
            };
            json!({
                "role": role,
                "parent_loop_index": profile_loop.parent_loop_index,
                "nesting_depth": profile_loop.nesting_depth,
                "edges": profile_loop.edges.iter().map(|edge| {
                    (edge.entity_id.to_string(), edge.reversed)
                }).collect::<Vec<_>>(),
            })
        }).collect::<Vec<_>>(),
    });
    let signature_bytes = serde_json::to_vec(&signature_payload)?;
    let profile_signature_sha256 = sha256_hex(&signature_bytes);

    Ok(ExtrudeFeature::new(
        name,
        sketch.id,
        sketch.reference_frame_id,
        profile_entity_ids,
        profile_signature_sha256,
        distance_m,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{SketchEntity, SketchGeometry};

    fn rectangle(sketch: &mut Sketch, minimum: [f64; 2], maximum: [f64; 2]) {
        let points = [
            minimum,
            [maximum[0], minimum[1]],
            maximum,
            [minimum[0], maximum[1]],
        ];
        for (start_m, end_m) in points
            .iter()
            .copied()
            .zip(points.iter().copied().cycle().skip(1))
            .take(points.len())
        {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::LineSegment {
                    start_m,
                    end_m,
                }));
        }
    }

    #[test]
    fn creates_deterministic_persistent_extrude_intent_without_mutating_sketch() {
        let mut sketch = Sketch::new("Profile", None);
        rectangle(&mut sketch, [0.0, 0.0], [0.04, 0.03]);
        let original = sketch.clone();

        let first = create_extrude_feature(
            &sketch,
            "Base plate",
            0.012,
            SketchProfileTolerance::default(),
        )
        .expect("valid rectangular profile");
        let second = create_extrude_feature(
            &sketch,
            "Base plate",
            0.012,
            SketchProfileTolerance::default(),
        )
        .expect("repeat feature definition");

        assert_eq!(sketch, original);
        assert_eq!(first.source_sketch_id, sketch.id);
        assert_eq!(first.profile_entity_ids.len(), 4);
        assert_eq!(
            first.profile_signature_sha256,
            second.profile_signature_sha256
        );
        assert_eq!(
            first.state,
            mecha_domain::ExtrudeFeatureState::NeedsRecompute
        );
        assert!(first.result_geometry_asset_id.is_none());
    }

    #[test]
    fn rejects_invalid_distance_and_open_profile() {
        let mut sketch = Sketch::new("Open profile", None);
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::LineSegment {
                start_m: [0.0, 0.0],
                end_m: [0.1, 0.0],
            }));
        assert!(matches!(
            create_extrude_feature(&sketch, "Invalid", 0.1, SketchProfileTolerance::default(),),
            Err(ExtrudeFeatureCreateError::NoMaterialRegion)
        ));
        assert!(matches!(
            create_extrude_feature(
                &sketch,
                "Invalid",
                f64::NAN,
                SketchProfileTolerance::default(),
            ),
            Err(ExtrudeFeatureCreateError::InvalidDistance)
        ));
    }
}
