//! Creation of persistent extrusion design-intent records from validated sketch profiles.
//!
//! This module does not call the geometry kernel or mutate a project. It creates
//! a deterministic feature definition that can be committed through DocumentSession.

use mecha_domain::{ExtrudeFeature, ExtrudeOperation, Sketch, SketchGeometry};
use mecha_geometry::{
    BackendShape, ExtrudeRequest, GeometryKernel, KernelCapability, KernelError, PlaneFrame3,
    ProfileLoop2d, ProfileSegment2d,
};
use mecha_project::sha256_hex;
use serde_json::json;
use thiserror::Error;

use crate::{
    ProfileLoopOrientation, ProfileLoopRole, SketchProfileAnalysis, SketchProfileError,
    SketchProfileLoop, SketchProfileTolerance, analyze_sketch_profiles,
};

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

/// Errors while evaluating an extrusion from persistent sketch intent.
#[derive(Debug, Error)]
pub enum ExtrudeFeatureEvaluationError {
    #[error(transparent)]
    Definition(#[from] ExtrudeFeatureCreateError),
    #[error(transparent)]
    Kernel(#[from] KernelError),
    #[error(transparent)]
    Profile(#[from] SketchProfileError),
    #[error("extrude feature does not reference the supplied source sketch")]
    InvalidFeatureReferences,
    #[error("the source sketch profile changed; recompute or reselect the extrusion profile")]
    ProfileChanged,
    #[error("the feature operation is not a new-solid extrusion")]
    NotNewSolid,
}

/// Build a neutral kernel request from the same analytic profile used by the
/// persistent feature factory. Arcs and circles remain analytic; no display
/// mesh tessellation is used to construct the authoritative solid.
pub(crate) fn extrusion_request(
    sketch: &Sketch,
    analysis: &SketchProfileAnalysis,
    distance_m: f64,
    tolerance: SketchProfileTolerance,
) -> Result<ExtrudeRequest, KernelError> {
    let outer = analysis
        .loops
        .iter()
        .find(|profile_loop| profile_loop.role == ProfileLoopRole::OuterBoundary)
        .ok_or_else(|| KernelError::InvalidRequest("extrusion has no outer profile".to_owned()))?;
    let outer_boundary = profile_loop_to_kernel(sketch, outer)?;
    let mut hole_boundaries = Vec::new();
    for profile_loop in analysis
        .loops
        .iter()
        .filter(|profile_loop| profile_loop.role == ProfileLoopRole::Hole)
    {
        hole_boundaries.push(profile_loop_to_kernel(sketch, profile_loop)?);
    }
    let request = ExtrudeRequest {
        outer_boundary,
        hole_boundaries,
        direction_unit: [0.0, 0.0, 1.0],
        distance_m,
        linear_tolerance_m: tolerance.linear_m,
    };
    request.validate()?;
    Ok(request)
}

pub(crate) fn profile_loop_to_kernel(
    sketch: &Sketch,
    profile_loop: &SketchProfileLoop,
) -> Result<ProfileLoop2d, KernelError> {
    let mut segments = Vec::with_capacity(profile_loop.edges.len());
    for edge in &profile_loop.edges {
        let entity = sketch
            .entities
            .iter()
            .find(|entity| entity.id == edge.entity_id)
            .ok_or_else(|| {
                KernelError::InvalidRequest("profile references a missing sketch entity".to_owned())
            })?;
        let segment = match &entity.geometry {
            SketchGeometry::LineSegment { start_m, end_m } => {
                let (start_m, end_m) = if edge.reversed {
                    (*end_m, *start_m)
                } else {
                    (*start_m, *end_m)
                };
                ProfileSegment2d::Line { start_m, end_m }
            }
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let (start_angle_rad, sweep_angle_rad) = if edge.reversed {
                    (*start_angle_rad + *sweep_angle_rad, -*sweep_angle_rad)
                } else {
                    (*start_angle_rad, *sweep_angle_rad)
                };
                ProfileSegment2d::CircularArc {
                    center_m: *center_m,
                    radius_m: *radius_m,
                    start_angle_rad,
                    sweep_angle_rad,
                }
            }
            SketchGeometry::Circle { center_m, radius_m } => {
                let sweep_angle_rad = match profile_loop.orientation() {
                    ProfileLoopOrientation::CounterClockwise => std::f64::consts::TAU,
                    ProfileLoopOrientation::Clockwise => -std::f64::consts::TAU,
                };
                ProfileSegment2d::CircularArc {
                    center_m: *center_m,
                    radius_m: *radius_m,
                    start_angle_rad: 0.0,
                    sweep_angle_rad,
                }
            }
            SketchGeometry::Point { .. } => {
                return Err(KernelError::InvalidRequest(
                    "profile cannot contain point geometry".to_owned(),
                ));
            }
        };
        segments.push(segment);
    }
    Ok(ProfileLoop2d { segments })
}

/// Evaluate a persistent extrusion definition without mutating the document.
/// The caller must keep the returned backend-owned shape on the kernel worker.
pub fn evaluate_extrude_on_plane(
    kernel: &dyn GeometryKernel,
    sketch: &Sketch,
    feature: &ExtrudeFeature,
    plane: &PlaneFrame3,
    tolerance: SketchProfileTolerance,
) -> Result<BackendShape, ExtrudeFeatureEvaluationError> {
    plane.validate()?;
    if feature.operation != ExtrudeOperation::NewSolid {
        return Err(ExtrudeFeatureEvaluationError::NotNewSolid);
    }
    if feature.source_sketch_id != sketch.id
        || feature.source_reference_frame_id != sketch.reference_frame_id
    {
        return Err(ExtrudeFeatureEvaluationError::InvalidFeatureReferences);
    }
    let current_definition =
        create_extrude_feature(sketch, feature.name.clone(), feature.distance_m, tolerance)?;
    if current_definition.profile_entity_ids != feature.profile_entity_ids
        || current_definition.profile_signature_sha256 != feature.profile_signature_sha256
    {
        return Err(ExtrudeFeatureEvaluationError::ProfileChanged);
    }
    let analysis = analyze_sketch_profiles(sketch, tolerance)?;
    let request = extrusion_request(sketch, &analysis, feature.distance_m, tolerance)?;
    let descriptor = kernel.descriptor();
    descriptor.validate()?;
    if !descriptor.supports(KernelCapability::Extrusion) {
        return Err(KernelError::UnsupportedCapability(KernelCapability::Extrusion).into());
    }
    if *plane != PlaneFrame3::IDENTITY && !descriptor.supports(KernelCapability::PlacedExtrusion) {
        return Err(KernelError::UnsupportedCapability(KernelCapability::PlacedExtrusion).into());
    }
    let solid = kernel.create_extrusion_on_plane(&request, plane)?;
    let validation = kernel.validate_shape(&solid)?;
    validation.validate()?;
    if !validation.is_valid || validation.solid_count != 1 {
        return Err(KernelError::BackendFailure(
            "extrusion did not produce exactly one valid solid".to_owned(),
        )
        .into());
    }
    Ok(solid)
}

pub fn evaluate_extrude(
    kernel: &dyn GeometryKernel,
    sketch: &Sketch,
    feature: &ExtrudeFeature,
    tolerance: SketchProfileTolerance,
) -> Result<BackendShape, ExtrudeFeatureEvaluationError> {
    evaluate_extrude_on_plane(kernel, sketch, feature, &PlaneFrame3::IDENTITY, tolerance)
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

    #[cfg(feature = "truck-kernel")]
    #[test]
    fn evaluates_a_persistent_extrude_with_the_selected_kernel() {
        use mecha_geometry::GeometryKernel;

        let mut sketch = Sketch::new("Evaluated profile", None);
        rectangle(&mut sketch, [0.0, 0.0], [0.04, 0.03]);
        let feature = create_extrude_feature(
            &sketch,
            "Evaluated base",
            0.012,
            SketchProfileTolerance::default(),
        )
        .unwrap();
        let kernel = crate::TruckKernel::new();
        let solid = evaluate_extrude(
            &kernel,
            &sketch,
            &feature,
            SketchProfileTolerance::default(),
        )
        .unwrap();
        let validation = kernel.validate_shape(&solid).unwrap();
        assert!(validation.is_valid);
        assert_eq!(validation.solid_count, 1);
        let expected = 0.04 * 0.03 * 0.012;
        if let Some(volume) = validation.volume_m3 {
            assert!((volume - expected).abs() < 1.0e-8);
        }

        // Truck has no native volume report. Independently check this planar
        // fixture by summing signed tetrahedra, without publishing a mesh
        // estimate as an engineering property of the BREP.
        let options = mecha_geometry::TessellationOptions {
            chordal_deviation_m: 0.001,
            angular_deflection_rad: 0.35,
            max_triangles: 10_000,
        };
        let mesh = kernel.tessellate(&solid, options).unwrap();
        let point = |index: u32| mesh.positions_m[index as usize].map(f64::from);
        let mut six_volume = 0.0;
        for triangle in mesh.indices.chunks_exact(3) {
            let [x, y, z] = point(triangle[0]);
            let [u, v, w] = point(triangle[1]);
            let [p, q, r] = point(triangle[2]);
            let cross = [v * r - w * q, w * p - u * r, u * q - v * p];
            six_volume += x * cross[0] + y * cross[1] + z * cross[2];
        }
        assert!((six_volume.abs() / 6.0 - expected).abs() < 1.0e-8);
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
