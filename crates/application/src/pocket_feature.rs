//! Persistent pocket design-intent factory.
//!
//! A pocket is represented by the existing parametric sketch-extrusion record
//! with an explicit upstream target feature. This keeps profile selection,
//! signatures, undo/redo commands, and result-asset lifecycle on one shared
//! feature path rather than creating a parallel feature subsystem.

use mecha_domain::{ExtrudeFeature, ExtrudeFeatureState, ExtrudeOperation, Sketch, SketchGeometry};
use mecha_geometry::{
    BackendShape, BooleanOperation, ExtrudeRequest, GeometryKernel, KernelCapability, KernelError,
    ProfileLoop2d, ProfileSegment2d,
};
use thiserror::Error;
use uuid::Uuid;

use crate::{
    ExtrudeFeatureCreateError, ProfileLoopOrientation, ProfileLoopRole, SketchProfileAnalysis,
    SketchProfileTolerance, analyze_sketch_profiles, create_extrude_feature,
};

/// Create a pocket feature that removes the sketch-normal extrusion from an
/// upstream feature's result. The target must exist in the owning project;
/// project validation enforces that reference and rejects dependency cycles.
///
/// This factory only creates persistent design intent. It does not invoke a
/// geometry kernel or mutate the project.
pub fn create_pocket_feature(
    sketch: &Sketch,
    name: impl Into<String>,
    depth_m: f64,
    target_feature_id: Uuid,
    tolerance: SketchProfileTolerance,
) -> Result<ExtrudeFeature, ExtrudeFeatureCreateError> {
    let mut feature = create_extrude_feature(sketch, name, depth_m, tolerance)?;
    feature.operation = ExtrudeOperation::Pocket { target_feature_id };
    Ok(feature)
}

/// Apply the Boolean Difference stage of a pocket evaluation.
///
/// Both inputs are immutable kernel-owned shapes. The function validates them
/// before the operation and validates the isolated result before returning it;
/// callers publish/persist the result only after their document transaction
/// succeeds. A backend without explicit BooleanDifference support fails closed.
pub fn subtract_pocket_volume(
    kernel: &dyn GeometryKernel,
    target_solid: &BackendShape,
    cutter_solid: &BackendShape,
) -> Result<BackendShape, KernelError> {
    let descriptor = kernel.descriptor();
    descriptor.validate()?;
    if !descriptor.supports(KernelCapability::BooleanDifference) {
        return Err(KernelError::UnsupportedCapability(
            KernelCapability::BooleanDifference,
        ));
    }

    for (label, shape) in [("target", target_solid), ("cutter", cutter_solid)] {
        shape.ensure_backend(&descriptor.backend_id)?;
        let validation = kernel.validate_shape(shape)?;
        validation.validate()?;
        if !validation.is_valid || validation.solid_count != 1 {
            return Err(KernelError::InvalidRequest(format!(
                "pocket {label} input must be exactly one valid solid"
            )));
        }
    }

    let result =
        kernel.boolean_operation(BooleanOperation::Difference, target_solid, cutter_solid)?;
    let validation = kernel.validate_shape(&result)?;
    validation.validate()?;
    if !validation.is_valid || validation.solid_count != 1 {
        return Err(KernelError::BackendFailure(
            "pocket Boolean Difference did not produce exactly one valid solid".to_owned(),
        ));
    }
    Ok(result)
}

#[derive(Debug, Error)]
pub enum PocketEvaluationError {
    #[error(transparent)]
    FeatureCreation(#[from] ExtrudeFeatureCreateError),
    #[error(transparent)]
    Kernel(#[from] KernelError),
    #[error(transparent)]
    Profile(#[from] crate::SketchProfileError),
    #[error("pocket feature, source sketch, or target feature references do not agree")]
    InvalidFeatureReferences,
    #[error("pocket target must have an up-to-date solid result")]
    TargetNotReady,
    #[error("the source sketch profile changed; recompute or reselect the pocket profile")]
    ProfileChanged,
}

/// Evaluate one pocket against an already-resolved upstream feature result.
///
/// The caller resolves the target feature's immutable B-rep asset on the
/// geometry worker. This function rebuilds the cutter from the current sketch,
/// verifies the stored profile signature and shared reference frame, then
/// returns an isolated Boolean Difference result. It never mutates the project.
pub fn evaluate_pocket(
    kernel: &dyn GeometryKernel,
    sketch: &Sketch,
    feature: &ExtrudeFeature,
    target_feature: &ExtrudeFeature,
    target_solid: &BackendShape,
    tolerance: SketchProfileTolerance,
) -> Result<BackendShape, PocketEvaluationError> {
    if feature.source_reference_frame_id != target_feature.source_reference_frame_id {
        return Err(PocketEvaluationError::InvalidFeatureReferences);
    }
    evaluate_pocket_on_plane(
        kernel,
        sketch,
        feature,
        target_feature,
        target_solid,
        &mecha_geometry::PlaneFrame3::IDENTITY,
        tolerance,
    )
}

/// Evaluate a pocket whose sketch plane has been resolved into the target solid's
/// owning coordinate space. The plane origin and basis are applied by the selected kernel;
/// no component/world transform is baked into the target solid or feature data.
pub fn evaluate_pocket_on_plane(
    kernel: &dyn GeometryKernel,
    sketch: &Sketch,
    feature: &ExtrudeFeature,
    target_feature: &ExtrudeFeature,
    target_solid: &BackendShape,
    plane: &mecha_geometry::PlaneFrame3,
    tolerance: SketchProfileTolerance,
) -> Result<BackendShape, PocketEvaluationError> {
    plane.validate()?;
    let target_feature_id = match feature.operation {
        ExtrudeOperation::Pocket { target_feature_id } => target_feature_id,
        ExtrudeOperation::NewSolid => return Err(PocketEvaluationError::InvalidFeatureReferences),
    };
    if feature.source_sketch_id != sketch.id
        || feature.source_reference_frame_id != sketch.reference_frame_id
        || target_feature_id != target_feature.id
        || target_feature.id == feature.id
    {
        return Err(PocketEvaluationError::InvalidFeatureReferences);
    }
    if target_feature.state != ExtrudeFeatureState::UpToDate
        || target_feature.result_geometry_asset_id.is_none()
    {
        return Err(PocketEvaluationError::TargetNotReady);
    }

    let current_definition =
        create_extrude_feature(sketch, feature.name.clone(), feature.distance_m, tolerance)?;
    if current_definition.profile_entity_ids != feature.profile_entity_ids
        || current_definition.profile_signature_sha256 != feature.profile_signature_sha256
    {
        return Err(PocketEvaluationError::ProfileChanged);
    }

    let analysis = analyze_sketch_profiles(sketch, tolerance)?;
    let request = pocket_cutter_request(sketch, &analysis, feature.distance_m, tolerance)?;
    let cutter_solid = kernel.create_extrusion_on_plane(&request, plane)?;
    Ok(subtract_pocket_volume(kernel, target_solid, &cutter_solid)?)
}

fn pocket_cutter_request(
    sketch: &Sketch,
    analysis: &SketchProfileAnalysis,
    depth_m: f64,
    tolerance: SketchProfileTolerance,
) -> Result<ExtrudeRequest, KernelError> {
    let outer = analysis
        .loops
        .iter()
        .find(|profile_loop| profile_loop.role == ProfileLoopRole::OuterBoundary)
        .ok_or_else(|| KernelError::InvalidRequest("pocket has no outer profile".to_owned()))?;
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
        distance_m: depth_m,
        linear_tolerance_m: tolerance.linear_m,
    };
    request.validate()?;
    Ok(request)
}

fn profile_loop_to_kernel(
    sketch: &Sketch,
    profile_loop: &crate::SketchProfileLoop,
) -> Result<ProfileLoop2d, KernelError> {
    let mut segments = Vec::with_capacity(profile_loop.edges.len());
    for edge in &profile_loop.edges {
        let entity = sketch
            .entities
            .iter()
            .find(|entity| entity.id == edge.entity_id)
            .ok_or_else(|| {
                KernelError::InvalidRequest(
                    "pocket profile references a missing sketch entity".to_owned(),
                )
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
                    "pocket profile cannot contain point geometry".to_owned(),
                ));
            }
        };
        segments.push(segment);
    }
    Ok(ProfileLoop2d { segments })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{ExtrudeFeatureState, SketchEntity, SketchGeometry};

    #[test]
    fn creates_persistent_pocket_intent_without_mutating_source_sketch() {
        let mut sketch = Sketch::new("Pocket profile", None);
        let corners = [[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]];
        for (start_m, end_m) in corners
            .iter()
            .copied()
            .zip(corners.iter().copied().cycle().skip(1))
            .take(corners.len())
        {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::LineSegment {
                    start_m,
                    end_m,
                }));
        }
        let original = sketch.clone();
        let target = Uuid::new_v4();

        let feature = create_pocket_feature(
            &sketch,
            "Mounting recess",
            0.004,
            target,
            SketchProfileTolerance::default(),
        )
        .expect("valid pocket profile");

        assert_eq!(sketch, original);
        assert_eq!(feature.source_sketch_id, sketch.id);
        assert_eq!(
            feature.operation,
            ExtrudeOperation::Pocket {
                target_feature_id: target
            }
        );
        assert_eq!(feature.distance_m, 0.004);
        assert_eq!(feature.state, ExtrudeFeatureState::NeedsRecompute);
        assert!(feature.result_geometry_asset_id.is_none());
    }

    #[test]
    fn rejects_invalid_pocket_depth() {
        let sketch = Sketch::new("Empty", None);
        assert!(
            create_pocket_feature(
                &sketch,
                "Invalid pocket",
                f64::NAN,
                Uuid::new_v4(),
                SketchProfileTolerance::default(),
            )
            .is_err()
        );
    }

    #[test]
    fn builds_a_valid_kernel_cutter_request_from_the_persistent_sketch_profile() {
        let mut sketch = Sketch::new("Pocket profile", None);
        let corners = [[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]];
        for (start_m, end_m) in corners
            .iter()
            .copied()
            .zip(corners.iter().copied().cycle().skip(1))
            .take(corners.len())
        {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::LineSegment {
                    start_m,
                    end_m,
                }));
        }
        let analysis = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default())
            .expect("analyze profile");

        let request =
            pocket_cutter_request(&sketch, &analysis, 0.006, SketchProfileTolerance::default())
                .expect("valid cutter request");

        request.validate().expect("kernel contract validation");
        assert_eq!(request.distance_m, 0.006);
        assert_eq!(request.direction_unit, [0.0, 0.0, 1.0]);
        assert_eq!(request.outer_boundary.segments.len(), 4);
        assert!(request.hole_boundaries.is_empty());
    }

    #[test]
    fn preserves_circular_holes_as_analytic_cutter_boundaries() {
        let mut sketch = Sketch::new("Pocket with bore", None);
        let corners = [[0.0, 0.0], [0.04, 0.0], [0.04, 0.03], [0.0, 0.03]];
        for (start_m, end_m) in corners
            .iter()
            .copied()
            .zip(corners.iter().copied().cycle().skip(1))
            .take(corners.len())
        {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::LineSegment {
                    start_m,
                    end_m,
                }));
        }
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Circle {
                center_m: [0.02, 0.015],
                radius_m: 0.004,
            }));

        let analysis = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default())
            .expect("analyze outer loop and circular hole");
        let request =
            pocket_cutter_request(&sketch, &analysis, 0.008, SketchProfileTolerance::default())
                .expect("build cutter with hole");

        assert_eq!(request.hole_boundaries.len(), 1);
        assert_eq!(request.hole_boundaries[0].segments.len(), 1);
        assert!(matches!(
            request.hole_boundaries[0].segments[0],
            ProfileSegment2d::CircularArc {
                sweep_angle_rad,
                ..
            } if (sweep_angle_rad.abs() - std::f64::consts::TAU).abs() < 1.0e-9
        ));
        request.validate().expect("valid analytic hole profile");
    }
}
