//! Persistent pocket design-intent factory.
//!
//! A pocket is represented by the existing parametric sketch-extrusion record
//! with an explicit upstream target feature. This keeps profile selection,
//! signatures, undo/redo commands, and result-asset lifecycle on one shared
//! feature path rather than creating a parallel feature subsystem.

use mecha_domain::{ExtrudeFeature, ExtrudeOperation, Sketch};
use mecha_geometry::{BackendShape, BooleanOperation, GeometryKernel, KernelCapability, KernelError};
use uuid::Uuid;

use crate::{ExtrudeFeatureCreateError, SketchProfileTolerance, create_extrude_feature};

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

    let result = kernel.boolean_operation(
        BooleanOperation::Difference,
        target_solid,
        cutter_solid,
    )?;
    let validation = kernel.validate_shape(&result)?;
    validation.validate()?;
    if !validation.is_valid || validation.solid_count != 1 {
        return Err(KernelError::BackendFailure(
            "pocket Boolean Difference did not produce exactly one valid solid".to_owned(),
        ));
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{ExtrudeFeatureState, SketchEntity, SketchGeometry};

    #[test]
    fn creates_persistent_pocket_intent_without_mutating_source_sketch() {
        let mut sketch = Sketch::new("Pocket profile", None);
        let corners = [
            [0.0, 0.0],
            [0.02, 0.0],
            [0.02, 0.01],
            [0.0, 0.01],
        ];
        for (start_m, end_m) in corners
            .iter()
            .copied()
            .zip(corners.iter().copied().cycle().skip(1))
            .take(corners.len())
        {
            sketch.entities.push(SketchEntity::new(
                SketchGeometry::LineSegment { start_m, end_m },
            ));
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
        assert!(create_pocket_feature(
            &sketch,
            "Invalid pocket",
            f64::NAN,
            Uuid::new_v4(),
            SketchProfileTolerance::default(),
        )
        .is_err());
    }
}
