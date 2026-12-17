//! Sketch-to-solid proof of concept using the optional native OCCT backend.
//!
//! This adapter deliberately supports one line-segment outer boundary with
//! zero or more line-segment holes. It rejects arcs, circles, multiple outer
//! regions, islands, and endpoints that would require geometric healing.
//! The returned BREP is transient: this module does not mutate the project or
//! create persistent feature-history records.

use std::collections::HashMap;
use std::time::Duration;

use mecha_domain::{Sketch, SketchEntity, SketchGeometry};
use mecha_import::{OcctPrismError, OcctPrismRequest, OcctPrismResult, create_prism_with_occt};
use thiserror::Error;
use uuid::Uuid;

use crate::{
    ProfileLoopRole, SketchProfileAnalysis, SketchProfileError, SketchProfileLoop,
    SketchProfileTolerance, analyze_sketch_profiles,
};

const SKETCH_KERNEL_VERTEX_TOLERANCE_M: f64 = 1.0e-9;

/// Transient, kernel-validated solid derived from a native sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPrismPreview {
    pub source_sketch_id: Uuid,
    /// The BREP remains in sketch-local coordinates; a body-local reference
    /// frame can place it later without baking that transform into the asset.
    pub source_reference_frame_id: Option<Uuid>,
    pub profile_analysis: SketchProfileAnalysis,
    pub kernel_result: OcctPrismResult,
}

/// Why a sketch cannot be converted by the initial polygonal OCCT prism path.
#[derive(Debug, Error)]
pub enum SketchPrismError {
    #[error(transparent)]
    Profile(#[from] SketchProfileError),
    #[error(transparent)]
    Kernel(#[from] OcctPrismError),
    #[error("profile has no closed material region")]
    NoMaterialRegion,
    #[error("the first OCCT prism path supports exactly one outer boundary")]
    MultipleOuterRegions,
    #[error("nested material islands are not yet supported by the first OCCT prism path")]
    NestedIslandUnsupported,
    #[error("profile topology contains a loop whose material role is not classifiable")]
    UnclassifiedLoop,
    #[error(
        "profile entity {entity_id} is not a line segment; the first OCCT prism path is polygonal"
    )]
    UnsupportedCurve { entity_id: Uuid },
    #[error("profile loop references missing sketch entity {entity_id}")]
    MissingEntity { entity_id: Uuid },
    #[error("profile loop has endpoints farther apart than the no-healing kernel tolerance")]
    NonCoincidentEndpoints,
    #[error("profile loop has fewer than three usable polygon vertices")]
    TooFewVertices,
}

fn polygon_from_loop(
    profile_loop: &SketchProfileLoop,
    entities_by_id: &HashMap<Uuid, &SketchEntity>,
) -> Result<Vec<[f64; 2]>, SketchPrismError> {
    let mut points = Vec::with_capacity(profile_loop.edges.len());
    let mut first_start = None;
    let mut previous_end: Option<[f64; 2]> = None;

    for oriented_edge in &profile_loop.edges {
        let entity = entities_by_id.get(&oriented_edge.entity_id).ok_or(
            SketchPrismError::MissingEntity {
                entity_id: oriented_edge.entity_id,
            },
        )?;
        let SketchGeometry::LineSegment { start_m, end_m } = &entity.geometry else {
            return Err(SketchPrismError::UnsupportedCurve {
                entity_id: oriented_edge.entity_id,
            });
        };

        let (start, end) = if oriented_edge.reversed {
            (*end_m, *start_m)
        } else {
            (*start_m, *end_m)
        };
        if let Some(previous) = previous_end {
            if (previous[0] - start[0]).hypot(previous[1] - start[1])
                > SKETCH_KERNEL_VERTEX_TOLERANCE_M
            {
                return Err(SketchPrismError::NonCoincidentEndpoints);
            }
        } else {
            first_start = Some(start);
        }
        points.push(start);
        previous_end = Some(end);
    }

    let Some(first_start) = first_start else {
        return Err(SketchPrismError::TooFewVertices);
    };
    let Some(last_end) = previous_end else {
        return Err(SketchPrismError::TooFewVertices);
    };
    if (last_end[0] - first_start[0]).hypot(last_end[1] - first_start[1])
        > SKETCH_KERNEL_VERTEX_TOLERANCE_M
    {
        return Err(SketchPrismError::NonCoincidentEndpoints);
    }
    if points.len() < 3 {
        return Err(SketchPrismError::TooFewVertices);
    }
    Ok(points)
}

fn build_prism_request(
    sketch: &Sketch,
    analysis: &SketchProfileAnalysis,
    height_m: f64,
) -> Result<OcctPrismRequest, SketchPrismError> {
    if !analysis.has_valid_region_topology() {
        return Err(SketchPrismError::NoMaterialRegion);
    }

    let outer_indices: Vec<usize> = analysis
        .loops
        .iter()
        .enumerate()
        .filter_map(|(index, profile_loop)| {
            (profile_loop.role == ProfileLoopRole::OuterBoundary).then_some(index)
        })
        .collect();
    if outer_indices.is_empty() {
        return Err(SketchPrismError::NoMaterialRegion);
    }
    if outer_indices.len() != 1 {
        return Err(SketchPrismError::MultipleOuterRegions);
    }
    if analysis
        .loops
        .iter()
        .any(|profile_loop| profile_loop.role == ProfileLoopRole::Island)
    {
        return Err(SketchPrismError::NestedIslandUnsupported);
    }
    if analysis
        .loops
        .iter()
        .any(|profile_loop| profile_loop.role == ProfileLoopRole::Unclassified)
    {
        return Err(SketchPrismError::UnclassifiedLoop);
    }

    let outer_index = outer_indices[0];
    let outer_loop = &analysis.loops[outer_index];
    let entities_by_id: HashMap<Uuid, &SketchEntity> = sketch
        .entities
        .iter()
        .filter(|entity| !entity.construction)
        .map(|entity| (entity.id, entity))
        .collect();

    let outer_boundary_m = polygon_from_loop(outer_loop, &entities_by_id)?;
    let mut hole_boundaries_m = Vec::new();
    for profile_loop in &analysis.loops {
        if profile_loop.role != ProfileLoopRole::Hole {
            continue;
        }
        if profile_loop.parent_loop_index != Some(outer_index) {
            return Err(SketchPrismError::NestedIslandUnsupported);
        }
        hole_boundaries_m.push(polygon_from_loop(profile_loop, &entities_by_id)?);
    }

    Ok(OcctPrismRequest {
        outer_boundary_m,
        hole_boundaries_m,
        height_m,
    })
}

/// Re-analyze a sketch, construct a transient OCCT prism, and return the
/// serialized native BREP with kernel-computed validity, volume and bounds.
///
/// This operation does not mutate the sketch, project, or document history.
/// Only straight-line polygonal loops are currently supported. Arcs and circles
/// remain analytic in the sketch model and will be added in a later kernel path.
pub fn create_sketch_prism_with_occt(
    sketch: &Sketch,
    height_m: f64,
    tolerance: SketchProfileTolerance,
    timeout: Duration,
) -> Result<SketchPrismPreview, SketchPrismError> {
    let analysis = analyze_sketch_profiles(sketch, tolerance)?;
    let request = build_prism_request(sketch, &analysis, height_m)?;
    let kernel_result = create_prism_with_occt(&request, timeout)?;
    Ok(SketchPrismPreview {
        source_sketch_id: sketch.id,
        source_reference_frame_id: sketch.reference_frame_id,
        profile_analysis: analysis,
        kernel_result,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(start_m: [f64; 2], end_m: [f64; 2]) -> SketchEntity {
        SketchEntity::new(SketchGeometry::LineSegment { start_m, end_m })
    }

    fn rectangle(sketch: &mut Sketch, minimum: [f64; 2], maximum: [f64; 2]) {
        let points = [
            minimum,
            [maximum[0], minimum[1]],
            maximum,
            [minimum[0], maximum[1]],
        ];
        for index in 0..4 {
            sketch
                .entities
                .push(line(points[index], points[(index + 1) % 4]));
        }
    }

    #[test]
    fn sketch_to_occt_prism_builds_a_real_solid_without_mutating_sketch() {
        let mut sketch = Sketch::new("Native sketch prism", None);
        rectangle(&mut sketch, [0.0, 0.0], [2.0, 3.0]);
        let original = sketch.clone();

        let preview = create_sketch_prism_with_occt(
            &sketch,
            4.0,
            SketchProfileTolerance::default(),
            Duration::from_secs(15),
        )
        .unwrap();

        assert_eq!(sketch, original);
        assert_eq!(preview.source_sketch_id, sketch.id);
        assert_eq!(preview.source_reference_frame_id, None);
        assert!(preview.profile_analysis.has_valid_region_topology());
        assert_eq!(preview.kernel_result.solid_count, 1);
        assert!((preview.kernel_result.volume_m3 - 24.0).abs() < 1.0e-8);
        assert!(!preview.kernel_result.brep_bytes.is_empty());
    }

    #[test]
    fn sketch_to_occt_prism_preserves_a_nested_rectangular_hole() {
        let mut sketch = Sketch::new("Sketch prism with hole", None);
        rectangle(&mut sketch, [0.0, 0.0], [4.0, 4.0]);
        rectangle(&mut sketch, [1.0, 1.0], [3.0, 3.0]);

        let preview = create_sketch_prism_with_occt(
            &sketch,
            3.0,
            SketchProfileTolerance::default(),
            Duration::from_secs(15),
        )
        .unwrap();

        assert_eq!(preview.profile_analysis.hole_count(), 1);
        assert!((preview.kernel_result.volume_m3 - 36.0).abs() < 1.0e-8);
    }

    #[test]
    fn unsupported_analytic_circle_is_rejected_without_tessellation() {
        let mut sketch = Sketch::new("Circle is not polygonized", None);
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Circle {
                center_m: [0.0, 0.0],
                radius_m: 1.0,
            }));

        let result = create_sketch_prism_with_occt(
            &sketch,
            1.0,
            SketchProfileTolerance::default(),
            Duration::from_secs(1),
        );
        assert!(matches!(
            result,
            Err(SketchPrismError::UnsupportedCurve { .. })
        ));
    }

    #[test]
    fn sketch_with_multiple_outer_regions_is_rejected() {
        let mut sketch = Sketch::new("Two separate profiles", None);
        rectangle(&mut sketch, [0.0, 0.0], [1.0, 1.0]);
        rectangle(&mut sketch, [3.0, 0.0], [4.0, 1.0]);

        let result = create_sketch_prism_with_occt(
            &sketch,
            1.0,
            SketchProfileTolerance::default(),
            Duration::from_secs(1),
        );
        assert!(matches!(
            result,
            Err(SketchPrismError::MultipleOuterRegions)
        ));
    }
}
