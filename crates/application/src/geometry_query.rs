//! Read-only assembly-space queries over validated analytic geometry metadata.
//!
//! Cylindrical descriptors are stored in reusable definition-local geometry
//! assets. This module composes the full component hierarchy before exposing
//! world-space features; it never creates joints or mutates a project.

use mecha_domain::{GeometryAsset, GeometryCylindricalFeature, ProjectDocument, Transform};
use mecha_project::{ProjectError, validate_project};
use std::collections::HashMap;
use thiserror::Error;
use uuid::Uuid;

/// One analytic cylindrical surface placed into project/world coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct CylindricalFeatureOccurrence {
    pub component_id: Uuid,
    pub component_name: String,
    pub geometry_asset_id: Uuid,
    pub feature_source_id: String,
    pub axis_origin_world_m: [f64; 3],
    pub axis_direction_world: [f64; 3],
    pub radius_world_m: f64,
    /// Axial coordinates along `axis_direction_world`, relative to
    /// `axis_origin_world_m`.
    pub axial_extent_world_m: [f64; 2],
}

/// Why an otherwise valid local feature was omitted from a world-space query.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CylindricalFeatureSkipReason {
    /// Nested non-uniform scale or shear would turn the right circular
    /// cylinder into an elliptical or oblique cylinder.
    NonCircularWorldTransform,
}

/// A feature skipped rather than returned with misleading circular geometry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SkippedCylindricalFeature {
    pub component_id: Uuid,
    pub feature_source_id: String,
    pub reason: CylindricalFeatureSkipReason,
}

/// Deterministic, read-only result of querying all cylinder descriptors in a project.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CylindricalFeatureQuery {
    /// Ordered by project component order, then geometry asset feature order.
    pub features: Vec<CylindricalFeatureOccurrence>,
    pub skipped: Vec<SkippedCylindricalFeature>,
}

/// A pair of distinct placed cylindrical surfaces whose axes and radial sizes
/// meet caller-supplied geometric tolerances. This is only a review candidate;
/// it does not imply internal/external surface type, fit, design intent, or a joint.
#[derive(Clone, Debug, PartialEq)]
pub struct CoaxialCylindricalCandidate {
    pub feature_a: CylindricalFeatureOccurrence,
    pub feature_b: CylindricalFeatureOccurrence,
    pub axis_angle_rad: f64,
    pub axis_offset_m: f64,
    pub radius_difference_m: f64,
    pub axial_overlap_m: f64,
}

/// Explicit tolerances for geometric coaxial-candidate ranking.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoaxialCandidateTolerance {
    pub axis_offset_m: f64,
    pub angular_rad: f64,
    pub radius_difference_m: f64,
    pub minimum_axial_overlap_m: f64,
}

impl CoaxialCandidateTolerance {
    fn validate(self) -> Result<(), GeometryQueryError> {
        if [
            self.axis_offset_m,
            self.angular_rad,
            self.radius_difference_m,
            self.minimum_axial_overlap_m,
        ]
        .iter()
        .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(GeometryQueryError::InvalidTolerance);
        }
        Ok(())
    }
}

/// Errors that prevent a trustworthy read-only geometry query.
#[derive(Debug, Error)]
pub enum GeometryQueryError {
    #[error(transparent)]
    Project(#[from] ProjectError),
    #[error("component {component_id} produced a non-finite world transform")]
    NonFiniteWorldTransform { component_id: Uuid },
    #[error("coaxial candidate tolerances must be finite and non-negative")]
    InvalidTolerance,
}

/// Return every definition-local cylindrical descriptor in world coordinates.
///
/// The complete parent-component chain is composed as affine matrices, not as
/// a simplified position/quaternion tuple. This matters when nested non-uniform
/// scales and rotations would otherwise introduce shear. Features that cease
/// to be right circular under the resulting affine transform are reported in
/// `skipped` instead of being treated as cylinders.
pub fn query_project_cylindrical_features(
    project: &ProjectDocument,
) -> Result<CylindricalFeatureQuery, GeometryQueryError> {
    validate_project(project)?;

    let components_by_id: HashMap<Uuid, &mecha_domain::Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    let assets_by_id: HashMap<Uuid, &GeometryAsset> = project
        .geometry_assets
        .iter()
        .map(|asset| (asset.id, asset))
        .collect();
    let world_transforms = build_world_transforms(project, &components_by_id)?;

    let mut result = CylindricalFeatureQuery::default();
    for component in &project.components {
        let Some(asset_id) = component.geometry_asset_id else {
            continue;
        };
        let asset = assets_by_id
            .get(&asset_id)
            .expect("project validation guarantees component asset references");
        if asset.cylindrical_features.is_empty() {
            continue;
        }
        let world = world_transforms
            .get(&component.id)
            .expect("a world transform is built for every validated component");

        for feature in &asset.cylindrical_features {
            match transform_cylindrical_feature(component, asset, feature, *world) {
                Some(transformed) => result.features.push(transformed),
                None => result.skipped.push(SkippedCylindricalFeature {
                    component_id: component.id,
                    feature_source_id: feature.source_id.clone(),
                    reason: CylindricalFeatureSkipReason::NonCircularWorldTransform,
                }),
            }
        }
    }
    Ok(result)
}

/// Find coaxial surface pairs using only explicit geometric tolerances.
///
/// Results are sorted by axis offset, then angular residual, then component and
/// source-feature identity. Same-component face pairs are excluded. A returned
/// pair is not an automatically inferred shaft, bore, mate, or kinematic joint.
pub fn find_coaxial_cylindrical_candidates(
    query: &CylindricalFeatureQuery,
    tolerance: CoaxialCandidateTolerance,
) -> Result<Vec<CoaxialCylindricalCandidate>, GeometryQueryError> {
    tolerance.validate()?;
    let mut candidates = Vec::new();

    for (index_a, feature_a) in query.features.iter().enumerate() {
        for feature_b in query.features.iter().skip(index_a + 1) {
            if feature_a.component_id == feature_b.component_id {
                continue;
            }
            let axis_angle_rad = dot(
                feature_a.axis_direction_world,
                feature_b.axis_direction_world,
            )
            .abs()
            .clamp(0.0, 1.0)
            .acos();
            if axis_angle_rad > tolerance.angular_rad {
                continue;
            }

            let delta = subtract(feature_b.axis_origin_world_m, feature_a.axis_origin_world_m);
            let direction_cross = cross(
                feature_a.axis_direction_world,
                feature_b.axis_direction_world,
            );
            let cross_norm = norm(direction_cross);
            let axis_offset_m = if cross_norm > 1.0e-10 {
                dot(delta, direction_cross).abs() / cross_norm
            } else {
                norm(cross(delta, feature_a.axis_direction_world))
            };
            if axis_offset_m > tolerance.axis_offset_m {
                continue;
            }

            let radius_difference_m = (feature_a.radius_world_m - feature_b.radius_world_m).abs();
            if radius_difference_m > tolerance.radius_difference_m {
                continue;
            }

            let axial_overlap_m = axial_overlap(feature_a, feature_b);
            if axial_overlap_m <= 0.0 || axial_overlap_m < tolerance.minimum_axial_overlap_m {
                continue;
            }

            candidates.push(CoaxialCylindricalCandidate {
                feature_a: feature_a.clone(),
                feature_b: feature_b.clone(),
                axis_angle_rad,
                axis_offset_m,
                radius_difference_m,
                axial_overlap_m,
            });
        }
    }

    candidates.sort_by(|left, right| {
        left.axis_offset_m
            .total_cmp(&right.axis_offset_m)
            .then_with(|| left.axis_angle_rad.total_cmp(&right.axis_angle_rad))
            .then_with(|| {
                left.radius_difference_m
                    .total_cmp(&right.radius_difference_m)
            })
            .then_with(|| {
                left.feature_a
                    .component_id
                    .cmp(&right.feature_a.component_id)
            })
            .then_with(|| {
                left.feature_b
                    .component_id
                    .cmp(&right.feature_b.component_id)
            })
            .then_with(|| {
                left.feature_a
                    .feature_source_id
                    .cmp(&right.feature_a.feature_source_id)
            })
            .then_with(|| {
                left.feature_b
                    .feature_source_id
                    .cmp(&right.feature_b.feature_source_id)
            })
    });
    Ok(candidates)
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct AffineTransform {
    linear: [[f64; 3]; 3],
    translation: [f64; 3],
}

impl AffineTransform {
    const fn identity() -> Self {
        Self {
            linear: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [0.0, 0.0, 0.0],
        }
    }

    fn from_transform(transform: &Transform) -> Self {
        let rotation = quaternion_matrix(transform.rotation_xyzw);
        let mut linear = rotation;
        for row in &mut linear {
            for (column, value) in row.iter_mut().enumerate() {
                *value *= transform.scale[column];
            }
        }
        Self {
            linear,
            translation: transform.position_m,
        }
    }

    fn compose(self, local: Self) -> Self {
        Self {
            linear: matrix_multiply(self.linear, local.linear),
            translation: add(
                self.translation,
                matrix_vector_multiply(self.linear, local.translation),
            ),
        }
    }

    pub(crate) fn transform_point(self, point: [f64; 3]) -> [f64; 3] {
        add(self.translation, matrix_vector_multiply(self.linear, point))
    }

    pub(crate) fn transform_vector(self, vector: [f64; 3]) -> [f64; 3] {
        matrix_vector_multiply(self.linear, vector)
    }

    fn is_finite(self) -> bool {
        self.linear
            .iter()
            .flatten()
            .chain(self.translation.iter())
            .all(|value| value.is_finite())
    }
}

pub(crate) fn build_world_transforms(
    project: &ProjectDocument,
    components_by_id: &HashMap<Uuid, &mecha_domain::Component>,
) -> Result<HashMap<Uuid, AffineTransform>, GeometryQueryError> {
    let mut world_by_id = HashMap::with_capacity(project.components.len());

    // Walk from each uncached component towards its nearest cached ancestor,
    // then compose the pending chain from parent to child. This avoids
    // recursion on deeply nested CAD assemblies.
    for component in &project.components {
        if world_by_id.contains_key(&component.id) {
            continue;
        }
        let mut chain = Vec::new();
        let mut current_id = component.id;
        let mut parent_world = AffineTransform::identity();

        loop {
            if let Some(cached) = world_by_id.get(&current_id) {
                parent_world = *cached;
                break;
            }
            let current = components_by_id
                .get(&current_id)
                .expect("project validation guarantees parent component references");
            chain.push(*current);
            match current.parent_component_id {
                Some(parent_id) => current_id = parent_id,
                None => break,
            }
        }

        for current in chain.into_iter().rev() {
            let world = parent_world.compose(AffineTransform::from_transform(&current.transform));
            if !world.is_finite() {
                return Err(GeometryQueryError::NonFiniteWorldTransform {
                    component_id: current.id,
                });
            }
            world_by_id.insert(current.id, world);
            parent_world = world;
        }
    }
    Ok(world_by_id)
}

fn transform_cylindrical_feature(
    component: &mecha_domain::Component,
    asset: &GeometryAsset,
    feature: &GeometryCylindricalFeature,
    world: AffineTransform,
) -> Option<CylindricalFeatureOccurrence> {
    let axis = normalize(feature.axis_direction)?;
    let reference_axis = least_aligned_axis(axis);
    let basis_a = normalize(cross(axis, reference_axis))?;
    let basis_b = cross(axis, basis_a);

    let transformed_axis = world.transform_vector(axis);
    let axis_scale = norm(transformed_axis);
    let direction_world = normalize(transformed_axis)?;
    let transformed_basis_a = world.transform_vector(basis_a);
    let transformed_basis_b = world.transform_vector(basis_b);
    let scale_a = norm(transformed_basis_a);
    let scale_b = norm(transformed_basis_b);
    if !scale_a.is_finite()
        || !scale_b.is_finite()
        || !axis_scale.is_finite()
        || scale_a <= f64::MIN_POSITIVE
        || scale_b <= f64::MIN_POSITIVE
        || axis_scale <= f64::MIN_POSITIVE
    {
        return None;
    }

    // A right circular cylinder remains circular only when its two transverse
    // basis directions stay equally scaled and orthogonal, and the transformed
    // axis remains normal to that transverse plane.
    const SHAPE_TOLERANCE: f64 = 1.0e-6;
    let transverse_scale = (scale_a + scale_b) * 0.5;
    let transverse_dot = dot(transformed_basis_a, transformed_basis_b);
    let axis_dot_a = dot(transformed_axis, transformed_basis_a);
    let axis_dot_b = dot(transformed_axis, transformed_basis_b);
    let circular = (scale_a - scale_b).abs() <= transverse_scale * SHAPE_TOLERANCE
        && transverse_dot.abs() <= scale_a * scale_b * SHAPE_TOLERANCE
        && axis_dot_a.abs() <= axis_scale * scale_a * SHAPE_TOLERANCE
        && axis_dot_b.abs() <= axis_scale * scale_b * SHAPE_TOLERANCE;
    if !circular {
        return None;
    }

    let axis_origin_world_m = world.transform_point(feature.axis_origin_m);
    let radius_world_m = feature.radius_m * transverse_scale;
    let axial_extent_world_m = [
        feature.axial_extent_m[0] * axis_scale,
        feature.axial_extent_m[1] * axis_scale,
    ];
    if !axis_origin_world_m.iter().all(|value| value.is_finite())
        || !radius_world_m.is_finite()
        || radius_world_m <= 0.0
        || !axial_extent_world_m.iter().all(|value| value.is_finite())
    {
        return None;
    }

    Some(CylindricalFeatureOccurrence {
        component_id: component.id,
        component_name: component.name.clone(),
        geometry_asset_id: asset.id,
        feature_source_id: feature.source_id.clone(),
        axis_origin_world_m,
        axis_direction_world: direction_world,
        radius_world_m,
        axial_extent_world_m,
    })
}

fn quaternion_matrix(rotation_xyzw: [f64; 4]) -> [[f64; 3]; 3] {
    let length = rotation_xyzw
        .iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt();
    let [x, y, z, w] = rotation_xyzw.map(|value| value / length);
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

fn matrix_multiply(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut output = [[0.0; 3]; 3];
    for (row_index, output_row) in output.iter_mut().enumerate() {
        for (column_index, output_value) in output_row.iter_mut().enumerate() {
            *output_value = a[row_index]
                .iter()
                .zip(b.iter().map(|row| row[column_index]))
                .map(|(left, right)| left * right)
                .sum();
        }
    }
    output
}

fn matrix_vector_multiply(matrix: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    [
        dot(matrix[0], vector),
        dot(matrix[1], vector),
        dot(matrix[2], vector),
    ]
}

fn axial_overlap(a: &CylindricalFeatureOccurrence, b: &CylindricalFeatureOccurrence) -> f64 {
    let reference_direction = a.axis_direction_world;
    let a_origin = dot(a.axis_origin_world_m, reference_direction);
    let b_origin = dot(b.axis_origin_world_m, reference_direction);
    let a_extent = [
        a_origin + a.axial_extent_world_m[0],
        a_origin + a.axial_extent_world_m[1],
    ];
    let b_start =
        b_origin + dot(b.axis_direction_world, reference_direction) * b.axial_extent_world_m[0];
    let b_end =
        b_origin + dot(b.axis_direction_world, reference_direction) * b.axial_extent_world_m[1];
    let b_extent = [b_start.min(b_end), b_start.max(b_end)];
    (a_extent[1].min(b_extent[1]) - a_extent[0].max(b_extent[0])).max(0.0)
}

fn least_aligned_axis(direction: [f64; 3]) -> [f64; 3] {
    let absolute = direction.map(f64::abs);
    if absolute[0] <= absolute[1] && absolute[0] <= absolute[2] {
        [1.0, 0.0, 0.0]
    } else if absolute[1] <= absolute[2] {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn normalize(vector: [f64; 3]) -> Option<[f64; 3]> {
    let length = norm(vector);
    if !length.is_finite() || length <= f64::MIN_POSITIVE {
        return None;
    }
    Some(scale(vector, 1.0 / length))
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(vector: [f64; 3]) -> f64 {
    dot(vector, vector).sqrt()
}

fn scale(vector: [f64; 3], amount: f64) -> [f64; 3] {
    [vector[0] * amount, vector[1] * amount, vector[2] * amount]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn subtract(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, Component, GeometryAsset, GeometryCylindricalFeature, GeometryFormat,
        LengthUnit, UpAxis,
    };

    fn asset_fixture() -> GeometryAsset {
        GeometryAsset {
            id: Uuid::new_v4(),
            name: "Cylindrical pin geometry".to_owned(),
            source_file_name: "pin.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: "a".repeat(64),
            source_byte_length: 1024,
            mesh_sha256: "b".repeat(64),
            mesh_byte_length: 84,
            brep_sha256: None,
            brep_byte_length: None,
            brep_format: None,
            brep_kernel_id: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "test".to_owned(),
            importer_version: "1".to_owned(),
            warnings: Vec::new(),
            cylindrical_features: vec![GeometryCylindricalFeature {
                source_id: "face:1".to_owned(),
                axis_origin_m: [0.0, 0.0, 0.0],
                axis_direction: [0.0, 0.0, 1.0],
                radius_m: 0.005,
                axial_extent_m: [0.0, 0.02],
            }],
            face_appearances: Vec::new(),
        }
    }

    fn project_with_component(component: Component, mut asset: GeometryAsset) -> ProjectDocument {
        let mut project = ProjectDocument::new("Cylinder query");
        asset.id = component.geometry_asset_id.unwrap();
        let mut component = component;
        component.geometry_asset_id = Some(asset.id);
        let body = AssemblyBody::new("Pin body", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.bodies.push(body.clone());
        project
            .reference_frames
            .push(mecha_domain::ReferenceFrame::new(
                "Origin",
                body.id,
                Transform::identity(),
            ));
        project
    }

    #[test]
    fn query_returns_root_definition_features_in_world_space() {
        let asset = asset_fixture();
        let component = Component::imported_part("Pin", asset.id, Transform::identity());
        let project = project_with_component(component, asset);
        let result = query_project_cylindrical_features(&project).unwrap();

        assert_eq!(result.features.len(), 1);
        assert!(result.skipped.is_empty());
        let feature = &result.features[0];
        assert_eq!(feature.component_name, "Pin");
        assert_eq!(feature.axis_origin_world_m, [0.0, 0.0, 0.0]);
        assert_eq!(feature.axis_direction_world, [0.0, 0.0, 1.0]);
        assert!((feature.radius_world_m - 0.005).abs() < 1.0e-12);
        assert_eq!(feature.axial_extent_world_m, [0.0, 0.02]);
    }

    #[test]
    fn query_composes_nested_rotated_placements_in_parent_order() {
        let asset = asset_fixture();
        let assembly = Component::assembly(
            "Rotated carrier",
            Transform {
                position_m: [1.0, 0.0, 0.0],
                rotation_xyzw: [
                    0.0,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                scale: [1.0; 3],
            },
        );
        let mut component = Component::imported_part(
            "Pin",
            asset.id,
            Transform {
                position_m: [1.0, 0.0, 0.0],
                ..Transform::identity()
            },
        );
        component.parent_component_id = Some(assembly.id);
        let mut project = ProjectDocument::new("Nested cylinder");
        project.components.extend([component.clone(), assembly]);
        let body = AssemblyBody::new("Pin body", component.id, true);
        project.bodies.push(body.clone());
        project
            .reference_frames
            .push(mecha_domain::ReferenceFrame::new(
                "Origin",
                body.id,
                Transform::identity(),
            ));
        project.geometry_assets.push(asset);

        let result = query_project_cylindrical_features(&project).unwrap();
        let feature = &result.features[0];
        assert!((feature.axis_origin_world_m[0] - 1.0).abs() < 1.0e-12);
        assert!((feature.axis_origin_world_m[1] - 1.0).abs() < 1.0e-12);
        assert!((feature.axis_origin_world_m[2]).abs() < 1.0e-12);
        assert!((feature.axis_direction_world[2] - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn query_applies_uniform_transverse_and_axial_scale_to_radius_and_extent() {
        let asset = asset_fixture();
        let component = Component::imported_part(
            "Scaled pin",
            asset.id,
            Transform {
                scale: [2.0, 2.0, 3.0],
                ..Transform::identity()
            },
        );
        let project = project_with_component(component, asset);
        let result = query_project_cylindrical_features(&project).unwrap();
        let feature = &result.features[0];
        assert!((feature.radius_world_m - 0.01).abs() < 1.0e-12);
        assert_eq!(feature.axial_extent_world_m, [0.0, 0.06]);
        assert_eq!(feature.axis_direction_world, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn query_skips_cylinders_distorted_into_elliptical_surfaces() {
        let asset = asset_fixture();
        let component = Component::imported_part(
            "Elliptical pin",
            asset.id,
            Transform {
                scale: [2.0, 1.0, 1.0],
                ..Transform::identity()
            },
        );
        let project = project_with_component(component.clone(), asset);
        let result = query_project_cylindrical_features(&project).unwrap();
        assert!(result.features.is_empty());
        assert_eq!(
            result.skipped,
            vec![SkippedCylindricalFeature {
                component_id: component.id,
                feature_source_id: "face:1".to_owned(),
                reason: CylindricalFeatureSkipReason::NonCircularWorldTransform,
            }]
        );
    }

    #[test]
    fn query_detects_elliptical_cylinder_after_nested_non_uniform_scale_and_rotation() {
        let asset = asset_fixture();
        let parent = Component::assembly(
            "Anisotropic carrier",
            Transform {
                scale: [2.0, 1.0, 1.0],
                ..Transform::identity()
            },
        );
        let mut child = Component::imported_part(
            "Rotated pin",
            asset.id,
            Transform {
                rotation_xyzw: [
                    0.0,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                ..Transform::identity()
            },
        );
        child.parent_component_id = Some(parent.id);
        let mut project = ProjectDocument::new("Nested anisotropic cylinder");
        project.components.extend([child.clone(), parent]);
        let body = AssemblyBody::new("Pin body", child.id, true);
        project.bodies.push(body.clone());
        project
            .reference_frames
            .push(mecha_domain::ReferenceFrame::new(
                "Origin",
                body.id,
                Transform::identity(),
            ));
        project.geometry_assets.push(asset);

        let result = query_project_cylindrical_features(&project).unwrap();
        assert!(result.features.is_empty());
        assert_eq!(result.skipped.len(), 1);
        assert_eq!(result.skipped[0].component_id, child.id);
        assert_eq!(
            result.skipped[0].reason,
            CylindricalFeatureSkipReason::NonCircularWorldTransform
        );
    }

    #[test]
    fn coaxial_candidate_query_uses_explicit_tolerances_and_never_creates_a_joint() {
        let asset = asset_fixture();
        let first = Component::imported_part("Shaft candidate", asset.id, Transform::identity());
        let second = Component::imported_part(
            "Bore candidate",
            asset.id,
            Transform {
                position_m: [0.0002, 0.0, 0.0],
                ..Transform::identity()
            },
        );
        let mut project = ProjectDocument::new("Coaxial surfaces");
        for component in [first.clone(), second.clone()] {
            let body = AssemblyBody::new(format!("{} body", component.name), component.id, false);
            project.components.push(component);
            project.bodies.push(body.clone());
            project
                .reference_frames
                .push(mecha_domain::ReferenceFrame::new(
                    "Origin",
                    body.id,
                    Transform::identity(),
                ));
        }
        project.bodies[0].grounded = true;
        project.geometry_assets.push(asset);

        let features = query_project_cylindrical_features(&project).unwrap();
        let candidates = find_coaxial_cylindrical_candidates(
            &features,
            CoaxialCandidateTolerance {
                axis_offset_m: 0.001,
                angular_rad: 0.01,
                radius_difference_m: 1.0e-9,
                minimum_axial_overlap_m: 0.01,
            },
        )
        .unwrap();
        assert_eq!(candidates.len(), 1);
        assert_eq!(candidates[0].feature_a.component_id, first.id);
        assert_eq!(candidates[0].feature_b.component_id, second.id);
        assert!((candidates[0].axis_offset_m - 0.0002).abs() < 1.0e-12);
        assert!((candidates[0].axial_overlap_m - 0.02).abs() < 1.0e-12);
        assert!(project.joints.is_empty());
    }

    #[test]
    fn candidate_query_rejects_non_finite_tolerances() {
        let query = CylindricalFeatureQuery::default();
        assert!(matches!(
            find_coaxial_cylindrical_candidates(
                &query,
                CoaxialCandidateTolerance {
                    axis_offset_m: f64::NAN,
                    angular_rad: 0.01,
                    radius_difference_m: 0.001,
                    minimum_axial_overlap_m: 0.0,
                }
            ),
            Err(GeometryQueryError::InvalidTolerance)
        ));
    }
}
