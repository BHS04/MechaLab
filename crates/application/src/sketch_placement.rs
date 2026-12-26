//! Rigid sketch-plane transform resolution.
//!
//! All transforms map local coordinates into their parent coordinate system.
//! Sketch entities stay in local 2D metres; this module resolves the rigid
//! attachment transform without baking component placement into geometry assets.

use mecha_domain::Transform;
use thiserror::Error;

const QUATERNION_TOLERANCE: f64 = 1.0e-6;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidTransform {
    pub translation_m: [f64; 3],
    /// Unit quaternion in xyzw order.
    pub rotation_xyzw: [f64; 4],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResolvedSketchPlane {
    pub origin_m: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub normal: [f64; 3],
}

impl ResolvedSketchPlane {
    /// Convert the resolved plane into the backend-neutral geometry contract.
    pub fn to_kernel_frame(self) -> Result<mecha_geometry::PlaneFrame3, SketchPlacementError> {
        let frame = mecha_geometry::PlaneFrame3 {
            origin_m: self.origin_m,
            x_axis_unit: self.x_axis,
            y_axis_unit: self.y_axis,
            normal_unit: self.normal,
        };
        frame
            .validate()
            .map_err(|_| SketchPlacementError::InvalidPlaneFrame)?;
        Ok(frame)
    }
}

#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum SketchPlacementError {
    #[error("sketch attachment has a missing frame, body or component")]
    MissingAttachment,
    #[error("sketch attachment contains a component cycle")]
    AttachmentCycle,
    #[error("sketch placement contains non-finite values")]
    NonFinite,
    #[error("sketch attachment must be rigid; scale must be exactly one")]
    NonRigidScale,
    #[error("sketch placement quaternion must be normalized")]
    InvalidRotation,
    #[error("resolved sketch plane is not a valid right-handed orthonormal frame")]
    InvalidPlaneFrame,
}

/// Resolve a body-local sketch to project coordinates, checking each link
/// independently so reciprocal scales cannot cancel and pass as rigid.
pub fn resolve_sketch_plane(
    project: &mecha_domain::ProjectDocument,
    frame_id: Option<uuid::Uuid>,
) -> Result<mecha_geometry::PlaneFrame3, SketchPlacementError> {
    let Some(id) = frame_id else {
        return Ok(mecha_geometry::PlaneFrame3::IDENTITY);
    };
    let frame = project
        .reference_frames
        .iter()
        .find(|item| item.id == id)
        .ok_or(SketchPlacementError::MissingAttachment)?;
    let body = project
        .bodies
        .iter()
        .find(|item| item.id == frame.body_id)
        .ok_or(SketchPlacementError::MissingAttachment)?;
    resolve_rigid_component_transform(project, body.component_id)?
        .compose(RigidTransform::from_transform(&frame.transform)?)
        .sketch_plane()
        .to_kernel_frame()
}

/// Resolve a rigid component and its ancestors to project coordinates.
pub fn resolve_rigid_component_transform(
    project: &mecha_domain::ProjectDocument,
    component_id: uuid::Uuid,
) -> Result<RigidTransform, SketchPlacementError> {
    let components: std::collections::HashMap<_, _> = project
        .components
        .iter()
        .map(|item| (item.id, item))
        .collect();
    let mut current = Some(component_id);
    let mut placement = RigidTransform::IDENTITY;
    let mut remaining = components.len();
    while let Some(id) = current {
        let component = components
            .get(&id)
            .ok_or(SketchPlacementError::MissingAttachment)?;
        remaining = remaining
            .checked_sub(1)
            .ok_or(SketchPlacementError::AttachmentCycle)?;
        placement = RigidTransform::from_transform(&component.transform)?.compose(placement);
        current = component.parent_component_id;
    }
    Ok(placement)
}

impl RigidTransform {
    pub const IDENTITY: Self = Self {
        translation_m: [0.0, 0.0, 0.0],
        rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
    };

    /// Convert a validated right-handed plane basis to a rigid placement.
    pub fn from_plane(frame: mecha_geometry::PlaneFrame3) -> Result<Self, SketchPlacementError> {
        frame
            .validate()
            .map_err(|_| SketchPlacementError::InvalidPlaneFrame)?;
        let [x, y, z] = [frame.x_axis_unit, frame.y_axis_unit, frame.normal_unit];
        // Rotation matrix columns are the local axes in parent coordinates.
        let trace = x[0] + y[1] + z[2];
        let q = if trace > 0.0 {
            let s = (trace + 1.0).sqrt() * 2.0;
            [
                (y[2] - z[1]) / s,
                (z[0] - x[2]) / s,
                (x[1] - y[0]) / s,
                s / 4.0,
            ]
        } else if x[0] >= y[1] && x[0] >= z[2] {
            let s = (1.0 + x[0] - y[1] - z[2]).sqrt() * 2.0;
            [
                s / 4.0,
                (y[0] + x[1]) / s,
                (z[0] + x[2]) / s,
                (y[2] - z[1]) / s,
            ]
        } else if y[1] >= z[2] {
            let s = (1.0 + y[1] - x[0] - z[2]).sqrt() * 2.0;
            [
                (y[0] + x[1]) / s,
                s / 4.0,
                (z[1] + y[2]) / s,
                (z[0] - x[2]) / s,
            ]
        } else {
            let s = (1.0 + z[2] - x[0] - y[1]).sqrt() * 2.0;
            [
                (z[0] + x[2]) / s,
                (z[1] + y[2]) / s,
                s / 4.0,
                (x[1] - y[0]) / s,
            ]
        };
        let norm = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        let result = Self::from_transform(&Transform {
            position_m: frame.origin_m,
            rotation_xyzw: q.map(|v| v / norm),
            scale: [1.0; 3],
        })?;
        let actual = result.sketch_plane().to_kernel_frame()?;
        if [actual.x_axis_unit, actual.y_axis_unit, actual.normal_unit]
            .into_iter()
            .zip([x, y, z])
            .any(|(a, b)| (0..3).any(|i| (a[i] - b[i]).abs() > 1e-6))
        {
            return Err(SketchPlacementError::InvalidPlaneFrame);
        }
        Ok(result)
    }

    pub fn from_transform(value: &Transform) -> Result<Self, SketchPlacementError> {
        if value
            .position_m
            .iter()
            .chain(value.rotation_xyzw.iter())
            .chain(value.scale.iter())
            .any(|component| !component.is_finite())
        {
            return Err(SketchPlacementError::NonFinite);
        }
        if value.scale != [1.0; 3] {
            return Err(SketchPlacementError::NonRigidScale);
        }
        let norm = value
            .rotation_xyzw
            .iter()
            .map(|component| component * component)
            .sum::<f64>()
            .sqrt();
        if (norm - 1.0).abs() > QUATERNION_TOLERANCE {
            return Err(SketchPlacementError::InvalidRotation);
        }
        Ok(Self {
            translation_m: value.position_m,
            rotation_xyzw: value.rotation_xyzw,
        })
    }

    /// Compose parent<-middle with middle<-local to produce parent<-local.
    #[must_use]
    pub fn compose(self, local: Self) -> Self {
        Self {
            translation_m: add(
                self.translation_m,
                rotate(self.rotation_xyzw, local.translation_m),
            ),
            rotation_xyzw: multiply(self.rotation_xyzw, local.rotation_xyzw),
        }
    }

    #[must_use]
    pub fn inverse(self) -> Self {
        let inverse_rotation = conjugate(self.rotation_xyzw);
        Self {
            translation_m: rotate(inverse_rotation, scale(self.translation_m, -1.0)),
            rotation_xyzw: inverse_rotation,
        }
    }

    #[must_use]
    pub fn transform_point(self, point_m: [f64; 3]) -> [f64; 3] {
        add(self.translation_m, rotate(self.rotation_xyzw, point_m))
    }

    #[must_use]
    pub fn transform_vector(self, vector: [f64; 3]) -> [f64; 3] {
        rotate(self.rotation_xyzw, vector)
    }

    /// Resolve sketch-local coordinates into target-solid-local coordinates.
    /// Both arguments map their local coordinates into the same project space.
    #[must_use]
    pub fn relative_to(self, target_to_project: Self) -> Self {
        target_to_project.inverse().compose(self)
    }

    #[must_use]
    pub fn sketch_plane(self) -> ResolvedSketchPlane {
        let x_axis = self.transform_vector([1.0, 0.0, 0.0]);
        let y_axis = self.transform_vector([0.0, 1.0, 0.0]);
        ResolvedSketchPlane {
            origin_m: self.translation_m,
            x_axis,
            y_axis,
            normal: cross(x_axis, y_axis),
        }
    }
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(v: [f64; 3], factor: f64) -> [f64; 3] {
    [v[0] * factor, v[1] * factor, v[2] * factor]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn conjugate(q: [f64; 4]) -> [f64; 4] {
    [-q[0], -q[1], -q[2], q[3]]
}

fn multiply(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

fn rotate(q: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    // Optimized q*v*q-conjugate form; avoids allocating an intermediate quaternion.
    let qv = [q[0], q[1], q[2]];
    let t = scale(cross(qv, vector), 2.0);
    add(vector, add(scale(t, q[3]), cross(qv, t)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: [f64; 3], expected: [f64; 3]) {
        for (actual, expected) in actual.into_iter().zip(expected) {
            assert!((actual - expected).abs() < 1.0e-9);
        }
    }

    fn transform(position_m: [f64; 3], rotation_xyzw: [f64; 4]) -> Transform {
        Transform {
            position_m,
            rotation_xyzw,
            scale: [1.0; 3],
        }
    }

    #[test]
    fn resolves_nested_body_and_rejects_scaled_or_broken_attachments() {
        use mecha_domain::{AssemblyBody, Component, ProjectDocument, ReferenceFrame};

        let mut project = ProjectDocument::new("Placement");
        let mut parent = Component::placeholder("Parent");
        parent.transform = transform([1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]);
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(parent.id);
        child.transform.position_m = [0.2, 0.1, 0.0];
        let body = AssemblyBody::new("Body", child.id, true);
        let mut frame = ReferenceFrame::new("Top", body.id, Transform::identity());
        frame.transform.position_m = [0.0, 0.0, 0.05];
        let id = Some(frame.id);
        project.components.extend([parent, child]);
        project.bodies.push(body);
        project.reference_frames.push(frame);
        let plane = resolve_sketch_plane(&project, id).unwrap();
        close(plane.origin_m, [0.8, -0.1, 0.05]);
        close(plane.x_axis_unit, [-1.0, 0.0, 0.0]);
        project.components[0].transform.scale = [2.0; 3];
        project.components[1].transform.scale = [0.5; 3];
        assert_eq!(
            resolve_sketch_plane(&project, id),
            Err(SketchPlacementError::NonRigidScale)
        );
        project.components.clear();
        assert_eq!(
            resolve_sketch_plane(&project, id),
            Err(SketchPlacementError::MissingAttachment)
        );
    }

    #[test]
    fn resolves_translated_sketch_plane() {
        let placement =
            RigidTransform::from_transform(&transform([0.1, -0.2, 0.3], [0.0, 0.0, 0.0, 1.0]))
                .unwrap();
        let plane = placement.sketch_plane();
        close(plane.origin_m, [0.1, -0.2, 0.3]);
        close(plane.x_axis, [1.0, 0.0, 0.0]);
        close(plane.y_axis, [0.0, 1.0, 0.0]);
        close(plane.normal, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn resolves_ninety_degree_rotation_about_x() {
        let half = std::f64::consts::FRAC_PI_4;
        let placement = RigidTransform::from_transform(&transform(
            [0.0; 3],
            [half.sin(), 0.0, 0.0, half.cos()],
        ))
        .unwrap();
        let plane = placement.sketch_plane();
        close(plane.x_axis, [1.0, 0.0, 0.0]);
        close(plane.y_axis, [0.0, 0.0, 1.0]);
        close(plane.normal, [0.0, -1.0, 0.0]);
    }

    #[test]
    fn relative_transform_handles_distinct_but_coincident_frames() {
        let identity = RigidTransform::IDENTITY;
        let sketch =
            RigidTransform::from_transform(&transform([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]))
                .unwrap();
        let target =
            RigidTransform::from_transform(&transform([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]))
                .unwrap();
        let relative = sketch.relative_to(target);
        close(
            relative.transform_point([0.02, 0.03, 0.0]),
            [0.02, 0.03, 0.0],
        );
        assert_eq!(relative, identity);
    }

    #[test]
    fn resolved_sketch_plane_converts_to_backend_neutral_frame() {
        let half = std::f64::consts::FRAC_PI_4;
        let placement = RigidTransform::from_transform(&transform(
            [0.1, 0.2, 0.3],
            [half.sin(), 0.0, 0.0, half.cos()],
        ))
        .unwrap();
        let frame = placement.sketch_plane().to_kernel_frame().unwrap();
        frame.validate().unwrap();
        close(frame.origin_m, [0.1, 0.2, 0.3]);
        close(frame.normal_unit, [0.0, -1.0, 0.0]);
    }

    #[test]
    fn plane_to_quaternion_round_trips_all_matrix_branches() {
        for rotation in [
            [0., 0., 0., 1.],
            [1., 0., 0., 0.],
            [0., 1., 0., 0.],
            [0., 0., 1., 0.],
            [0.5, 0.5, 0.5, 0.5],
        ] {
            let original = RigidTransform {
                translation_m: [0.02, -0.03, 0.04],
                rotation_xyzw: rotation,
            };
            let frame = original.sketch_plane().to_kernel_frame().unwrap();
            let restored = RigidTransform::from_plane(frame).unwrap().sketch_plane();
            close(restored.origin_m, frame.origin_m);
            close(restored.x_axis, frame.x_axis_unit);
            close(restored.y_axis, frame.y_axis_unit);
            close(restored.normal, frame.normal_unit);
        }
        let mut bad = mecha_geometry::PlaneFrame3::IDENTITY;
        bad.normal_unit = [0., 0., -1.];
        assert_eq!(
            RigidTransform::from_plane(bad),
            Err(SketchPlacementError::InvalidPlaneFrame)
        );
    }

    #[test]
    fn composition_and_inverse_round_trip_points() {
        let half = std::f64::consts::FRAC_PI_4;
        let parent = RigidTransform::from_transform(&transform(
            [1.0, 2.0, 3.0],
            [0.0, 0.0, half.sin(), half.cos()],
        ))
        .unwrap();
        let local =
            RigidTransform::from_transform(&transform([0.5, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]))
                .unwrap();
        let composed = parent.compose(local);
        let point = [0.25, 0.75, -0.5];
        close(
            composed
                .inverse()
                .transform_point(composed.transform_point(point)),
            point,
        );
    }

    #[test]
    fn rejects_non_rigid_scale_and_invalid_quaternion() {
        let mut scaled = Transform::identity();
        scaled.scale = [1.0, 2.0, 1.0];
        assert_eq!(
            RigidTransform::from_transform(&scaled),
            Err(SketchPlacementError::NonRigidScale)
        );

        let mut invalid = Transform::identity();
        invalid.rotation_xyzw = [0.0, 0.0, 0.0, 2.0];
        assert_eq!(
            RigidTransform::from_transform(&invalid),
            Err(SketchPlacementError::InvalidRotation)
        );
    }
}
