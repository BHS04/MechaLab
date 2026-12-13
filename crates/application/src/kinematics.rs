//! Project-aware mating-frame diagnostics.
//!
//! This module adapts persisted component/body/frame/joint records into the
//! backend-independent kinematics service. It is read-only: it reports
//! compatibility residuals and never moves components or rewrites frames.

use std::collections::{HashMap, HashSet};

use mecha_domain::{
    AssemblyBody, Component, JointType, ProjectDocument, ReferenceFrame, Transform,
};
use mecha_kinematics::{
    AssemblyModel, Body as KinematicBody, Joint as KinematicJoint, JointKind, KinematicMode,
    MatingFrameError, MatingFramePose, MatingFrameReport, MatingFrameTolerance, MobilityError,
    MobilityReport, analyze_mobility, validate_mating_frames,
};
use mecha_project::validate_project;
use thiserror::Error;
use uuid::Uuid;

/// Bound parent-chain traversal even for an invalid or hostile in-memory
/// document. Persisted projects are validated separately before this query.
pub const MAX_PROJECT_COMPONENT_HIERARCHY_DEPTH: usize = 512;

#[derive(Clone, Debug, PartialEq)]
pub struct ProjectJointMatingFrameReport {
    pub joint_id: Uuid,
    pub joint_name: String,
    pub body_a_id: Uuid,
    pub body_b_id: Uuid,
    pub frame_a_id: Uuid,
    pub frame_b_id: Uuid,
    pub report: MatingFrameReport,
}

#[derive(Debug, Error, PartialEq)]
pub enum ProjectKinematicsError {
    #[error("project validation failed before mating-frame analysis: {0}")]
    InvalidProject(String),
    #[error("joint {joint_id} references missing body {body_id}")]
    MissingBody { joint_id: Uuid, body_id: Uuid },
    #[error("joint {joint_id} references missing frame {frame_id}")]
    MissingFrame { joint_id: Uuid, frame_id: Uuid },
    #[error(
        "joint {joint_id} assigns frame {frame_id} to body {actual_body_id}, not {expected_body_id}"
    )]
    FrameBodyMismatch {
        joint_id: Uuid,
        frame_id: Uuid,
        expected_body_id: Uuid,
        actual_body_id: Uuid,
    },
    #[error("body {body_id} references missing component {component_id}")]
    MissingBodyComponent { body_id: Uuid, component_id: Uuid },
    #[error("component {component_id} is missing from the project")]
    MissingComponent { component_id: Uuid },
    #[error("component hierarchy contains a cycle involving {component_id}")]
    ComponentHierarchyCycle { component_id: Uuid },
    #[error("component hierarchy for {component_id} exceeds the {max_depth} level analysis limit")]
    ComponentHierarchyTooDeep {
        component_id: Uuid,
        max_depth: usize,
    },
    #[error(
        "{entity} {id} has non-unit scale; rigid-body mating frames do not support scaled ancestors"
    )]
    NonRigidScale { entity: &'static str, id: Uuid },
    #[error(transparent)]
    MatingFrame(#[from] MatingFrameError),
    #[error(transparent)]
    Mobility(#[from] MobilityError),
}

/// Analyze nominal assembly mobility from the persisted body/joint graph.
///
/// This applies the Grübler–Kutzbach assumptions implemented by the
/// kinematics crate. It does not use mating-frame geometry or Jacobian rank;
/// a zero nominal DOF is not proof that a nonlinear assembly is solvable.
pub fn analyze_project_mobility(
    project: &ProjectDocument,
    mode: KinematicMode,
) -> Result<MobilityReport, ProjectKinematicsError> {
    validate_project(project)
        .map_err(|error| ProjectKinematicsError::InvalidProject(error.to_string()))?;

    let bodies = project
        .bodies
        .iter()
        .map(|body| KinematicBody {
            id: body.id,
            name: body.name.clone(),
            grounded: body.grounded,
        })
        .collect();
    let joints = project
        .joints
        .iter()
        .map(|joint| KinematicJoint {
            id: joint.id,
            name: joint.name.clone(),
            body_a: joint.body_a_id,
            body_b: joint.body_b_id,
            kind: to_kinematic_joint_kind(joint.kind),
        })
        .collect();
    let model = AssemblyModel::new(mode, bodies, joints);
    Ok(analyze_mobility(&model)?)
}

/// Validate every persisted joint's mating frames in project world space.
///
/// Component transforms are composed from the root assembly down to the
/// body's component, then the body-local reference-frame transform is
/// composed on top. All positions are meters and all rotations are active
/// local-to-parent [x,y,z,w] quaternions. Scaled component/frame transforms are
/// rejected because this rigid-body solver does not model scaled bodies.
///
/// The result order follows project.joints. This query does not mutate the
/// project and does not apply suggested corrections.
pub fn validate_project_mating_frames(
    project: &ProjectDocument,
    tolerance: MatingFrameTolerance,
) -> Result<Vec<ProjectJointMatingFrameReport>, ProjectKinematicsError> {
    if !tolerance.translation_m.is_finite()
        || !tolerance.angle_rad.is_finite()
        || tolerance.translation_m < 0.0
        || tolerance.angle_rad < 0.0
    {
        return Err(MatingFrameError::InvalidTolerance.into());
    }
    validate_project(project)
        .map_err(|error| ProjectKinematicsError::InvalidProject(error.to_string()))?;

    let components_by_id: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    let bodies_by_id: HashMap<Uuid, &AssemblyBody> =
        project.bodies.iter().map(|body| (body.id, body)).collect();
    let frames_by_id: HashMap<Uuid, &ReferenceFrame> = project
        .reference_frames
        .iter()
        .map(|frame| (frame.id, frame))
        .collect();
    let mut component_world_cache = HashMap::with_capacity(project.components.len());
    let mut reports = Vec::with_capacity(project.joints.len());

    for joint in &project.joints {
        let body_a =
            bodies_by_id
                .get(&joint.body_a_id)
                .ok_or(ProjectKinematicsError::MissingBody {
                    joint_id: joint.id,
                    body_id: joint.body_a_id,
                })?;
        let body_b =
            bodies_by_id
                .get(&joint.body_b_id)
                .ok_or(ProjectKinematicsError::MissingBody {
                    joint_id: joint.id,
                    body_id: joint.body_b_id,
                })?;
        let frame_a =
            frames_by_id
                .get(&joint.frame_a_id)
                .ok_or(ProjectKinematicsError::MissingFrame {
                    joint_id: joint.id,
                    frame_id: joint.frame_a_id,
                })?;
        let frame_b =
            frames_by_id
                .get(&joint.frame_b_id)
                .ok_or(ProjectKinematicsError::MissingFrame {
                    joint_id: joint.id,
                    frame_id: joint.frame_b_id,
                })?;

        validate_frame_ownership(joint.id, frame_a, body_a.id)?;
        validate_frame_ownership(joint.id, frame_b, body_b.id)?;

        let component_a = components_by_id.get(&body_a.component_id).ok_or(
            ProjectKinematicsError::MissingBodyComponent {
                body_id: body_a.id,
                component_id: body_a.component_id,
            },
        )?;
        let component_b = components_by_id.get(&body_b.component_id).ok_or(
            ProjectKinematicsError::MissingBodyComponent {
                body_id: body_b.id,
                component_id: body_b.component_id,
            },
        )?;

        let world_component_a = component_world_transform(
            component_a.id,
            &components_by_id,
            &mut component_world_cache,
        )?;
        let world_component_b = component_world_transform(
            component_b.id,
            &components_by_id,
            &mut component_world_cache,
        )?;
        let world_frame_a = compose_rigid(&world_component_a, &frame_a.transform);
        let world_frame_b = compose_rigid(&world_component_b, &frame_b.transform);

        let report = validate_mating_frames(
            to_kinematic_joint_kind(joint.kind),
            MatingFramePose::new(world_frame_a.position_m, world_frame_a.rotation_xyzw),
            MatingFramePose::new(world_frame_b.position_m, world_frame_b.rotation_xyzw),
            tolerance,
        )?;

        reports.push(ProjectJointMatingFrameReport {
            joint_id: joint.id,
            joint_name: joint.name.clone(),
            body_a_id: joint.body_a_id,
            body_b_id: joint.body_b_id,
            frame_a_id: joint.frame_a_id,
            frame_b_id: joint.frame_b_id,
            report,
        });
    }

    Ok(reports)
}

fn validate_frame_ownership(
    joint_id: Uuid,
    frame: &ReferenceFrame,
    expected_body_id: Uuid,
) -> Result<(), ProjectKinematicsError> {
    if frame.body_id != expected_body_id {
        return Err(ProjectKinematicsError::FrameBodyMismatch {
            joint_id,
            frame_id: frame.id,
            expected_body_id,
            actual_body_id: frame.body_id,
        });
    }
    validate_unit_scale("reference frame", frame.id, frame.transform.scale)
}

fn component_world_transform(
    component_id: Uuid,
    components_by_id: &HashMap<Uuid, &Component>,
    cache: &mut HashMap<Uuid, Transform>,
) -> Result<Transform, ProjectKinematicsError> {
    if let Some(transform) = cache.get(&component_id) {
        return Ok(transform.clone());
    }

    let mut path = Vec::new();
    let mut active = HashSet::new();
    let mut cursor = Some(component_id);
    let mut world = Transform::identity();

    while let Some(id) = cursor {
        if let Some(cached) = cache.get(&id) {
            world = cached.clone();
            break;
        }
        if !active.insert(id) {
            return Err(ProjectKinematicsError::ComponentHierarchyCycle { component_id: id });
        }
        if path.len() >= MAX_PROJECT_COMPONENT_HIERARCHY_DEPTH {
            return Err(ProjectKinematicsError::ComponentHierarchyTooDeep {
                component_id,
                max_depth: MAX_PROJECT_COMPONENT_HIERARCHY_DEPTH,
            });
        }
        let component = components_by_id
            .get(&id)
            .ok_or(ProjectKinematicsError::MissingComponent { component_id: id })?;
        validate_unit_scale("component", component.id, component.transform.scale)?;
        path.push(id);
        cursor = component.parent_component_id;
    }

    for id in path.into_iter().rev() {
        let component = components_by_id
            .get(&id)
            .expect("component IDs were resolved while building the chain");
        world = compose_rigid(&world, &component.transform);
        cache.insert(id, world.clone());
    }

    cache
        .get(&component_id)
        .cloned()
        .ok_or(ProjectKinematicsError::MissingComponent { component_id })
}

fn validate_unit_scale(
    entity: &'static str,
    id: Uuid,
    scale: [f64; 3],
) -> Result<(), ProjectKinematicsError> {
    const SCALE_TOLERANCE: f64 = 1.0e-9;
    if scale
        .iter()
        .any(|value| !value.is_finite() || (*value - 1.0).abs() > SCALE_TOLERANCE)
    {
        return Err(ProjectKinematicsError::NonRigidScale { entity, id });
    }
    Ok(())
}

fn compose_rigid(parent: &Transform, local: &Transform) -> Transform {
    // Project schema validation permits a small quaternion normalization
    // tolerance. Normalize here before applying rotation and multiplication
    // so the stricter kinematics pose validator receives a true unit quaternion.
    let parent_rotation = normalize_quaternion(parent.rotation_xyzw);
    let local_rotation = normalize_quaternion(local.rotation_xyzw);
    let rotated_position = rotate_vector(parent_rotation, local.position_m);
    Transform {
        position_m: [
            parent.position_m[0] + rotated_position[0],
            parent.position_m[1] + rotated_position[1],
            parent.position_m[2] + rotated_position[2],
        ],
        rotation_xyzw: normalize_quaternion(multiply_quaternions(
            parent_rotation,
            local_rotation,
        )),
        scale: [1.0, 1.0, 1.0],
    }
}

fn normalize_quaternion(rotation: [f64; 4]) -> [f64; 4] {
    let norm = rotation.iter().map(|value| value * value).sum::<f64>().sqrt();
    [
        rotation[0] / norm,
        rotation[1] / norm,
        rotation[2] / norm,
        rotation[3] / norm,
    ]
}

fn multiply_quaternions(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

fn rotate_vector(rotation: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = rotation;
    let axis = [x, y, z];
    let cross_a = [
        axis[1] * vector[2] - axis[2] * vector[1],
        axis[2] * vector[0] - axis[0] * vector[2],
        axis[0] * vector[1] - axis[1] * vector[0],
    ];
    let cross_b = [
        axis[1] * cross_a[2] - axis[2] * cross_a[1],
        axis[2] * cross_a[0] - axis[0] * cross_a[2],
        axis[0] * cross_a[1] - axis[1] * cross_a[0],
    ];
    [
        vector[0] + 2.0 * w * cross_a[0] + 2.0 * cross_b[0],
        vector[1] + 2.0 * w * cross_a[1] + 2.0 * cross_b[1],
        vector[2] + 2.0 * w * cross_a[2] + 2.0 * cross_b[2],
    ]
}

fn to_kinematic_joint_kind(kind: JointType) -> JointKind {
    match kind {
        JointType::Fixed => JointKind::Fixed,
        JointType::Revolute => JointKind::Revolute,
        JointType::Prismatic => JointKind::Prismatic,
        JointType::Cylindrical => JointKind::Cylindrical,
        JointType::Universal => JointKind::Universal,
        JointType::Spherical => JointKind::Spherical,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{AssemblyBody, AssemblyJoint, Component, ProjectDocument, ReferenceFrame};

    fn transform(position_m: [f64; 3], rotation_xyzw: [f64; 4]) -> Transform {
        Transform {
            position_m,
            rotation_xyzw,
            scale: [1.0; 3],
        }
    }

    #[test]
    fn project_mobility_query_maps_saved_bodies_and_joints_into_spatial_analysis() {
        let mut project = ProjectDocument::new("Project mobility");
        let ground_component = Component::placeholder("Ground");
        let link_component = Component::placeholder("Link");
        project
            .components
            .extend([ground_component.clone(), link_component.clone()]);
        let ground = AssemblyBody::new("Ground body", ground_component.id, true);
        let link = AssemblyBody::new("Link body", link_component.id, false);
        let frame_ground = ReferenceFrame::new("Ground datum", ground.id, Transform::identity());
        let frame_link = ReferenceFrame::new("Link datum", link.id, Transform::identity());
        project.bodies.extend([ground.clone(), link.clone()]);
        project
            .reference_frames
            .extend([frame_ground.clone(), frame_link.clone()]);
        project.joints.push(AssemblyJoint::new(
            "Input revolute",
            JointType::Revolute,
            ground.id,
            link.id,
            frame_ground.id,
            frame_link.id,
        ));

        let report =
            analyze_project_mobility(&project, KinematicMode::Spatial).expect("valid body graph");
        assert_eq!(report.body_count, 2);
        assert_eq!(report.joint_count, 1);
        assert_eq!(report.nominal_mobility, 1);
        assert_eq!(report.connected_body_ids, vec![ground.id, link.id]);
        assert!(report.disconnected_body_ids.is_empty());
    }

    #[test]
    fn project_mobility_query_reports_disconnected_bodies() {
        let mut project = ProjectDocument::new("Disconnected assembly");
        let ground_component = Component::placeholder("Ground");
        let loose_component = Component::placeholder("Loose");
        project
            .components
            .extend([ground_component.clone(), loose_component.clone()]);
        let ground = AssemblyBody::new("Ground body", ground_component.id, true);
        let loose = AssemblyBody::new("Loose body", loose_component.id, false);
        project.bodies.extend([ground.clone(), loose.clone()]);

        let report =
            analyze_project_mobility(&project, KinematicMode::Spatial).expect("valid body graph");
        assert_eq!(report.disconnected_body_ids, vec![loose.id]);
        assert!(report.nominal_mobility > 0);
    }

    #[test]
    fn mating_frame_query_rejects_invalid_tolerance_even_without_joints() {
        let project = ProjectDocument::new("No joints");
        let error = validate_project_mating_frames(&project, MatingFrameTolerance::new(-1.0, 0.01))
            .expect_err("negative tolerance is invalid for an empty assembly too");
        assert_eq!(
            error,
            ProjectKinematicsError::MatingFrame(MatingFrameError::InvalidTolerance)
        );
    }

    #[test]
    fn mating_frame_query_composes_nested_component_and_body_local_frame_transforms() {
        let mut project = ProjectDocument::new("Mating frame adapter");
        let quarter_turn_z = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];

        let carrier = Component::assembly("Carrier", transform([1.0, 0.0, 0.0], quarter_turn_z));
        let mut moving_component = Component::placeholder("Moving component");
        moving_component.parent_component_id = Some(carrier.id);
        moving_component.transform = transform([1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]);
        let mut fixed_component = Component::placeholder("Ground component");
        fixed_component.transform = transform([0.0, 1.0, 0.0], quarter_turn_z);
        project
            .components
            .extend([carrier, moving_component.clone(), fixed_component.clone()]);

        let body_a = AssemblyBody::new("Ground body", fixed_component.id, true);
        let body_b = AssemblyBody::new("Moving body", moving_component.id, false);
        let frame_a = ReferenceFrame::new("Ground datum", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new(
            "Moving datum",
            body_b.id,
            transform([0.0, 1.0, 0.0], Transform::identity().rotation_xyzw),
        );
        let joint = AssemblyJoint::new(
            "Ground revolute",
            JointType::Revolute,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        );
        project.bodies.extend([body_a, body_b]);
        project.reference_frames.extend([frame_a, frame_b]);
        project.joints.push(joint);

        let reports = validate_project_mating_frames(&project, MatingFrameTolerance::default())
            .expect("valid assembly mating frames");
        assert_eq!(reports.len(), 1);
        assert!(reports[0].report.is_compatible());
        assert!(reports[0].report.translation_residual_m < 1.0e-12);
        assert!(reports[0].report.axis_residual_rad.unwrap() < 1.0e-12);
    }

    #[test]
    fn mating_frame_query_reports_incompatible_translation_without_mutating_project() {
        let mut project = ProjectDocument::new("Mating frame residual");
        let component_a = Component::placeholder("A");
        let mut component_b = Component::placeholder("B");
        component_b.transform.position_m = [0.005, 0.0, 0.0];
        project
            .components
            .extend([component_a.clone(), component_b.clone()]);

        let body_a = AssemblyBody::new("Body A", component_a.id, true);
        let body_b = AssemblyBody::new("Body B", component_b.id, false);
        let frame_a = ReferenceFrame::new("A", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new("B", body_b.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Revolute",
            JointType::Revolute,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        );
        project.bodies.extend([body_a, body_b]);
        project.reference_frames.extend([frame_a, frame_b]);
        project.joints.push(joint);

        let before = project.clone();
        let reports = validate_project_mating_frames(&project, MatingFrameTolerance::default())
            .expect("valid but incompatible frame poses return a report");
        assert!(!reports[0].report.is_compatible());
        assert!(
            reports[0]
                .report
                .violations
                .contains(&mecha_kinematics::MatingFrameViolation::TranslationResidual)
        );
        assert_eq!(project, before);
    }

    #[test]
    fn mating_frame_query_normalizes_quaternions_accepted_by_project_schema() {
        let mut project = ProjectDocument::new("Quaternion normalization boundary");
        let component_a = Component::placeholder("Ground");
        let mut component_b = Component::placeholder("Link");
        // validate_project accepts norms within 1e-3; the kinematics core uses
        // a stricter 1e-6 tolerance and expects this adapter to normalize it.
        component_b.transform.rotation_xyzw = [0.0, 0.0, 0.0, 1.0002];
        project
            .components
            .extend([component_a.clone(), component_b.clone()]);
        let body_a = AssemblyBody::new("Ground body", component_a.id, true);
        let body_b = AssemblyBody::new("Link body", component_b.id, false);
        let frame_a = ReferenceFrame::new("Ground datum", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new("Link datum", body_b.id, Transform::identity());
        project.bodies.extend([body_a.clone(), body_b.clone()]);
        project
            .reference_frames
            .extend([frame_a.clone(), frame_b.clone()]);
        project.joints.push(AssemblyJoint::new(
            "Fixed",
            JointType::Fixed,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        ));

        let reports = validate_project_mating_frames(&project, MatingFrameTolerance::default())
            .expect("project-valid quaternion should be normalized by adapter");
        assert_eq!(reports.len(), 1);
        assert!(reports[0].report.is_compatible());
        assert!(reports[0]
            .report
            .orientation_residual_rad
            .is_some_and(|angle| angle < 1.0e-12));
    }

    #[test]
    fn mating_frame_query_rejects_scaled_rigid_body_ancestors() {
        let mut project = ProjectDocument::new("Scaled rigid body");
        let mut component = Component::placeholder("Scaled body");
        component.transform.scale = [2.0, 1.0, 1.0];
        project.components.push(component.clone());
        let body = AssemblyBody::new("Body", component.id, true);
        project.bodies.push(body);

        // A joint-free project is still valid and needs no frame traversal.
        assert!(
            validate_project_mating_frames(&project, MatingFrameTolerance::default())
                .expect("no joints to validate")
                .is_empty()
        );

        let other = Component::placeholder("Other body");
        project.components.push(other.clone());
        let body_b = AssemblyBody::new("Other body", other.id, false);
        let frame_a = ReferenceFrame::new("Scaled datum", body.id, Transform::identity());
        let frame_b = ReferenceFrame::new("Other datum", body_b.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Fixed",
            JointType::Fixed,
            body.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        );
        project.bodies.push(body_b);
        project.reference_frames.extend([frame_a, frame_b]);
        project.joints.push(joint);

        assert!(matches!(
            validate_project_mating_frames(&project, MatingFrameTolerance::default()),
            Err(ProjectKinematicsError::NonRigidScale {
                entity: "component",
                ..
            })
        ));
    }

    #[test]
    fn mating_frame_query_rejects_frame_body_mismatch() {
        let mut project = ProjectDocument::new("Frame ownership");
        let component_a = Component::placeholder("A");
        let component_b = Component::placeholder("B");
        project
            .components
            .extend([component_a.clone(), component_b.clone()]);
        let body_a = AssemblyBody::new("Body A", component_a.id, true);
        let body_b = AssemblyBody::new("Body B", component_b.id, false);
        let frame_a = ReferenceFrame::new("A", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new("B", body_a.id, Transform::identity());
        project.bodies.extend([body_a.clone(), body_b.clone()]);
        project
            .reference_frames
            .extend([frame_a.clone(), frame_b.clone()]);
        project.joints.push(AssemblyJoint::new(
            "Bad joint",
            JointType::Revolute,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        ));

        assert!(matches!(
            validate_project_mating_frames(&project, MatingFrameTolerance::default()),
            Err(ProjectKinematicsError::InvalidProject(_))
        ));
    }

    #[test]
    fn mating_frame_query_rejects_scaled_reference_frame() {
        let mut project = ProjectDocument::new("Scaled reference frame");
        let component_a = Component::placeholder("A");
        let component_b = Component::placeholder("B");
        project.components.extend([component_a.clone(), component_b.clone()]);
        let body_a = AssemblyBody::new("Body A", component_a.id, true);
        let body_b = AssemblyBody::new("Body B", component_b.id, false);
        let mut frame_a = ReferenceFrame::new("A", body_a.id, Transform::identity());
        frame_a.transform.scale = [1.0, 2.0, 1.0];
        let frame_b = ReferenceFrame::new("B", body_b.id, Transform::identity());
        project.bodies.extend([body_a.clone(), body_b.clone()]);
        project
            .reference_frames
            .extend([frame_a.clone(), frame_b.clone()]);
        project.joints.push(AssemblyJoint::new(
            "Bad frame scale",
            JointType::Fixed,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        ));

        assert!(matches!(
            validate_project_mating_frames(&project, MatingFrameTolerance::default()),
            Err(ProjectKinematicsError::NonRigidScale {
                entity: "reference frame",
                ..
            })
        ));
    }
}
