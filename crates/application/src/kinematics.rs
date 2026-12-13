//! Project-aware mating-frame diagnostics.
//!
//! This module adapts persisted component/body/frame/joint records into the
//! backend-independent kinematics service. It is read-only: it reports
//! compatibility residuals and never moves components or rewrites frames.

use std::collections::{HashMap, HashSet};

use crate::{CommandReceipt, DocumentCommand, DocumentSession, SessionError};
use mecha_domain::{
    AssemblyBody, Component, ComponentKind, JointType, ProjectDocument, ReferenceFrame, Transform,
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

#[derive(Clone, Debug, PartialEq)]
pub struct MatingFrameCorrectionJointImpact {
    pub joint_id: Uuid,
    pub joint_name: String,
    pub original_report: MatingFrameReport,
    pub proposed_report: MatingFrameReport,
}

#[derive(Clone, Debug, PartialEq)]
pub struct MatingFrameCorrectionProposal {
    pub project_revision: u64,
    pub tolerance: MatingFrameTolerance,
    pub joint_id: Uuid,
    pub joint_name: String,
    pub stationary_body_id: Uuid,
    pub moving_body_id: Uuid,
    pub moving_component_id: Uuid,
    pub original_component_transform: Transform,
    pub proposed_component_transform: Transform,
    pub original_report: MatingFrameReport,
    pub proposed_report: MatingFrameReport,
    pub affected_component_ids: Vec<Uuid>,
    pub affected_joint_ids: Vec<Uuid>,
    pub affected_joint_impacts: Vec<MatingFrameCorrectionJointImpact>,
}

#[derive(Debug, Error, PartialEq)]
pub enum MatingFrameCorrectionError {
    #[error(transparent)]
    Analysis(#[from] ProjectKinematicsError),
    #[error("joint {joint_id} does not exist in the project")]
    MissingJoint { joint_id: Uuid },
    #[error("body {body_id} is not an endpoint of joint {joint_id}")]
    MovingBodyNotEndpoint { joint_id: Uuid, body_id: Uuid },
    #[error(
        "grounded body {body_id} cannot be selected as the moving endpoint for joint {joint_id}"
    )]
    GroundedBodyCannotMove { joint_id: Uuid, body_id: Uuid },
    #[error(
        "universal joint {joint_id} has parallel mating axes; a unique minimum-change correction cannot be proposed"
    )]
    AmbiguousUniversalAxis { joint_id: Uuid },
}

/// Create a read-only, single-joint alignment proposal.
///
/// The chosen moving body is repositioned by changing only its linked
/// component's local transform. Its descendants move with it. The other
/// endpoint is held fixed. The proposal reports every descendant component
/// and every joint connected to those components. No project record is
/// changed; callers must display the proposal and require a separate
/// revision-checked confirmation before applying it.
pub fn preview_mating_frame_correction(
    project: &ProjectDocument,
    project_revision: u64,
    joint_id: Uuid,
    moving_body_id: Uuid,
    tolerance: MatingFrameTolerance,
) -> Result<MatingFrameCorrectionProposal, MatingFrameCorrectionError> {
    let original_reports = validate_project_mating_frames(project, tolerance)?;
    let original_report = original_reports
        .iter()
        .find(|item| item.joint_id == joint_id)
        .cloned()
        .ok_or(MatingFrameCorrectionError::MissingJoint { joint_id })?;

    let joint = project
        .joints
        .iter()
        .find(|joint| joint.id == joint_id)
        .ok_or(MatingFrameCorrectionError::MissingJoint { joint_id })?;
    let moving_is_a = if moving_body_id == joint.body_a_id {
        true
    } else if moving_body_id == joint.body_b_id {
        false
    } else {
        return Err(MatingFrameCorrectionError::MovingBodyNotEndpoint {
            joint_id,
            body_id: moving_body_id,
        });
    };

    let bodies_by_id: HashMap<Uuid, &AssemblyBody> =
        project.bodies.iter().map(|body| (body.id, body)).collect();
    let frames_by_id: HashMap<Uuid, &ReferenceFrame> = project
        .reference_frames
        .iter()
        .map(|frame| (frame.id, frame))
        .collect();
    let components_by_id: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();

    let body_a = bodies_by_id
        .get(&joint.body_a_id)
        .ok_or(ProjectKinematicsError::MissingBody {
            joint_id,
            body_id: joint.body_a_id,
        })?;
    let body_b = bodies_by_id
        .get(&joint.body_b_id)
        .ok_or(ProjectKinematicsError::MissingBody {
            joint_id,
            body_id: joint.body_b_id,
        })?;
    let frame_a =
        frames_by_id
            .get(&joint.frame_a_id)
            .ok_or(ProjectKinematicsError::MissingFrame {
                joint_id,
                frame_id: joint.frame_a_id,
            })?;
    let frame_b =
        frames_by_id
            .get(&joint.frame_b_id)
            .ok_or(ProjectKinematicsError::MissingFrame {
                joint_id,
                frame_id: joint.frame_b_id,
            })?;

    validate_frame_ownership(joint_id, frame_a, body_a.id)?;
    validate_frame_ownership(joint_id, frame_b, body_b.id)?;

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
    let mut world_cache = HashMap::with_capacity(project.components.len());
    let world_component_a =
        component_world_transform(component_a.id, &components_by_id, &mut world_cache)?;
    let world_component_b =
        component_world_transform(component_b.id, &components_by_id, &mut world_cache)?;
    let world_frame_a = compose_rigid(&world_component_a, &frame_a.transform);
    let world_frame_b = compose_rigid(&world_component_b, &frame_b.transform);

    let selected_moving_body = if moving_is_a { body_a } else { body_b };
    if selected_moving_body.grounded {
        return Err(MatingFrameCorrectionError::GroundedBodyCannotMove {
            joint_id,
            body_id: selected_moving_body.id,
        });
    }

    let (
        moving_body,
        stationary_body,
        moving_component,
        moving_frame,
        moving_world_frame,
        stationary_world_frame,
    ) = if moving_is_a {
        (
            body_a,
            body_b,
            component_a,
            frame_a,
            &world_frame_a,
            &world_frame_b,
        )
    } else {
        (
            body_b,
            body_a,
            component_b,
            frame_b,
            &world_frame_b,
            &world_frame_a,
        )
    };

    let target_frame = target_mating_frame_pose(
        joint.kind,
        moving_is_a,
        stationary_world_frame,
        moving_world_frame,
    )
    .map_err(|error| match error {
        TargetFrameError::AmbiguousUniversalAxis => {
            MatingFrameCorrectionError::AmbiguousUniversalAxis { joint_id }
        }
    })?;

    let moving_component_world =
        component_world_transform(moving_component.id, &components_by_id, &mut world_cache)?;

    // A body is often attached to a part nested inside an assembly. Correct
    // the nearest containing assembly as one rigid subassembly, preserving all
    // child-local placements; otherwise a mating correction would move only
    // the selected leaf and silently distort the imported assembly layout.
    let correction_component = if moving_component.kind == ComponentKind::Assembly {
        moving_component
    } else {
        moving_component
            .parent_component_id
            .and_then(|parent_id| components_by_id.get(&parent_id).copied())
            .filter(|parent| parent.kind == ComponentKind::Assembly)
            .unwrap_or(moving_component)
    };
    let correction_component_world =
        component_world_transform(correction_component.id, &components_by_id, &mut world_cache)?;
    let body_relative_to_correction_component =
        local_transform_from_world_pose(&correction_component_world, &moving_component_world);
    let frame_relative_to_correction_component = compose_rigid(
        &body_relative_to_correction_component,
        &moving_frame.transform,
    );
    let target_correction_component_world =
        component_pose_from_frame_pose(&target_frame, &frame_relative_to_correction_component);

    let correction_parent_world = match correction_component.parent_component_id {
        Some(parent_id) => {
            component_world_transform(parent_id, &components_by_id, &mut world_cache)?
        }
        None => Transform::identity(),
    };
    let proposed_local_transform = local_transform_from_world_pose(
        &correction_parent_world,
        &target_correction_component_world,
    );

    let mut candidate = project.clone();
    let candidate_component = candidate
        .components
        .iter_mut()
        .find(|component| component.id == correction_component.id)
        .ok_or(ProjectKinematicsError::MissingComponent {
            component_id: correction_component.id,
        })?;
    candidate_component.transform = proposed_local_transform.clone();

    let proposed_reports = validate_project_mating_frames(&candidate, tolerance)?;
    let proposed_report = proposed_reports
        .iter()
        .find(|item| item.joint_id == joint_id)
        .cloned()
        .ok_or(MatingFrameCorrectionError::MissingJoint { joint_id })?;

    let affected_component_set = descendant_component_ids(&candidate, correction_component.id);
    let affected_component_ids = candidate
        .components
        .iter()
        .filter(|component| affected_component_set.contains(&component.id))
        .map(|component| component.id)
        .collect::<Vec<_>>();
    let affected_body_ids: HashSet<Uuid> = candidate
        .bodies
        .iter()
        .filter(|body| affected_component_set.contains(&body.component_id))
        .map(|body| body.id)
        .collect();
    let affected_joint_ids: Vec<Uuid> = candidate
        .joints
        .iter()
        .filter(|item| {
            affected_body_ids.contains(&item.body_a_id)
                || affected_body_ids.contains(&item.body_b_id)
        })
        .map(|item| item.id)
        .collect();
    let original_reports_by_id: HashMap<Uuid, &MatingFrameReport> = original_reports
        .iter()
        .map(|item| (item.joint_id, &item.report))
        .collect();
    let proposed_reports_by_id: HashMap<Uuid, &MatingFrameReport> = proposed_reports
        .iter()
        .map(|item| (item.joint_id, &item.report))
        .collect();
    let affected_joint_impacts = candidate
        .joints
        .iter()
        .filter(|item| affected_joint_ids.contains(&item.id))
        .filter_map(|item| {
            let original_report = original_reports_by_id.get(&item.id)?;
            let proposed_report = proposed_reports_by_id.get(&item.id)?;
            Some(MatingFrameCorrectionJointImpact {
                joint_id: item.id,
                joint_name: item.name.clone(),
                original_report: (*original_report).clone(),
                proposed_report: (*proposed_report).clone(),
            })
        })
        .collect();

    Ok(MatingFrameCorrectionProposal {
        project_revision,
        tolerance,
        joint_id,
        joint_name: joint.name.clone(),
        stationary_body_id: stationary_body.id,
        moving_body_id: moving_body.id,
        moving_component_id: correction_component.id,
        original_component_transform: correction_component.transform.clone(),
        proposed_component_transform: proposed_local_transform,
        original_report: original_report.report,
        proposed_report: proposed_report.report,
        affected_component_ids,
        affected_joint_ids,
        affected_joint_impacts,
    })
}

#[derive(Debug, Error)]
pub enum MatingFrameCorrectionApplyError {
    #[error(transparent)]
    Session(#[from] SessionError),
    #[error(transparent)]
    Preview(#[from] MatingFrameCorrectionError),
    #[error("the approved correction preview no longer matches the current project state")]
    PreviewChanged,
    #[error("the selected joint remains incompatible after the proposed correction")]
    TargetJointStillIncompatible,
}

/// Apply a previously reviewed correction as one undoable component-transform
/// command. The service recomputes the complete proposal from the current
/// document and compares it with the approved preview; caller-supplied
/// transforms or impact reports are never trusted.
///
/// The session revision must still match both the explicit expected revision
/// and the revision recorded in the preview. Only the selected joint is
/// required to pass its tolerance after the move. Other connected-joint
/// effects are allowed only after the caller has explicitly reviewed the
/// complete impact report carried by the proposal.
pub fn apply_mating_frame_correction(
    session: &mut DocumentSession,
    expected_revision: u64,
    approved_proposal: &MatingFrameCorrectionProposal,
) -> Result<CommandReceipt, MatingFrameCorrectionApplyError> {
    let current_revision = session.revision();
    if current_revision != expected_revision {
        return Err(SessionError::StaleRevision {
            expected: expected_revision,
            actual: current_revision,
        }
        .into());
    }
    if approved_proposal.project_revision != expected_revision {
        return Err(MatingFrameCorrectionApplyError::PreviewChanged);
    }

    let recomputed = preview_mating_frame_correction(
        session.document(),
        expected_revision,
        approved_proposal.joint_id,
        approved_proposal.moving_body_id,
        approved_proposal.tolerance,
    )?;
    if recomputed != *approved_proposal {
        return Err(MatingFrameCorrectionApplyError::PreviewChanged);
    }
    if !recomputed.proposed_report.is_compatible() {
        return Err(MatingFrameCorrectionApplyError::TargetJointStillIncompatible);
    }

    Ok(session.execute(
        DocumentCommand::SetComponentTransform {
            component_id: recomputed.moving_component_id,
            transform: recomputed.proposed_component_transform,
        },
        expected_revision,
    )?)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum TargetFrameError {
    AmbiguousUniversalAxis,
}

fn target_mating_frame_pose(
    kind: JointType,
    moving_is_a: bool,
    stationary: &Transform,
    moving: &Transform,
) -> Result<Transform, TargetFrameError> {
    let stationary_axis = rotate_vector(stationary.rotation_xyzw, [0.0, 0.0, 1.0]);
    let moving_axis = rotate_vector(moving.rotation_xyzw, [0.0, 0.0, 1.0]);
    let delta = subtract(moving.position_m, stationary.position_m);

    let (target_axis, orientation) = match kind {
        JointType::Fixed => (
            stationary_axis,
            normalize_quaternion(stationary.rotation_xyzw),
        ),
        JointType::Spherical => (moving_axis, normalize_quaternion(moving.rotation_xyzw)),
        JointType::Prismatic => (
            stationary_axis,
            normalize_quaternion(stationary.rotation_xyzw),
        ),
        JointType::Revolute | JointType::Cylindrical => {
            let target_axis = if dot(moving_axis, stationary_axis) < 0.0 {
                scale(stationary_axis, -1.0)
            } else {
                stationary_axis
            };
            let alignment = shortest_arc_quaternion(moving_axis, target_axis);
            (
                target_axis,
                normalize_quaternion(multiply_quaternions(alignment, moving.rotation_xyzw)),
            )
        }
        JointType::Universal => {
            let projection = subtract(
                moving_axis,
                scale(stationary_axis, dot(moving_axis, stationary_axis)),
            );
            if norm(projection) <= 1.0e-10 {
                return Err(TargetFrameError::AmbiguousUniversalAxis);
            }
            let projected_axis = normalize_vector(projection);
            let alignment = shortest_arc_quaternion(moving_axis, projected_axis);
            (
                projected_axis,
                normalize_quaternion(multiply_quaternions(alignment, moving.rotation_xyzw)),
            )
        }
    };

    let position = match kind {
        JointType::Prismatic | JointType::Cylindrical => {
            let signed_axial_offset = if moving_is_a {
                dot(scale(delta, -1.0), target_axis)
            } else {
                dot(delta, target_axis)
            };
            let offset = scale(target_axis, signed_axial_offset);
            if moving_is_a {
                subtract(stationary.position_m, offset)
            } else {
                add(stationary.position_m, offset)
            }
        }
        _ => stationary.position_m,
    };

    Ok(Transform {
        position_m: position,
        rotation_xyzw: orientation,
        scale: [1.0, 1.0, 1.0],
    })
}

fn shortest_arc_quaternion(from: [f64; 3], to: [f64; 3]) -> [f64; 4] {
    let from = normalize_vector(from);
    let to = normalize_vector(to);
    let cosine = dot(from, to).clamp(-1.0, 1.0);
    if cosine >= 1.0 - 1.0e-12 {
        return [0.0, 0.0, 0.0, 1.0];
    }
    if cosine <= -1.0 + 1.0e-12 {
        let basis = if from[0].abs() < 0.8 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let axis = normalize_vector(cross(from, basis));
        return [axis[0], axis[1], axis[2], 0.0];
    }
    let axis = cross(from, to);
    normalize_quaternion([axis[0], axis[1], axis[2], 1.0 + cosine])
}

fn component_pose_from_frame_pose(world_frame: &Transform, local_frame: &Transform) -> Transform {
    let component_rotation = normalize_quaternion(multiply_quaternions(
        world_frame.rotation_xyzw,
        conjugate_quaternion(local_frame.rotation_xyzw),
    ));
    Transform {
        position_m: subtract(
            world_frame.position_m,
            rotate_vector(component_rotation, local_frame.position_m),
        ),
        rotation_xyzw: component_rotation,
        scale: [1.0, 1.0, 1.0],
    }
}

fn local_transform_from_world_pose(parent_world: &Transform, world: &Transform) -> Transform {
    let inverse_parent_rotation =
        conjugate_quaternion(normalize_quaternion(parent_world.rotation_xyzw));
    Transform {
        position_m: rotate_vector(
            inverse_parent_rotation,
            subtract(world.position_m, parent_world.position_m),
        ),
        rotation_xyzw: normalize_quaternion(multiply_quaternions(
            inverse_parent_rotation,
            normalize_quaternion(world.rotation_xyzw),
        )),
        scale: [1.0, 1.0, 1.0],
    }
}

fn conjugate_quaternion(rotation: [f64; 4]) -> [f64; 4] {
    [-rotation[0], -rotation[1], -rotation[2], rotation[3]]
}

fn normalize_vector(vector: [f64; 3]) -> [f64; 3] {
    let magnitude = norm(vector);
    scale(vector, 1.0 / magnitude)
}

fn descendant_component_ids(project: &ProjectDocument, root_id: Uuid) -> HashSet<Uuid> {
    let mut descendants = HashSet::from([root_id]);
    loop {
        let previous_count = descendants.len();
        for component in &project.components {
            if component
                .parent_component_id
                .is_some_and(|parent_id| descendants.contains(&parent_id))
            {
                descendants.insert(component.id);
            }
        }
        if descendants.len() == previous_count {
            break;
        }
    }
    descendants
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
        rotation_xyzw: normalize_quaternion(multiply_quaternions(parent_rotation, local_rotation)),
        scale: [1.0, 1.0, 1.0],
    }
}

fn normalize_quaternion(rotation: [f64; 4]) -> [f64; 4] {
    let norm = rotation
        .iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt();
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

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn subtract(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(vector: [f64; 3], factor: f64) -> [f64; 3] {
    [vector[0] * factor, vector[1] * factor, vector[2] * factor]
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
    fn applying_confirmed_mating_correction_recomputes_and_commits_one_undoable_transform() {
        let mut project = ProjectDocument::new("Apply mating correction");
        let fixed_component = Component::placeholder("Ground");
        let mut moving_component = Component::placeholder("Moving component");
        moving_component.transform.position_m = [0.006, -0.002, 0.0];
        let moving_component_id = moving_component.id;
        project
            .components
            .extend([fixed_component.clone(), moving_component]);
        let fixed_body = AssemblyBody::new("Ground body", fixed_component.id, true);
        let moving_body = AssemblyBody::new("Moving body", moving_component_id, false);
        let fixed_frame = ReferenceFrame::new("Ground datum", fixed_body.id, Transform::identity());
        let moving_frame =
            ReferenceFrame::new("Moving datum", moving_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Fixed connection",
            JointType::Fixed,
            fixed_body.id,
            moving_body.id,
            fixed_frame.id,
            moving_frame.id,
        );
        project.bodies.extend([fixed_body, moving_body.clone()]);
        project.reference_frames.extend([fixed_frame, moving_frame]);
        project.joints.push(joint.clone());

        let mut session = DocumentSession::new_unsaved(project).expect("valid project");
        let before = session.document().clone();
        let revision = session.revision();
        let proposal = preview_mating_frame_correction(
            session.document(),
            revision,
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("correction preview");
        assert!(proposal.proposed_report.is_compatible());

        let receipt = apply_mating_frame_correction(&mut session, revision, &proposal)
            .expect("approved proposal should commit");
        assert!(receipt.changed);
        assert_eq!(receipt.revision, revision + 1);
        let updated_component = session
            .document()
            .components
            .iter()
            .find(|component| component.id == moving_component_id)
            .expect("moving component remains");
        assert_eq!(
            updated_component.transform,
            proposal.proposed_component_transform
        );
        assert_eq!(session.document().bodies, before.bodies);
        assert_eq!(session.document().reference_frames, before.reference_frames);
        assert_eq!(session.document().joints, before.joints);
        assert_eq!(session.document().geometry_assets, before.geometry_assets);

        session
            .undo(session.revision())
            .expect("correction can be undone");
        assert_eq!(session.document(), &before);
        session
            .redo(session.revision())
            .expect("correction can be redone");
        assert_eq!(
            session
                .document()
                .components
                .iter()
                .find(|component| component.id == moving_component_id)
                .unwrap()
                .transform,
            proposal.proposed_component_transform
        );
    }

    #[test]
    fn applying_mating_correction_rejects_stale_revision_without_mutation() {
        let mut project = ProjectDocument::new("Stale correction");
        let fixed_component = Component::placeholder("Ground");
        let moving_component = Component::placeholder("Moving");
        project
            .components
            .extend([fixed_component.clone(), moving_component.clone()]);
        let fixed_body = AssemblyBody::new("Ground body", fixed_component.id, true);
        let moving_body = AssemblyBody::new("Moving body", moving_component.id, false);
        let fixed_frame = ReferenceFrame::new("Ground", fixed_body.id, Transform::identity());
        let moving_frame = ReferenceFrame::new("Moving", moving_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Fixed",
            JointType::Fixed,
            fixed_body.id,
            moving_body.id,
            fixed_frame.id,
            moving_frame.id,
        );
        project.bodies.extend([fixed_body, moving_body.clone()]);
        project.reference_frames.extend([fixed_frame, moving_frame]);
        project.joints.push(joint.clone());

        let mut session = DocumentSession::new_unsaved(project).expect("valid project");
        let proposal = preview_mating_frame_correction(
            session.document(),
            session.revision(),
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("correction preview");
        session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Changed after preview".to_owned(),
                },
                session.revision(),
            )
            .expect("advance document revision");

        let before = session.document().clone();
        let current_revision = session.revision();
        let error =
            apply_mating_frame_correction(&mut session, proposal.project_revision, &proposal)
                .expect_err("a stale preview cannot be applied");
        assert!(matches!(
            error,
            MatingFrameCorrectionApplyError::Session(SessionError::StaleRevision { .. })
        ));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), current_revision);
    }

    #[test]
    fn applying_mating_correction_rejects_a_tampered_preview_token() {
        let mut project = ProjectDocument::new("Tampered correction");
        let fixed_component = Component::placeholder("Ground");
        let moving_component = Component::placeholder("Moving");
        project
            .components
            .extend([fixed_component.clone(), moving_component.clone()]);
        let fixed_body = AssemblyBody::new("Ground body", fixed_component.id, true);
        let moving_body = AssemblyBody::new("Moving body", moving_component.id, false);
        let fixed_frame = ReferenceFrame::new("Ground", fixed_body.id, Transform::identity());
        let moving_frame = ReferenceFrame::new("Moving", moving_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Fixed",
            JointType::Fixed,
            fixed_body.id,
            moving_body.id,
            fixed_frame.id,
            moving_frame.id,
        );
        project.bodies.extend([fixed_body, moving_body.clone()]);
        project.reference_frames.extend([fixed_frame, moving_frame]);
        project.joints.push(joint.clone());

        let mut session = DocumentSession::new_unsaved(project).expect("valid project");
        let revision = session.revision();
        let mut proposal = preview_mating_frame_correction(
            session.document(),
            revision,
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("correction preview");
        proposal.proposed_component_transform.position_m[0] += 1.0;

        let before = session.document().clone();
        let error = apply_mating_frame_correction(&mut session, revision, &proposal)
            .expect_err("caller-modified transform is not trusted");
        assert!(matches!(
            error,
            MatingFrameCorrectionApplyError::PreviewChanged
        ));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), revision);
    }

    #[test]
    fn mating_frame_correction_preview_aligns_fixed_joint_without_mutating_project() {
        let mut project = ProjectDocument::new("Fixed-joint correction");
        let fixed_component = Component::placeholder("Ground");
        let mut moving_component = Component::placeholder("Moving link");
        moving_component.transform.position_m = [0.005, 0.0, 0.0];
        project
            .components
            .extend([fixed_component.clone(), moving_component.clone()]);
        let fixed_body = AssemblyBody::new("Ground body", fixed_component.id, true);
        let moving_body = AssemblyBody::new("Moving body", moving_component.id, false);
        let fixed_frame = ReferenceFrame::new("Ground datum", fixed_body.id, Transform::identity());
        let moving_frame =
            ReferenceFrame::new("Moving datum", moving_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Fixed connection",
            JointType::Fixed,
            fixed_body.id,
            moving_body.id,
            fixed_frame.id,
            moving_frame.id,
        );
        project
            .bodies
            .extend([fixed_body.clone(), moving_body.clone()]);
        project
            .reference_frames
            .extend([fixed_frame.clone(), moving_frame.clone()]);
        project.joints.push(joint.clone());
        let before = project.clone();

        let proposal = preview_mating_frame_correction(
            &project,
            17,
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("fixed-joint correction should be previewable");

        assert_eq!(proposal.project_revision, 17);
        assert_eq!(proposal.stationary_body_id, fixed_body.id);
        assert_eq!(proposal.moving_component_id, moving_component.id);
        assert!(!proposal.original_report.is_compatible());
        assert!(proposal.proposed_report.is_compatible());
        assert!(
            proposal
                .proposed_component_transform
                .position_m
                .iter()
                .all(|value| value.abs() < 1.0e-12)
        );
        assert_eq!(proposal.affected_component_ids, vec![moving_component.id]);
        assert_eq!(proposal.affected_joint_ids, vec![joint.id]);
        assert_eq!(project, before);

        assert!(matches!(
            preview_mating_frame_correction(
                &project,
                17,
                joint.id,
                fixed_body.id,
                MatingFrameTolerance::default(),
            ),
            Err(MatingFrameCorrectionError::GroundedBodyCannotMove { .. })
        ));
    }

    #[test]
    fn mating_frame_correction_preview_can_move_body_a_when_body_b_is_grounded() {
        let mut project = ProjectDocument::new("Move joint body A");
        let mut moving_component = Component::placeholder("Moving A");
        moving_component.transform.position_m = [0.0, 0.003, 0.0];
        let fixed_component = Component::placeholder("Ground B");
        project
            .components
            .extend([moving_component.clone(), fixed_component.clone()]);
        let moving_body = AssemblyBody::new("Moving body A", moving_component.id, false);
        let fixed_body = AssemblyBody::new("Ground body B", fixed_component.id, true);
        let moving_frame = ReferenceFrame::new("Frame A", moving_body.id, Transform::identity());
        let fixed_frame = ReferenceFrame::new("Frame B", fixed_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Fixed A-to-B",
            JointType::Fixed,
            moving_body.id,
            fixed_body.id,
            moving_frame.id,
            fixed_frame.id,
        );
        project
            .bodies
            .extend([moving_body.clone(), fixed_body.clone()]);
        project.reference_frames.extend([moving_frame, fixed_frame]);
        project.joints.push(joint.clone());

        let proposal = preview_mating_frame_correction(
            &project,
            21,
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("non-grounded body A can be moved toward grounded body B");
        assert_eq!(proposal.stationary_body_id, fixed_body.id);
        assert_eq!(proposal.moving_component_id, moving_component.id);
        assert!(proposal.proposed_report.is_compatible());
        assert!(
            proposal
                .proposed_component_transform
                .position_m
                .iter()
                .all(|value| value.abs() < 1.0e-12)
        );
    }

    #[test]
    fn mating_frame_correction_preview_preserves_prismatic_axial_offset() {
        let mut project = ProjectDocument::new("Prismatic correction");
        let fixed_component = Component::placeholder("Ground");
        let mut moving_component = Component::placeholder("Slider");
        moving_component.transform.position_m = [0.004, 0.0, 0.025];
        moving_component.transform.rotation_xyzw = [
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        project
            .components
            .extend([fixed_component.clone(), moving_component.clone()]);
        let fixed_body = AssemblyBody::new("Ground body", fixed_component.id, true);
        let moving_body = AssemblyBody::new("Slider body", moving_component.id, false);
        let fixed_frame = ReferenceFrame::new("Axis A", fixed_body.id, Transform::identity());
        let moving_frame = ReferenceFrame::new("Axis B", moving_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Linear slide",
            JointType::Prismatic,
            fixed_body.id,
            moving_body.id,
            fixed_frame.id,
            moving_frame.id,
        );
        project.bodies.extend([fixed_body, moving_body.clone()]);
        project.reference_frames.extend([fixed_frame, moving_frame]);
        project.joints.push(joint.clone());

        let proposal = preview_mating_frame_correction(
            &project,
            3,
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("prismatic correction should be previewable");
        assert!(proposal.proposed_report.is_compatible());
        assert!((proposal.proposed_component_transform.position_m[2] - 0.025).abs() < 1.0e-12);
        assert!(proposal.proposed_component_transform.position_m[0].abs() < 1.0e-12);
        assert!(proposal.proposed_component_transform.position_m[1].abs() < 1.0e-12);
    }

    #[test]
    fn mating_frame_correction_preview_includes_nested_descendants_and_connected_joints() {
        let mut project = ProjectDocument::new("Correction impact preview");
        let ground_component = Component::placeholder("Ground");
        let moving_assembly = Component::assembly("Moving subassembly", Transform::identity());
        let mut moving_child = Component::placeholder("Moving child");
        moving_child.parent_component_id = Some(moving_assembly.id);
        moving_child.transform.position_m = [0.01, 0.0, 0.0];
        let other_component = Component::placeholder("Other component");
        project.components.extend([
            ground_component.clone(),
            moving_assembly.clone(),
            moving_child.clone(),
            other_component.clone(),
        ]);

        let ground_body = AssemblyBody::new("Ground", ground_component.id, true);
        let moving_body = AssemblyBody::new("Moving child body", moving_child.id, false);
        let other_body = AssemblyBody::new("Other body", other_component.id, false);
        let ground_frame =
            ReferenceFrame::new("Ground datum", ground_body.id, Transform::identity());
        let moving_frame =
            ReferenceFrame::new("Moving datum", moving_body.id, Transform::identity());
        let other_frame = ReferenceFrame::new("Other datum", other_body.id, Transform::identity());
        let primary_joint = AssemblyJoint::new(
            "Primary fixed",
            JointType::Fixed,
            ground_body.id,
            moving_body.id,
            ground_frame.id,
            moving_frame.id,
        );
        let dependent_joint = AssemblyJoint::new(
            "Dependent spherical",
            JointType::Spherical,
            moving_body.id,
            other_body.id,
            moving_frame.id,
            other_frame.id,
        );
        project
            .bodies
            .extend([ground_body, moving_body.clone(), other_body]);
        project
            .reference_frames
            .extend([ground_frame, moving_frame, other_frame]);
        project
            .joints
            .extend([primary_joint.clone(), dependent_joint.clone()]);

        let mut session = DocumentSession::new_unsaved(project).expect("valid nested assembly");
        let before = session.document().clone();
        let revision = session.revision();
        let proposal = preview_mating_frame_correction(
            session.document(),
            revision,
            primary_joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("nested correction preview should succeed");

        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), revision);

        // The correction moves the nearest containing assembly, not the leaf
        // part. This preserves the part's local placement and every other
        // descendant's position relative to the subassembly.
        assert_eq!(proposal.moving_component_id, moving_assembly.id);
        assert_eq!(
            proposal.original_component_transform,
            moving_assembly.transform
        );
        assert!((proposal.proposed_component_transform.position_m[0] + 0.01).abs() < 1.0e-12);
        assert_eq!(
            proposal.affected_component_ids,
            vec![moving_assembly.id, moving_child.id]
        );
        assert_eq!(
            proposal.affected_joint_ids,
            vec![primary_joint.id, dependent_joint.id]
        );
        assert_eq!(proposal.affected_joint_impacts.len(), 2);
        assert_eq!(
            proposal.affected_joint_impacts[0].joint_id,
            primary_joint.id
        );
        assert_eq!(
            proposal.affected_joint_impacts[1].joint_id,
            dependent_joint.id
        );
        assert!(
            proposal
                .affected_joint_impacts
                .iter()
                .all(|impact| impact.proposed_report.is_compatible())
        );
        let dependent_impact = proposal
            .affected_joint_impacts
            .iter()
            .find(|impact| impact.joint_id == dependent_joint.id)
            .expect("dependent joint impact should be included");
        assert!(!dependent_impact.original_report.is_compatible());
        assert!(
            dependent_impact
                .original_report
                .violations
                .contains(&mecha_kinematics::MatingFrameViolation::TranslationResidual)
        );
        assert!(dependent_impact.proposed_report.is_compatible());
        assert!(proposal.proposed_report.is_compatible());

        apply_mating_frame_correction(&mut session, revision, &proposal)
            .expect("the reviewed subassembly correction should commit");
        let updated_assembly = session
            .document()
            .components
            .iter()
            .find(|component| component.id == moving_assembly.id)
            .expect("moving assembly remains");
        let updated_child = session
            .document()
            .components
            .iter()
            .find(|component| component.id == moving_child.id)
            .expect("moving child remains");
        assert_eq!(
            updated_assembly.transform,
            proposal.proposed_component_transform
        );
        assert_eq!(updated_child.transform, moving_child.transform);
        assert_eq!(session.document().bodies, before.bodies);
        assert_eq!(session.document().reference_frames, before.reference_frames);
        assert_eq!(session.document().joints, before.joints);
        let updated_reports =
            validate_project_mating_frames(session.document(), MatingFrameTolerance::default())
                .expect("all mating frames should still be valid");
        assert!(
            updated_reports
                .iter()
                .filter(|report| {
                    report.joint_id == primary_joint.id || report.joint_id == dependent_joint.id
                })
                .all(|report| report.report.is_compatible())
        );

        session
            .undo(session.revision())
            .expect("nested assembly correction should undo");
        assert_eq!(session.document(), &before);
    }

    #[test]
    fn mating_frame_correction_moves_nested_assembly_itself_when_it_owns_the_body() {
        let mut project = ProjectDocument::new("Nested assembly owns rigid body");
        let ground_component = Component::placeholder("Ground");
        let root_assembly = Component::assembly("Root assembly", Transform::identity());
        let mut moving_assembly = Component::assembly("Moving assembly", Transform::identity());
        moving_assembly.parent_component_id = Some(root_assembly.id);
        moving_assembly.transform.position_m = [0.015, 0.0, 0.0];
        let mut child_part = Component::placeholder("Child part");
        child_part.parent_component_id = Some(moving_assembly.id);
        child_part.transform.position_m = [0.02, 0.0, 0.0];
        project.components.extend([
            ground_component.clone(),
            root_assembly.clone(),
            moving_assembly.clone(),
            child_part.clone(),
        ]);

        let ground_body = AssemblyBody::new("Ground body", ground_component.id, true);
        let moving_body = AssemblyBody::new("Assembly rigid body", moving_assembly.id, false);
        let ground_frame =
            ReferenceFrame::new("Ground datum", ground_body.id, Transform::identity());
        let moving_frame =
            ReferenceFrame::new("Assembly datum", moving_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Assembly-to-ground fixed",
            JointType::Fixed,
            ground_body.id,
            moving_body.id,
            ground_frame.id,
            moving_frame.id,
        );
        project.bodies.extend([ground_body, moving_body.clone()]);
        project
            .reference_frames
            .extend([ground_frame, moving_frame]);
        project.joints.push(joint.clone());

        let proposal = preview_mating_frame_correction(
            &project,
            12,
            joint.id,
            moving_body.id,
            MatingFrameTolerance::default(),
        )
        .expect("the assembly-owned body should be correctable");

        assert_eq!(proposal.moving_component_id, moving_assembly.id);
        assert_eq!(
            proposal.original_component_transform,
            moving_assembly.transform
        );
        // The proposal contains the absolute local transform to apply, not
        // a delta. Because this assembly owns the body and its datum is at
        // the assembly origin, aligning it with the grounded origin means 0 m.
        assert!(
            proposal
                .proposed_component_transform
                .position_m
                .iter()
                .all(|value| value.abs() < 1.0e-12)
        );
        assert!(proposal.proposed_report.is_compatible());
        assert_eq!(
            proposal.affected_component_ids,
            vec![moving_assembly.id, child_part.id]
        );
        assert!(!proposal.affected_component_ids.contains(&root_assembly.id));
    }

    #[test]
    fn mating_frame_correction_preview_rejects_non_endpoint_and_ambiguous_universal_axes() {
        let mut project = ProjectDocument::new("Correction preconditions");
        let component_a = Component::placeholder("A");
        let component_b = Component::placeholder("B");
        let component_c = Component::placeholder("C");
        project.components.extend([
            component_a.clone(),
            component_b.clone(),
            component_c.clone(),
        ]);
        let body_a = AssemblyBody::new("A", component_a.id, true);
        let body_b = AssemblyBody::new("B", component_b.id, false);
        let body_c = AssemblyBody::new("C", component_c.id, false);
        let frame_a = ReferenceFrame::new("A", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new("B", body_b.id, Transform::identity());
        let frame_c = ReferenceFrame::new("C", body_c.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Universal",
            JointType::Universal,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        );
        project
            .bodies
            .extend([body_a.clone(), body_b.clone(), body_c.clone()]);
        project
            .reference_frames
            .extend([frame_a.clone(), frame_b.clone(), frame_c.clone()]);
        project.joints.push(joint.clone());

        assert!(matches!(
            preview_mating_frame_correction(
                &project,
                1,
                joint.id,
                body_c.id,
                MatingFrameTolerance::default(),
            ),
            Err(MatingFrameCorrectionError::MovingBodyNotEndpoint { .. })
        ));
        assert!(matches!(
            preview_mating_frame_correction(
                &project,
                1,
                joint.id,
                body_b.id,
                MatingFrameTolerance::default(),
            ),
            Err(MatingFrameCorrectionError::AmbiguousUniversalAxis { .. })
        ));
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
        assert!(
            reports[0]
                .report
                .orientation_residual_rad
                .is_some_and(|angle| angle < 1.0e-12)
        );
    }

    #[test]
    fn mating_frame_query_rejects_scaled_rigid_body_ancestors() {
        let mut project = ProjectDocument::new("Scaled rigid body");
        let mut component = Component::placeholder("Scaled body");
        component.transform.scale = [2.0, 1.0, 1.0];
        project.components.push(component.clone());
        let body = AssemblyBody::new("Body", component.id, true);
        project.bodies.push(body.clone());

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
        project
            .components
            .extend([component_a.clone(), component_b.clone()]);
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
