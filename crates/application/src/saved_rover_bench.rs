//! Validate a deliberately narrow saved rover assembly before a bounded
//! side-view simulation. geometry/rendering data are not used as collision
//! meshes; masses, discs and chassis box dimensions are explicit inputs.

use mecha_domain::{JointType, ProjectDocument};
use mecha_simulation::{
    dc_motor::DcMotorParameters,
    driven_rover::{DrivenRover, DrivenRoverError},
    rover_bench::{BenchConfig, BenchError},
};
use thiserror::Error;
use uuid::Uuid;

use crate::sketch_placement::{RigidTransform, resolve_rigid_component_transform};

const TOLERANCE_M: f64 = 1.0e-6;
const AXIS_TOLERANCE: f64 = 1.0e-6;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoverBodies {
    pub chassis_body: Uuid,
    pub rear_wheel_body: Uuid,
    pub front_wheel_body: Uuid,
    pub rear_axle_joint: Uuid,
    pub front_axle_joint: Uuid,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimplifiedRoverMassAndShape {
    pub chassis_mass_kg: f64,
    pub chassis_half_length_m: f64,
    pub chassis_half_height_m: f64,
    pub wheel_mass_kg: f64,
    pub wheel_radius_m: f64,
    pub friction: f64,
}

impl Default for SimplifiedRoverMassAndShape {
    fn default() -> Self {
        let config = BenchConfig::default();
        Self {
            chassis_mass_kg: config.chassis_mass_kg,
            chassis_half_length_m: config.chassis_half_length_m,
            chassis_half_height_m: config.chassis_half_height_m,
            wheel_mass_kg: config.wheel_mass_kg,
            wheel_radius_m: config.wheel_radius_m,
            friction: config.friction,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SavedRoverBenchPlan {
    pub project_id: Uuid,
    pub bodies: RoverBodies,
    /// Length and height in the bench map to project +X/+Z. The separately
    /// specified floor is at project Z=0; the chassis starting X is re-based.
    pub authored_chassis_x_m: f64,
    pub config: BenchConfig,
}

#[derive(Debug, Error)]
pub enum SavedRoverBenchError {
    #[error(transparent)]
    Project(#[from] mecha_project::ProjectError),
    #[error("saved rover cannot be mapped to the side-view bench: {0}")]
    Unsupported(String),
    #[error(transparent)]
    Bench(#[from] BenchError),
    #[error(transparent)]
    Drive(#[from] DrivenRoverError),
}

impl SavedRoverBenchPlan {
    pub fn bind(
        document: &ProjectDocument,
        bodies: RoverBodies,
        mass_and_shape: SimplifiedRoverMassAndShape,
    ) -> Result<Self, SavedRoverBenchError> {
        mecha_project::validate_project(document)?;
        let unsupported = |why: &str| SavedRoverBenchError::Unsupported(why.to_owned());
        let RoverBodies {
            chassis_body,
            rear_wheel_body,
            front_wheel_body,
            rear_axle_joint,
            front_axle_joint,
        } = bodies;
        if chassis_body == rear_wheel_body
            || chassis_body == front_wheel_body
            || rear_wheel_body == front_wheel_body
            || rear_axle_joint == front_axle_joint
        {
            return Err(unsupported(
                "select three distinct bodies and two distinct axles",
            ));
        }
        let body_pose = |id| {
            let body = document
                .bodies
                .iter()
                .find(|body| body.id == id)
                .ok_or_else(|| unsupported("selected body does not exist"))?;
            if body.grounded {
                return Err(unsupported(
                    "the chassis and wheels must be mobile; use a separate ground reference",
                ));
            }
            resolve_rigid_component_transform(document, body.component_id).map_err(|err| {
                SavedRoverBenchError::Unsupported(format!("component placement: {err}"))
            })
        };
        let chassis = body_pose(chassis_body)?;
        let rear = body_pose(rear_wheel_body)?;
        let front = body_pose(front_wheel_body)?;
        if !document.bodies.iter().any(|body| body.grounded) {
            return Err(unsupported("a separate grounded body is required"));
        }
        if chassis
            .transform_vector([1.0, 0.0, 0.0])
            .iter()
            .zip([1.0, 0.0, 0.0])
            .any(|(a, b)| (a - b).abs() > AXIS_TOLERANCE)
            || chassis
                .transform_vector([0.0, 0.0, 1.0])
                .iter()
                .zip([0.0, 0.0, 1.0])
                .any(|(a, b)| (a - b).abs() > AXIS_TOLERANCE)
        {
            return Err(unsupported(
                "the chassis must initially align with project +X forward and +Z up",
            ));
        }
        let validate_axle = |joint_id, wheel_id, wheel: RigidTransform| {
            let joint = document
                .joints
                .iter()
                .find(|joint| joint.id == joint_id)
                .ok_or_else(|| unsupported("the selected axle does not exist"))?;
            let endpoints = [joint.body_a_id, joint.body_b_id];
            if joint.kind != JointType::Revolute
                || joint.limits.is_some()
                || !endpoints.contains(&chassis_body)
                || !endpoints.contains(&wheel_id)
            {
                return Err(unsupported(
                    "each axle must be an unlimited revolute joint directly joining the chosen chassis and wheel",
                ));
            }
            for (body, frame) in [
                (joint.body_a_id, joint.frame_a_id),
                (joint.body_b_id, joint.frame_b_id),
            ] {
                let frame = document
                    .reference_frames
                    .iter()
                    .find(|candidate| candidate.id == frame)
                    .ok_or_else(|| unsupported("axle frame does not exist"))?;
                let local = RigidTransform::from_transform(&frame.transform).map_err(|err| {
                    SavedRoverBenchError::Unsupported(format!("axle frame: {err}"))
                })?;
                let world = (if body == chassis_body { chassis } else { wheel }).compose(local);
                let spin = world.transform_vector([0.0, 0.0, 1.0]);
                if spin[0].abs() > AXIS_TOLERANCE
                    || spin[2].abs() > AXIS_TOLERANCE
                    || world
                        .translation_m
                        .iter()
                        .zip(wheel.translation_m)
                        .any(|(a, b)| (a - b).abs() > TOLERANCE_M)
                {
                    return Err(unsupported(
                        "axle frames must coincide at the wheel center with both spin axes along project Y",
                    ));
                }
            }
            Ok(())
        };
        validate_axle(rear_axle_joint, rear_wheel_body, rear)?;
        validate_axle(front_axle_joint, front_wheel_body, front)?;
        if document.joints.iter().any(|joint| {
            joint.id != rear_axle_joint
                && joint.id != front_axle_joint
                && [joint.body_a_id, joint.body_b_id]
                    .iter()
                    .any(|id| [chassis_body, rear_wheel_body, front_wheel_body].contains(id))
        }) {
            return Err(unsupported(
                "the side-view bench does not model other joints on these bodies",
            ));
        }
        let [x, y, z] = chassis.translation_m;
        let [rear_x, rear_y, rear_z] = rear.translation_m;
        let [front_x, front_y, front_z] = front.translation_m;
        if !(rear_x < x && x < front_x)
            || ((rear_x + front_x) * 0.5 - x).abs() > TOLERANCE_M
            || (rear_y - y).abs() > TOLERANCE_M
            || (front_y - y).abs() > TOLERANCE_M
            || (front_z - rear_z).abs() > TOLERANCE_M
        {
            return Err(unsupported(
                "wheel centers must be symmetric front/back, coplanar with the chassis centerline, and at equal height",
            ));
        }
        let config = BenchConfig {
            chassis_mass_kg: mass_and_shape.chassis_mass_kg,
            chassis_half_length_m: mass_and_shape.chassis_half_length_m,
            chassis_half_height_m: mass_and_shape.chassis_half_height_m,
            wheel_mass_kg: mass_and_shape.wheel_mass_kg,
            wheel_radius_m: mass_and_shape.wheel_radius_m,
            axle_half_spacing_m: (front_x - rear_x) * 0.5,
            axle_drop_m: (z - rear_z).max(0.0),
            initial_clearance_m: (rear_z - mass_and_shape.wheel_radius_m).max(0.0),
            friction: mass_and_shape.friction,
        };
        if rear_z > z + TOLERANCE_M || rear_z + TOLERANCE_M < mass_and_shape.wheel_radius_m {
            return Err(unsupported(
                "authored axles cannot be above the chassis center or penetrate the simplified floor",
            ));
        }
        Ok(Self {
            project_id: document.project_id,
            bodies,
            authored_chassis_x_m: x,
            config: config.validate()?,
        })
    }

    pub fn start(self, motor: DcMotorParameters) -> Result<DrivenRover, SavedRoverBenchError> {
        Ok(DrivenRover::new(self.config, motor)?)
    }
}
