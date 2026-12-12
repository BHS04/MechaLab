//! Deterministic, backend-independent kinematics services.
//!
//! No renderer, CAD-kernel handles, physics runtime, or model-provider
//! dependency is required. Inputs use stable IDs and SI/radian values.

use std::collections::{HashMap, HashSet};
use thiserror::Error;
use uuid::Uuid;

pub const KINEMATICS_API_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum KinematicMode {
    Planar,
    Spatial,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum JointKind {
    Fixed,
    Revolute,
    Prismatic,
    Cylindrical,
    Universal,
    Spherical,
}

impl JointKind {
    #[must_use]
    pub const fn degrees_of_freedom(self, mode: KinematicMode) -> Option<i64> {
        match (mode, self) {
            (KinematicMode::Planar, Self::Fixed) => Some(0),
            (KinematicMode::Planar, Self::Revolute | Self::Prismatic) => Some(1),
            (KinematicMode::Spatial, Self::Fixed) => Some(0),
            (KinematicMode::Spatial, Self::Revolute | Self::Prismatic) => Some(1),
            (KinematicMode::Spatial, Self::Cylindrical | Self::Universal) => Some(2),
            (KinematicMode::Spatial, Self::Spherical) => Some(3),
            (KinematicMode::Planar, Self::Cylindrical | Self::Universal | Self::Spherical) => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    pub id: Uuid,
    pub name: String,
    pub grounded: bool,
}

impl Body {
    #[must_use]
    pub fn new(name: impl Into<String>, grounded: bool) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            grounded,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub id: Uuid,
    pub name: String,
    pub body_a: Uuid,
    pub body_b: Uuid,
    pub kind: JointKind,
}

impl Joint {
    #[must_use]
    pub fn new(name: impl Into<String>, body_a: Uuid, body_b: Uuid, kind: JointKind) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            body_a,
            body_b,
            kind,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyModel {
    pub mode: KinematicMode,
    pub bodies: Vec<Body>,
    pub joints: Vec<Joint>,
}

impl AssemblyModel {
    #[must_use]
    pub fn new(mode: KinematicMode, bodies: Vec<Body>, joints: Vec<Joint>) -> Self {
        Self {
            mode,
            bodies,
            joints,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MobilityClass {
    Underconstrained,
    NominallyConstrained,
    NominallyOverconstrained,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum MobilityDiagnostic {
    DisconnectedBodies { body_ids: Vec<Uuid> },
    RemainingMobility { degrees_of_freedom: i64 },
    NegativeMobility { value: i64 },
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MobilityReport {
    pub mode: KinematicMode,
    pub body_count: usize,
    pub joint_count: usize,
    pub total_joint_degrees_of_freedom: i64,
    pub nominal_mobility: i64,
    pub classification: MobilityClass,
    pub connected_body_ids: Vec<Uuid>,
    pub disconnected_body_ids: Vec<Uuid>,
    pub diagnostics: Vec<MobilityDiagnostic>,
}

#[derive(Debug, Error, Eq, PartialEq)]
pub enum MobilityError {
    #[error("an assembly must contain at least one body")]
    EmptyAssembly,
    #[error("exactly one body must be grounded; found {actual}")]
    GroundCount { actual: usize },
    #[error("{entity} {id} has an empty name")]
    EmptyName { entity: &'static str, id: Uuid },
    #[error("duplicate persistent ID {0} in the assembly input")]
    DuplicateId(Uuid),
    #[error("joint {joint_id} references missing body {body_id}")]
    MissingBody { joint_id: Uuid, body_id: Uuid },
    #[error("joint {0} connects a body to itself")]
    SelfJoint(Uuid),
    #[error("joint {joint_id} of kind {kind:?} is not supported in {mode:?} analysis")]
    UnsupportedJoint {
        joint_id: Uuid,
        kind: JointKind,
        mode: KinematicMode,
    },
}

/// Estimate mobility using Grübler–Kutzbach. Planar: M = 3(n - 1 - j) + sum(f_i).
/// Spatial: M = 6(n - 1 - j) + sum(f_i). This assumes independent ideal
/// constraints; it does not inspect geometry, axes, loop closure, or Jacobian rank.
pub fn analyze_mobility(model: &AssemblyModel) -> Result<MobilityReport, MobilityError> {
    if model.bodies.is_empty() {
        return Err(MobilityError::EmptyAssembly);
    }
    let ground_count = model.bodies.iter().filter(|body| body.grounded).count();
    if ground_count != 1 {
        return Err(MobilityError::GroundCount {
            actual: ground_count,
        });
    }

    let mut ids = HashSet::with_capacity(model.bodies.len() + model.joints.len());
    let mut body_by_id = HashMap::with_capacity(model.bodies.len());
    for body in &model.bodies {
        if body.name.trim().is_empty() {
            return Err(MobilityError::EmptyName {
                entity: "body",
                id: body.id,
            });
        }
        if !ids.insert(body.id) {
            return Err(MobilityError::DuplicateId(body.id));
        }
        body_by_id.insert(body.id, body);
    }

    let mut total_joint_dof = 0_i64;
    let mut adjacency: HashMap<Uuid, Vec<Uuid>> = HashMap::with_capacity(model.bodies.len());
    for joint in &model.joints {
        if joint.name.trim().is_empty() {
            return Err(MobilityError::EmptyName {
                entity: "joint",
                id: joint.id,
            });
        }
        if !ids.insert(joint.id) {
            return Err(MobilityError::DuplicateId(joint.id));
        }
        if joint.body_a == joint.body_b {
            return Err(MobilityError::SelfJoint(joint.id));
        }
        for body_id in [joint.body_a, joint.body_b] {
            if !body_by_id.contains_key(&body_id) {
                return Err(MobilityError::MissingBody {
                    joint_id: joint.id,
                    body_id,
                });
            }
        }
        let dof =
            joint
                .kind
                .degrees_of_freedom(model.mode)
                .ok_or(MobilityError::UnsupportedJoint {
                    joint_id: joint.id,
                    kind: joint.kind,
                    mode: model.mode,
                })?;
        total_joint_dof = total_joint_dof.saturating_add(dof);
        adjacency
            .entry(joint.body_a)
            .or_default()
            .push(joint.body_b);
        adjacency
            .entry(joint.body_b)
            .or_default()
            .push(joint.body_a);
    }

    let ground = model
        .bodies
        .iter()
        .find(|body| body.grounded)
        .expect("ground count validated");
    let mut visited = HashSet::with_capacity(model.bodies.len());
    let mut pending = vec![ground.id];
    while let Some(body_id) = pending.pop() {
        if !visited.insert(body_id) {
            continue;
        }
        if let Some(neighbours) = adjacency.get(&body_id) {
            pending.extend(neighbours.iter().copied());
        }
    }

    let connected_body_ids: Vec<_> = model
        .bodies
        .iter()
        .filter(|body| visited.contains(&body.id))
        .map(|body| body.id)
        .collect();
    let disconnected_body_ids: Vec<_> = model
        .bodies
        .iter()
        .filter(|body| !visited.contains(&body.id))
        .map(|body| body.id)
        .collect();

    let body_dof = match model.mode {
        KinematicMode::Planar => 3_i64,
        KinematicMode::Spatial => 6_i64,
    };
    let body_count = i64::try_from(model.bodies.len()).unwrap_or(i64::MAX);
    let joint_count = i64::try_from(model.joints.len()).unwrap_or(i64::MAX);
    let free_body_terms = body_count - 1 - joint_count;
    let nominal_mobility = body_dof
        .saturating_mul(free_body_terms)
        .saturating_add(total_joint_dof);
    let classification = match nominal_mobility.cmp(&0) {
        std::cmp::Ordering::Less => MobilityClass::NominallyOverconstrained,
        std::cmp::Ordering::Equal => MobilityClass::NominallyConstrained,
        std::cmp::Ordering::Greater => MobilityClass::Underconstrained,
    };

    let mut diagnostics = Vec::new();
    if !disconnected_body_ids.is_empty() {
        diagnostics.push(MobilityDiagnostic::DisconnectedBodies {
            body_ids: disconnected_body_ids.clone(),
        });
    }
    if nominal_mobility > 0 {
        diagnostics.push(MobilityDiagnostic::RemainingMobility {
            degrees_of_freedom: nominal_mobility,
        });
    } else if nominal_mobility < 0 {
        diagnostics.push(MobilityDiagnostic::NegativeMobility {
            value: nominal_mobility,
        });
    }

    Ok(MobilityReport {
        mode: model.mode,
        body_count: model.bodies.len(),
        joint_count: model.joints.len(),
        total_joint_degrees_of_freedom: total_joint_dof,
        nominal_mobility,
        classification,
        connected_body_ids,
        disconnected_body_ids,
        diagnostics,
    })
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AssemblyBranch {
    PositiveNormal,
    NegativeNormal,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FourBarDimensions {
    pub ground_m: f64,
    pub crank_m: f64,
    pub coupler_m: f64,
    pub rocker_m: f64,
}

impl FourBarDimensions {
    #[must_use]
    pub const fn new(ground_m: f64, crank_m: f64, coupler_m: f64, rocker_m: f64) -> Self {
        Self {
            ground_m,
            crank_m,
            coupler_m,
            rocker_m,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FourBarSolver {
    dimensions: FourBarDimensions,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FourBarSolution {
    pub branch: AssemblyBranch,
    pub input_angle_rad: f64,
    pub coupler_angle_rad: f64,
    pub rocker_angle_rad: f64,
    pub crank_pin_m: [f64; 2],
    pub rocker_pin_m: [f64; 2],
    pub closure_error_m: f64,
    pub is_singular: bool,
}

#[derive(Debug, Error, Clone, Copy, Eq, PartialEq)]
pub enum FourBarError {
    #[error("all four link lengths must be finite and strictly positive")]
    InvalidLength,
    #[error("the four link lengths cannot form a non-degenerate closed quadrilateral")]
    ImpossibleLinkSet,
    #[error("input angle must be finite")]
    InvalidInputAngle,
    #[error("the crank pin and fixed output pivot coincide; circle intersection is indeterminate")]
    CoincidentCircleCenters,
    #[error("the requested input angle has no closed assembly configuration")]
    NoAssemblyConfiguration,
}

impl FourBarSolver {
    pub fn new(dimensions: FourBarDimensions) -> Result<Self, FourBarError> {
        let lengths = [
            dimensions.ground_m,
            dimensions.crank_m,
            dimensions.coupler_m,
            dimensions.rocker_m,
        ];
        if lengths
            .iter()
            .any(|value| !value.is_finite() || *value <= 0.0)
        {
            return Err(FourBarError::InvalidLength);
        }
        let sum = lengths.iter().sum::<f64>();
        let longest = lengths.iter().copied().fold(0.0_f64, f64::max);
        if longest >= sum - longest {
            return Err(FourBarError::ImpossibleLinkSet);
        }
        Ok(Self { dimensions })
    }

    #[must_use]
    pub const fn dimensions(&self) -> FourBarDimensions {
        self.dimensions
    }

    /// Solve one of the two circle-intersection positions for an input crank angle.
    pub fn solve(
        &self,
        input_angle_rad: f64,
        branch: AssemblyBranch,
    ) -> Result<FourBarSolution, FourBarError> {
        if !input_angle_rad.is_finite() {
            return Err(FourBarError::InvalidInputAngle);
        }
        let FourBarDimensions {
            ground_m,
            crank_m,
            coupler_m,
            rocker_m,
        } = self.dimensions;
        let (sin_angle, cos_angle) = input_angle_rad.sin_cos();
        let crank_pin = [crank_m * cos_angle, crank_m * sin_angle];
        let output_pivot = [ground_m, 0.0];
        let delta = [
            output_pivot[0] - crank_pin[0],
            output_pivot[1] - crank_pin[1],
        ];
        let center_distance = delta[0].hypot(delta[1]);
        let scale = ground_m.max(crank_m).max(coupler_m).max(rocker_m);
        let tolerance = 1.0e-12 * scale;
        if center_distance <= tolerance {
            return Err(FourBarError::CoincidentCircleCenters);
        }

        let along_axis = (coupler_m * coupler_m - rocker_m * rocker_m
            + center_distance * center_distance)
            / (2.0 * center_distance);
        let height_squared = coupler_m * coupler_m - along_axis * along_axis;
        let squared_tolerance = 1.0e-12 * scale * scale;
        if height_squared < -squared_tolerance {
            return Err(FourBarError::NoAssemblyConfiguration);
        }

        let is_singular = height_squared <= squared_tolerance;
        let height = height_squared.max(0.0).sqrt();
        let unit = [delta[0] / center_distance, delta[1] / center_distance];
        let base = [
            crank_pin[0] + along_axis * unit[0],
            crank_pin[1] + along_axis * unit[1],
        ];
        let sign = match branch {
            AssemblyBranch::PositiveNormal => 1.0,
            AssemblyBranch::NegativeNormal => -1.0,
        };
        let rocker_pin = [
            base[0] - sign * height * unit[1],
            base[1] + sign * height * unit[0],
        ];
        let coupler_vector = [rocker_pin[0] - crank_pin[0], rocker_pin[1] - crank_pin[1]];
        let rocker_vector = [
            rocker_pin[0] - output_pivot[0],
            rocker_pin[1] - output_pivot[1],
        ];
        let coupler_angle_rad = coupler_vector[1].atan2(coupler_vector[0]);
        let rocker_angle_rad = rocker_vector[1].atan2(rocker_vector[0]);
        let measured_coupler = coupler_vector[0].hypot(coupler_vector[1]);
        let measured_rocker = rocker_vector[0].hypot(rocker_vector[1]);
        let closure_error_m = (measured_coupler - coupler_m)
            .abs()
            .max((measured_rocker - rocker_m).abs());

        Ok(FourBarSolution {
            branch,
            input_angle_rad,
            coupler_angle_rad,
            rocker_angle_rad,
            crank_pin_m: crank_pin,
            rocker_pin_m: rocker_pin,
            closure_error_m,
            is_singular,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn revolute(name: &str, a: Uuid, b: Uuid) -> Joint {
        Joint::new(name, a, b, JointKind::Revolute)
    }

    #[test]
    fn planar_four_bar_has_one_nominal_degree_of_freedom() {
        let ground = Body::new("Ground", true);
        let crank = Body::new("Crank", false);
        let coupler = Body::new("Coupler", false);
        let rocker = Body::new("Rocker", false);
        let model = AssemblyModel::new(
            KinematicMode::Planar,
            vec![
                ground.clone(),
                crank.clone(),
                coupler.clone(),
                rocker.clone(),
            ],
            vec![
                revolute("Ground-crank", ground.id, crank.id),
                revolute("Crank-coupler", crank.id, coupler.id),
                revolute("Coupler-rocker", coupler.id, rocker.id),
                revolute("Rocker-ground", rocker.id, ground.id),
            ],
        );
        let report = analyze_mobility(&model).expect("valid four-bar graph");
        assert_eq!(report.nominal_mobility, 1);
        assert_eq!(report.classification, MobilityClass::Underconstrained);
        assert!(report.disconnected_body_ids.is_empty());
    }

    #[test]
    fn joint_freedoms_and_planar_compatibility_are_explicit() {
        assert_eq!(
            JointKind::Revolute.degrees_of_freedom(KinematicMode::Spatial),
            Some(1)
        );
        assert_eq!(
            JointKind::Spherical.degrees_of_freedom(KinematicMode::Spatial),
            Some(3)
        );
        assert_eq!(
            JointKind::Spherical.degrees_of_freedom(KinematicMode::Planar),
            None
        );
    }

    #[test]
    fn mobility_requires_exactly_one_ground() {
        let none = AssemblyModel::new(
            KinematicMode::Planar,
            vec![Body::new("Floating", false)],
            vec![],
        );
        assert_eq!(
            analyze_mobility(&none),
            Err(MobilityError::GroundCount { actual: 0 })
        );
        let two = AssemblyModel::new(
            KinematicMode::Planar,
            vec![Body::new("Ground A", true), Body::new("Ground B", true)],
            vec![],
        );
        assert_eq!(
            analyze_mobility(&two),
            Err(MobilityError::GroundCount { actual: 2 })
        );
    }

    #[test]
    fn mobility_reports_disconnected_bodies() {
        let ground = Body::new("Ground", true);
        let connected = Body::new("Connected", false);
        let isolated = Body::new("Isolated", false);
        let model = AssemblyModel::new(
            KinematicMode::Planar,
            vec![ground.clone(), connected.clone(), isolated.clone()],
            vec![revolute("Ground-connected", ground.id, connected.id)],
        );
        let report = analyze_mobility(&model).expect("valid graph");
        assert_eq!(report.disconnected_body_ids, vec![isolated.id]);
        assert!(report.diagnostics.iter().any(|item| matches!(
            item, MobilityDiagnostic::DisconnectedBodies { body_ids } if body_ids == &vec![isolated.id]
        )));
    }

    #[test]
    fn mobility_rejects_missing_joint_references_and_self_joints() {
        let ground = Body::new("Ground", true);
        let invalid = AssemblyModel::new(
            KinematicMode::Planar,
            vec![ground.clone()],
            vec![revolute("Missing body", ground.id, Uuid::new_v4())],
        );
        assert!(matches!(
            analyze_mobility(&invalid),
            Err(MobilityError::MissingBody { .. })
        ));
        let self_joint = AssemblyModel::new(
            KinematicMode::Planar,
            vec![ground.clone()],
            vec![revolute("Self", ground.id, ground.id)],
        );
        assert!(matches!(
            analyze_mobility(&self_joint),
            Err(MobilityError::SelfJoint(_))
        ));
    }

    #[test]
    fn redundant_joint_count_can_produce_negative_nominal_mobility() {
        let ground = Body::new("Ground", true);
        let link = Body::new("Link", false);
        let model = AssemblyModel::new(
            KinematicMode::Planar,
            vec![ground.clone(), link.clone()],
            vec![
                revolute("Joint A", ground.id, link.id),
                revolute("Joint B", ground.id, link.id),
            ],
        );
        let report = analyze_mobility(&model).expect("valid input graph");
        assert_eq!(report.nominal_mobility, -1);
        assert_eq!(
            report.classification,
            MobilityClass::NominallyOverconstrained
        );
    }

    #[test]
    fn planar_mobility_rejects_spatial_only_joints() {
        let ground = Body::new("Ground", true);
        let body = Body::new("Ball", false);
        let model = AssemblyModel::new(
            KinematicMode::Planar,
            vec![ground.clone(), body.clone()],
            vec![Joint::new(
                "Ball joint",
                ground.id,
                body.id,
                JointKind::Spherical,
            )],
        );
        assert!(matches!(
            analyze_mobility(&model),
            Err(MobilityError::UnsupportedJoint { .. })
        ));
    }

    #[test]
    fn four_bar_solves_both_branches_and_closes_link_lengths() {
        let solver = FourBarSolver::new(FourBarDimensions::new(0.10, 0.04, 0.09, 0.08))
            .expect("valid loop dimensions");
        let positive = solver
            .solve(std::f64::consts::FRAC_PI_3, AssemblyBranch::PositiveNormal)
            .expect("positive branch");
        let negative = solver
            .solve(std::f64::consts::FRAC_PI_3, AssemblyBranch::NegativeNormal)
            .expect("negative branch");
        assert!(positive.closure_error_m < 1.0e-12);
        assert!(negative.closure_error_m < 1.0e-12);
        assert!((positive.rocker_pin_m[1] - negative.rocker_pin_m[1]).abs() > 1.0e-6);
    }

    #[test]
    fn four_bar_rejects_an_impossible_input_pose() {
        let solver = FourBarSolver::new(FourBarDimensions::new(0.10, 0.09, 0.15, 0.04))
            .expect("loop can close at some poses");
        assert_eq!(
            solver.solve(0.0, AssemblyBranch::PositiveNormal),
            Err(FourBarError::NoAssemblyConfiguration)
        );
    }

    #[test]
    fn four_bar_rejects_invalid_dimensions_and_angles() {
        assert_eq!(
            FourBarSolver::new(FourBarDimensions::new(0.1, 0.0, 0.1, 0.1)),
            Err(FourBarError::InvalidLength)
        );
        assert_eq!(
            FourBarSolver::new(FourBarDimensions::new(0.1, 0.05, 0.03, 0.02)),
            Err(FourBarError::ImpossibleLinkSet)
        );
        let solver = FourBarSolver::new(FourBarDimensions::new(0.10, 0.04, 0.09, 0.08))
            .expect("valid dimensions");
        assert_eq!(
            solver.solve(f64::NAN, AssemblyBranch::PositiveNormal),
            Err(FourBarError::InvalidInputAngle)
        );
    }
}
