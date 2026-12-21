//! Read-only first-release engineering checks. This report is not a safety
//! certification or a claim that deferred rules passed.

use crate::kinematics::{analyze_project_mobility, validate_project_mating_frames};
use mecha_domain::ProjectDocument;
use mecha_kinematics::{KinematicMode, MatingFrameTolerance};
use mecha_project::validate_project;
use serde_json::{Value, json};
use uuid::Uuid;

pub const ENGINEERING_VALIDATION_SCHEMA: &str = "mechalab.engineering-validation.v1";
pub const ENGINEERING_VALIDATION_RULESET_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ValidationStatus {
    Pass,
    Warning,
    Fail,
    NotEvaluated,
}

impl ValidationStatus {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Warning => "warning",
            Self::Fail => "fail",
            Self::NotEvaluated => "not_evaluated",
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ValidationRule {
    ProjectIntegrity,
    AssetSidecarIntegrity,
    AssemblyGrounding,
    AssemblyConnectivity,
    NominalMobility,
    MatingFrameCompatibility,
    GeometryClearance,
    ElectricalCompatibility,
    Dynamics,
}

impl ValidationRule {
    pub const fn id(self) -> &'static str {
        match self {
            Self::ProjectIntegrity => "project.integrity",
            Self::AssetSidecarIntegrity => "project.asset_sidecar_integrity",
            Self::AssemblyGrounding => "assembly.grounding",
            Self::AssemblyConnectivity => "assembly.connectivity",
            Self::NominalMobility => "assembly.nominal_mobility",
            Self::MatingFrameCompatibility => "assembly.mating_frame_compatibility",
            Self::GeometryClearance => "geometry.clearance",
            Self::ElectricalCompatibility => "electrical.compatibility",
            Self::Dynamics => "dynamics.behavior",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineeringValidationOptions {
    pub mobility_mode: KinematicMode,
    /// The intended nominal mobility for this scenario, if explicitly known.
    pub expected_nominal_mobility: Option<i64>,
    pub mating_tolerance: MatingFrameTolerance,
}

impl Default for EngineeringValidationOptions {
    fn default() -> Self {
        Self {
            mobility_mode: KinematicMode::Spatial,
            expected_nominal_mobility: None,
            mating_tolerance: MatingFrameTolerance::default(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ValidationFinding {
    /// Stable within the project/ruleset; joint-specific records use the joint UUID.
    pub id: String,
    pub rule: ValidationRule,
    pub status: ValidationStatus,
    pub entity_ids: Vec<Uuid>,
    pub message: String,
    pub evidence: Value,
}

impl ValidationFinding {
    fn new(
        rule: ValidationRule,
        status: ValidationStatus,
        mut entity_ids: Vec<Uuid>,
        message: impl Into<String>,
        evidence: Value,
    ) -> Self {
        entity_ids.sort_unstable();
        entity_ids.dedup();
        Self {
            id: rule.id().to_owned(),
            rule,
            status,
            entity_ids,
            message: message.into(),
            evidence,
        }
    }

    fn for_joint(mut self, joint_id: Uuid) -> Self {
        self.id = format!("{}/{joint_id}", self.rule.id());
        self
    }

    fn skipped(rule: ValidationRule, ids: Vec<Uuid>, message: impl Into<String>) -> Self {
        Self::new(
            rule,
            ValidationStatus::NotEvaluated,
            ids,
            message,
            Value::Null,
        )
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct EngineeringValidationReport {
    pub project_id: Uuid,
    pub project_schema_version: u32,
    pub options: EngineeringValidationOptions,
    pub findings: Vec<ValidationFinding>,
}

impl EngineeringValidationReport {
    /// Serialize the report without inventing an overall passing status.
    pub fn to_json(&self) -> Value {
        let findings: Vec<_> = self
            .findings
            .iter()
            .map(|finding| {
                json!({
                    "id": finding.id,
                    "rule_id": finding.rule.id(),
                    "rule_version": ENGINEERING_VALIDATION_RULESET_VERSION,
                    "status": finding.status.as_str(),
                    "entity_ids": finding.entity_ids,
                    "message": finding.message,
                    "evidence": finding.evidence,
                })
            })
            .collect();
        json!({
            "schema": ENGINEERING_VALIDATION_SCHEMA,
            "ruleset_version": ENGINEERING_VALIDATION_RULESET_VERSION,
            "project_id": self.project_id,
            "project_schema_version": self.project_schema_version,
            "options": {
                "mobility_mode": mode_name(self.options.mobility_mode),
                "expected_nominal_mobility": self.options.expected_nominal_mobility,
                "mating_translation_tolerance_m": self.options.mating_tolerance.translation_m,
                "mating_angle_tolerance_rad": self.options.mating_tolerance.angle_rad,
            },
            "findings": findings,
        })
    }
}

const fn mode_name(mode: KinematicMode) -> &'static str {
    match mode {
        KinematicMode::Planar => "planar",
        KinematicMode::Spatial => "spatial",
    }
}

/// Evaluate the project snapshot without modifying it or reading external
/// files. Sidecar bytes, geometric clearances, electrical checks, and dynamics
/// are explicitly outside this report's evaluated scope.
pub fn build_engineering_validation_report(
    project: &ProjectDocument,
    options: EngineeringValidationOptions,
) -> EngineeringValidationReport {
    let mut findings = Vec::new();
    let project_ok = match validate_project(project) {
        Ok(()) => {
            findings.push(ValidationFinding::new(
                ValidationRule::ProjectIntegrity,
                ValidationStatus::Pass,
                vec![project.project_id],
                "Project manifest satisfies the current schema and reference checks.",
                json!({ "project_schema_version": project.schema_version }),
            ));
            true
        }
        Err(error) => {
            findings.push(ValidationFinding::new(
                ValidationRule::ProjectIntegrity,
                ValidationStatus::Fail,
                vec![project.project_id],
                "Project manifest failed schema or reference checks.",
                json!({ "error": error.to_string() }),
            ));
            false
        }
    };
    let grounding = grounding_finding(project, project_ok);
    let valid_ground = grounding.status == ValidationStatus::Pass;
    findings.push(grounding);
    if project_ok {
        evaluate_assembly(project, options, valid_ground, &mut findings);
        evaluate_mating_frames(project, options.mating_tolerance, &mut findings);
    } else {
        for rule in [
            ValidationRule::AssemblyConnectivity,
            ValidationRule::NominalMobility,
            ValidationRule::MatingFrameCompatibility,
        ] {
            findings.push(ValidationFinding::skipped(
                rule,
                vec![project.project_id],
                "Skipped because the project manifest did not pass integrity checks.",
            ));
        }
    }
    for (rule, reason) in [
        (
            ValidationRule::AssetSidecarIntegrity,
            "External asset bytes were not read or verified by this snapshot report.",
        ),
        (
            ValidationRule::GeometryClearance,
            "No geometry-interference or clearance calculation was run.",
        ),
        (
            ValidationRule::ElectricalCompatibility,
            "No electrical connectivity, component rating, or simulation inputs were evaluated.",
        ),
        (
            ValidationRule::Dynamics,
            "No force, contact, actuation, or dynamic simulation was run.",
        ),
    ] {
        findings.push(ValidationFinding::skipped(
            rule,
            vec![project.project_id],
            reason,
        ));
    }
    EngineeringValidationReport {
        project_id: project.project_id,
        project_schema_version: project.schema_version,
        options,
        findings,
    }
}

fn grounding_finding(project: &ProjectDocument, project_ok: bool) -> ValidationFinding {
    if project.bodies.is_empty() {
        return ValidationFinding::skipped(
            ValidationRule::AssemblyGrounding,
            vec![project.project_id],
            "The project has no assembly bodies.",
        );
    }
    let grounded_ids: Vec<_> = project
        .bodies
        .iter()
        .filter(|body| body.grounded)
        .map(|body| body.id)
        .collect();
    let ground_count = grounded_ids.len();
    // Counting flags does not require a valid attachment graph. An invalid
    // flag count can therefore be shown even when manifest validation caught it.
    let (status, message) = if ground_count != 1 {
        (
            ValidationStatus::Fail,
            "This analysis requires exactly one grounded body.",
        )
    } else if project_ok {
        (
            ValidationStatus::Pass,
            "Exactly one assembly body is grounded.",
        )
    } else {
        (
            ValidationStatus::NotEvaluated,
            "Grounding was not confirmed because the project manifest is invalid.",
        )
    };
    ValidationFinding::new(
        ValidationRule::AssemblyGrounding,
        status,
        if ground_count == 0 {
            project.bodies.iter().map(|body| body.id).collect()
        } else {
            grounded_ids
        },
        message,
        json!({ "ground_count": ground_count, "expected_ground_count": 1 }),
    )
}

fn evaluate_assembly(
    project: &ProjectDocument,
    options: EngineeringValidationOptions,
    valid_ground: bool,
    findings: &mut Vec<ValidationFinding>,
) {
    let body_ids: Vec<_> = project.bodies.iter().map(|body| body.id).collect();
    if !valid_ground {
        let message = if body_ids.is_empty() {
            "The project has no assembly bodies."
        } else {
            "Skipped because the assembly does not contain exactly one grounded body."
        };
        for rule in [
            ValidationRule::AssemblyConnectivity,
            ValidationRule::NominalMobility,
        ] {
            findings.push(ValidationFinding::skipped(
                rule,
                if body_ids.is_empty() {
                    vec![project.project_id]
                } else {
                    body_ids.clone()
                },
                message,
            ));
        }
        return;
    }

    // Connectivity is graph-only and does not depend on whether every joint
    // type is representable in the requested planar mobility calculation.
    let selected_report = analyze_project_mobility(project, options.mobility_mode);
    let spatial_fallback =
        selected_report.is_err() && options.mobility_mode == KinematicMode::Planar;
    let fallback_report =
        spatial_fallback.then(|| analyze_project_mobility(project, KinematicMode::Spatial));
    let connectivity_response = fallback_report.as_ref().unwrap_or(&selected_report);
    match connectivity_response {
        Ok(report) => {
            let has_disconnected = !report.disconnected_body_ids.is_empty();
            findings.push(ValidationFinding::new(
                ValidationRule::AssemblyConnectivity,
                if has_disconnected {
                    ValidationStatus::Fail
                } else {
                    ValidationStatus::Pass
                },
                if has_disconnected {
                    report.disconnected_body_ids.clone()
                } else {
                    body_ids.clone()
                },
                if has_disconnected {
                    "Some bodies have no joint path to the grounded body."
                } else {
                    "Every body has a joint path to the grounded body."
                },
                json!({
                    "body_count": report.body_count,
                    "connected_body_count": report.connected_body_ids.len(),
                    "disconnected_body_count": report.disconnected_body_ids.len(),
                }),
            ));
        }
        Err(error) => findings.push(ValidationFinding::new(
            ValidationRule::AssemblyConnectivity,
            ValidationStatus::NotEvaluated,
            body_ids.clone(),
            "The assembly graph could not be evaluated.",
            json!({ "error": error.to_string() }),
        )),
    }

    match selected_report {
        Ok(report) => {
            let nominal = report.nominal_mobility;
            let (status, message) = if !report.disconnected_body_ids.is_empty() {
                (
                    ValidationStatus::NotEvaluated,
                    "No single-assembly mobility result is claimed for disconnected bodies.",
                )
            } else if let Some(expected) = options.expected_nominal_mobility {
                if expected < 0 {
                    (
                        ValidationStatus::NotEvaluated,
                        "An expected mobility count must be non-negative.",
                    )
                } else if nominal == expected {
                    (
                        ValidationStatus::Pass,
                        "Nominal mobility matches the configured expectation; solvability was not checked.",
                    )
                } else {
                    (
                        ValidationStatus::Fail,
                        "The nominal mobility estimate differs from the configured expectation.",
                    )
                }
            } else if nominal < 0 {
                (
                    ValidationStatus::Warning,
                    "Negative nominal mobility suggests redundant or excess constraints; solvability was not checked.",
                )
            } else if nominal > 0 {
                (
                    ValidationStatus::Warning,
                    "Nominal degrees of freedom remain; no expected count was configured.",
                )
            } else {
                (
                    ValidationStatus::Pass,
                    "Nominal mobility is zero; nonlinear solvability was not checked.",
                )
            };

            findings.push(ValidationFinding::new(
                ValidationRule::NominalMobility,
                status,
                body_ids,
                message,
                json!({
                    "mode": mode_name(report.mode),
                    "body_count": report.body_count,
                    "joint_count": report.joint_count,
                    "joint_degrees_of_freedom": report.total_joint_degrees_of_freedom,
                    "nominal_degrees_of_freedom": report.disconnected_body_ids.is_empty().then_some(nominal),
                    "expected_nominal_degrees_of_freedom": options.expected_nominal_mobility,
                }),
            ));
        }
        Err(error) => findings.push(ValidationFinding::new(
            ValidationRule::NominalMobility,
            ValidationStatus::NotEvaluated,
            body_ids,
            "Nominal mobility could not be evaluated in the selected mode.",
            json!({ "mode": mode_name(options.mobility_mode), "error": error.to_string() }),
        )),
    }
}

fn evaluate_mating_frames(
    project: &ProjectDocument,
    tolerance: MatingFrameTolerance,
    findings: &mut Vec<ValidationFinding>,
) {
    if project.joints.is_empty() {
        findings.push(ValidationFinding::skipped(
            ValidationRule::MatingFrameCompatibility,
            vec![project.project_id],
            "The project has no joint mating frames to compare.",
        ));
        return;
    }
    let mut reports = match validate_project_mating_frames(project, tolerance) {
        Ok(reports) => reports,
        Err(error) => {
            findings.push(ValidationFinding::new(
                ValidationRule::MatingFrameCompatibility,
                ValidationStatus::NotEvaluated,
                project.joints.iter().map(|joint| joint.id).collect(),
                "The mating-frame query did not complete; no joint comparison is claimed.",
                json!({ "error": error.to_string() }),
            ));
            return;
        }
    };
    reports.sort_unstable_by_key(|report| report.joint_id);
    for joint in reports {
        let compatible = joint.report.is_compatible();
        findings.push(
            ValidationFinding::new(
                ValidationRule::MatingFrameCompatibility,
                if compatible {
                    ValidationStatus::Pass
                } else {
                    ValidationStatus::Fail
                },
                vec![
                    joint.joint_id,
                    joint.body_a_id,
                    joint.body_b_id,
                    joint.frame_a_id,
                    joint.frame_b_id,
                ],
                if compatible {
                    "Joint mating frames are compatible within the configured tolerances."
                } else {
                    "Joint mating frames exceed one or more configured tolerances."
                },
                json!({
                    "joint_id": joint.joint_id,
                    "joint_name": joint.joint_name,
                    "translation_residual_m": joint.report.translation_residual_m,
                    "orientation_residual_rad": joint.report.orientation_residual_rad,
                    "axis_residual_rad": joint.report.axis_residual_rad,
                    "translation_along_axis_m": joint.report.translation_along_axis_m,
                    "translation_tolerance_m": joint.report.tolerance.translation_m,
                    "angular_tolerance_rad": joint.report.tolerance.angle_rad,
                }),
            )
            .for_joint(joint.joint_id),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, AssemblyJoint, Component, JointType, ReferenceFrame, Transform,
    };

    fn fixture(kind: JointType, offset_m: f64) -> ProjectDocument {
        let mut project = ProjectDocument::new("Inert chassis and wheel");
        let chassis = Component::placeholder("Chassis");
        let wheel = Component::placeholder("Wheel");
        let chassis_body = AssemblyBody::new("Chassis body", chassis.id, true);
        let wheel_body = AssemblyBody::new("Wheel body", wheel.id, false);
        let chassis_frame =
            ReferenceFrame::new("Axle frame", chassis_body.id, Transform::identity());
        let mut wheel_pose = Transform::identity();
        wheel_pose.position_m[0] = offset_m;
        let wheel_frame = ReferenceFrame::new("Wheel frame", wheel_body.id, wheel_pose);
        project.joints.push(AssemblyJoint::new(
            "Wheel joint",
            kind,
            chassis_body.id,
            wheel_body.id,
            chassis_frame.id,
            wheel_frame.id,
        ));
        project.components.extend([chassis, wheel]);
        project.bodies.extend([chassis_body, wheel_body]);
        project
            .reference_frames
            .extend([chassis_frame, wheel_frame]);
        project
    }

    fn finding(report: &EngineeringValidationReport, rule: ValidationRule) -> &ValidationFinding {
        report
            .findings
            .iter()
            .find(|finding| finding.rule == rule)
            .unwrap()
    }

    #[test]
    fn reports_verified_assembly_without_claiming_skipped_checks() {
        let project = fixture(JointType::Revolute, 0.0);
        let original = project.clone();
        let options = EngineeringValidationOptions {
            expected_nominal_mobility: Some(1),
            ..Default::default()
        };
        let report = build_engineering_validation_report(&project, options);
        assert_eq!(project, original);
        assert_eq!(
            build_engineering_validation_report(&project, options),
            report
        );
        for rule in [
            ValidationRule::ProjectIntegrity,
            ValidationRule::AssemblyGrounding,
            ValidationRule::AssemblyConnectivity,
            ValidationRule::NominalMobility,
            ValidationRule::MatingFrameCompatibility,
        ] {
            assert_eq!(finding(&report, rule).status, ValidationStatus::Pass);
        }
        for rule in [
            ValidationRule::AssetSidecarIntegrity,
            ValidationRule::GeometryClearance,
            ValidationRule::ElectricalCompatibility,
            ValidationRule::Dynamics,
        ] {
            assert_eq!(
                finding(&report, rule).status,
                ValidationStatus::NotEvaluated
            );
        }
        let joint = finding(&report, ValidationRule::MatingFrameCompatibility);
        assert!(joint.id.ends_with(&project.joints[0].id.to_string()));
        assert_eq!(joint.entity_ids.len(), 5);
        let json = report.to_json();
        assert_eq!(json["schema"], ENGINEERING_VALIDATION_SCHEMA);
        assert_eq!(json["project_id"], project.project_id.to_string());
        assert!(json.get("overall_pass").is_none());
    }

    #[test]
    fn distinguishes_mobility_warning_and_joint_failure() {
        let project = fixture(JointType::Revolute, 0.02);
        let report = build_engineering_validation_report(&project, Default::default());
        assert_eq!(
            finding(&report, ValidationRule::NominalMobility).status,
            ValidationStatus::Warning
        );
        let joint = finding(&report, ValidationRule::MatingFrameCompatibility);
        assert_eq!(joint.status, ValidationStatus::Fail);
        assert_eq!(joint.evidence["translation_residual_m"], 0.02);
        let mismatch = build_engineering_validation_report(
            &project,
            EngineeringValidationOptions {
                expected_nominal_mobility: Some(0),
                ..Default::default()
            },
        );
        assert_eq!(
            finding(&mismatch, ValidationRule::NominalMobility).status,
            ValidationStatus::Fail
        );
    }

    #[test]
    fn rejects_disconnection_and_does_not_claim_mobility_for_separate_groups() {
        let mut project = fixture(JointType::Fixed, 0.0);
        project.joints.clear();
        let report = build_engineering_validation_report(&project, Default::default());
        let connectivity = finding(&report, ValidationRule::AssemblyConnectivity);
        assert_eq!(connectivity.status, ValidationStatus::Fail);
        assert_eq!(connectivity.entity_ids, vec![project.bodies[1].id]);
        let mobility = finding(&report, ValidationRule::NominalMobility);
        assert_eq!(mobility.status, ValidationStatus::NotEvaluated);
        assert!(mobility.evidence["nominal_degrees_of_freedom"].is_null());
        assert_eq!(
            finding(&report, ValidationRule::MatingFrameCompatibility).status,
            ValidationStatus::NotEvaluated
        );
    }

    #[test]
    fn reports_no_ground_and_skips_graph_analysis() {
        let mut project = fixture(JointType::Fixed, 0.0);
        project.bodies[0].grounded = false;
        let report = build_engineering_validation_report(&project, Default::default());
        assert_eq!(
            finding(&report, ValidationRule::AssemblyGrounding).status,
            ValidationStatus::Fail
        );
        assert_eq!(
            finding(&report, ValidationRule::AssemblyConnectivity).status,
            ValidationStatus::NotEvaluated
        );
        assert_eq!(
            finding(&report, ValidationRule::NominalMobility).status,
            ValidationStatus::NotEvaluated
        );
    }

    #[test]
    fn keeps_graph_connectivity_separate_from_unsupported_planar_mobility() {
        let project = fixture(JointType::Spherical, 0.0);
        let report = build_engineering_validation_report(
            &project,
            EngineeringValidationOptions {
                mobility_mode: KinematicMode::Planar,
                ..Default::default()
            },
        );
        assert_eq!(
            finding(&report, ValidationRule::AssemblyConnectivity).status,
            ValidationStatus::Pass
        );
        assert_eq!(
            finding(&report, ValidationRule::NominalMobility).status,
            ValidationStatus::NotEvaluated
        );
    }

    #[test]
    fn invalid_manifest_blocks_all_dependent_assembly_claims() {
        let mut project = fixture(JointType::Fixed, 0.0);
        project.components.clear();
        let report = build_engineering_validation_report(&project, Default::default());
        assert_eq!(
            finding(&report, ValidationRule::ProjectIntegrity).status,
            ValidationStatus::Fail
        );
        for rule in [
            ValidationRule::AssemblyGrounding,
            ValidationRule::AssemblyConnectivity,
            ValidationRule::NominalMobility,
            ValidationRule::MatingFrameCompatibility,
        ] {
            assert_eq!(
                finding(&report, rule).status,
                ValidationStatus::NotEvaluated
            );
        }
    }
}
