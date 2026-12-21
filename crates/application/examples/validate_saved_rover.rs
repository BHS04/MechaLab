//! Engineering report for a saved inert project; optionally check one
//! explicitly selected pair of full-resolution visual meshes.
use mecha_application::{
    clearance::{BroadPhaseStatus, ClearancePair, ClearanceTolerance},
    engineering_validation::{EngineeringValidationOptions, build_engineering_validation_report},
    saved_clearance::assess_saved_mesh_clearance,
};
use serde_json::json;
use std::{error::Error, path::PathBuf};
use uuid::Uuid;

const USAGE: &str =
    "usage: validate_saved_rover PROJECT [FIRST_COMPONENT SECOND_COMPONENT MIN_CLEARANCE_METRES]";

fn main() -> Result<(), Box<dyn Error>> {
    let args = std::env::args_os().skip(1).collect::<Vec<_>>();
    if !matches!(args.len(), 1 | 4) {
        return Err(USAGE.into());
    }
    let path = PathBuf::from(&args[0]);
    let (project, manifest_sha256) = mecha_project::load_project_with_fingerprint(&path)?;
    let mut report =
        build_engineering_validation_report(&project, EngineeringValidationOptions::default())
            .to_json();
    report["manifest_sha256"] = json!(&manifest_sha256);
    if args.len() == 4 {
        let ids = [
            args[1].to_str().ok_or(USAGE)?.parse::<Uuid>()?,
            args[2].to_str().ok_or(USAGE)?.parse::<Uuid>()?,
        ];
        let required = args[3].to_str().ok_or(USAGE)?.parse::<f64>()?;
        let pair = ClearancePair::new(ids[0], ids[1])?;
        let result =
            assess_saved_mesh_clearance(&path, &[pair], ClearanceTolerance::new(required)?)?;
        let reread = mecha_project::manifest_expectation(&path)?;
        if reread != mecha_project::ManifestExpectation::Sha256(manifest_sha256) {
            return Err("project changed during validation; run the report again".into());
        }
        let finding = result
            .findings
            .first()
            .ok_or("no clearance finding for selected pair")?;
        report["selected_visual_clearance"] = json!({
            "method": "conservative_world_aabb_of_verified_visual_mesh",
            "exact_interference_evaluated": false,
            "components": finding.pair.ids(),
            "required_m": result.tolerance.minimum_gap_m(),
            "status": match finding.status {
                BroadPhaseStatus::MinimumClearanceEstablished => "lower_bound_establishes_minimum",
                BroadPhaseStatus::MinimumClearanceNotEstablished => "minimum_not_established",
                BroadPhaseStatus::PossibleInterference => "possible_interference",
            },
            "aabb_separation_m": finding.aabb_separation_m,
            "axis_gap_m": finding.axis_gap_m,
            "axis_overlap_m": finding.axis_overlap_m,
        });
    }
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}
