use std::{collections::HashMap, error::Error, path::Path, process::ExitCode};

use mecha_application::{
    clearance::{BroadPhaseStatus, ClearanceTolerance},
    clearance_selection::{saved_mesh_members, saved_mesh_pairs},
    saved_clearance::assess_saved_mesh_clearance_at,
};
use mecha_domain::Component;
use serde_json::json;
use uuid::Uuid;

const USAGE: &str = r#"Usage: mechalab-clearance PROJECT.json MIN_GAP_MM COMPONENT_A COMPONENT_B

Use an exact component name or UUID. An assembly selection includes its saved
mesh descendants. Keep the .json.assets folder beside the project. Save and
close the project before checking. Output is JSON on stdout.

0: minimum modeled mesh clearance established for all selected pairs
1: at least one pair needs closer inspection
2: invalid input or check could not run

This is a conservative mesh-bounds check, not exact CAD or hardware validation."#;

fn root(components: &[Component], selector: &str) -> Result<Uuid, String> {
    if let Ok(id) = Uuid::parse_str(selector) {
        return components
            .iter()
            .find(|c| c.id == id)
            .map(|c| c.id)
            .ok_or_else(|| format!("unknown component UUID: {id}"));
    }
    let matches: Vec<_> = components.iter().filter(|c| c.name == selector).collect();
    match matches.as_slice() {
        [] => Err(format!("unknown component name: {selector:?}")),
        [component] => Ok(component.id),
        _ => Err(format!(
            "ambiguous component name {selector:?}; use one of these UUIDs: {}",
            matches
                .iter()
                .map(|c| c.id.to_string())
                .collect::<Vec<_>>()
                .join(", ")
        )),
    }
}

fn run(args: &[String]) -> Result<bool, Box<dyn Error>> {
    let [file, margin, first, second] = args else {
        return Err(USAGE.into());
    };
    let path = Path::new(file);
    let tolerance = ClearanceTolerance::new(margin.parse::<f64>()? / 1000.0)?;
    let (document, revision) = mecha_project::load_project_with_fingerprint(path)?;
    let a = root(&document.components, first)?;
    let b = root(&document.components, second)?;
    let pairs = saved_mesh_pairs(
        &saved_mesh_members(&document.components, a)?,
        &saved_mesh_members(&document.components, b)?,
    )?;
    let report = assess_saved_mesh_clearance_at(path, &pairs, tolerance, Some(&revision))?;
    let by_id: HashMap<_, _> = document
        .components
        .iter()
        .map(|c| (c.id, &c.name))
        .collect();
    let part = |id| json!({"id": id, "name": by_id[&id]});
    let mut clear = true;
    let findings: Vec<_> = report
        .findings
        .iter()
        .map(|f| {
            let [left, right] = f.pair.ids();
            let status = match f.status {
                BroadPhaseStatus::MinimumClearanceEstablished => "minimum_established",
                BroadPhaseStatus::MinimumClearanceNotEstablished => "minimum_not_established",
                BroadPhaseStatus::PossibleInterference => "possible_interference",
            };
            clear &= f.status == BroadPhaseStatus::MinimumClearanceEstablished;
            json!({
                "components": [part(left), part(right)],
                "status": status,
                "mesh_bounds_gap_mm": f.aabb_separation_m * 1000.0,
                "mesh_bounds_overlap_xyz_mm": f.axis_overlap_m.map(|v| v.map(|n| n * 1000.0)),
            })
        })
        .collect();
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "schema_version": 1,
            "check": "saved_mesh_bounds_only",
            "project": document.name,
            "project_revision": revision,
            "selected": [part(a), part(b)],
            "requested_gap_mm": tolerance.minimum_gap_m() * 1000.0,
            "minimum_established_for_all_pairs": clear,
            "findings": findings,
            "limitations": "No exact CAD collision, tolerances, wiring, or hardware are evaluated.",
        }))?
    );
    Ok(clear)
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if matches!(args.as_slice(), [arg] if arg == "--help" || arg == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    match run(&args) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::Transform;
    use std::collections::BTreeSet;

    #[test]
    fn resolves_visible_names_and_nested_meshes() {
        let group = Component::assembly("Board", Transform::identity());
        let mut inner = Component::assembly("Inner", Transform::identity());
        inner.parent_component_id = Some(group.id);
        let mut part = Component::imported_part("Header", Uuid::new_v4(), Transform::identity());
        part.parent_component_id = Some(inner.id);
        let (group_id, part_id) = (group.id, part.id);
        let components = [group, inner, part];
        assert_eq!(root(&components, "Board"), Ok(group_id));
        assert_eq!(root(&components, &part_id.to_string()), Ok(part_id));
        assert_eq!(
            saved_mesh_members(&components, group_id),
            Ok(BTreeSet::from([part_id]))
        );
    }

    #[test]
    fn refuses_ambiguous_names_and_meshless_leaf() {
        let group = Component::assembly("Board", Transform::identity());
        let mut first = Component::placeholder("Header");
        first.parent_component_id = Some(group.id);
        let second = Component::placeholder("Header");
        let group_id = group.id;
        let components = [group, first, second];
        assert!(
            root(&components, "Header")
                .unwrap_err()
                .contains("ambiguous")
        );
        assert!(
            saved_mesh_members(&components, group_id)
                .unwrap_err()
                .contains("no directly attached mesh")
        );
    }

    #[test]
    fn refuses_overlapping_selections_and_pair_explosion() {
        let first = BTreeSet::from([Uuid::new_v4()]);
        assert!(saved_mesh_pairs(&first, &first).is_err());
        let a: BTreeSet<_> = (0..100).map(|_| Uuid::new_v4()).collect();
        let b: BTreeSet<_> = (0..100).map(|_| Uuid::new_v4()).collect();
        assert!(saved_mesh_pairs(&a, &b).is_err());
    }
}
