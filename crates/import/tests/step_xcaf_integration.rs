//! Integration coverage for the production XCAF bridge.
//!
//! Fixtures are small, redistributable Part 21 samples. These tests are only
//! compiled when the optional Open CASCADE STEP backend is enabled.

#![cfg(feature = "step-import")]

use mecha_domain::{LengthUnit, UpAxis};
use mecha_import::{ImportOptions, import_file};
use std::path::Path;

fn fixture(name: &str) -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join("step")
        .join(name)
}

fn import(name: &str) -> mecha_import::ImportResult {
    import_file(
        &fixture(name),
        ImportOptions {
            source_unit: LengthUnit::Unknown,
            source_up_axis: UpAxis::Z,
        },
    )
    .expect("valid STEP XCAF fixture imports")
}

#[test]
fn single_part_fixture_returns_definition_local_geometry_and_root_occurrence() {
    let result = import("cube.step");
    let assembly = result.assembly.expect("STEP import returns source assembly");

    assert_eq!(result.source_unit, LengthUnit::Millimeter);
    assert_eq!(result.parts.len(), 1);
    assert_eq!(assembly.definitions.len(), 1);
    assert_eq!(assembly.occurrences.len(), 1);
    assert_eq!(assembly.definitions[0].geometry_part_index, Some(0));
    assert_eq!(assembly.occurrences[0].parent_occurrence_id, None);
    assert_eq!(result.parts[0].transform, mecha_domain::Transform::identity());
    assembly
        .validate(result.parts.len())
        .expect("root occurrence and local mesh references are valid");
}

#[test]
fn repeated_step_part_uses_share_geometry_but_keep_distinct_occurrence_paths() {
    let result = import("assembly.step");
    let assembly = result.assembly.expect("STEP import returns source assembly");

    assert_eq!(result.parts.len(), 1);
    assert_eq!(assembly.definitions.len(), 2);
    assert_eq!(assembly.occurrences.len(), 3);

    let root = assembly
        .occurrences
        .iter()
        .find(|occurrence| occurrence.parent_occurrence_id.is_none())
        .expect("one top-level assembly occurrence");
    let children: Vec<_> = assembly
        .occurrences
        .iter()
        .filter(|occurrence| occurrence.parent_occurrence_id.as_deref() == Some(&root.source_id))
        .collect();

    assert_eq!(children.len(), 2);
    assert_eq!(children[0].definition_id, children[1].definition_id);
    assert_ne!(children[0].source_id, children[1].source_id);
    assert!(children.iter().all(|occurrence| {
        assembly
            .definitions
            .iter()
            .find(|definition| definition.source_id == occurrence.definition_id)
            .and_then(|definition| definition.geometry_part_index)
            == Some(0)
    }));

    let mut positions: Vec<_> = children
        .iter()
        .map(|occurrence| occurrence.transform.position_m[0])
        .collect();
    positions.sort_by(f64::total_cmp);
    assert!((positions[0] - 0.0).abs() < 1.0e-8);
    assert!((positions[1] - 0.01).abs() < 1.0e-6);

    assembly
        .validate(result.parts.len())
        .expect("repeated placed occurrences share one validated definition");
}
