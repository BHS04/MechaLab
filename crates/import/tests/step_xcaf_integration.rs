//! Integration coverage for the production XCAF bridge.
//!
//! Fixtures are small, redistributable Part 21 samples. These tests are only
//! compiled when the optional Open CASCADE STEP backend is enabled.

#![cfg(feature = "step-import")]

use mecha_domain::{CadDefinitionKind, LengthUnit, UpAxis};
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

fn mesh_bounds(mesh: &[u8]) -> ([f32; 3], [f32; 3]) {
    let vertex_count = u64::from_le_bytes(mesh[8..16].try_into().expect("mesh header"));
    let mut minimum = [f32::INFINITY; 3];
    let mut maximum = [f32::NEG_INFINITY; 3];
    for vertex in 0..vertex_count as usize {
        let offset = 24 + vertex * 12;
        for axis in 0..3 {
            let start = offset + axis * 4;
            let value = f32::from_le_bytes(mesh[start..start + 4].try_into().expect("mesh vertex"));
            minimum[axis] = minimum[axis].min(value);
            maximum[axis] = maximum[axis].max(value);
        }
    }
    (minimum, maximum)
}

#[test]
fn single_part_fixture_returns_definition_local_geometry_and_root_occurrence() {
    let result = import("cube.step");
    let assembly = result
        .assembly
        .expect("STEP import returns source assembly");

    assert_eq!(result.source_unit, LengthUnit::Millimeter);
    assert_eq!(result.parts.len(), 1);
    assert_eq!(assembly.definitions.len(), 1);
    assert_eq!(assembly.occurrences.len(), 1);
    assert_eq!(assembly.definitions[0].geometry_part_index, Some(0));
    assert_eq!(assembly.occurrences[0].parent_occurrence_id, None);
    assert_eq!(
        result.parts[0].transform,
        mecha_domain::Transform::identity()
    );
    assembly
        .validate(result.parts.len())
        .expect("root occurrence and local mesh references are valid");
}

#[test]
fn repeated_step_part_uses_share_geometry_but_keep_distinct_occurrence_paths() {
    let result = import("assembly.step");
    let assembly = result
        .assembly
        .expect("STEP import returns source assembly");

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
    let rotated = children
        .iter()
        .find(|occurrence| occurrence.transform.position_m[0] > 0.005)
        .expect("translated second occurrence exists");
    let half_sqrt_two = 0.5_f64.sqrt();
    assert!((rotated.transform.rotation_xyzw[2].abs() - half_sqrt_two).abs() < 1.0e-6);
    assert!((rotated.transform.rotation_xyzw[3].abs() - half_sqrt_two).abs() < 1.0e-6);

    assembly
        .validate(result.parts.len())
        .expect("repeated placed occurrences share one validated definition");

    // The part definition mesh is local and therefore remains a 1 mm cube;
    // neither the 10 mm instance placement nor the assembly world transform
    // may have been baked into the reusable geometry payload.
    let (minimum, maximum) = mesh_bounds(&result.parts[0].mesh_bytes);
    for axis in 0..3 {
        assert!((maximum[axis] - minimum[axis] - 0.001).abs() < 1.0e-6);
        assert!(maximum[axis] < 0.002);
    }
}

#[cfg(feature = "step-test-fixtures")]
#[test]
fn generated_nested_repeated_multi_solid_multi_root_step_fixture_roundtrips() {
    let nonce = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("system clock is after Unix epoch")
        .as_nanos();
    let path = std::env::temp_dir().join(format!(
        "mechalab-generated-xcaf-{}-{nonce}.step",
        std::process::id()
    ));
    tridi_step::create_nested_assembly_test_fixture(&path)
        .expect("OCCT writes a nested assembly fixture");

    let result = import_file(
        &path,
        ImportOptions {
            source_unit: LengthUnit::Unknown,
            source_up_axis: UpAxis::Z,
        },
    )
    .expect("generated STEP file is imported by the production XCAF path");
    let _ = std::fs::remove_file(&path);

    assert_eq!(result.source_unit, LengthUnit::Millimeter);
    assert_eq!(result.parts.len(), 2);
    let assembly = result.assembly.expect("STEP result contains its XCAF tree");
    assembly
        .validate(result.parts.len())
        .expect("generated source assembly validates");

    let roots: Vec<_> = assembly
        .occurrences
        .iter()
        .filter(|occurrence| occurrence.parent_occurrence_id.is_none())
        .collect();
    assert_eq!(roots.len(), 2, "machine and loose part are separate roots");

    let machine = roots
        .iter()
        .find(|occurrence| {
            assembly
                .definitions
                .iter()
                .find(|definition| definition.source_id == occurrence.definition_id)
                .is_some_and(|definition| definition.kind == CadDefinitionKind::Assembly)
        })
        .expect("one assembly root exists");
    let machine_definition = assembly
        .definitions
        .iter()
        .find(|definition| definition.source_id == machine.definition_id)
        .expect("machine definition exists");
    assert_eq!(machine_definition.name, "Machine root");

    let gearbox_definition = assembly
        .definitions
        .iter()
        .find(|definition| definition.name == "Reusable gearbox")
        .expect("reusable gearbox definition survives STEP transfer");
    assert_eq!(gearbox_definition.kind, CadDefinitionKind::Assembly);
    assert_eq!(gearbox_definition.geometry_part_index, None);

    let gearbox_occurrences: Vec<_> = assembly
        .occurrences
        .iter()
        .filter(|occurrence| occurrence.definition_id == gearbox_definition.source_id)
        .collect();
    assert_eq!(gearbox_occurrences.len(), 2);
    assert_ne!(
        gearbox_occurrences[0].source_id,
        gearbox_occurrences[1].source_id
    );
    assert!(gearbox_occurrences.iter().all(|occurrence| {
        occurrence.parent_occurrence_id.as_deref() == Some(machine.source_id.as_str())
    }));

    let gear_definition = assembly
        .definitions
        .iter()
        .find(|definition| definition.name == "Two-solid gear")
        .expect("multi-solid part definition survives STEP transfer");
    assert_eq!(gear_definition.kind, CadDefinitionKind::Part);
    let gear_part_index = gear_definition
        .geometry_part_index
        .expect("gear definition maps to its own mesh");
    let gear_occurrences: Vec<_> = assembly
        .occurrences
        .iter()
        .filter(|occurrence| occurrence.definition_id == gear_definition.source_id)
        .collect();
    assert_eq!(gear_occurrences.len(), 2);
    assert_ne!(gear_occurrences[0].source_id, gear_occurrences[1].source_id);
    assert_eq!(
        gear_occurrences
            .iter()
            .map(|occurrence| occurrence.parent_occurrence_id.as_deref())
            .collect::<std::collections::HashSet<_>>(),
        gearbox_occurrences
            .iter()
            .map(|occurrence| Some(occurrence.source_id.as_str()))
            .collect()
    );
    assert!(gear_occurrences.iter().all(|occurrence| {
        occurrence
            .transform
            .position_m
            .iter()
            .zip([0.01, 0.0, 0.0])
            .all(|(actual, expected)| (actual - expected).abs() < 1.0e-6)
    }));

    // The compound definition contains two separate box solids. Each
    // triangulates to at least 12 triangles; a single box would be smaller.
    assert!(result.parts[gear_part_index].vertex_count >= 72);
    assert!(result.parts[gear_part_index].index_count >= 72);
    let (minimum, maximum) = mesh_bounds(&result.parts[gear_part_index].mesh_bytes);
    assert!((minimum[0] - 0.0).abs() < 1.0e-6);
    assert!((maximum[0] - 0.03).abs() < 1.0e-6);
    assert!((maximum[1] - 0.01).abs() < 1.0e-6);
    assert!((maximum[2] - 0.01).abs() < 1.0e-6);

    let loose_root = roots
        .iter()
        .find(|occurrence| occurrence.source_id != machine.source_id)
        .expect("independent part root survives export");
    let loose_definition = assembly
        .definitions
        .iter()
        .find(|definition| definition.source_id == loose_root.definition_id)
        .expect("independent part definition exists");
    assert_eq!(loose_definition.kind, CadDefinitionKind::Part);
    assert!(loose_definition.geometry_part_index.is_some());
    assert_ne!(loose_definition.geometry_part_index, Some(gear_part_index));
}

#[cfg(feature = "step-test-fixtures")]
#[test]
fn generated_centimeter_step_fixture_converts_mesh_and_occurrence_units_once() {
    let nonce = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("system clock is after Unix epoch")
        .as_nanos();
    let path = std::env::temp_dir().join(format!(
        "mechalab-generated-centimeter-xcaf-{}-{nonce}.step",
        std::process::id()
    ));
    tridi_step::create_nested_assembly_test_fixture_with_unit(&path, 0.01)
        .expect("OCCT writes a centimeter STEP fixture");

    let result = import_file(
        &path,
        ImportOptions {
            source_unit: LengthUnit::Unknown,
            source_up_axis: UpAxis::Z,
        },
    )
    .expect("centimeter STEP file imports through production XCAF path");
    let _ = std::fs::remove_file(&path);

    assert_eq!(
        result.source_unit,
        LengthUnit::Centimeter,
        "source unit mismatch; importer warnings: {:?}",
        result.warnings
    );
    assert!(result.warnings.iter().any(|warning| {
        warning.contains("Declared STEP length units:")
            && warning.to_ascii_lowercase().contains("centi")
    }));
    assert!(result.warnings.iter().any(|warning| {
        warning.contains("STEP transfer document unit:") && warning.contains("0.001")
    }));
    let assembly = result.assembly.expect("STEP contains an XCAF hierarchy");
    let gear_definition = assembly
        .definitions
        .iter()
        .find(|definition| definition.name == "Two-solid gear")
        .expect("multi-solid gear definition exists");
    let gear_part_index = gear_definition
        .geometry_part_index
        .expect("gear definition has exact geometry mapping");
    let gear_occurrence = assembly
        .occurrences
        .iter()
        .find(|occurrence| occurrence.definition_id == gear_definition.source_id)
        .expect("gear occurrence exists");
    assert!((gear_occurrence.transform.position_m[0] - 0.1).abs() < 1.0e-6);

    let (minimum, maximum) = mesh_bounds(&result.parts[gear_part_index].mesh_bytes);
    assert!((minimum[0] - 0.0).abs() < 1.0e-6);
    assert!((maximum[0] - 0.3).abs() < 1.0e-5);
    assert!((maximum[1] - 0.1).abs() < 1.0e-5);
    assert!((maximum[2] - 0.1).abs() < 1.0e-5);

    let gearbox_definition = assembly
        .definitions
        .iter()
        .find(|definition| definition.name == "Reusable gearbox")
        .expect("reusable gearbox definition exists");
    let mut gearbox_positions: Vec<_> = assembly
        .occurrences
        .iter()
        .filter(|occurrence| occurrence.definition_id == gearbox_definition.source_id)
        .map(|occurrence| occurrence.transform.position_m)
        .collect();
    gearbox_positions.sort_by(|left, right| left[0].total_cmp(&right[0]));
    assert_eq!(gearbox_positions.len(), 2);
    assert!((gearbox_positions[0][1] - 2.0).abs() < 1.0e-5);
    assert!((gearbox_positions[1][0] - 1.0).abs() < 1.0e-5);
}
