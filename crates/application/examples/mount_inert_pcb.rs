//! Mount the pinned board-only STEP in the pinned inert rover fixture.
//!
//! Run via cargo run -p mecha-application --features
//! pcb-native-step --example mount_inert_pcb --
//! BASE FIXTURE_DIR NEW_OUT TX TY TZ QX QY QZ QW AGAINST_UUID GAP_METRES
//!
//! TX/TY/TZ are metres, and xyzw is an active unit quaternion. The caller
//! must author the transform from native **board definition-local** metres
//! to chassis-local metres. We deliberately don't align the STEP using pad
//! coordinates, dimensions, source occurrence transforms, or bounding boxes.
//! The result is a visual attachment, not an electrical or collision model.

use mecha_application::{
    clearance::{BroadPhaseStatus, ClearancePair, ClearanceTolerance},
    saved_clearance::assess_saved_mesh_clearance,
    sketch_placement::RigidTransform,
};
use mecha_domain::{
    Component, ComponentKind, GeometryAsset, GeometryCylindricalFeature, GeometryFormat,
    ImportEntityKind, ImportIdentityMapping, ImportIdentityStability, ImportLineage, Transform,
};
use mecha_import::{ImportOptions, ImportedDefinitionKind, import_file_with_assembly};
use mecha_project::{
    AssetObject, ManifestExpectation, load_project_geometry_mesh, load_project_with_fingerprint,
    manifest_expectation, save_project_with_assets_from_checked, sha256_hex,
};
use serde_json::{Value, json};
use std::{
    error::Error,
    fs,
    io::Read,
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};
use uuid::Uuid;

type BoxError = Box<dyn Error>;

const USAGE: &str =
    "usage: mount_inert_pcb BASE FIXTURE_DIR NEW_OUT TX TY TZ QX QY QZ QW AGAINST_UUID GAP_METRES";
const MAX_INPUT_BYTES: u64 = 4 * 1024 * 1024;
const ROVER_SHA: &str = "053a5493057ccfa54913d76330421958c1b6b06e8a28e5935787ddb6fdf28ed1";
const BOARD_FILE: &str = "inert-rover-board.kicad_pcb";
const STEP_FILE: &str = "inert-rover-board.step";
const META_FILE: &str = "inert-rover-metadata.json";
const PROVENANCE_FILE: &str = "inert-rover-step-provenance.json";
const BOARD_SHA: &str = "f29f6d051d78f0ca018411cc9b8372a284cbc1093208f6d507ec437fecc59cf0";
const STEP_SHA: &str = "e6eacd1af89413b70cc3344b64f98645fdd918ba87b7c2cf73ea74bdbc698746";
const META_SHA: &str = "e756c3cfb690b6e5d022cfced6520e74167af37a0c181bd93d667a1421d31b5b";
const PROVENANCE_SHA: &str = "6afddb9d1bb3da9e59a612d3244f9c79a4e37d7e5e644f977cda47169bc14fff";
const fn id(tag: u128) -> Uuid {
    Uuid::from_u128(0x4d4c_524f_5645_4000_8000_0000_0000_0000 | tag)
}
const CHASSIS: Uuid = id(2);
const FRONT_WHEEL: Uuid = id(3);
const REAR_WHEEL: Uuid = id(4);
const MOUNTED_PCB: Uuid = id(50);
const PCB_ASSET: Uuid = id(51);
const PCB_LINEAGE: Uuid = id(52);

fn read_pinned(directory: &Path, name: &str, digest: &str) -> Result<Vec<u8>, BoxError> {
    let mut bytes = Vec::new();
    let path = directory.join(name);
    fs::File::open(&path)
        .map_err(|error| format!("cannot open pinned fixture {}: {error}", path.display()))?
        .take(MAX_INPUT_BYTES + 1)
        .read_to_end(&mut bytes)?;
    if bytes.len() as u64 > MAX_INPUT_BYTES || sha256_hex(&bytes) != digest {
        return Err(format!("{name} differs from the pinned KiCad fixture").into());
    }
    Ok(bytes)
}

// SHA-256, object sizes, face styles and IDs remain exact. Analytic
// coordinates are f64 JSON numbers rather than preserved native binary
// values, so compare round trips within 1e-12 m / 1e-12 axis component.
fn same_asset(expected: &GeometryAsset, saved: Option<&GeometryAsset>) -> bool {
    let Some(saved) = saved else {
        return false;
    };
    let mut a = expected.clone();
    let mut b = saved.clone();
    let one = std::mem::take(&mut a.cylindrical_features);
    let two = std::mem::take(&mut b.cylindrical_features);
    a == b
        && one.len() == two.len()
        && one.iter().zip(&two).all(|(a, b)| {
            let scalars = |f: &GeometryCylindricalFeature| {
                f.axis_origin_m
                    .into_iter()
                    .chain(f.axis_direction)
                    .chain([f.radius_m])
                    .chain(f.axial_extent_m)
            };
            a.source_id == b.source_id
                && scalars(a)
                    .zip(scalars(b))
                    .all(|(x, y)| (x - y).abs() <= 1e-12)
        })
}

fn main() -> Result<(), BoxError> {
    let args = std::env::args_os().skip(1).collect::<Vec<_>>();
    if args.len() != 12 {
        return Err(USAGE.into());
    }
    let value = |i: usize| -> Result<&str, BoxError> { args[i].to_str().ok_or(USAGE.into()) };
    let number = |i: usize| -> Result<f64, BoxError> { Ok(value(i)?.parse()?) };
    let base = PathBuf::from(&args[0]);
    let inputs = PathBuf::from(&args[1]);
    let output = PathBuf::from(&args[2]);
    let explicit_mount = Transform {
        position_m: [number(3)?, number(4)?, number(5)?],
        rotation_xyzw: [number(6)?, number(7)?, number(8)?, number(9)?],
        scale: [1.0; 3],
    };
    RigidTransform::from_transform(&explicit_mount)?;
    let selected_inert: Uuid = value(10)?.parse()?;
    if ![CHASSIS, FRONT_WHEEL, REAR_WHEEL].contains(&selected_inert) {
        return Err(
            "choose the pinned chassis or one of its two wheel visuals for clearance".into(),
        );
    }
    let pair = ClearancePair::new(MOUNTED_PCB, selected_inert)?;
    let tolerance = ClearanceTolerance::new(number(11)?)?;

    let (mut project, base_sha) = load_project_with_fingerprint(&base)?;
    if base_sha != ROVER_SHA || project.project_id != id(1) {
        return Err("base is not the pinned inert rover fixture".into());
    }
    let original = project.clone();
    let board = read_pinned(&inputs, BOARD_FILE, BOARD_SHA)?;
    let step = read_pinned(&inputs, STEP_FILE, STEP_SHA)?;
    let metadata = read_pinned(&inputs, META_FILE, META_SHA)?;
    let evidence = read_pinned(&inputs, PROVENANCE_FILE, PROVENANCE_SHA)?;
    let meta: Value = serde_json::from_slice(&metadata)?;
    let provenance: Value = serde_json::from_slice(&evidence)?;
    if meta["source"]["boardSha256"] != BOARD_SHA
        || provenance["sourceBoardSha256"] != BOARD_SHA
        || provenance["geometrySha256"] != STEP_SHA
        || provenance["exportMode"] != "pcb export step --board-only"
    {
        return Err("embedded PCB and STEP provenance disagrees with the pinned bytes".into());
    }

    fs::create_dir(&output)?;
    let staged = output.join("verified-inputs");
    fs::create_dir(&staged)?;
    for (name, bytes) in [
        (BOARD_FILE, &board),
        (STEP_FILE, &step),
        (META_FILE, &metadata),
        (PROVENANCE_FILE, &evidence),
    ] {
        fs::write(staged.join(name), bytes)?;
    }
    let (imported, assembly) =
        import_file_with_assembly(&staged.join(STEP_FILE), ImportOptions::default())?;
    let assembly = assembly.ok_or("native STEP/XCAF assembly metadata is required")?;
    if imported.importer != "mecha-occt-xcaf"
        || imported.format != GeometryFormat::Step
        || imported.source_sha256 != STEP_SHA
        || imported.source_bytes != step
    {
        return Err("expected exact board-only native STEP/XCAF import".into());
    }
    assembly.validate(imported.parts.len())?;
    let mut definitions = assembly
        .definitions
        .iter()
        .filter(|d| d.geometry_part_index.is_some());
    let definition = definitions
        .next()
        .ok_or("native STEP contains no board definition mesh")?;
    if definitions.next().is_some() || definition.kind != ImportedDefinitionKind::Part {
        return Err("the pinned board-only STEP must have one visual part definition".into());
    }
    let mut occurrences = assembly
        .occurrences
        .iter()
        .filter(|o| o.definition_id == definition.source_id);
    let occurrence = occurrences
        .next()
        .ok_or("native board part has no placed occurrence")?;
    if occurrences.next().is_some()
        || assembly
            .occurrences
            .iter()
            .any(|o| o.parent_occurrence_id.as_deref() == Some(&occurrence.source_id))
    {
        return Err("expected exactly one leaf board occurrence".into());
    }
    let part = &imported.parts[definition
        .geometry_part_index
        .expect("selected mesh definition")];
    if part.transform != Transform::identity() {
        return Err("native mesh is not stored in the expected definition-local frame".into());
    }

    let src = AssetObject::from_bytes(imported.source_bytes.clone());
    let mesh = AssetObject::from_bytes(part.mesh_bytes.clone());
    let asset = GeometryAsset {
        id: PCB_ASSET,
        name: "KiCad board substrate (visual)".to_owned(),
        source_file_name: STEP_FILE.to_owned(),
        source_format: imported.format,
        source_sha256: src.sha256.clone(),
        source_byte_length: src.bytes.len() as u64,
        mesh_sha256: mesh.sha256.clone(),
        mesh_byte_length: mesh.bytes.len() as u64,
        brep_sha256: None,
        brep_byte_length: None,
        brep_kernel_id: None,
        brep_format: None,
        brep_kernel_version: None,
        vertex_count: part.vertex_count,
        index_count: part.index_count,
        source_unit: imported.source_unit,
        source_up_axis: imported.source_up_axis,
        importer: imported.importer.clone(),
        importer_version: imported.importer_version.clone(),
        warnings: imported
            .warnings
            .iter()
            .chain(&part.warnings)
            .cloned()
            .collect(),
        face_appearances: part.face_appearances.clone(),
        cylindrical_features: definition
            .cylindrical_features
            .iter()
            .map(|feature| GeometryCylindricalFeature {
                source_id: feature.source_id.clone(),
                axis_origin_m: feature.axis_origin_m,
                axis_direction: feature.axis_direction,
                radius_m: feature.radius_m,
                axial_extent_m: feature.axial_extent_m,
            })
            .collect(),
    };
    let component = Component {
        id: MOUNTED_PCB,
        name: "Mounted inert PCB substrate".to_owned(),
        kind: ComponentKind::Part,
        transform: explicit_mount,
        parent_component_id: Some(CHASSIS),
        geometry_asset_id: Some(PCB_ASSET),
        appearance: definition.appearance,
    };
    let lineage = ImportLineage {
        id: PCB_LINEAGE,
        name: "Pinned board-only KiCad STEP".to_owned(),
        source_file_name: STEP_FILE.to_owned(),
        source_format: imported.format,
        source_sha256: src.sha256.clone(),
        source_byte_length: src.bytes.len() as u64,
        source_unit: imported.source_unit,
        source_file_length_units: imported.source_file_length_units.clone(),
        source_up_axis: imported.source_up_axis,
        source_document_id: assembly.source_document_id.clone(),
        importer: imported.importer.clone(),
        importer_version: imported.importer_version.clone(),
        identity_namespace: "occt-xcaf-label-entry-path".to_owned(),
        identity_contract_version: "1".to_owned(),
        identity_stability: ImportIdentityStability::SnapshotScoped,
        snapshot_complete: false, // explicitly governed leaf, not necessarily the full source tree
        approved_revision: 1,
        approved_at_unix_ms: SystemTime::now()
            .duration_since(UNIX_EPOCH)?
            .as_millis()
            .try_into()?,
        mappings: vec![
            ImportIdentityMapping {
                source_id: definition.source_id.clone(),
                entity_kind: ImportEntityKind::Definition,
                definition_source_id: None,
                component_id: None,
                geometry_asset_id: Some(PCB_ASSET),
            },
            ImportIdentityMapping {
                source_id: occurrence.source_id.clone(),
                entity_kind: ImportEntityKind::Occurrence,
                definition_source_id: Some(definition.source_id.clone()),
                component_id: Some(MOUNTED_PCB),
                geometry_asset_id: None, // resolve from its mapped definition
            },
        ],
    };
    project.geometry_assets.push(asset.clone());
    project.components.push(component.clone());
    project.import_lineages.push(lineage.clone());
    let manifest = output.join("inert-rover-with-pcb.json");
    let staged_objects = [src, mesh.clone()];
    let saved_sha = save_project_with_assets_from_checked(
        &manifest,
        &project,
        &staged_objects,
        Some(&base),
        ManifestExpectation::Missing,
    )?;

    let (reopened, reopened_sha) = load_project_with_fingerprint(&manifest)?;
    let placement_ok = reopened.components.last().is_some_and(|actual| {
        actual.id == MOUNTED_PCB
            && actual.parent_component_id == Some(CHASSIS)
            && actual.geometry_asset_id == Some(PCB_ASSET)
            && actual.kind == component.kind
            && actual
                .transform
                .position_m
                .into_iter()
                .chain(actual.transform.rotation_xyzw)
                .zip(
                    component
                        .transform
                        .position_m
                        .into_iter()
                        .chain(component.transform.rotation_xyzw),
                )
                .all(|(a, b)| (a - b).abs() <= 1.0e-12)
            && actual.transform.scale == [1.0; 3]
    });
    let asset_ok = same_asset(&asset, reopened.geometry_assets.last());
    if reopened_sha != saved_sha
        || reopened.project_id != original.project_id
        || !placement_ok
        || reopened.components.len() != original.components.len() + 1
        || reopened.components[..original.components.len()] != original.components
        || reopened.bodies != original.bodies
        || reopened.joints != original.joints
        || reopened.reference_frames != original.reference_frames
        || !asset_ok
        || reopened.import_lineages.last() != Some(&lineage)
        || load_project_geometry_mesh(&manifest, PCB_ASSET)?.1 != mesh
        || manifest_expectation(&base)? != ManifestExpectation::Sha256(base_sha.clone())
    {
        return Err(format!(
            "mounted fixture reopen verification failed (manifest={}, placement={}, asset={}, lineage={}, initial components={}, bodies={}, joints={}, frames={})",
            reopened_sha == saved_sha, placement_ok, asset_ok,
            reopened.import_lineages.last() == Some(&lineage),
            reopened.components.get(..original.components.len()) == Some(original.components.as_slice()),
            reopened.bodies == original.bodies, reopened.joints == original.joints,
            reopened.reference_frames == original.reference_frames,
        ).into());
    }

    let report = assess_saved_mesh_clearance(&manifest, &[pair], tolerance)?;
    if manifest_expectation(&manifest)? != ManifestExpectation::Sha256(saved_sha.clone()) {
        return Err("mounted project changed during clearance verification".into());
    }
    let finding = report
        .findings
        .first()
        .ok_or("missing selected pair finding")?;
    if report.findings.len() != 1 || finding.pair != pair {
        return Err("clearance output did not match the explicit pair".into());
    }
    let result = json!({
        "schema": "mechalab.inert-pcb-mount.v1",
        "base_project_manifest_sha256": base_sha,
        "mounted_project_manifest_sha256": saved_sha,
        "board_sha256": BOARD_SHA,
        "step_sha256": STEP_SHA,
        "recorded_metadata_sha256": META_SHA,
        "step_provenance_sha256": PROVENANCE_SHA,
        "step_provenance": provenance,
        "pcb": {
            "component_id": MOUNTED_PCB, "asset_id": PCB_ASSET, "lineage_id": PCB_LINEAGE,
            "verified_native_importer": imported.importer, "verified_mesh_sha256": mesh.sha256,
            "native_source_definition_id": definition.source_id,
            "native_source_occurrence_id": occurrence.source_id,
            "native_source_parent_id": occurrence.parent_occurrence_id,
            "native_local_occurrence_transform_not_applied": occurrence.transform,
            "explicit_board_definition_to_chassis_transform": component.transform,
        },
        "clearance": {
            "selected_components": finding.pair.ids(),
            "required_m": tolerance.minimum_gap_m(),
            "world_aabb_separation_m": finding.aabb_separation_m,
            "world_axis_gap_m": finding.axis_gap_m,
            "world_axis_overlap_m": finding.axis_overlap_m,
            "status": match finding.status {
                BroadPhaseStatus::MinimumClearanceEstablished => "lower_bound_establishes_minimum",
                BroadPhaseStatus::MinimumClearanceNotEstablished => "minimum_not_established",
                BroadPhaseStatus::PossibleInterference => "possible_interference",
            },
            "exact_interference_evaluated": false,
        },
        "limitations": "Inert substrate visual only. Explicit test placement; no inferred alignment, physical mount validation, wiring, contact simulation, exact collision, or manufacturing/certification claim.",
    });
    let formatted = serde_json::to_string_pretty(&result)?;
    fs::write(output.join("pcb-placement-report.json"), &formatted)?;
    println!("{formatted}");
    Ok(())
}
