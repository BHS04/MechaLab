use mecha_domain::{
    Component, GeometryAsset, GeometryFormat, ImportEntityKind, ImportIdentityMapping,
    ImportIdentityStability, ImportLineage, LengthUnit, ProjectDocument, UpAxis,
};
use mecha_project::{
    AssetObject, ProjectError, load_project, save_project_with_assets,
    save_project_with_assets_from, validate_project,
};
use std::{fs, path::PathBuf};
use uuid::Uuid;

fn lineage(component_id: Uuid) -> ImportLineage {
    ImportLineage {
        id: Uuid::new_v4(),
        name: "Imported gearbox".into(),
        source_file_name: "gearbox.step".into(),
        source_format: GeometryFormat::Step,
        source_sha256: "a".repeat(64),
        source_byte_length: 4096,
        source_unit: LengthUnit::Millimeter,
        source_file_length_units: Vec::new(),
        source_up_axis: UpAxis::Z,
        source_document_id: Some("source-document-fingerprint".into()),
        importer: "mecha-import".into(),
        importer_version: "0.1.0".into(),
        identity_namespace: "step-xcaf-label-path".into(),
        identity_contract_version: "1".into(),
        identity_stability: ImportIdentityStability::SnapshotScoped,
        snapshot_complete: true,
        approved_revision: 1,
        approved_at_unix_ms: 1,
        mappings: vec![
            ImportIdentityMapping {
                source_id: "definition/root-assembly".into(),
                entity_kind: ImportEntityKind::Definition,
                definition_source_id: None,
                component_id: None,
                geometry_asset_id: None,
            },
            ImportIdentityMapping {
                source_id: "occurrence/root-assembly/gear-left".into(),
                entity_kind: ImportEntityKind::Occurrence,
                definition_source_id: Some("definition/root-assembly".into()),
                component_id: Some(component_id),
                geometry_asset_id: None,
            },
        ],
    }
}

fn project_with_lineage() -> ProjectDocument {
    let mut project = ProjectDocument::new("Lineage validation");
    let component = Component::placeholder("Gear left");
    let mut source = lineage(component.id);
    source.snapshot_complete = false;
    project.components.push(component);
    project.import_lineages.push(source);
    project
}

fn project_with_geometry_lineage() -> ProjectDocument {
    let mut project = project_with_lineage();
    let asset_id = Uuid::new_v4();
    project.geometry_assets.push(GeometryAsset {
        id: asset_id,
        name: "Imported gear geometry".into(),
        source_file_name: "gear.step".into(),
        source_format: GeometryFormat::Step,
        source_sha256: "a".repeat(64),
        source_byte_length: 1024,
        mesh_sha256: "b".repeat(64),
        mesh_byte_length: 72,
        brep_sha256: None,
        brep_byte_length: None,
        brep_kernel_id: None,
        brep_format: None,
        brep_kernel_version: None,
        vertex_count: 3,
        index_count: 3,
        source_unit: LengthUnit::Millimeter,
        source_up_axis: UpAxis::Z,
        importer: "mecha-import".into(),
        importer_version: "0.1.0".into(),
        warnings: Vec::new(),
        cylindrical_features: Vec::new(),
        face_appearances: Vec::new(),
    });
    project.components[0].geometry_asset_id = Some(asset_id);
    project.import_lineages[0].mappings[0].geometry_asset_id = Some(asset_id);
    validate_project(&project).expect("fixture geometry lineage should be valid");
    project
}

#[test]
fn valid_snapshot_scoped_lineage_and_incomplete_snapshot_are_accepted() {
    let project = project_with_lineage();
    validate_project(&project).expect("valid import lineage");
    assert!(!project.import_lineages[0].snapshot_complete);
}

#[test]
fn occurrence_mapping_must_reference_an_existing_component() {
    let mut project = ProjectDocument::new("Missing mapping target");
    project.import_lineages.push(lineage(Uuid::new_v4()));

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("references missing component")
    ));
}

#[test]
fn one_component_cannot_be_claimed_by_two_import_lineages() {
    let mut project = project_with_lineage();
    let component_id = project.components[0].id;
    let mut second = lineage(component_id);
    second.name = "Second source".into();
    second.source_file_name = "other.step".into();
    second.source_sha256 = "b".repeat(64);
    second.id = Uuid::new_v4();
    project.import_lineages.push(second);

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("claimed by multiple import occurrence mappings")
    ));
}

#[test]
fn duplicate_source_identity_in_one_namespace_is_rejected() {
    let mut project = project_with_lineage();
    let duplicate = project.import_lineages[0].mappings[1].clone();
    project.import_lineages[0].mappings.push(duplicate);

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("duplicate Occurrence source identity")
    ));
}

#[test]
fn source_paths_are_not_persisted_as_import_filenames() {
    let mut project = project_with_lineage();
    project.import_lineages[0].source_file_name = "../../outside.step".into();

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("source filename must be a basename")
    ));
}

#[test]
fn schema_v5_import_lineage_round_trips_through_manifest_persistence() {
    let nonce = Uuid::new_v4();
    let path: PathBuf = std::env::temp_dir().join(format!("mechalab-lineage-{nonce}.json"));
    let mut project = project_with_lineage();
    let source_object = AssetObject::from_bytes(b"approved source snapshot".to_vec());
    project.import_lineages[0].source_sha256 = source_object.sha256.clone();
    project.import_lineages[0].source_byte_length = source_object.bytes.len() as u64;

    save_project_with_assets(&path, &project, std::slice::from_ref(&source_object))
        .expect("save schema v5 project and approved source snapshot");
    let loaded = load_project(&path).expect("reload schema v5 project");
    assert_eq!(loaded, project);
    assert_eq!(
        loaded.import_lineages[0].mappings[1].component_id,
        Some(loaded.components[0].id)
    );

    let stored_source = mecha_project::asset_store_path(&path)
        .join("sha256")
        .join(&source_object.sha256[..2])
        .join(&source_object.sha256);
    assert_eq!(
        fs::read(&stored_source).expect("read approved source snapshot"),
        source_object.bytes
    );
    fs::remove_file(&stored_source).expect("remove required source object");
    assert!(matches!(
        load_project(&path),
        Err(ProjectError::MissingAssetObject(_))
    ));

    fs::remove_file(&path).expect("remove temporary manifest");
    let _ = fs::remove_dir_all(mecha_project::asset_store_path(&path));
}

#[test]
fn save_as_copies_the_approved_lineage_source_snapshot() {
    let source_path =
        std::env::temp_dir().join(format!("mechalab-lineage-source-{}.json", Uuid::new_v4()));
    let destination_path =
        std::env::temp_dir().join(format!("mechalab-lineage-copy-{}.json", Uuid::new_v4()));
    let mut project = project_with_lineage();
    let source_object = AssetObject::from_bytes(b"save-as source snapshot".to_vec());
    project.import_lineages[0].source_sha256 = source_object.sha256.clone();
    project.import_lineages[0].source_byte_length = source_object.bytes.len() as u64;

    save_project_with_assets(&source_path, &project, std::slice::from_ref(&source_object))
        .expect("write source project and lineage source");
    save_project_with_assets_from(&destination_path, &project, &[], Some(&source_path))
        .expect("copy lineage source object during Save As");

    let loaded = load_project(&destination_path).expect("destination should verify");
    assert_eq!(loaded, project);
    let copied_source = mecha_project::asset_store_path(&destination_path)
        .join("sha256")
        .join(&source_object.sha256[..2])
        .join(&source_object.sha256);
    assert_eq!(
        fs::read(copied_source).expect("read copied approved source"),
        source_object.bytes
    );

    fs::remove_file(&source_path).unwrap();
    fs::remove_file(&destination_path).unwrap();
    let _ = fs::remove_dir_all(mecha_project::asset_store_path(&source_path));
    let _ = fs::remove_dir_all(mecha_project::asset_store_path(&destination_path));
}

#[test]
fn occurrence_mapping_must_resolve_its_source_definition() {
    let mut project = project_with_lineage();
    project.import_lineages[0].mappings[1].definition_source_id = Some("missing-definition".into());

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("references missing source definition")
    ));
}

#[test]
fn occurrence_component_geometry_must_match_its_source_definition() {
    use mecha_domain::{GeometryAsset, GeometryFormat};

    let mut project = project_with_lineage();
    let asset_id = Uuid::new_v4();
    project.geometry_assets.push(GeometryAsset {
        id: asset_id,
        name: "Definition geometry".into(),
        source_file_name: "definition.obj".into(),
        source_format: GeometryFormat::Obj,
        source_sha256: "a".repeat(64),
        source_byte_length: 1,
        mesh_sha256: "b".repeat(64),
        mesh_byte_length: 1,
        brep_sha256: None,
        brep_byte_length: None,
        brep_kernel_id: None,
        brep_format: None,
        brep_kernel_version: None,
        vertex_count: 3,
        index_count: 3,
        source_unit: LengthUnit::Millimeter,
        source_up_axis: UpAxis::Z,
        importer: "mecha-import".into(),
        importer_version: "0.1.0".into(),
        warnings: Vec::new(),
        face_appearances: Vec::new(),
        cylindrical_features: Vec::new(),
    });
    project.import_lineages[0].mappings[0].geometry_asset_id = Some(asset_id);
    let mut unrelated_component = Component::placeholder("Unmapped component");
    unrelated_component.geometry_asset_id = Some(asset_id);
    project.components.push(unrelated_component);

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("component geometry does not match source definition")
    ));
}

fn remove_later_collections(value: &mut serde_json::Value) {
    let object = value.as_object_mut().expect("legacy project object");
    object.remove("sketches");
    object.remove("extrude_features");
    object.remove("generated_geometry_provenance");
    object.remove("generated_geometry_assets");
}

#[test]
fn schema_v4_lineages_migrate_to_current_without_inventing_metadata() {
    let mut project = project_with_geometry_lineage();
    project.import_lineages[0].source_file_length_units = Vec::new();
    let mut value = serde_json::to_value(&project).expect("serialize current project");
    value["schema_version"] = serde_json::Value::from(4);
    remove_later_collections(&mut value);
    for component in value["components"].as_array_mut().expect("component list") {
        component
            .as_object_mut()
            .expect("component object")
            .remove("appearance");
    }
    for lineage in value["import_lineages"]
        .as_array_mut()
        .expect("lineage list")
    {
        lineage
            .as_object_mut()
            .expect("lineage object")
            .remove("source_file_length_units");
    }

    for asset in value["geometry_assets"]
        .as_array_mut()
        .expect("geometry asset list")
    {
        let asset = asset.as_object_mut().expect("geometry asset object");
        asset.remove("cylindrical_features");
        asset.remove("face_appearances");
        for field in [
            "brep_sha256",
            "brep_byte_length",
            "brep_kernel_id",
            "brep_format",
            "brep_kernel_version",
        ] {
            asset.remove(field);
        }
    }
    let migrated = mecha_project::deserialize_project(
        &serde_json::to_string(&value).expect("encode v4 fixture"),
    )
    .expect("schema v4 should migrate to current schema");

    assert_eq!(
        migrated.schema_version,
        mecha_domain::CURRENT_SCHEMA_VERSION
    );
    assert_eq!(migrated.project_id, project.project_id);
    assert_eq!(migrated.components[0].id, project.components[0].id);
    assert_eq!(
        migrated.import_lineages[0].id,
        project.import_lineages[0].id
    );
    assert!(
        migrated.import_lineages[0]
            .source_file_length_units
            .is_empty()
    );
    assert!(
        migrated
            .geometry_assets
            .iter()
            .all(|asset| asset.cylindrical_features.is_empty()),
        "schema v7 migration must add empty analytic-feature metadata without inferring geometry"
    );
}

#[test]
fn schema_v5_components_migrate_through_v6_to_current_without_changing_identity() {
    let project = project_with_geometry_lineage();
    let mut value = serde_json::to_value(&project).expect("serialize current project");
    value["schema_version"] = serde_json::Value::from(5);
    remove_later_collections(&mut value);
    for component in value["components"].as_array_mut().expect("component list") {
        component
            .as_object_mut()
            .expect("component object")
            .remove("appearance");
    }

    for asset in value["geometry_assets"]
        .as_array_mut()
        .expect("geometry asset list")
    {
        let asset = asset.as_object_mut().expect("geometry asset object");
        asset.remove("cylindrical_features");
        asset.remove("face_appearances");
        for field in [
            "brep_sha256",
            "brep_byte_length",
            "brep_kernel_id",
            "brep_format",
            "brep_kernel_version",
        ] {
            asset.remove(field);
        }
    }
    let migrated = mecha_project::deserialize_project(
        &serde_json::to_string(&value).expect("encode schema v5 fixture"),
    )
    .expect("schema v5 should migrate to current schema");

    assert_eq!(
        migrated.schema_version,
        mecha_domain::CURRENT_SCHEMA_VERSION
    );
    assert_eq!(migrated.project_id, project.project_id);
    assert_eq!(migrated.components[0].id, project.components[0].id);
    assert_eq!(migrated.components[0].appearance, None);
    assert_eq!(
        migrated.import_lineages[0].id,
        project.import_lineages[0].id
    );
    assert_eq!(migrated.geometry_assets, project.geometry_assets);
}

#[test]
fn schema_v6_component_appearance_round_trips_and_validates() {
    let mut project = project_with_lineage();
    let appearance = mecha_domain::ComponentAppearance {
        base_color_srgba: [0.15, 0.35, 0.75, 0.8],
    };
    project.components[0].appearance = Some(appearance);

    validate_project(&project).expect("normalized sRGB appearance is valid");
    let encoded = serde_json::to_string(&project).expect("serialize schema v6 appearance");
    let decoded = mecha_project::deserialize_project(&encoded).expect("reload schema v6 project");
    assert_eq!(decoded.components[0].appearance, Some(appearance));

    for base_color_srgba in [
        [f32::NAN, 0.0, 0.0, 1.0],
        [0.0, f32::INFINITY, 0.0, 1.0],
        [-0.01, 0.0, 0.0, 1.0],
        [0.0, 0.0, 1.01, 1.0],
    ] {
        let mut invalid = project.clone();
        invalid.components[0].appearance =
            Some(mecha_domain::ComponentAppearance { base_color_srgba });
        assert!(matches!(
            validate_project(&invalid),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid sRGB appearance color")
        ));
    }
}

#[test]
fn schema_v5_rejects_appearance_fields_from_a_future_schema() {
    let project = project_with_lineage();
    let mut value = serde_json::to_value(&project).expect("serialize current project");
    value["schema_version"] = serde_json::Value::from(5);
    remove_later_collections(&mut value);
    value["components"][0]["appearance"] = serde_json::json!({
        "base_color_srgba": [1.0, 0.0, 0.0, 1.0]
    });

    assert!(matches!(
        mecha_project::deserialize_project(
            &serde_json::to_string(&value).expect("encode invalid schema v5 fixture")
        ),
        Err(ProjectError::InvalidProject(message))
            if message.contains("schema v5 component contains schema-v6 appearance metadata")
    ));
}

#[test]
fn source_file_length_unit_contexts_round_trip_and_validate() {
    let mut project = project_with_lineage();
    project.import_lineages[0].source_file_length_units = vec![
        mecha_domain::SourceFileLengthUnit {
            name: "INCH".to_owned(),
            meters_per_unit: 0.0254,
        },
        mecha_domain::SourceFileLengthUnit {
            name: "MILLIMETER".to_owned(),
            meters_per_unit: 0.001,
        },
    ];

    validate_project(&project).expect("valid original unit contexts should be accepted");
    let encoded = serde_json::to_string(&project).expect("serialize unit contexts");
    let decoded = mecha_project::deserialize_project(&encoded).expect("reload unit contexts");
    assert_eq!(
        decoded.import_lineages[0].source_file_length_units,
        project.import_lineages[0].source_file_length_units
    );
}

#[test]
fn invalid_source_file_length_unit_contexts_are_rejected() {
    let invalid_contexts = [
        mecha_domain::SourceFileLengthUnit {
            name: "  ".to_owned(),
            meters_per_unit: 0.001,
        },
        mecha_domain::SourceFileLengthUnit {
            name: "MILLIMETER".to_owned(),
            meters_per_unit: 0.0,
        },
        mecha_domain::SourceFileLengthUnit {
            name: "MILLIMETER".to_owned(),
            meters_per_unit: -0.001,
        },
        mecha_domain::SourceFileLengthUnit {
            name: "MILLIMETER".to_owned(),
            meters_per_unit: f64::INFINITY,
        },
        mecha_domain::SourceFileLengthUnit {
            name: "M".repeat(129),
            meters_per_unit: 1.0,
        },
    ];

    for unit in invalid_contexts {
        let mut project = project_with_lineage();
        project.import_lineages[0].source_file_length_units = vec![unit];
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid source-file length-unit metadata")
        ));
    }
}

#[test]
fn excessive_source_file_length_unit_contexts_are_rejected() {
    let mut project = project_with_lineage();
    project.import_lineages[0].source_file_length_units = (0..257)
        .map(|index| mecha_domain::SourceFileLengthUnit {
            name: format!("UNIT-{index}"),
            meters_per_unit: 1.0,
        })
        .collect();

    assert!(matches!(
        validate_project(&project),
        Err(ProjectError::InvalidProject(message))
            if message.contains("too many source-file length-unit contexts")
    ));
}

#[test]
fn schema_v4_migration_rejects_unexpected_v5_unit_metadata() {
    let project = project_with_lineage();
    let mut value = serde_json::to_value(&project).expect("serialize current project");
    value["schema_version"] = serde_json::Value::from(4);
    remove_later_collections(&mut value);
    assert!(matches!(
        mecha_project::deserialize_project(
            &serde_json::to_string(&value).expect("encode invalid v4 fixture")
        ),
        Err(ProjectError::InvalidProject(message))
            if message.contains("schema v4 lineage contains schema-v5 source unit metadata")
    ));
}

#[test]
fn schema_v5_requires_source_file_length_unit_metadata_field() {
    let project = project_with_lineage();
    let mut value = serde_json::to_value(&project).expect("serialize current project");
    value["import_lineages"][0]
        .as_object_mut()
        .expect("lineage object")
        .remove("source_file_length_units");

    assert!(matches!(
        mecha_project::deserialize_project(
            &serde_json::to_string(&value).expect("encode incomplete v5 fixture")
        ),
        Err(ProjectError::Json(_))
    ));
}
