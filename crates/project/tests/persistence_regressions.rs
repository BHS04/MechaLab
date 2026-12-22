use mecha_domain::{
    AssemblyBody, Component, GeometryAsset, GeometryFormat, LengthUnit, ProjectDocument,
    ReferenceFrame, Transform, UpAxis,
};
use mecha_project::{
    AssetObject, ProjectError, asset_store_path, load_project, save_project,
    save_project_with_assets, save_project_with_assets_from, sha256_hex,
};
use std::{fs, path::PathBuf};
use uuid::Uuid;

struct TestDir(PathBuf);

impl TestDir {
    fn new() -> Self {
        let path = std::env::temp_dir().join(format!("mechalab-project-it-{}", Uuid::new_v4()));
        fs::create_dir_all(&path).expect("create test directory");
        Self(path)
    }

    fn project(&self, name: &str) -> PathBuf {
        self.0.join(format!("{name}.json"))
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn assembly_with_asset() -> (ProjectDocument, Vec<AssetObject>) {
    let source = AssetObject::from_bytes(b"source-cad-file".to_vec());
    let mesh = AssetObject::from_bytes(b"canonical-triangle-mesh".to_vec());
    let asset = GeometryAsset {
        id: Uuid::new_v4(),
        name: "Bracket".into(),
        source_file_name: "bracket.step".into(),
        source_format: GeometryFormat::Step,
        source_sha256: source.sha256.clone(),
        source_byte_length: source.bytes.len() as u64,
        mesh_sha256: mesh.sha256.clone(),
        mesh_byte_length: mesh.bytes.len() as u64,
        brep_sha256: None,
        brep_byte_length: None,
        brep_kernel_id: None,
        brep_format: None,
        brep_kernel_version: None,
        vertex_count: 3,
        index_count: 3,
        source_unit: LengthUnit::Millimeter,
        source_up_axis: UpAxis::Z,
        importer: "test-importer".into(),
        importer_version: "1.0.0".into(),
        warnings: vec!["Test fixture: tessellated representation".into()],
        cylindrical_features: Vec::new(),
        face_appearances: Vec::new(),
    };
    let component = Component::imported_part("Bracket instance", asset.id, Transform::identity());
    let body = AssemblyBody::new("Bracket body", component.id, true);
    let frame = ReferenceFrame::new("Mounting datum", body.id, Transform::identity());

    let mut project = ProjectDocument::new("Assembly persistence fixture");
    project.components.push(component);
    project.geometry_assets.push(asset);
    project.bodies.push(body);
    project.reference_frames.push(frame);
    (project, vec![source, mesh])
}

#[test]
fn save_as_copies_referenced_content_addressed_objects_and_preserves_identity() {
    let dir = TestDir::new();
    let source_path = dir.project("source");
    let destination_path = dir.project("copy");
    let (project, objects) = assembly_with_asset();

    save_project_with_assets(&source_path, &project, &objects).expect("save source");
    save_project_with_assets_from(&destination_path, &project, &[], Some(&source_path))
        .expect("save as without restaging objects");

    assert_eq!(load_project(&destination_path).expect("load copy"), project);
    assert_eq!(
        load_project(&source_path).expect("source remains intact"),
        project
    );
    assert!(asset_store_path(&destination_path).exists());
    assert_ne!(source_path, destination_path);
}

#[test]
fn invalid_save_does_not_replace_the_last_valid_manifest() {
    let dir = TestDir::new();
    let path = dir.project("stable");
    let mut project = ProjectDocument::new("Known good project");
    save_project(&path, &project).expect("initial save");
    let original_manifest = fs::read(&path).expect("read original manifest");

    project.name = "   ".into();
    assert!(matches!(
        save_project(&path, &project),
        Err(ProjectError::InvalidProject(_))
    ));

    assert_eq!(
        fs::read(&path).expect("read manifest after rejected save"),
        original_manifest
    );
    assert_eq!(
        load_project(&path)
            .expect("last valid project remains loadable")
            .name,
        "Known good project"
    );
}

#[test]
fn v1_manifest_is_not_rewritten_until_a_successful_save() {
    let dir = TestDir::new();
    let path = dir.project("legacy");
    let project_id = Uuid::new_v4();
    let component_id = Uuid::new_v4();
    let legacy = format!(
        r#"{{"format":"mechalab-project","schema_version":1,"project_id":"{project_id}","name":"Legacy","created_at_unix_ms":1,"components":[{{"id":"{component_id}","name":"Base","kind":"placeholder","transform":{{"position_m":[0,0,0],"rotation_xyzw":[0,0,0,1],"scale":[1,1,1]}}}}]}}"#
    );
    fs::write(&path, &legacy).expect("write v1 fixture");

    let loaded = load_project(&path).expect("load migrated project");
    assert_eq!(loaded.schema_version, mecha_domain::CURRENT_SCHEMA_VERSION);
    assert_eq!(loaded.project_id, project_id);
    assert_eq!(loaded.components[0].id, component_id);
    assert_eq!(fs::read_to_string(&path).expect("read legacy file"), legacy);

    save_project(&path, &loaded).expect("save migrated project");
    let saved = fs::read_to_string(&path).expect("read saved current-schema file");
    assert!(saved.contains(&format!(
        r#""schema_version": {}"#,
        mecha_domain::CURRENT_SCHEMA_VERSION
    )));
    assert_eq!(load_project(&path).expect("reload current schema"), loaded);
}

#[test]
fn sidecar_object_digest_is_stable_and_matches_the_stored_bytes() {
    let dir = TestDir::new();
    let path = dir.project("digest");
    let (project, objects) = assembly_with_asset();
    save_project_with_assets(&path, &project, &objects).expect("save project");

    for object in objects {
        assert_eq!(sha256_hex(&object.bytes), object.sha256);
        let stored = asset_store_path(&path)
            .join("sha256")
            .join(&object.sha256[..2])
            .join(&object.sha256);
        assert_eq!(fs::read(stored).expect("read object"), object.bytes);
    }
}

#[test]
fn untouched_transforms_round_trip_without_floating_point_drift() {
    let directory = TestDir::new();
    let first = directory.project("original");
    let second = directory.project("edited");
    let mut original = ProjectDocument::new("precision regression");
    let mut part = Component::placeholder("unchanged geometry");
    part.transform.position_m = [0.026000000000000002, -0.025500000000000002, 0.001595];
    part.transform.rotation_xyzw = [0.0, 0.0, 1.0, 6.123233995735e-17];
    original.components.push(part);
    save_project(&first, &original).unwrap();
    let mut edited = load_project(&first).unwrap();
    edited
        .components
        .push(Component::placeholder("unrelated edit"));
    save_project(&second, &edited).unwrap();
    let reopened = load_project(&second).unwrap();
    let expected = &original.components[0].transform;
    let actual = &reopened.components[0].transform;
    assert_eq!(
        actual.position_m.map(f64::to_bits),
        expected.position_m.map(f64::to_bits)
    );
    assert_eq!(
        actual.rotation_xyzw.map(f64::to_bits),
        expected.rotation_xyzw.map(f64::to_bits)
    );
}
