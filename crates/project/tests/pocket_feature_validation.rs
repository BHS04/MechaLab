use mecha_domain::{
    ExtrudeFeature, ExtrudeOperation, ProjectDocument, Sketch, SketchEntity, SketchGeometry,
};
use mecha_project::validate_project;
use uuid::Uuid;

fn fixture() -> (ProjectDocument, Sketch, Vec<Uuid>) {
    let mut project = ProjectDocument::new("Pocket validation");
    let mut sketch = Sketch::new("Profile", None);
    let points = [[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]];
    let mut entity_ids = Vec::new();
    for (start_m, end_m) in points
        .iter()
        .copied()
        .zip(points.iter().copied().cycle().skip(1))
        .take(points.len())
    {
        let entity = SketchEntity::new(SketchGeometry::LineSegment { start_m, end_m });
        entity_ids.push(entity.id);
        sketch.entities.push(entity);
    }
    project.sketches.push(sketch.clone());
    (project, sketch, entity_ids)
}

fn feature(sketch: &Sketch, entity_ids: &[Uuid], name: &str) -> ExtrudeFeature {
    ExtrudeFeature::new(
        name,
        sketch.id,
        sketch.reference_frame_id,
        entity_ids.to_vec(),
        "a".repeat(64),
        0.005,
    )
}

#[test]
fn rejects_pocket_referencing_a_missing_target_feature() {
    let (mut project, sketch, entity_ids) = fixture();
    let mut pocket = feature(&sketch, &entity_ids, "Pocket");
    pocket.operation = ExtrudeOperation::Pocket {
        target_feature_id: Uuid::new_v4(),
    };
    project.extrude_features.push(pocket);

    assert!(validate_project(&project).is_err());
}

#[test]
fn rejects_cyclic_pocket_feature_dependencies() {
    let (mut project, sketch, entity_ids) = fixture();
    let mut first = feature(&sketch, &entity_ids, "First");
    let mut second = feature(&sketch, &entity_ids, "Second");
    first.operation = ExtrudeOperation::Pocket {
        target_feature_id: second.id,
    };
    second.operation = ExtrudeOperation::Pocket {
        target_feature_id: first.id,
    };
    project.extrude_features.extend([first, second]);

    assert!(validate_project(&project).is_err());
}

#[test]
fn accepts_a_pocket_targeting_an_existing_base_feature() {
    let (mut project, sketch, entity_ids) = fixture();
    let base = feature(&sketch, &entity_ids, "Base");
    let mut pocket = feature(&sketch, &entity_ids, "Pocket");
    pocket.operation = ExtrudeOperation::Pocket {
        target_feature_id: base.id,
    };
    project.extrude_features.extend([base, pocket]);

    validate_project(&project).expect("valid base-to-pocket dependency");
}

fn schema_v12_fixture(project: &ProjectDocument) -> serde_json::Value {
    let mut value = serde_json::to_value(project).expect("serialize project");
    value["schema_version"] = serde_json::Value::from(12);
    let object = value.as_object_mut().expect("schema v12 object");
    object.remove("generated_geometry_provenance");
    object.remove("generated_geometry_assets");
    value
}

#[test]
fn migrates_schema_v12_new_solid_projects_to_current() {
    let (mut project, sketch, entity_ids) = fixture();
    let base = feature(&sketch, &entity_ids, "Base");
    project.extrude_features.push(base.clone());
    let value = schema_v12_fixture(&project);
    let contents = serde_json::to_string(&value).expect("encode schema v12");

    let migrated = mecha_project::deserialize_project(&contents).expect("migrate schema v12");
    assert_eq!(
        migrated.schema_version,
        mecha_domain::CURRENT_SCHEMA_VERSION
    );
    assert_eq!(migrated.extrude_features, vec![base]);
}

#[test]
fn rejects_pocket_operation_smuggled_into_schema_v12() {
    let (mut project, sketch, entity_ids) = fixture();
    let base = feature(&sketch, &entity_ids, "Base");
    let mut pocket = feature(&sketch, &entity_ids, "Pocket");
    pocket.operation = ExtrudeOperation::Pocket {
        target_feature_id: base.id,
    };
    project.extrude_features.extend([base, pocket]);
    let value = schema_v12_fixture(&project);
    let contents = serde_json::to_string(&value).expect("encode invalid schema v12");

    assert!(matches!(
        mecha_project::deserialize_project(&contents),
        Err(mecha_project::ProjectError::InvalidProject(message))
            if message.contains("unsupported feature operation")
    ));
}
