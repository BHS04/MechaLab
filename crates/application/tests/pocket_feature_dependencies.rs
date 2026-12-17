use mecha_application::{DocumentCommand, DocumentSession};
use mecha_domain::{
    ExtrudeFeature, ExtrudeFeatureState, ExtrudeOperation, ProjectDocument, Sketch, SketchEntity,
    SketchGeometry,
};
use uuid::Uuid;

fn fixture() -> (ProjectDocument, ExtrudeFeature, ExtrudeFeature) {
    let mut project = ProjectDocument::new("Pocket dependency invalidation");
    let mut sketch = Sketch::new("Shared profile", None);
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

    let base = ExtrudeFeature::new(
        "Base solid",
        sketch.id,
        None,
        entity_ids.clone(),
        "a".repeat(64),
        0.01,
    );
    let mut pocket = ExtrudeFeature::new(
        "Pocket",
        sketch.id,
        None,
        entity_ids,
        "b".repeat(64),
        0.004,
    );
    pocket.operation = ExtrudeOperation::Pocket {
        target_feature_id: base.id,
    };
    pocket.state = ExtrudeFeatureState::Failed;
    pocket.last_error = Some("old evaluation failure".to_owned());

    project.sketches.push(sketch);
    project.extrude_features.extend([base.clone(), pocket.clone()]);
    (project, base, pocket)
}

#[test]
fn editing_upstream_feature_invalidates_dependent_pocket_chain() {
    let (project, base, pocket) = fixture();
    let mut session = DocumentSession::new_unsaved(project).expect("valid initial document");
    let mut updated_base = base;
    updated_base.distance_m = 0.012;

    let revision = session.revision();
    session
        .execute(
            DocumentCommand::UpdateExtrudeFeature {
                feature: Box::new(updated_base),
            },
            revision,
        )
        .expect("update upstream feature");

    let updated_pocket = session
        .document()
        .extrude_features
        .iter()
        .find(|feature| feature.id == pocket.id)
        .expect("dependent pocket remains in the document");
    assert_eq!(updated_pocket.state, ExtrudeFeatureState::NeedsRecompute);
    assert!(updated_pocket.last_error.is_none());
}
