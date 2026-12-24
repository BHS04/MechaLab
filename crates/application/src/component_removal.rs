//! Explicit, undoable removal of one unbound leaf occurrence. Never cascades
//! into geometry assets, managed imports, feature history or mechanical bodies.
use crate::{DocumentCommand, DocumentSession};
use mecha_domain::ComponentKind;
use std::collections::HashMap;
use uuid::Uuid;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RemovalDraft {
    session_id: Uuid,
    revision: u64,
    pub component_id: Uuid,
    pub name: String,
    pub kind: ComponentKind,
    pub parent_id: Option<Uuid>,
    pub parent_name: Option<String>,
    pub asset_id: Option<Uuid>,
    pub asset_name: Option<String>,
    /// Number of other occurrences that reference this same immutable asset.
    pub other_asset_occurrences: usize,
    pub blockers: Vec<String>,
}

impl RemovalDraft {
    pub fn is_current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id() && self.revision == session.revision()
    }
    pub fn can_remove(&self) -> bool {
        self.blockers.is_empty()
    }
}

pub fn review_removal(session: &DocumentSession, id: Uuid) -> Result<RemovalDraft, String> {
    let doc = session.document();
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let source = components
        .get(&id)
        .ok_or("The selected component no longer exists.")?;
    let mut blockers = Vec::new();
    let child_count = doc
        .components
        .iter()
        .filter(|c| c.parent_component_id == Some(id))
        .count();
    if child_count > 0 {
        blockers.push(format!(
            "This assembly has {child_count} direct children. Remove or reorganize them separately."
        ));
    }
    let bodies: HashMap<_, _> = doc.bodies.iter().map(|b| (b.component_id, b)).collect();
    if let Some(body) = bodies.get(&id) {
        let joints = doc
            .joints
            .iter()
            .filter(|j| j.body_a_id == body.id || j.body_b_id == body.id)
            .count();
        let frames = doc
            .reference_frames
            .iter()
            .filter(|f| f.body_id == body.id)
            .count();
        blockers.push(format!(
            "Linked to body {} ({} joint(s), {} frame(s)). Review it in Assembly first.",
            body.name, joints, frames
        ));
    }
    // A mesh without its own body can still contribute collision geometry to
    // a parent body. Do not silently change that body's simulated shape.
    let mut ancestor = source.parent_component_id;
    while let Some(parent) = ancestor {
        if let Some(body) = bodies.get(&parent) {
            blockers.push(format!("Part of ancestor body {}. Removing it can change body geometry; review in Assembly first.",body.name));
            break;
        }
        ancestor = components[&parent].parent_component_id;
    }
    if let Some(lineage) = doc
        .import_lineages
        .iter()
        .find(|l| l.mappings.iter().any(|m| m.component_id == Some(id)))
    {
        blockers.push(format!(
            "Managed by import lineage {}. Use the import reconciliation workflow.",
            lineage.name
        ));
    }
    let asset_id = source.geometry_asset_id;
    let generated =
        asset_id.and_then(|id| doc.generated_geometry_assets.iter().find(|a| a.id == id));
    if generated.is_some() {
        blockers.push("Native generated geometry belongs to feature history. Edit the owning feature instead.".into());
    }
    let asset_name = asset_id
        .and_then(|id| {
            doc.geometry_assets
                .iter()
                .find(|a| a.id == id)
                .map(|a| a.name.clone())
        })
        .or_else(|| generated.map(|a| a.name.clone()));
    let other_asset_occurrences = asset_id.map_or(0, |asset| {
        doc.components
            .iter()
            .filter(|c| c.id != id && c.geometry_asset_id == Some(asset))
            .count()
    });
    // Schema v15 rejects orphaned assets. Last-instance removal would require
    // a separate asset retirement transaction and undo-safe Save As handling.
    if asset_id.is_some() && other_asset_occurrences == 0 && generated.is_none() {
        blockers.push("Last occurrence of this geometry asset. Keep it until an explicit asset retirement workflow is available.".into());
    }
    let parent_name = source
        .parent_component_id
        .map(|p| components[&p].name.clone());
    Ok(RemovalDraft {
        session_id: session.session_id(),
        revision: session.revision(),
        component_id: id,
        name: source.name.clone(),
        kind: source.kind,
        parent_id: source.parent_component_id,
        parent_name,
        asset_id,
        asset_name,
        other_asset_occurrences,
        blockers,
    })
}

/// Apply only the exact reviewed leaf removal, preserving reusable geometry
/// metadata and sidecar objects. Last imported occurrences are protected by
/// the review because schema v15 rejects unreferenced assets.
/// The session's complete project validation remains the final guard.
pub fn apply_removal(session: &mut DocumentSession, draft: &RemovalDraft) -> Result<(), String> {
    if !draft.is_current(session) || review_removal(session, draft.component_id)? != *draft {
        return Err("Document changed. Reopen removal review.".into());
    }
    if !draft.can_remove() {
        return Err(draft.blockers.join("\n"));
    }
    session
        .execute(
            DocumentCommand::RemoveComponent {
                component_id: draft.component_id,
            },
            draft.revision,
        )
        .map_err(|e| e.to_string())?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{AssemblyBody, Component, ProjectDocument, Transform};

    #[test]
    fn blocks_children_and_mechanical_body_ancestors() {
        let mut doc = ProjectDocument::new("Assembly");
        let group = Component::assembly("Group", Transform::identity());
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(group.id);
        let group_id = group.id;
        let child_id = child.id;
        doc.components = vec![group, child];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let group = review_removal(&session, group_id).unwrap();
        assert!(!group.can_remove());
        assert!(apply_removal(&mut session, &group).is_err());
        let body = AssemblyBody::new("Parent body", group_id, true);
        doc.bodies.push(body);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let child = review_removal(&session, child_id).unwrap();
        assert!(child.blockers.iter().any(|s| s.contains("ancestor body")));
        assert!(apply_removal(&mut session, &child).is_err());
        assert_eq!(session.document(), &doc);
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn reviewed_leaf_removal_undo_redo_preserves_order_and_rejects_stale_or_foreign() {
        let mut doc = ProjectDocument::new("Assembly");
        let a = Component::placeholder("A");
        let id = a.id;
        doc.components = vec![a, Component::placeholder("B")];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = review_removal(&session, id).unwrap();
        let mut other = DocumentSession::new_clean(doc.clone()).unwrap();
        assert!(apply_removal(&mut other, &draft).is_err());
        apply_removal(&mut session, &draft).unwrap();
        assert_eq!(session.document().components, &doc.components[1..]);
        assert!(!session.document().components.iter().any(|c| c.id == id));
        assert_eq!(session.revision(), 1);
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(apply_removal(&mut session, &draft).is_err());
        session.redo(session.revision()).unwrap();
        assert_eq!(session.document().components, &doc.components[1..]);
        assert!(review_removal(&session, id).is_err());
    }
    #[test]
    fn generated_geometry_is_protected_even_when_shared() {
        use mecha_domain::GeneratedGeometryAsset;
        let mut doc = ProjectDocument::new("Generated");
        let asset = GeneratedGeometryAsset {
            id: Uuid::new_v4(),
            name: "Feature output".into(),
            mesh_sha256: "1".repeat(64),
            mesh_byte_length: 1,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            face_appearances: vec![],
            cylindrical_features: vec![],
        };
        let a = Component::imported_part("Generated A", asset.id, Transform::identity());
        let id = a.id;
        doc.components = vec![
            a,
            Component::imported_part("Generated B", asset.id, Transform::identity()),
        ];
        doc.generated_geometry_assets.push(asset);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let review = review_removal(&session, id).unwrap();
        assert_eq!(review.other_asset_occurrences, 1);
        assert!(
            review
                .blockers
                .iter()
                .any(|s| s.contains("feature history"))
        );
        assert!(apply_removal(&mut session, &review).is_err());
        assert_eq!(session.document(), &doc);
    }
}
