//! Group loose siblings under a new identity-transform subassembly.
//! The inserted coordinate frame is identical to the previous parent frame.
use crate::{DocumentCommand, DocumentSession};
use mecha_domain::{Component, ComponentKind, ProjectDocument, Transform};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

pub const MAX_GROUP_MEMBERS: usize = 64;
const MAX_GROUP_SIBLINGS: usize = 512;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GroupChoice {
    pub id: Uuid,
    pub name: String,
    pub blocker: Option<String>,
}
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GroupDraft {
    session_id: Uuid,
    revision: u64,
    anchor: Uuid,
    pub parent_id: Option<Uuid>,
    pub parent_name: Option<String>,
    pub choices: Vec<GroupChoice>,
}
impl GroupDraft {
    pub fn is_current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id() && self.revision == session.revision()
    }
}

struct Guards<'a> {
    components: HashMap<Uuid, &'a Component>,
    parents: HashSet<Uuid>,
    bodies: HashSet<Uuid>,
    managed: HashSet<Uuid>,
    generated: HashSet<Uuid>,
}
impl<'a> Guards<'a> {
    fn new(doc: &'a ProjectDocument) -> Self {
        Self {
            components: doc.components.iter().map(|c| (c.id, c)).collect(),
            parents: doc
                .components
                .iter()
                .filter_map(|c| c.parent_component_id)
                .collect(),
            bodies: doc.bodies.iter().map(|b| b.component_id).collect(),
            managed: doc
                .import_lineages
                .iter()
                .flat_map(|l| &l.mappings)
                .filter_map(|m| m.component_id)
                .collect(),
            generated: doc.generated_geometry_assets.iter().map(|a| a.id).collect(),
        }
    }
    fn blocked_chain(&self, mut id: Option<Uuid>) -> Option<String> {
        let mut visited = HashSet::new();
        while let Some(current) = id {
            if !visited.insert(current) {
                return Some("Invalid component hierarchy.".into());
            }
            let Some(c) = self.components.get(&current) else {
                return Some("Missing component.".into());
            };
            if self.bodies.contains(&current) {
                return Some(format!("{} is linked to a mechanical body.", c.name));
            }
            if self.managed.contains(&current) {
                return Some(format!("{} is managed by an import lineage.", c.name));
            }
            if c.geometry_asset_id
                .is_some_and(|a| self.generated.contains(&a))
            {
                return Some(format!("{} is native feature geometry.", c.name));
            }
            id = c.parent_component_id;
        }
        None
    }
    fn loose_leaf(&self, id: Uuid) -> Option<String> {
        if !self.components.contains_key(&id) {
            return Some("Missing component.".into());
        }
        if self.parents.contains(&id) {
            return Some("Contains child occurrences; group loose leaves only.".into());
        }
        self.blocked_chain(Some(id))
    }
    fn identity_group(&self, id: Uuid, parent: Option<Uuid>) -> bool {
        self.components.get(&id).is_some_and(|c| {
            c.kind == ComponentKind::Assembly
                && c.parent_component_id == parent
                && c.geometry_asset_id.is_none()
                && c.transform == Transform::identity()
        }) && self.blocked_chain(Some(id)).is_none()
    }
}

/// Command-level guard. Only insert a single identity frame between the
/// occurrence and its current parent, or reverse that exact kind of move.
/// General reparenting with a different coordinate frame is intentionally not
/// allowed through this command. Both directions preserve world transforms.
pub(crate) fn validate_identity_reparent(
    doc: &ProjectDocument,
    id: Uuid,
    new_parent: Option<Uuid>,
) -> Result<(), String> {
    let guards = Guards::new(doc);
    if let Some(reason) = guards.loose_leaf(id) {
        return Err(reason);
    }
    let old_parent = guards.components[&id].parent_component_id;
    if old_parent == new_parent || new_parent == Some(id) {
        return Err("Choose a distinct identity subassembly frame.".into());
    }
    let grouping = new_parent.is_some_and(|parent| guards.identity_group(parent, old_parent));
    let ungrouping = old_parent.is_some_and(|parent| guards.identity_group(parent, new_parent));
    if !grouping && !ungrouping {
        return Err("Reparenting requires an unbound identity-transform subassembly immediately above or below the current parent.".into());
    }
    Ok(())
}

pub fn begin_group(session: &DocumentSession, anchor: Uuid) -> Result<GroupDraft, String> {
    let doc = session.document();
    let guards = Guards::new(doc);
    let c = guards
        .components
        .get(&anchor)
        .ok_or("Selected occurrence missing.")?;
    let siblings = doc
        .components
        .iter()
        .filter(|s| s.parent_component_id == c.parent_component_id);
    let mut choices = Vec::new();
    for sibling in siblings {
        if choices.len() == MAX_GROUP_SIBLINGS {
            return Err("Too many siblings for the bounded grouping review.".into());
        }
        choices.push(GroupChoice {
            id: sibling.id,
            name: sibling.name.clone(),
            blocker: guards.loose_leaf(sibling.id),
        });
    }
    Ok(GroupDraft {
        session_id: session.session_id(),
        revision: session.revision(),
        anchor,
        parent_id: c.parent_component_id,
        parent_name: c
            .parent_component_id
            .map(|p| guards.components[&p].name.clone()),
        choices,
    })
}

pub fn apply_group(
    session: &mut DocumentSession,
    draft: &GroupDraft,
    name: &str,
    selected: &[Uuid],
) -> Result<Uuid, String> {
    if !draft.is_current(session) || begin_group(session, draft.anchor)? != *draft {
        return Err("Document changed. Reopen grouping review.".into());
    }
    if !(2..=MAX_GROUP_MEMBERS).contains(&selected.len()) {
        return Err(format!(
            "Choose 2 to {MAX_GROUP_MEMBERS} sibling occurrences."
        ));
    }
    let name = name.trim();
    if name.is_empty() {
        return Err("Enter a subassembly name.".into());
    }
    if draft.choices.iter().any(|c| c.name == name) {
        return Err("A sibling already has this name.".into());
    }
    let selected_ids: HashSet<_> = selected.iter().copied().collect();
    if selected_ids.len() != selected.len() {
        return Err("Duplicate selection.".into());
    }
    for id in selected {
        let choice = draft
            .choices
            .iter()
            .find(|c| c.id == *id)
            .ok_or("Selected occurrence is not a sibling.")?;
        if let Some(reason) = &choice.blocker {
            return Err(reason.clone());
        }
    }
    let mut group = Component::assembly(name, Transform::identity());
    group.parent_component_id = draft.parent_id;
    let group_id = group.id;
    let mut commands = vec![DocumentCommand::AddComponent {
        component: group,
        index: None,
    }];
    // Preserve existing document order, not the order checkboxes were clicked.
    for choice in &draft.choices {
        if selected_ids.contains(&choice.id) {
            commands.push(DocumentCommand::SetIdentityGroupParent {
                component_id: choice.id,
                parent_component_id: Some(group_id),
            });
        }
    }
    session
        .execute_batch(commands, draft.revision)
        .map_err(|e| e.to_string())?;
    Ok(group_id)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry_query::build_world_transforms;
    use mecha_domain::AssemblyBody;
    #[test]
    fn grouping_under_scaled_rotated_parent_preserves_world_and_undo_order() {
        let mut doc = ProjectDocument::new("Parts");
        let mut parent = Component::assembly("Parent", Transform::identity());
        parent.transform.position_m = [0.1, 0.2, 0.3];
        parent.transform.scale = [2., 3., 1.];
        let q = std::f64::consts::FRAC_1_SQRT_2;
        parent.transform.rotation_xyzw = [0., 0., q, q];
        let mut a = Component::placeholder("A");
        a.parent_component_id = Some(parent.id);
        a.transform.position_m = [0.012345678901234, 0.02, 0.03];
        let mut b = Component::placeholder("B");
        b.parent_component_id = Some(parent.id);
        b.transform.position_m = [-0.02, 0.04, 0.01];
        let (a_id, b_id, p_id) = (a.id, b.id, parent.id);
        doc.components = vec![a, parent, b];
        let before =
            build_world_transforms(&doc, &doc.components.iter().map(|c| (c.id, c)).collect())
                .unwrap();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_group(&session, a_id).unwrap();
        let group = apply_group(&mut session, &draft, "Bracket assembly", &[b_id, a_id]).unwrap();
        let result = session.document().clone();
        let map = result.components.iter().map(|c| (c.id, c)).collect();
        let after = build_world_transforms(&result, &map).unwrap();
        assert_eq!(map[&group].parent_component_id, Some(p_id));
        assert_eq!(map[&group].transform, Transform::identity());
        for old in &doc.components {
            let new = map[&old.id];
            let mut expected = old.clone();
            if old.id == a_id || old.id == b_id {
                expected.parent_component_id = Some(group);
            }
            assert_eq!(new, &expected);
            for point in [[0.; 3], [1., 2., 3.]] {
                assert_eq!(
                    before[&old.id].transform_point(point),
                    after[&old.id].transform_point(point)
                );
            }
        }
        assert_eq!(session.revision(), 1);
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(!session.can_undo());
        assert!(apply_group(&mut session, &draft, "Stale", &[a_id, b_id]).is_err());
        session.redo(session.revision()).unwrap();
        assert_eq!(session.document(), &result);
    }

    #[test]
    fn protects_body_children_and_nonidentity_reparent_and_rejects_invalid_selection() {
        let mut doc = ProjectDocument::new("Parts");
        let a = Component::placeholder("A");
        let b = Component::placeholder("B");
        let (a_id, b_id) = (a.id, b.id);
        let mut moved = Component::assembly("Moved", Transform::identity());
        moved.transform.position_m[0] = 0.1;
        let moved_id = moved.id;
        doc.components = vec![a, b, moved];
        doc.bodies.push(AssemblyBody::new("Grounded", b_id, true));
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_group(&session, a_id).unwrap();
        for (name, ids) in [
            ("Valid", vec![a_id, b_id]),
            ("Valid", vec![a_id, a_id]),
            ("A", vec![a_id, moved_id]),
            ("Valid", vec![a_id, Uuid::new_v4()]),
        ] {
            assert!(apply_group(&mut session, &draft, name, &ids).is_err());
            assert_eq!(session.document(), &doc);
        }
        assert!(
            session
                .execute(
                    DocumentCommand::SetIdentityGroupParent {
                        component_id: a_id,
                        parent_component_id: Some(moved_id)
                    },
                    0
                )
                .is_err()
        );
        assert_eq!(session.revision(), 0);
        assert_eq!(session.document(), &doc);
    }
}
