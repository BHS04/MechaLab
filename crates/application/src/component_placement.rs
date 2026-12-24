//! Explicit revision-bound translation of a component occurrence and its subtree.
//! This does not solve constraints or alter stored mesh geometry.
use crate::{DocumentCommand, DocumentSession, geometry_query::build_world_transforms};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

#[derive(Debug, Clone, PartialEq)]
pub struct PlacementDraft {
    session_id: Uuid,
    revision: u64,
    pub component_id: Uuid,
    pub name: String,
    pub original_mm: [f64; 3],
    pub moved_occurrences: usize,
}

pub fn begin_translation(
    session: &DocumentSession,
    component_id: Uuid,
) -> Result<PlacementDraft, String> {
    let doc = session.document();
    let component = doc
        .components
        .iter()
        .find(|c| c.id == component_id)
        .ok_or("Component no longer exists.")?;
    let mut children: HashMap<Uuid, Vec<Uuid>> = HashMap::new();
    for c in &doc.components {
        if let Some(parent) = c.parent_component_id {
            children.entry(parent).or_default().push(c.id);
        }
    }
    let mut moved = HashSet::new();
    let mut pending = vec![component_id];
    while let Some(id) = pending.pop() {
        if moved.insert(id)
            && let Some(ids) = children.get(&id)
        {
            pending.extend(ids);
        }
    }
    let bodies: HashSet<_> = doc
        .bodies
        .iter()
        .filter(|b| moved.contains(&b.component_id))
        .map(|b| b.id)
        .collect();
    if doc
        .bodies
        .iter()
        .any(|b| bodies.contains(&b.id) && b.grounded)
    {
        return Err("This selection contains a grounded body.".into());
    }
    if doc
        .joints
        .iter()
        .any(|j| bodies.contains(&j.body_a_id) != bodies.contains(&j.body_b_id))
    {
        return Err("A joint crosses the selection boundary. Use Kinematics to review the connected motion instead.".into());
    }
    let original_mm = component.transform.position_m.map(|v| v * 1000.0);
    if original_mm.iter().any(|v| !v.is_finite()) {
        return Err("Local coordinates cannot be represented in millimeters.".into());
    }
    Ok(PlacementDraft {
        session_id: session.session_id(),
        revision: session.revision(),
        component_id,
        name: component.name.clone(),
        original_mm,
        moved_occurrences: moved.len(),
    })
}

impl PlacementDraft {
    pub fn is_current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id() && self.revision == session.revision()
    }
}

/// Apply a single validated command. Unedited coordinates retain their exact
/// persisted SI values; local rotation and scale are unchanged.
pub fn apply_translation(
    session: &mut DocumentSession,
    draft: &PlacementDraft,
    target_mm: [f64; 3],
) -> Result<bool, String> {
    if !draft.is_current(session) {
        return Err("The document changed. Reopen the placement editor.".into());
    }
    if begin_translation(session, draft.component_id)? != *draft {
        return Err("Placement review no longer matches the document.".into());
    }
    if target_mm.iter().any(|v| !v.is_finite()) {
        return Err("Enter finite coordinates.".into());
    }
    if target_mm == draft.original_mm {
        return Ok(false);
    }
    let mut candidate = session.document().clone();
    let component = candidate
        .components
        .iter_mut()
        .find(|c| c.id == draft.component_id)
        .ok_or("Component no longer exists.")?;
    let mut transform = component.transform.clone();
    for (axis, mm) in target_mm.into_iter().enumerate() {
        if mm != draft.original_mm[axis] {
            transform.position_m[axis] = mm / 1000.0;
        }
    }
    component.transform = transform.clone();
    let by_id = candidate.components.iter().map(|c| (c.id, c)).collect();
    build_world_transforms(&candidate, &by_id).map_err(|e| e.to_string())?;
    session
        .execute(
            DocumentCommand::SetComponentTransform {
                component_id: draft.component_id,
                transform,
            },
            draft.revision,
        )
        .map(|receipt| receipt.changed)
        .map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component_inspection::inspect_component;
    use mecha_domain::{
        AssemblyBody, AssemblyJoint, Component, JointType, ProjectDocument, ReferenceFrame,
        Transform,
    };

    #[test]
    fn translated_subtree_preserves_other_axes_rotation_scale_and_undo() {
        let mut doc = ProjectDocument::new("Nested");
        let mut parent = Component::assembly("Parent", Transform::identity());
        parent.transform.position_m = [0.031, 0.002_345_678_901_234, 0.0];
        parent.transform.rotation_xyzw = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        parent.transform.scale = [1.5, 2.0, 1.0];
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(parent.id);
        child.transform.position_m = [0.03, 0.0, 0.0];
        let (p, c) = (parent.id, child.id);
        doc.components = vec![parent, child];
        let original = doc.clone();
        let mut session = DocumentSession::new_clean(doc).unwrap();
        let before = inspect_component(&session, c)
            .unwrap()
            .unwrap()
            .world_origin_m;
        let draft = begin_translation(&session, p).unwrap();
        assert_eq!(draft.moved_occurrences, 2);
        assert!(!apply_translation(&mut session, &draft, draft.original_mm).unwrap());
        let mut target = draft.original_mm;
        target[0] += 12.0;
        assert!(apply_translation(&mut session, &draft, target).unwrap());
        let after = inspect_component(&session, c)
            .unwrap()
            .unwrap()
            .world_origin_m;
        assert!((after[0] - before[0] - 0.012).abs() < 1e-12);
        assert_eq!(after[1], before[1]);
        assert_eq!(
            session.document().components[0].transform.position_m[1],
            original.components[0].transform.position_m[1]
        );
        assert_eq!(
            session.document().components[0].transform.rotation_xyzw,
            original.components[0].transform.rotation_xyzw
        );
        assert_eq!(
            session.document().components[0].transform.scale,
            original.components[0].transform.scale
        );
        assert_eq!(session.document().components[1], original.components[1]);
        assert!(apply_translation(&mut session, &draft, target).is_err());
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &original);
        assert!(apply_translation(&mut session, &draft, target).is_err());
    }

    #[test]
    fn boundary_joints_grounding_and_invalid_values_block_mutation() {
        let mut doc = ProjectDocument::new("Assembly");
        let group = Component::assembly("Group", Transform::identity());
        let mut a = Component::placeholder("A");
        let mut b = Component::placeholder("B");
        a.parent_component_id = Some(group.id);
        b.parent_component_id = Some(group.id);
        let (g, a_id) = (group.id, a.id);
        let ba = AssemblyBody::new("A", a.id, false);
        let bb = AssemblyBody::new("B", b.id, false);
        let fa = ReferenceFrame::new("A", ba.id, Transform::identity());
        let fb = ReferenceFrame::new("B", bb.id, Transform::identity());
        doc.joints.push(AssemblyJoint::new(
            "Hinge",
            JointType::Revolute,
            ba.id,
            bb.id,
            fa.id,
            fb.id,
        ));
        let ground = Component::placeholder("Ground");
        let ground_body = AssemblyBody::new("Ground", ground.id, true);
        doc.components = vec![group, a, b, ground];
        doc.bodies = vec![ba, bb, ground_body];
        doc.reference_frames = vec![fa, fb];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        assert!(begin_translation(&session, a_id).is_err());
        let draft = begin_translation(&session, g).unwrap();
        assert!(apply_translation(&mut session, &draft, [f64::NAN, 0.0, 0.0]).is_err());
        assert_eq!(session.document(), &doc);
        assert!(apply_translation(&mut session, &draft, [1.0, 2.0, 3.0]).unwrap());
        assert_eq!(session.document().joints, doc.joints);
        doc.bodies[0].grounded = true;
        doc.bodies[2].grounded = false;
        let session = DocumentSession::new_clean(doc).unwrap();
        assert!(begin_translation(&session, g).is_err());
    }
}
