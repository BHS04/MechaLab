//! Explicit revision-bound pose editing of a component occurrence and its subtree.
//! This does not solve constraints or alter stored mesh geometry.
use crate::{
    DocumentCommand, DocumentSession,
    geometry_query::{AffineTransform, build_world_transforms},
};
use mecha_domain::ProjectDocument;
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

#[derive(Debug, Clone, PartialEq)]
pub struct PlacementDraft {
    session_id: Uuid,
    revision: u64,
    pub component_id: Uuid,
    pub name: String,
    pub original_mm: [f64; 3],
    pub rotation_block_reason: Option<String>,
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
    let moved = subtree_ids(doc, component_id);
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
    // A rotation about the parent axes is a rigid world-space movement only
    // when the ancestor chain is conformal. Nonuniform scaling can shear the
    // rotated subtree and change its internal joint geometry. Reject that
    // case conservatively; translation remains available.
    let by_id: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let mut ancestor = component.parent_component_id;
    let mut rotation_block_reason = None;
    while let Some(id) = ancestor {
        let parent = by_id[&id];
        let [x, y, z] = parent.transform.scale;
        if x != y || y != z {
            rotation_block_reason = Some(
                "Rotation needs uniformly scaled ancestors; translation is still available.".into(),
            );
            break;
        }
        ancestor = parent.parent_component_id;
    }
    Ok(PlacementDraft {
        session_id: session.session_id(),
        revision: session.revision(),
        component_id,
        name: component.name.clone(),
        original_mm,
        rotation_block_reason,
        moved_occurrences: moved.len(),
    })
}

fn subtree_ids(doc: &ProjectDocument, component_id: Uuid) -> HashSet<Uuid> {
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
    moved
}

impl PlacementDraft {
    pub fn is_current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id() && self.revision == session.revision()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RotationAxis {
    X,
    Y,
    #[default]
    Z,
}

impl RotationAxis {
    fn vector(self) -> [f64; 3] {
        match self {
            Self::X => [1.0, 0.0, 0.0],
            Self::Y => [0.0, 1.0, 0.0],
            Self::Z => [0.0, 0.0, 1.0],
        }
    }
}

/// Compatibility wrapper for translation-only callers.
pub fn apply_translation(
    session: &mut DocumentSession,
    draft: &PlacementDraft,
    target_mm: [f64; 3],
) -> Result<bool, String> {
    apply_placement(session, draft, target_mm, RotationAxis::Z, 0.0)
}

/// Commit translation and incremental right-handed rotation in one undo step.
/// The angle is about an immediate-parent axis through the component origin,
/// not an Euler angle or a rotation around the global origin. Scale stays
/// unchanged; unedited position axes preserve the exact persisted SI values.
pub fn apply_placement(
    session: &mut DocumentSession,
    draft: &PlacementDraft,
    target_mm: [f64; 3],
    axis: RotationAxis,
    angle_deg: f64,
) -> Result<bool, String> {
    let (candidate, transform) = candidate_placement(session, draft, target_mm, axis, angle_deg)?;
    if session
        .document()
        .components
        .iter()
        .find(|c| c.id == draft.component_id)
        .is_some_and(|c| c.transform == transform)
    {
        return Ok(false);
    }
    candidate_world(&candidate)?;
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

fn candidate_placement(
    session: &DocumentSession,
    draft: &PlacementDraft,
    target_mm: [f64; 3],
    axis: RotationAxis,
    angle_deg: f64,
) -> Result<(ProjectDocument, mecha_domain::Transform), String> {
    if !draft.is_current(session) {
        return Err("The document changed. Reopen the placement editor.".into());
    }
    if begin_translation(session, draft.component_id)? != *draft {
        return Err("Placement review no longer matches the document.".into());
    }
    if target_mm.iter().any(|v| !v.is_finite()) {
        return Err("Enter finite coordinates.".into());
    }
    if !angle_deg.is_finite() || !(-360.0..=360.0).contains(&angle_deg) {
        return Err("Enter a finite rotation between -360 and 360 degrees.".into());
    }
    let rotates = angle_deg != 0.0 && angle_deg.abs() != 360.0;
    if rotates && let Some(reason) = &draft.rotation_block_reason {
        return Err(reason.clone());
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
    if rotates {
        // Left-multiply by an axis quaternion in parent coordinates.
        let [x, y, z, w] = transform.rotation_xyzw;
        let (sin, cos) = (angle_deg.to_radians() * 0.5).sin_cos();
        let [a, b, c] = axis.vector().map(|v| v * sin);
        let product = [
            cos * x + a * w + b * z - c * y,
            cos * y - a * z + b * w + c * x,
            cos * z + a * y - b * x + c * w,
            cos * w - a * x - b * y - c * z,
        ];
        let norm = product.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !norm.is_finite() || norm <= f64::MIN_POSITIVE {
            return Err("Rotation quaternion is invalid.".into());
        }
        transform.rotation_xyzw = product.map(|v| v / norm);
    }
    component.transform = transform.clone();
    Ok((candidate, transform))
}

fn candidate_world(doc: &ProjectDocument) -> Result<HashMap<Uuid, AffineTransform>, String> {
    let by_id = doc.components.iter().map(|c| (c.id, c)).collect();
    build_world_transforms(doc, &by_id).map_err(|e| e.to_string())
}

/// Display-only proposed world transform. No persistent assets or command history.
#[derive(Debug, Clone, PartialEq)]
pub struct PlacementOccurrencePreview {
    pub component_id: Uuid,
    pub asset_id: Option<Uuid>,
    pub original_origin_m: [f64; 3],
    pub origin_m: [f64; 3],
    /// Columns of the affine linear part, allowing scaled CAD occurrences.
    pub axes: [[f64; 3]; 3],
}

impl PlacementOccurrencePreview {
    pub fn transform_point(&self, local: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| {
            self.origin_m[i] + (0..3).map(|j| self.axes[j][i] * local[j]).sum::<f64>()
        })
    }
}

pub const MAX_PLACEMENT_PREVIEW_OCCURRENCES: usize = 256;

#[derive(Debug, Clone, PartialEq)]
pub struct PlacementPreview {
    /// Selected occurrence first; remaining entries follow document order.
    pub occurrences: Vec<PlacementOccurrencePreview>,
    pub total_occurrences: usize,
}

/// Use the same verified candidate and transform composition as Apply.
/// Preview is capped for display; Apply still validates every world transform.
pub fn preview_placement(
    session: &DocumentSession,
    draft: &PlacementDraft,
    target_mm: [f64; 3],
    axis: RotationAxis,
    angle_deg: f64,
) -> Result<PlacementPreview, String> {
    let (candidate, _) = candidate_placement(session, draft, target_mm, axis, angle_deg)?;
    let before = candidate_world(session.document())?;
    let after = candidate_world(&candidate)?;
    let moved = subtree_ids(&candidate, draft.component_id);
    let root = candidate
        .components
        .iter()
        .find(|c| c.id == draft.component_id)
        .ok_or("Component no longer exists.")?;
    let occurrences = std::iter::once(root)
        .chain(
            candidate
                .components
                .iter()
                .filter(|c| c.id != root.id && moved.contains(&c.id)),
        )
        .take(MAX_PLACEMENT_PREVIEW_OCCURRENCES)
        .map(|c| {
            let transform = after[&c.id];
            PlacementOccurrencePreview {
                component_id: c.id,
                asset_id: c.geometry_asset_id,
                original_origin_m: before[&c.id].transform_point([0.0; 3]),
                origin_m: transform.transform_point([0.0; 3]),
                axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
                    .map(|axis| transform.transform_vector(axis)),
            }
        })
        .collect();
    Ok(PlacementPreview {
        occurrences,
        total_occurrences: moved.len(),
    })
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
    fn rotates_about_parent_axis_and_translates_atomically() {
        let mut doc = ProjectDocument::new("Rotated nested assembly");
        let mut parent = Component::assembly("Parent", Transform::identity());
        parent.transform.position_m = [0.3, 0.1, 0.0];
        let q = std::f64::consts::FRAC_1_SQRT_2;
        parent.transform.rotation_xyzw = [0.0, 0.0, q, q];
        parent.transform.scale = [2.0; 3];
        let mut group = Component::assembly("Group", Transform::identity());
        group.parent_component_id = Some(parent.id);
        group.transform.position_m = [0.1, 0.0, 0.0];
        group.transform.rotation_xyzw = [q, 0.0, 0.0, q];
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(group.id);
        child.transform.position_m = [0.0, 0.02, 0.0];
        let (g, c) = (group.id, child.id);
        doc.components = vec![parent, group, child];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_translation(&session, g).unwrap();
        assert!(
            !apply_placement(
                &mut session,
                &draft,
                draft.original_mm,
                RotationAxis::Y,
                360.0
            )
            .unwrap()
        );
        assert!(
            apply_placement(
                &mut session,
                &draft,
                [110.0, 0.0, 0.0],
                RotationAxis::Y,
                90.0
            )
            .unwrap()
        );
        // Child +Y becomes +Z under original X rotation, then +X under
        // parent-axis Y rotation, then +Y in world under parent's Z rotation.
        let world = inspect_component(&session, c)
            .unwrap()
            .unwrap()
            .world_origin_m;
        for (actual, expected) in world.into_iter().zip([0.3, 0.36, 0.0]) {
            assert!((actual - expected).abs() < 1e-12, "{world:?}");
        }
        assert_eq!(session.document().components[2], doc.components[2]);
        assert_eq!(session.document().components[1].transform.scale, [1.0; 3]);
        assert!(
            apply_placement(
                &mut session,
                &draft,
                draft.original_mm,
                RotationAxis::Z,
                20.0
            )
            .is_err()
        );
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        session.redo(session.revision()).unwrap();
        let replay = inspect_component(&session, c)
            .unwrap()
            .unwrap()
            .world_origin_m;
        assert_eq!(replay, world);
        let root = std::env::temp_dir().join(format!("mechalab-placement-{}", Uuid::new_v4()));
        std::fs::create_dir(&root).unwrap();
        let path = root.join("project.json");
        mecha_project::save_project(&path, session.document()).unwrap();
        let reopened =
            DocumentSession::new_clean(mecha_project::load_project(&path).unwrap()).unwrap();
        std::fs::remove_dir_all(root).unwrap();
        assert_eq!(reopened.document(), session.document());
        assert_eq!(
            inspect_component(&reopened, c)
                .unwrap()
                .unwrap()
                .world_origin_m,
            world
        );
        assert!(!draft.is_current(&reopened));
    }

    #[test]
    fn preview_matches_commit_and_is_bounded_without_mutation() {
        let mut doc = ProjectDocument::new("Preview");
        let root = Component::assembly("Group", Transform::identity());
        let root_id = root.id;
        for index in 0..300 {
            let mut child = Component::placeholder(format!("Child {index}"));
            child.parent_component_id = Some(root_id);
            child.transform.position_m = [0.02, 0.0, 0.0];
            doc.components.push(child);
        }
        doc.components.push(root);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_translation(&session, root_id).unwrap();
        let preview =
            preview_placement(&session, &draft, [10.0, 0.0, 0.0], RotationAxis::Z, 90.0).unwrap();
        assert_eq!(preview.total_occurrences, 301);
        assert_eq!(preview.occurrences.len(), MAX_PLACEMENT_PREVIEW_OCCURRENCES);
        assert_eq!(preview.occurrences[0].component_id, root_id);
        assert_eq!(session.document(), &doc);
        assert!(!session.is_dirty());
        assert!(
            preview_placement(
                &session,
                &draft,
                [f64::NAN, 0.0, 0.0],
                RotationAxis::Z,
                90.0
            )
            .is_err()
        );
        apply_placement(
            &mut session,
            &draft,
            [10.0, 0.0, 0.0],
            RotationAxis::Z,
            90.0,
        )
        .unwrap();
        let world = candidate_world(session.document()).unwrap();
        for occurrence in &preview.occurrences {
            let actual = world[&occurrence.component_id].transform_point([0.02, 0.01, 0.03]);
            let predicted = occurrence.transform_point([0.02, 0.01, 0.03]);
            assert!(
                actual
                    .into_iter()
                    .zip(predicted)
                    .all(|(a, b)| (a - b).abs() < 1e-12)
            );
        }
        assert!(
            preview_placement(&session, &draft, [10.0, 0.0, 0.0], RotationAxis::Z, 90.0).is_err()
        );
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
    }

    #[test]
    fn nonuniform_ancestor_and_invalid_angle_reject_entire_edit() {
        let mut doc = ProjectDocument::new("Scale guard");
        let mut parent = Component::assembly("Parent", Transform::identity());
        parent.transform.scale = [1.0, 2.0, 1.0];
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(parent.id);
        let id = child.id;
        doc.components = vec![parent, child];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_translation(&session, id).unwrap();
        assert!(draft.rotation_block_reason.is_some());
        for angle in [45.0, f64::NAN, 361.0] {
            assert!(
                apply_placement(
                    &mut session,
                    &draft,
                    [1.0, 2.0, 3.0],
                    RotationAxis::X,
                    angle
                )
                .is_err()
            );
            assert_eq!(session.document(), &doc);
            assert!(!session.is_dirty());
        }
        assert!(apply_translation(&mut session, &draft, [1.0, 2.0, 3.0]).unwrap());
    }

    #[test]
    fn boundary_joints_grounding_and_invalid_values_block_mutation() {
        let mut doc = ProjectDocument::new("Assembly");
        let group = Component::assembly("Group", Transform::identity());
        let mut a = Component::placeholder("A");
        let mut b = Component::placeholder("B");
        a.parent_component_id = Some(group.id);
        b.parent_component_id = Some(group.id);
        b.transform.position_m = [0.02, 0.0, 0.0];
        let (g, a_id, b_id) = (group.id, a.id, b.id);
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
        let draft = begin_translation(&session, g).unwrap();
        assert!(
            apply_placement(
                &mut session,
                &draft,
                draft.original_mm,
                RotationAxis::Z,
                90.0
            )
            .unwrap()
        );
        let a_world = inspect_component(&session, a_id)
            .unwrap()
            .unwrap()
            .world_origin_m;
        let b_world = inspect_component(&session, b_id)
            .unwrap()
            .unwrap()
            .world_origin_m;
        assert!((b_world[0] - a_world[0]).abs() < 1e-12);
        assert!((b_world[1] - a_world[1] - 0.02).abs() < 1e-12);
        assert_eq!(session.document().joints, doc.joints);
        assert_eq!(session.document().reference_frames, doc.reference_frames);
        doc.bodies[0].grounded = true;
        doc.bodies[2].grounded = false;
        let session = DocumentSession::new_clean(doc).unwrap();
        assert!(begin_translation(&session, g).is_err());
    }
}
