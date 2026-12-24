//! Read-only occurrence inspection over the current, validated document session.
//! Geometry information is manifest metadata, not a sidecar verification or fit test.

use crate::{
    DocumentSession,
    geometry_query::{GeometryQueryError, build_world_transforms},
};
use mecha_domain::{AssemblyBody, AssemblyJoint, Component, ReferenceFrame};
use std::collections::HashMap;
use uuid::Uuid;

#[derive(Clone, Debug, PartialEq)]
pub struct GeometryInspection {
    pub id: Uuid,
    pub name: String,
    pub source: String,
    pub vertices: u64,
    pub triangles: u64,
    pub brep_kernel: Option<String>,
    pub occurrences: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ComponentInspection {
    pub component: Component,
    pub parent: Option<(Uuid, String)>,
    pub children: Vec<(Uuid, String)>,
    pub world_origin_m: [f64; 3],
    pub geometry: Option<GeometryInspection>,
    pub body: Option<AssemblyBody>,
    pub frames: Vec<ReferenceFrame>,
    pub joints: Vec<(AssemblyJoint, Uuid, String)>,
}

/// Inspect an occurrence, rather than a reusable geometry definition. The
/// owning session guarantees valid references; missing selection returns None.
/// World coordinates compose the full affine hierarchy including nested scales.
pub fn inspect_component(
    session: &DocumentSession,
    id: Uuid,
) -> Result<Option<ComponentInspection>, GeometryQueryError> {
    let doc = session.document();
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let Some(component) = components.get(&id).copied() else {
        return Ok(None);
    };
    let world = build_world_transforms(doc, &components)?;
    let parent = component
        .parent_component_id
        .map(|id| (id, components[&id].name.clone()));
    let children = doc
        .components
        .iter()
        .filter(|c| c.parent_component_id == Some(id))
        .map(|c| (c.id, c.name.clone()))
        .collect();
    let geometry = component.geometry_asset_id.and_then(|asset_id| {
        let occurrences = doc
            .components
            .iter()
            .filter(|c| c.geometry_asset_id == Some(asset_id))
            .count();
        if let Some(asset) = doc.geometry_assets.iter().find(|a| a.id == asset_id) {
            Some(GeometryInspection {
                id: asset.id,
                name: asset.name.clone(),
                source: format!(
                    "Imported {:?} ({:?})",
                    asset.source_format, asset.source_unit
                ),
                vertices: asset.vertex_count,
                triangles: asset.index_count / 3,
                brep_kernel: asset.brep_kernel_id.clone(),
                occurrences,
            })
        } else {
            doc.generated_geometry_assets
                .iter()
                .find(|a| a.id == asset_id)
                .map(|asset| GeometryInspection {
                    id: asset.id,
                    name: asset.name.clone(),
                    source: "Native generated geometry".into(),
                    vertices: asset.vertex_count,
                    triangles: asset.index_count / 3,
                    brep_kernel: asset.brep_kernel_id.clone(),
                    occurrences,
                })
        }
    });
    let body = doc.bodies.iter().find(|b| b.component_id == id).cloned();
    let mut frames = Vec::new();
    let mut joints = Vec::new();
    if let Some(body) = &body {
        frames.extend(
            doc.reference_frames
                .iter()
                .filter(|f| f.body_id == body.id)
                .cloned(),
        );
        let bodies: HashMap<_, _> = doc.bodies.iter().map(|b| (b.id, b)).collect();
        for joint in &doc.joints {
            let other = if joint.body_a_id == body.id {
                joint.body_b_id
            } else if joint.body_b_id == body.id {
                joint.body_a_id
            } else {
                continue;
            };
            let peer = bodies[&other].component_id;
            joints.push((joint.clone(), peer, components[&peer].name.clone()));
        }
    }
    Ok(Some(ComponentInspection {
        component: component.clone(),
        parent,
        children,
        world_origin_m: world[&id].transform_point([0.0; 3]),
        geometry,
        body,
        frames,
        joints,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{AssemblyJoint, JointType, ProjectDocument, Transform};

    #[test]
    fn nested_scaled_rotated_occurrence_and_missing_selection() {
        let mut doc = ProjectDocument::new("Inspection");
        let mut parent = Component::assembly("Parent", Transform::identity());
        parent.transform.position_m = [0.1, 0.2, 0.3];
        parent.transform.scale = [2.0, 3.0, 1.0];
        let s = std::f64::consts::FRAC_1_SQRT_2;
        parent.transform.rotation_xyzw = [0.0, 0.0, s, s];
        let mut child = Component::placeholder("Child");
        child.parent_component_id = Some(parent.id);
        child.transform.position_m = [0.01, 0.02, 0.03];
        let (p, c) = (parent.id, child.id);
        doc.components = vec![child, parent];
        let session = DocumentSession::new_clean(doc).unwrap();
        let inspected = inspect_component(&session, c).unwrap().unwrap();
        assert_eq!(inspected.parent, Some((p, "Parent".to_string())));
        for (actual, expected) in inspected.world_origin_m.into_iter().zip([0.04, 0.22, 0.33]) {
            assert!((actual - expected).abs() < 1e-12);
        }
        assert_eq!(
            inspect_component(&session, p).unwrap().unwrap().children,
            vec![(c, "Child".to_string())]
        );
        assert!(
            inspect_component(&session, Uuid::new_v4())
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn body_frames_and_joints_resolve_by_occurrence_not_name() {
        let mut doc = ProjectDocument::new("Inspection");
        let a = Component::placeholder("Same");
        let b = Component::placeholder("Same");
        let (a_id, b_id) = (a.id, b.id);
        doc.components = vec![a, b];
        let ba = AssemblyBody::new("Base", a_id, true);
        let bb = AssemblyBody::new("Arm", b_id, false);
        let fa = ReferenceFrame::new("Base frame", ba.id, Transform::identity());
        let fb = ReferenceFrame::new("Arm frame", bb.id, Transform::identity());
        let joint = AssemblyJoint::new("Hinge", JointType::Revolute, ba.id, bb.id, fa.id, fb.id);
        doc.bodies = vec![ba, bb];
        doc.reference_frames = vec![fa.clone(), fb.clone()];
        doc.joints = vec![joint.clone()];
        let session = DocumentSession::new_clean(doc).unwrap();
        let base = inspect_component(&session, a_id).unwrap().unwrap();
        assert!(base.body.unwrap().grounded);
        assert_eq!(base.frames, vec![fa]);
        assert_eq!(base.joints, vec![(joint.clone(), b_id, "Same".to_string())]);
        let arm = inspect_component(&session, b_id).unwrap().unwrap();
        assert!(!arm.body.unwrap().grounded);
        assert_eq!(arm.frames, vec![fb]);
        assert_eq!(arm.joints, vec![(joint, a_id, "Same".to_string())]);
    }
}
