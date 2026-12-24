//! Duplicate a leaf imported part as an independent occurrence of its immutable asset.
//! No new import mapping, physical body, joint, reference frame, or feature is created.
use crate::{
    DocumentCommand, DocumentSession, clearance::MAX_ABS_WORLD_COORDINATE_M,
    geometry_query::build_world_transforms,
};
use mecha_domain::{ComponentKind, ProjectDocument};
use std::collections::HashSet;
use uuid::Uuid;

#[derive(Debug, Clone, PartialEq)]
pub struct DuplicateDraft {
    session_id: Uuid,
    revision: u64,
    pub component_id: Uuid,
    pub source_name: String,
    pub suggested_name: String,
    pub asset_id: Uuid,
    pub parent_name: Option<String>,
}

impl DuplicateDraft {
    pub fn is_current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id() && self.revision == session.revision()
    }
}

pub fn begin_duplicate(
    session: &DocumentSession,
    component_id: Uuid,
) -> Result<DuplicateDraft, String> {
    let doc = session.document();
    let source = doc
        .components
        .iter()
        .find(|c| c.id == component_id)
        .ok_or("The selected component is missing.")?;
    let asset_id = source.geometry_asset_id.filter(|id| doc.geometry_assets.iter().any(|a| a.id == *id))
        .filter(|_| source.kind == ComponentKind::Part)
        .ok_or("Select an imported part. Assemblies, placeholders and generated features cannot be duplicated here.")?;
    // Imported assets can be reused; generated feature ownership must never be copied.
    let names: HashSet<_> = doc
        .components
        .iter()
        .filter(|c| c.parent_component_id == source.parent_component_id)
        .map(|c| c.name.as_str())
        .collect();
    let base = format!("{} copy", source.name);
    let suggested_name = if !names.contains(base.as_str()) {
        base.clone()
    } else {
        (2..=names.len() + 2)
            .map(|n| format!("{base} {n}"))
            .find(|name| !names.contains(name.as_str()))
            .expect("finite sibling names")
    };
    let parent_name = source
        .parent_component_id
        .and_then(|id| doc.components.iter().find(|c| c.id == id))
        .map(|c| c.name.clone());
    Ok(DuplicateDraft {
        session_id: session.session_id(),
        revision: session.revision(),
        component_id,
        source_name: source.name.clone(),
        suggested_name,
        asset_id,
        parent_name,
    })
}

/// Maximum number of new occurrences in one pattern to keep a single edit bounded.
pub const MAX_PATTERN_COPIES: usize = 64;

/// Add one sibling, keeping the original single-duplicate naming contract.
pub fn duplicate_part(
    session: &mut DocumentSession,
    draft: &DuplicateDraft,
    name: &str,
    offset_mm: [f64; 3],
) -> Result<Uuid, String> {
    let ids = duplicate_linear_pattern(session, draft, name, offset_mm, 1)?;
    Ok(ids[0])
}

/// Add independently placed siblings in one transaction. Copy i is at the
/// source origin plus i times the signed parent-axis step (i starts at 1).
/// Rotation, scale, appearance and immutable imported geometry are shared
/// as in single duplication; no history, mechanical dependencies or import
/// ownership are cloned. For a multi-copy pattern names are "prefix 1", etc.
/// This creates occurrences, not a persistent parametric pattern feature.
pub fn duplicate_linear_pattern(
    session: &mut DocumentSession,
    draft: &DuplicateDraft,
    name: &str,
    step_mm: [f64; 3],
    count: usize,
) -> Result<Vec<Uuid>, String> {
    if !draft.is_current(session) || begin_duplicate(session, draft.component_id)? != *draft {
        return Err("Document changed. Reopen Duplicate part.".into());
    }
    if !(1..=MAX_PATTERN_COPIES).contains(&count) {
        return Err(format!("Create between 1 and {MAX_PATTERN_COPIES} copies."));
    }
    let name = name.trim();
    if name.is_empty() {
        return Err("Enter a name for the new part.".into());
    }
    if step_mm.iter().any(|v| !v.is_finite()) || step_mm.iter().all(|v| *v == 0.0) {
        return Err("Enter a finite, nonzero step.".into());
    }
    let doc = session.document();
    let source = doc
        .components
        .iter()
        .find(|c| c.id == draft.component_id)
        .unwrap();
    let existing_names: HashSet<_> = doc
        .components
        .iter()
        .filter(|c| c.parent_component_id == source.parent_component_id)
        .map(|c| c.name.as_str())
        .collect();
    let mut copies = Vec::with_capacity(count);
    for i in 1..=count {
        let copy_name = if count == 1 {
            name.to_owned()
        } else {
            format!("{name} {i}")
        };
        if existing_names.contains(copy_name.as_str()) {
            return Err(format!("A sibling named {copy_name} already exists."));
        }
        let mut copy = source.clone();
        copy.id = Uuid::new_v4();
        copy.name = copy_name;
        for (axis, mm) in step_mm.into_iter().enumerate() {
            if mm != 0.0 {
                // Calculate each position from the original, never accumulate
                // the previous placement's rounding errors.
                copy.transform.position_m[axis] += (mm / 1000.0) * i as f64;
            }
        }
        copies.push(copy);
    }
    let mut candidate: ProjectDocument = doc.clone();
    candidate.components.extend(copies.iter().cloned());
    let by_id = candidate.components.iter().map(|c| (c.id, c)).collect();
    let world = build_world_transforms(&candidate, &by_id).map_err(|e| e.to_string())?;
    let mut origins = vec![world[&source.id].transform_point([0.0; 3])];
    for copy in &copies {
        let position = world[&copy.id].transform_point([0.0; 3]);
        if position
            .iter()
            .any(|v| !v.is_finite() || v.abs() > MAX_ABS_WORLD_COORDINATE_M)
        {
            return Err("A pattern origin is outside the supported world-coordinate range.".into());
        }
        if origins.contains(&position) {
            return Err("Step is too small to separate all pattern origins in world space.".into());
        }
        origins.push(position);
    }
    let ids = copies.iter().map(|c| c.id).collect();
    let commands = copies
        .into_iter()
        .map(|component| DocumentCommand::AddComponent {
            component,
            index: None,
        })
        .collect();
    session
        .execute_batch(commands, draft.revision)
        .map_err(|e| e.to_string())?;
    Ok(ids)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        Component, ComponentAppearance, GeometryAsset, GeometryFormat, LengthUnit, Transform,
        UpAxis,
    };

    fn fixture() -> (ProjectDocument, Uuid) {
        let mut doc = ProjectDocument::new("Repeated components");
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "bracket".into(),
            source_file_name: "bracket.obj".into(),
            source_format: GeometryFormat::Obj,
            source_sha256: "a".repeat(64),
            source_byte_length: 12,
            mesh_sha256: "b".repeat(64),
            mesh_byte_length: 24,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "test".into(),
            importer_version: "1".into(),
            warnings: vec![],
            face_appearances: vec![],
            cylindrical_features: vec![],
        };
        let mut parent = Component::assembly("Frame", Transform::identity());
        let q = std::f64::consts::FRAC_1_SQRT_2;
        parent.transform.rotation_xyzw = [0., 0., q, q];
        parent.transform.scale = [2., 3., 1.];
        let mut source = Component::imported_part("Bracket", asset.id, Transform::identity());
        source.parent_component_id = Some(parent.id);
        source.transform.position_m = [0.123456789123, 0.2, 0.3];
        source.appearance = Some(ComponentAppearance {
            base_color_srgba: [0.1, 0.2, 0.3, 1.],
        });
        let id = source.id;
        doc.geometry_assets.push(asset);
        doc.components = vec![parent, source];
        (doc, id)
    }

    #[test]
    fn shares_geometry_and_sibling_pose_with_single_undo_redo() {
        let (doc, id) = fixture();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let new_id =
            duplicate_part(&mut session, &draft, &draft.suggested_name, [50., 0., 0.]).unwrap();
        let updated = session.document().clone();
        let copy = updated.components.last().unwrap();
        assert_ne!(new_id, id);
        assert_eq!(copy.id, new_id);
        assert_eq!(
            copy.parent_component_id,
            doc.components[1].parent_component_id
        );
        assert_eq!(copy.appearance, doc.components[1].appearance);
        assert_eq!(
            copy.transform.position_m[1..],
            doc.components[1].transform.position_m[1..]
        );
        let mut expected = doc.clone();
        expected.components.push(copy.clone());
        assert_eq!(updated, expected);
        let by_id = updated.components.iter().map(|c| (c.id, c)).collect();
        let world = build_world_transforms(&updated, &by_id).unwrap();
        let a = world[&id].transform_point([0.; 3]);
        let b = world[&new_id].transform_point([0.; 3]);
        assert!((b[1] - a[1] - 0.1).abs() < 1e-12);
        assert!((b[0] - a[0]).abs() < 1e-12);
        assert_eq!(
            begin_duplicate(&session, id).unwrap().suggested_name,
            "Bracket copy 2"
        );
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(duplicate_part(&mut session, &draft, "Stale", [10., 0., 0.]).is_err());
        session.redo(session.revision()).unwrap();
        assert_eq!(session.document(), &updated);
    }

    #[test]
    fn managed_source_mapping_is_not_copied() {
        use mecha_domain::{
            ImportEntityKind, ImportIdentityMapping, ImportIdentityStability, ImportLineage,
        };
        let (mut doc, id) = fixture();
        let asset = &doc.geometry_assets[0];
        doc.import_lineages.push(ImportLineage {
            id: Uuid::new_v4(),
            name: "Imported frame".into(),
            source_file_name: asset.source_file_name.clone(),
            source_format: asset.source_format,
            source_sha256: asset.source_sha256.clone(),
            source_byte_length: asset.source_byte_length,
            source_unit: asset.source_unit,
            source_file_length_units: vec![],
            source_up_axis: asset.source_up_axis,
            source_document_id: None,
            importer: asset.importer.clone(),
            importer_version: asset.importer_version.clone(),
            identity_namespace: "fixture".into(),
            identity_contract_version: "1".into(),
            identity_stability: ImportIdentityStability::SnapshotScoped,
            snapshot_complete: true,
            approved_revision: 1,
            approved_at_unix_ms: 1,
            mappings: vec![
                ImportIdentityMapping {
                    source_id: "definition".into(),
                    entity_kind: ImportEntityKind::Definition,
                    definition_source_id: None,
                    component_id: None,
                    geometry_asset_id: Some(asset.id),
                },
                ImportIdentityMapping {
                    source_id: "occurrence".into(),
                    entity_kind: ImportEntityKind::Occurrence,
                    definition_source_id: Some("definition".into()),
                    component_id: Some(id),
                    geometry_asset_id: None,
                },
            ],
        });
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let copy_id = duplicate_part(&mut session, &draft, "Copy", [50., 0., 0.]).unwrap();
        assert_eq!(session.document().import_lineages, doc.import_lineages);
        assert!(
            session
                .document()
                .import_lineages
                .iter()
                .flat_map(|l| &l.mappings)
                .all(|m| m.component_id != Some(copy_id))
        );
        assert_eq!(session.document().geometry_assets, doc.geometry_assets);
    }

    #[test]
    fn rejects_invalid_offsets_names_foreign_draft_and_nonparts_without_mutation() {
        let (doc, id) = fixture();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        for (name, offset) in [
            ("", [1., 0., 0.]),
            ("Bracket", [1., 0., 0.]),
            ("New", [0.; 3]),
            ("New", [f64::NAN, 0., 0.]),
            ("New", [f64::MIN_POSITIVE, 0., 0.]),
        ] {
            assert!(duplicate_part(&mut session, &draft, name, offset).is_err());
        }
        assert!(begin_duplicate(&session, doc.components[0].id).is_err());
        let mut foreign = DocumentSession::new_clean(doc.clone()).unwrap();
        assert!(duplicate_part(&mut foreign, &draft, "New", [1., 0., 0.]).is_err());
        assert_eq!(session.document(), &doc);
        assert_eq!(session.revision(), 0);
    }
    #[test]
    fn pattern_uses_signed_parent_steps_and_one_history_entry() {
        let (doc, id) = fixture();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let ids =
            duplicate_linear_pattern(&mut session, &draft, "Mount", [25., -10., 0.], 5).unwrap();
        let updated = session.document().clone();
        let by_id = updated.components.iter().map(|c| (c.id, c)).collect();
        let world = build_world_transforms(&updated, &by_id).unwrap();
        let base = world[&id].transform_point([0.; 3]);
        let mut expected = doc.clone();
        for (i, new_id) in ids.iter().enumerate() {
            let c = by_id[new_id];
            let n = (i + 1) as f64;
            assert_eq!(c.name, format!("Mount {}", i + 1));
            assert_eq!(c.geometry_asset_id, doc.components[1].geometry_asset_id);
            assert_eq!(c.parent_component_id, doc.components[1].parent_component_id);
            assert_eq!(c.appearance, doc.components[1].appearance);
            assert_eq!(
                c.transform.position_m[2],
                doc.components[1].transform.position_m[2]
            );
            let p = world[new_id].transform_point([0.; 3]);
            assert!((p[0] - base[0] - 0.03 * n).abs() < 1e-12);
            assert!((p[1] - base[1] - 0.05 * n).abs() < 1e-12);
            expected.components.push(c.clone());
        }
        assert_eq!(updated, expected);
        assert_eq!(session.revision(), 1);
        assert_eq!(ids.iter().collect::<HashSet<_>>().len(), 5);
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(!session.can_undo());
        session.redo(session.revision()).unwrap();
        assert_eq!(session.document(), &updated);
    }

    #[test]
    fn pattern_rejects_partial_name_conflict_and_bad_count_or_step() {
        let (mut doc, id) = fixture();
        let mut existing = doc.components[1].clone();
        existing.id = Uuid::new_v4();
        existing.name = "Mount 3".into();
        doc.components.push(existing);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        for (name, step, count) in [
            ("Mount", [20., 0., 0.], 5),
            ("Free", [20., 0., 0.], 0),
            ("Free", [20., 0., 0.], MAX_PATTERN_COPIES + 1),
            ("Free", [f64::INFINITY, 0., 0.], 5),
            ("Free", [f64::MIN_POSITIVE, 0., 0.], 5),
            ("Free", [f64::MAX, 0., 0.], MAX_PATTERN_COPIES),
        ] {
            assert!(duplicate_linear_pattern(&mut session, &draft, name, step, count).is_err());
            assert_eq!(session.document(), &doc);
            assert_eq!(session.revision(), 0);
            assert!(!session.can_undo());
        }
        let ids = duplicate_linear_pattern(
            &mut session,
            &draft,
            "Free",
            [-20., 0., 0.],
            MAX_PATTERN_COPIES,
        )
        .unwrap();
        assert_eq!(ids.len(), MAX_PATTERN_COPIES);
        assert_eq!(session.document().geometry_assets, doc.geometry_assets);
        assert_eq!(
            session.document().components.len(),
            doc.components.len() + MAX_PATTERN_COPIES
        );
    }
}
