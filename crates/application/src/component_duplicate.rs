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
    apply_pattern(
        session,
        draft,
        name,
        PatternRequest::Linear { step_mm, count },
    )
}

fn linear_placements(
    name: &str,
    step_mm: [f64; 3],
    count: usize,
) -> Result<Vec<PatternPlacement>, String> {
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
    let copies = (1..=count)
        .map(|i| {
            let copy_name = if count == 1 {
                name.to_owned()
            } else {
                format!("{name} {i}")
            };
            (copy_name, step_mm.map(|mm| (mm / 1000.0) * i as f64), None)
        })
        .collect();
    Ok(copies)
}

/// Grid axes are the immediate parent's coordinate axes. Columns advance along
/// the first axis, rows along the second; the original is row 1, column 1.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum GridPlane {
    #[default]
    XY,
    XZ,
    YZ,
}

impl GridPlane {
    pub fn axes(self) -> [usize; 2] {
        match self {
            Self::XY => [0, 1],
            Self::XZ => [0, 2],
            Self::YZ => [1, 2],
        }
    }
}

/// Counts include the source occurrence, which is not added or modified.
pub fn grid_copy_count(rows: usize, columns: usize) -> Result<usize, String> {
    if rows < 2 || columns < 2 {
        return Err("A grid needs at least two rows and two columns.".into());
    }
    rows.checked_mul(columns)
        .and_then(|total| total.checked_sub(1))
        .filter(|count| *count <= MAX_PATTERN_COPIES)
        .ok_or_else(|| format!("A grid can contain at most {MAX_PATTERN_COPIES} new copies."))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RectangularPattern {
    pub plane: GridPlane,
    pub rows: usize,
    pub columns: usize,
    pub column_pitch_mm: f64,
    pub row_pitch_mm: f64,
}

/// Add a bounded rectangular grid, in row-major order, with explicit signed
/// pitch along two distinct parent axes. Parent-space rectangular spacing can
/// become skewed in world space under nonuniformly scaled ancestors. Every
/// cell gets a separate occurrence ID; this is not a parametric feature.
pub fn duplicate_rectangular_pattern(
    session: &mut DocumentSession,
    draft: &DuplicateDraft,
    name: &str,
    grid: RectangularPattern,
) -> Result<Vec<Uuid>, String> {
    apply_pattern(session, draft, name, PatternRequest::Rectangular(grid))
}

fn rectangular_placements(
    name: &str,
    grid: RectangularPattern,
) -> Result<Vec<PatternPlacement>, String> {
    let count = grid_copy_count(grid.rows, grid.columns)?;
    let name = name.trim();
    if name.is_empty() {
        return Err("Enter a name prefix.".into());
    }
    if [grid.column_pitch_mm, grid.row_pitch_mm]
        .iter()
        .any(|v| !v.is_finite() || *v == 0.0)
    {
        return Err("Enter finite, nonzero row and column pitch.".into());
    }
    let [column_axis, row_axis] = grid.plane.axes();
    let mut copies = Vec::with_capacity(count);
    for row in 0..grid.rows {
        for column in 0..grid.columns {
            if row == 0 && column == 0 {
                continue;
            }
            let mut offset_m = [0.0; 3];
            offset_m[column_axis] = (grid.column_pitch_mm / 1000.0) * column as f64;
            offset_m[row_axis] = (grid.row_pitch_mm / 1000.0) * row as f64;
            copies.push((
                format!("{name} r{} c{}", row + 1, column + 1),
                offset_m,
                None,
            ));
        }
    }
    Ok(copies)
}

/// Positive rotation follows the right-hand rule about the selected parent axis.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum CircularAxis {
    X,
    Y,
    #[default]
    Z,
}

impl CircularAxis {
    /// Ordered perpendicular axes, such that u cross v is the positive axis.
    pub fn plane_axes(self) -> [usize; 2] {
        match self {
            Self::X => [1, 2],
            Self::Y => [2, 0],
            Self::Z => [0, 1],
        }
    }

    fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CircularPattern {
    pub axis: CircularAxis,
    /// Axis center relative to the source origin on the ordered plane axes.
    pub center_offset_mm: [f64; 2],
    pub new_copies: usize,
    /// Signed span, in degrees. A full revolution excludes the source endpoint.
    pub sweep_deg: f64,
    pub rotate_parts: bool,
}

/// Circular or arc pattern in immediate-parent coordinates. The existing part
/// is at angle zero. A full revolution spaces the original and copies evenly;
/// a partial arc includes its final endpoint. The source is not modified.
pub fn duplicate_circular_pattern(
    session: &mut DocumentSession,
    draft: &DuplicateDraft,
    name: &str,
    pattern: CircularPattern,
) -> Result<Vec<Uuid>, String> {
    apply_pattern(session, draft, name, PatternRequest::Circular(pattern))
}

fn circular_placements(
    name: &str,
    pattern: CircularPattern,
) -> Result<Vec<PatternPlacement>, String> {
    if !(1..=MAX_PATTERN_COPIES).contains(&pattern.new_copies) {
        return Err(format!("Create between 1 and {MAX_PATTERN_COPIES} copies."));
    }
    let name = name.trim();
    if name.is_empty() {
        return Err("Enter a name prefix.".into());
    }
    if !pattern.sweep_deg.is_finite() || pattern.sweep_deg == 0.0 || pattern.sweep_deg.abs() > 360.0
    {
        return Err("Enter a finite nonzero sweep between -360 and 360 degrees.".into());
    }
    if pattern.center_offset_mm.iter().any(|v| !v.is_finite())
        || pattern.center_offset_mm.iter().all(|v| *v == 0.0)
    {
        return Err("Enter a finite axis center away from the part origin.".into());
    }
    let [u, v] = pattern.axis.plane_axes();
    let [cu, cv] = pattern.center_offset_mm.map(|mm| mm / 1000.0);
    let denominator = if pattern.sweep_deg.abs() == 360.0 {
        pattern.new_copies + 1
    } else {
        pattern.new_copies
    };
    let mut copies = Vec::with_capacity(pattern.new_copies);
    for i in 1..=pattern.new_copies {
        let theta = (pattern.sweep_deg * i as f64 / denominator as f64).to_radians();
        let (half_sin, half_cos) = (theta * 0.5).sin_cos();
        let sin = 2.0 * half_sin * half_cos;
        let one_minus_cos = 2.0 * half_sin * half_sin;
        // C + R(-C), expressed as (I-R)C to avoid cancelling a large
        // center against a nearly equal rotated radius at a small angle.
        let mut offset = [0.0; 3];
        offset[u] = one_minus_cos * cu + sin * cv;
        offset[v] = one_minus_cos * cv - sin * cu;
        let rotation = pattern.rotate_parts.then(|| {
            let mut q = [0.0, 0.0, 0.0, half_cos];
            q[pattern.axis.index()] = half_sin;
            q
        });
        copies.push((format!("{name} {i}"), offset, rotation));
    }
    Ok(copies)
}

type PatternPlacement = (String, [f64; 3], Option<[f64; 4]>);

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PatternRequest {
    Linear { step_mm: [f64; 3], count: usize },
    Rectangular(RectangularPattern),
    Circular(CircularPattern),
}

impl PatternRequest {
    fn placements(self, name: &str) -> Result<Vec<PatternPlacement>, String> {
        match self {
            Self::Linear { step_mm, count } => linear_placements(name, step_mm, count),
            Self::Rectangular(grid) => rectangular_placements(name, grid),
            Self::Circular(circle) => circular_placements(name, circle),
        }
    }
}

/// Preview uses the same candidate builder as Apply. The UUIDs in this
/// display-only snapshot are temporary and are never registered or selectable.
pub fn preview_pattern(
    session: &DocumentSession,
    draft: &DuplicateDraft,
    name: &str,
    request: PatternRequest,
) -> Result<crate::component_placement::PlacementPreview, String> {
    let (_, preview) = prepare_pattern(session, draft, request.placements(name)?)?;
    Ok(preview)
}

pub fn apply_pattern(
    session: &mut DocumentSession,
    draft: &DuplicateDraft,
    name: &str,
    request: PatternRequest,
) -> Result<Vec<Uuid>, String> {
    let (copies, _) = prepare_pattern(session, draft, request.placements(name)?)?;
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

/// Shared validation and geometry snapshot for both review and commit.
fn prepare_pattern(
    session: &DocumentSession,
    draft: &DuplicateDraft,
    placements: Vec<PatternPlacement>,
) -> Result<
    (
        Vec<mecha_domain::Component>,
        crate::component_placement::PlacementPreview,
    ),
    String,
> {
    if !draft.is_current(session) || begin_duplicate(session, draft.component_id)? != *draft {
        return Err("Document changed. Reopen Duplicate part.".into());
    }
    if !(1..=MAX_PATTERN_COPIES).contains(&placements.len()) {
        return Err(format!("Create between 1 and {MAX_PATTERN_COPIES} copies."));
    }
    let doc = session.document();
    let source = doc
        .components
        .iter()
        .find(|c| c.id == draft.component_id)
        .unwrap();
    let mut names: HashSet<String> = doc
        .components
        .iter()
        .filter(|c| c.parent_component_id == source.parent_component_id)
        .map(|c| c.name.clone())
        .collect();
    let mut copies = Vec::with_capacity(placements.len());
    for (copy_name, offset_m, rotation) in placements {
        if !names.insert(copy_name.clone()) {
            return Err(format!("A sibling named {copy_name} already exists."));
        }
        let mut copy = source.clone();
        copy.id = Uuid::new_v4();
        copy.name = copy_name;
        for (axis, offset) in offset_m.into_iter().enumerate() {
            if offset != 0.0 {
                // Calculate each position from the original, never accumulate
                // the previous placement's rounding errors.
                copy.transform.position_m[axis] += offset;
            }
        }
        if let Some([a, b, c, d]) = rotation {
            let [x, y, z, w] = copy.transform.rotation_xyzw;
            let product = [
                d * x + a * w + b * z - c * y,
                d * y - a * z + b * w + c * x,
                d * z + a * y - b * x + c * w,
                d * w - a * x - b * y - c * z,
            ];
            let norm = product.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !norm.is_finite() || norm <= f64::MIN_POSITIVE {
                return Err("Pattern rotation is invalid.".into());
            }
            copy.transform.rotation_xyzw = product.map(|v| v / norm);
        }
        copies.push(copy);
    }
    let mut candidate: ProjectDocument = doc.clone();
    candidate.components.extend(copies.iter().cloned());
    mecha_project::validate_project(&candidate).map_err(|e| e.to_string())?;
    let by_id = candidate.components.iter().map(|c| (c.id, c)).collect();
    let world = build_world_transforms(&candidate, &by_id).map_err(|e| e.to_string())?;
    let source_origin = world[&source.id].transform_point([0.0; 3]);
    let mut origins = vec![source_origin];
    let mut occurrences = Vec::with_capacity(copies.len());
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
        let transform = world[&copy.id];
        occurrences.push(crate::component_placement::PlacementOccurrencePreview {
            component_id: copy.id,
            asset_id: copy.geometry_asset_id,
            original_origin_m: source_origin,
            origin_m: position,
            axes: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
                .map(|axis| transform.transform_vector(axis)),
        });
    }
    let preview = crate::component_placement::PlacementPreview {
        total_occurrences: occurrences.len(),
        occurrences,
    };
    Ok((copies, preview))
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
        let removal = crate::component_removal::review_removal(&session, id).unwrap();
        assert!(!removal.can_remove());
        assert!(
            removal
                .blockers
                .iter()
                .any(|s| s.contains("import lineage"))
        );
        assert!(crate::component_removal::apply_removal(&mut session, &removal).is_err());
        let removal = crate::component_removal::review_removal(&session, copy_id).unwrap();
        assert!(removal.can_remove());
        let group = crate::component_grouping::begin_group(&session, copy_id).unwrap();
        assert!(
            group
                .choices
                .iter()
                .find(|c| c.id == id)
                .unwrap()
                .blocker
                .is_some()
        );
        assert!(
            crate::component_grouping::apply_group(
                &mut session,
                &group,
                "Managed group",
                &[id, copy_id]
            )
            .is_err()
        );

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
    #[test]
    fn rectangular_grid_places_rows_and_columns_in_each_parent_plane() {
        let (doc, id) = fixture();
        for plane in [GridPlane::XY, GridPlane::XZ, GridPlane::YZ] {
            let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
            let draft = begin_duplicate(&session, id).unwrap();
            let grid = RectangularPattern {
                plane,
                rows: 3,
                columns: 4,
                column_pitch_mm: -25.0,
                row_pitch_mm: 12.5,
            };
            let ids = duplicate_rectangular_pattern(&mut session, &draft, "Mount", grid).unwrap();
            assert_eq!(ids.len(), 11);
            let result = session.document().clone();
            let mut expected = doc.clone();
            let [c_axis, r_axis] = plane.axes();
            for (idx, new_id) in ids.iter().enumerate() {
                let row = (idx + 1) / 4;
                let column = (idx + 1) % 4;
                let copy = result.components.iter().find(|c| c.id == *new_id).unwrap();
                assert_eq!(copy.name, format!("Mount r{} c{}", row + 1, column + 1));
                let mut position = doc.components[1].transform.position_m;
                position[c_axis] += -0.025 * column as f64;
                position[r_axis] += 0.0125 * row as f64;
                assert_eq!(copy.transform.position_m, position);
                assert_eq!(copy.geometry_asset_id, doc.components[1].geometry_asset_id);
                assert_eq!(copy.appearance, doc.components[1].appearance);
                expected.components.push(copy.clone());
            }
            assert_eq!(result, expected);
            assert_eq!(session.revision(), 1);
            session.undo(session.revision()).unwrap();
            assert_eq!(session.document(), &doc);
            assert!(!session.can_undo());
            session.redo(session.revision()).unwrap();
            assert_eq!(session.document(), &result);
        }
    }

    #[test]
    fn grid_rejects_degenerate_or_oversized_patterns_atomically() {
        let (mut doc, id) = fixture();
        let mut collision = doc.components[1].clone();
        collision.id = Uuid::new_v4();
        collision.name = "Mount r2 c2".into();
        doc.components.push(collision);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let grid = RectangularPattern {
            plane: GridPlane::XY,
            rows: 2,
            columns: 2,
            column_pitch_mm: 50.,
            row_pitch_mm: 25.,
        };
        assert_eq!(grid_copy_count(5, 13).unwrap(), 64);
        for (rows, columns) in [(1, 3), (3, 1), (0, 0), (9, 8), (usize::MAX, usize::MAX)] {
            assert!(grid_copy_count(rows, columns).is_err());
        }
        for (name, g) in [
            ("Mount", grid),
            (
                "Free",
                RectangularPattern {
                    row_pitch_mm: 0.,
                    ..grid
                },
            ),
            (
                "Free",
                RectangularPattern {
                    column_pitch_mm: f64::NAN,
                    ..grid
                },
            ),
            (
                "Free",
                RectangularPattern {
                    row_pitch_mm: f64::MIN_POSITIVE,
                    ..grid
                },
            ),
            (
                "Free",
                RectangularPattern {
                    column_pitch_mm: f64::MAX,
                    ..grid
                },
            ),
            (
                "Free",
                RectangularPattern {
                    rows: 9,
                    columns: 8,
                    ..grid
                },
            ),
        ] {
            assert!(duplicate_rectangular_pattern(&mut session, &draft, name, g).is_err());
            assert_eq!(session.document(), &doc);
            assert_eq!(session.revision(), 0);
            assert!(!session.can_undo());
        }
        let ids = duplicate_rectangular_pattern(
            &mut session,
            &draft,
            "Free",
            RectangularPattern {
                rows: 5,
                columns: 13,
                ..grid
            },
        )
        .unwrap();
        assert_eq!(ids.len(), 64);
        assert!(duplicate_rectangular_pattern(&mut session, &draft, "Again", grid).is_err());
        assert_eq!(session.document().geometry_assets, doc.geometry_assets);
    }
    #[test]
    fn circle_preserves_radius_and_has_no_duplicate_endpoint_in_all_planes() {
        let (doc, id) = fixture();
        for axis in [CircularAxis::X, CircularAxis::Y, CircularAxis::Z] {
            let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
            let draft = begin_duplicate(&session, id).unwrap();
            let pattern = CircularPattern {
                axis,
                center_offset_mm: [-50., 0.],
                new_copies: 3,
                sweep_deg: 360.,
                rotate_parts: true,
            };
            let ids = duplicate_circular_pattern(&mut session, &draft, "Ring", pattern).unwrap();
            let result = session.document().clone();
            let source = &doc.components[1];
            let [u, v] = axis.plane_axes();
            let mut expected = doc.clone();
            for (i, new_id) in ids.iter().enumerate() {
                let c = result.components.iter().find(|c| c.id == *new_id).unwrap();
                let theta = ((i + 1) as f64 * 90.).to_radians();
                let mut target = source.transform.position_m;
                target[u] += 0.05 * (theta.cos() - 1.);
                target[v] += 0.05 * theta.sin();
                for j in 0..3 {
                    assert!((target[j] - c.transform.position_m[j]).abs() < 1e-12);
                }
                let (sin, cos) = (theta * 0.5).sin_cos();
                let mut q = [0., 0., 0., cos];
                q[axis.index()] = sin;
                assert!(
                    q.iter()
                        .zip(c.transform.rotation_xyzw)
                        .all(|(a, b)| (a - b).abs() < 1e-12)
                );
                assert_eq!(c.geometry_asset_id, source.geometry_asset_id);
                assert_eq!(c.transform.scale, source.transform.scale);
                expected.components.push(c.clone());
            }
            assert_eq!(result, expected);
            session.undo(session.revision()).unwrap();
            assert_eq!(session.document(), &doc);
            session.redo(session.revision()).unwrap();
            assert_eq!(session.document(), &result);
        }
    }

    #[test]
    fn signed_arc_reaches_endpoint_and_orientation_is_optional() {
        let (mut doc, id) = fixture();
        let q = std::f64::consts::FRAC_1_SQRT_2;
        doc.components[1].transform.rotation_xyzw = [q, 0., 0., q];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let pattern = CircularPattern {
            axis: CircularAxis::Z,
            center_offset_mm: [-50., 0.],
            new_copies: 2,
            sweep_deg: -180.,
            rotate_parts: false,
        };
        let ids = duplicate_circular_pattern(&mut session, &draft, "Arc", pattern).unwrap();
        let first = session
            .document()
            .components
            .iter()
            .find(|c| c.id == ids[0])
            .unwrap();
        let last = session
            .document()
            .components
            .iter()
            .find(|c| c.id == ids[1])
            .unwrap();
        let base = doc.components[1].transform.position_m;
        assert!((first.transform.position_m[0] - base[0] + 0.05).abs() < 1e-12);
        assert!((first.transform.position_m[1] - base[1] + 0.05).abs() < 1e-12);
        assert!((last.transform.position_m[0] - base[0] + 0.1).abs() < 1e-12);
        assert_eq!(
            last.transform.rotation_xyzw,
            doc.components[1].transform.rotation_xyzw
        );
        session.undo(session.revision()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let ids = duplicate_circular_pattern(
            &mut session,
            &draft,
            "Arc",
            CircularPattern {
                rotate_parts: true,
                ..pattern
            },
        )
        .unwrap();
        let first = session
            .document()
            .components
            .iter()
            .find(|c| c.id == ids[0])
            .unwrap();
        // Rz(-90) times source Rx(90), not the reverse multiplication.
        let target = [0.5, -0.5, -0.5, 0.5];
        assert!(
            target
                .iter()
                .zip(first.transform.rotation_xyzw)
                .all(|(a, b)| (a - b).abs() < 1e-12)
        );
    }

    #[test]
    fn circle_rejects_invalid_parameters_and_name_conflicts_atomically() {
        let (mut doc, id) = fixture();
        let mut sibling = doc.components[1].clone();
        sibling.id = Uuid::new_v4();
        sibling.name = "Ring 2".into();
        doc.components.push(sibling);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let p = CircularPattern {
            axis: CircularAxis::Z,
            center_offset_mm: [-50., 0.],
            new_copies: 3,
            sweep_deg: 360.,
            rotate_parts: true,
        };
        for (name, pattern) in [
            ("Ring", p),
            ("New", CircularPattern { new_copies: 0, ..p }),
            (
                "New",
                CircularPattern {
                    new_copies: 65,
                    ..p
                },
            ),
            (
                "New",
                CircularPattern {
                    sweep_deg: 361.,
                    ..p
                },
            ),
            ("New", CircularPattern { sweep_deg: 0., ..p }),
            (
                "New",
                CircularPattern {
                    sweep_deg: f64::NAN,
                    ..p
                },
            ),
            (
                "New",
                CircularPattern {
                    center_offset_mm: [0.; 2],
                    ..p
                },
            ),
            (
                "New",
                CircularPattern {
                    center_offset_mm: [f64::INFINITY, 0.],
                    ..p
                },
            ),
            (
                "New",
                CircularPattern {
                    center_offset_mm: [f64::MIN_POSITIVE, 0.],
                    ..p
                },
            ),
        ] {
            assert!(duplicate_circular_pattern(&mut session, &draft, name, pattern).is_err());
            assert_eq!(session.document(), &doc);
            assert!(!session.can_undo());
        }
        assert_eq!(
            duplicate_circular_pattern(
                &mut session,
                &draft,
                "New",
                CircularPattern {
                    new_copies: 64,
                    ..p
                }
            )
            .unwrap()
            .len(),
            64
        );
        assert_eq!(session.document().geometry_assets, doc.geometry_assets);
    }
    #[test]
    fn preview_and_apply_share_exact_world_geometry_for_every_pattern() {
        let (doc, id) = fixture();
        for request in [
            PatternRequest::Linear {
                step_mm: [25., -10., 0.],
                count: 4,
            },
            PatternRequest::Rectangular(RectangularPattern {
                plane: GridPlane::XZ,
                rows: 3,
                columns: 4,
                column_pitch_mm: 30.,
                row_pitch_mm: -25.,
            }),
            PatternRequest::Circular(CircularPattern {
                axis: CircularAxis::Y,
                center_offset_mm: [-30., 20.],
                new_copies: 8,
                sweep_deg: -360.,
                rotate_parts: true,
            }),
        ] {
            let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
            let draft = begin_duplicate(&session, id).unwrap();
            let preview = preview_pattern(&session, &draft, "Preview", request).unwrap();
            assert_eq!(session.document(), &doc);
            assert_eq!(session.revision(), 0);
            assert!(!session.can_undo());
            assert!(
                preview
                    .occurrences
                    .iter()
                    .all(|p| !doc.components.iter().any(|c| c.id == p.component_id))
            );
            let ids = apply_pattern(&mut session, &draft, "Preview", request).unwrap();
            assert_eq!(ids.len(), preview.total_occurrences);
            let by_id = session
                .document()
                .components
                .iter()
                .map(|c| (c.id, c))
                .collect();
            let world = build_world_transforms(session.document(), &by_id).unwrap();
            for (p, id) in preview.occurrences.iter().zip(ids) {
                let t = world[&id];
                assert_eq!(p.origin_m, t.transform_point([0.; 3]));
                assert_eq!(
                    p.axes,
                    [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|a| t.transform_vector(a))
                );
                assert_eq!(p.asset_id, by_id[&id].geometry_asset_id);
            }
            assert!(preview_pattern(&session, &draft, "Preview", request).is_err());
        }
    }

    #[test]
    fn invalid_preview_returns_same_failure_as_apply_without_mutation() {
        let (doc, id) = fixture();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let request = PatternRequest::Rectangular(RectangularPattern {
            plane: GridPlane::XY,
            rows: 30,
            columns: 30,
            column_pitch_mm: 10.,
            row_pitch_mm: 10.,
        });
        assert_eq!(
            preview_pattern(&session, &draft, "Too big", request).unwrap_err(),
            apply_pattern(&mut session, &draft, "Too big", request).unwrap_err()
        );
        assert_eq!(session.document(), &doc);
        assert!(!session.can_undo());
    }
    #[test]
    fn pattern_fit_checks_existing_and_proposed_pairs_and_handles_missing_geometry() {
        use crate::{
            clearance::ClearanceTolerance, live_measurement::CachedMeshBounds,
            pattern_fit::review_pattern_fit,
        };
        let (mut doc, id) = fixture();
        // Same source mesh on a second occurrence far from the pattern and a
        // separately registered but unavailable asset, plus a meshless leaf.
        let mut second = doc.components[1].clone();
        second.id = Uuid::new_v4();
        second.name = "Other".into();
        second.transform.position_m[0] += 0.5;
        doc.components.push(second);
        let mut missing_asset = doc.geometry_assets[0].clone();
        missing_asset.id = Uuid::new_v4();
        let missing = Component::imported_part("Missing", missing_asset.id, Transform::identity());
        doc.geometry_assets.push(missing_asset);
        doc.components.push(missing);
        doc.components.push(Component::placeholder("Unknown"));
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let asset = doc.geometry_assets[0].id;
        let digest = doc.geometry_assets[0].mesh_sha256.as_str();
        let lookup = |key| {
            (key == asset).then_some(CachedMeshBounds {
                mesh_sha256: digest,
                min_m: [-0.01; 3],
                max_m: [0.01; 3],
            })
        };
        let tolerance = ClearanceTolerance::new(0.005).unwrap();
        let preview = preview_pattern(
            &session,
            &draft,
            "Fit",
            PatternRequest::Linear {
                step_mm: [8., 0., 0.],
                count: 2,
            },
        )
        .unwrap();
        let review = review_pattern_fit(&session, &draft, &preview, tolerance, lookup).unwrap();
        assert_eq!(review.expected_pairs, 7);
        assert_eq!(review.checked_pairs, 5);
        assert_eq!(review.unavailable_mesh_occurrences, 1);
        assert_eq!(review.meshless_leaves, 1);
        assert_eq!(review.possible_interference_pairs, 3);
        assert_eq!(review.warning_ids.len(), 2);
        assert_eq!(review.closest_gap_m, Some(0.));
        assert_eq!(session.document(), &doc);
        assert!(review_pattern_fit(&session, &draft, &preview, tolerance, |_| None).is_err());
        assert!(
            review_pattern_fit(&session, &draft, &preview, tolerance, |_| Some(
                CachedMeshBounds {
                    mesh_sha256: "wrong",
                    min_m: [-0.01; 3],
                    max_m: [0.01; 3]
                }
            ))
            .is_err()
        );
        let separated = preview_pattern(
            &session,
            &draft,
            "Far",
            PatternRequest::Linear {
                step_mm: [100., 0., 0.],
                count: 2,
            },
        )
        .unwrap();
        let review = review_pattern_fit(&session, &draft, &separated, tolerance, lookup).unwrap();
        assert_eq!(review.possible_interference_pairs, 0);
        assert_eq!(review.margin_not_established_pairs, 0);
        assert!(review.warning_ids.is_empty());
        // A partial report never establishes clearance against missing assets.
        assert!(review.checked_pairs < review.expected_pairs);
    }

    #[test]
    fn pattern_fit_reports_insufficient_gap_without_claiming_collision() {
        use crate::{
            clearance::ClearanceTolerance, live_measurement::CachedMeshBounds,
            pattern_fit::review_pattern_fit,
        };
        let (doc, id) = fixture();
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let preview = preview_pattern(
            &session,
            &draft,
            "Fit",
            PatternRequest::Linear {
                step_mm: [21., 0., 0.],
                count: 1,
            },
        )
        .unwrap();
        let review = review_pattern_fit(
            &session,
            &draft,
            &preview,
            ClearanceTolerance::new(0.005).unwrap(),
            |_| {
                Some(CachedMeshBounds {
                    mesh_sha256: &doc.geometry_assets[0].mesh_sha256,
                    min_m: [-0.01; 3],
                    max_m: [0.01; 3],
                })
            },
        )
        .unwrap();
        assert_eq!(review.checked_pairs, 1);
        assert_eq!(review.possible_interference_pairs, 0);
        assert_eq!(review.margin_not_established_pairs, 1);
        assert!((review.closest_gap_m.unwrap() - 0.002).abs() < 1e-12);
        assert!(
            review
                .warning_ids
                .contains(&preview.occurrences[0].component_id)
        );
    }
    #[test]
    fn removal_of_pattern_copy_keeps_source_and_protects_last_asset() {
        use crate::component_removal::{apply_removal, review_removal};
        let (doc, id) = fixture();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, id).unwrap();
        let copy = duplicate_part(&mut session, &draft, "Copy", [50., 0., 0.]).unwrap();
        let removal = review_removal(&session, copy).unwrap();
        assert!(removal.can_remove());
        assert_eq!(removal.other_asset_occurrences, 1);
        apply_removal(&mut session, &removal).unwrap();
        assert_eq!(session.document(), &doc);
        let original = review_removal(&session, id).unwrap();
        assert_eq!(original.other_asset_occurrences, 0);
        assert!(!original.can_remove());
        assert!(
            original
                .blockers
                .iter()
                .any(|s| s.contains("Last occurrence"))
        );
        assert!(apply_removal(&mut session, &original).is_err());
        assert_eq!(session.document(), &doc);
        session.undo(session.revision()).unwrap();
        assert!(session.document().components.iter().any(|c| c.id == copy));
        assert_eq!(session.document().geometry_assets, doc.geometry_assets);
    }
}
