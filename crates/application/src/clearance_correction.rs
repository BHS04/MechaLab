//! Conservative, reviewed translations for one loose, root imported mesh.
//! Conservative straight translation sweep only; no contact solver, mating
//! correction or fabrication approval.
use crate::{
    DocumentSession,
    clearance::{
        BroadPhaseClearanceReport, BroadPhaseStatus, ClearancePair, ClearanceTolerance,
        ComponentBounds, MAX_CLEARANCE_COMPONENTS, WorldAabb, assess_broad_phase_clearance,
    },
    component_placement::{PlacementDraft, RotationAxis, begin_translation, preview_placement},
    geometry_query::build_world_transforms,
    live_measurement::{CachedMeshBounds, MAX_MEASUREMENT_COMPONENTS},
    saved_clearance::world_bounds,
};
use mecha_domain::ComponentKind;
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

pub const MAX_CORRECTION_M: f64 = 1.0;

#[derive(Debug, Clone)]
pub struct Correction {
    pub draft: PlacementDraft,
    pub target_mm: [f64; 3],
    pub delta_mm: [f64; 3],
    pub pair_before_mm: f64,
    pub pair_after_mm: f64,
    pub required_gap_mm: f64,
    pub checked_pairs: usize,
    pub closest_after_mm: f64,
    pub meshless_leaves: usize,
    pub sweep: SweepReview,
}

/// The union of start/end AABBs encloses the entire single-axis translation.
/// Existing warnings are retained; a new or worsened bound warning blocks
/// a proposed path. This is not an exact collision test or a motion command.
#[derive(Debug, Clone, PartialEq)]
pub struct SweepReview {
    pub checked_pairs: usize,
    pub start_warning_pairs: usize,
    pub closest_swept_gap_mm: f64,
    pub new_or_worsened_pairs: Vec<ClearancePair>,
}

fn review_sweep(
    bounds: &[ComponentBounds],
    moving_index: usize,
    start: WorldAabb,
    destination: WorldAabb,
    pairs: &[ClearancePair],
    baseline: &BroadPhaseClearanceReport,
    tolerance: ClearanceTolerance,
) -> Result<SweepReview, String> {
    let mut swept = bounds.to_vec();
    let union = WorldAabb::new(
        std::array::from_fn(|i| start.min_m()[i].min(destination.min_m()[i])),
        std::array::from_fn(|i| start.max_m()[i].max(destination.max_m()[i])),
    )
    .map_err(|e| e.to_string())?;
    swept[moving_index].world_aabb = union;
    let report =
        assess_broad_phase_clearance(&swept, pairs, tolerance).map_err(|e| e.to_string())?;
    let by_pair: std::collections::BTreeMap<_, _> =
        baseline.findings.iter().map(|f| (f.pair, f)).collect();
    let mut blocked = Vec::new();
    for f in &report.findings {
        let original = by_pair.get(&f.pair).ok_or("Sweep baseline pair missing.")?;
        // A pair clear at the start must stay clear throughout. A previously
        // disjoint but insufficient-margin pair must not get even closer.
        // Starting touching/overlap remains explicitly unresolved.
        if (original.status == BroadPhaseStatus::MinimumClearanceEstablished
            && f.status != BroadPhaseStatus::MinimumClearanceEstablished)
            || (original.status == BroadPhaseStatus::MinimumClearanceNotEstablished
                && (f.status == BroadPhaseStatus::PossibleInterference
                    || f.aabb_separation_m < original.aabb_separation_m))
        {
            blocked.push(f.pair);
        }
    }
    Ok(SweepReview {
        checked_pairs: report.findings.len(),
        start_warning_pairs: baseline
            .findings
            .iter()
            .filter(|f| f.status != BroadPhaseStatus::MinimumClearanceEstablished)
            .count(),
        closest_swept_gap_mm: report
            .findings
            .iter()
            .map(|f| f.aabb_separation_m)
            .reduce(f64::min)
            .ok_or("No swept pairs.")?
            * 1000.,
        new_or_worsened_pairs: blocked,
    })
}

/// Suggest the shortest of six single-axis separating translations that
/// establishes the requested positive bound separation against all loaded
/// mesh occurrences without introducing a new or worsened broad-phase warning
/// on the straight translation. Missing or stale meshes prevent suggestions.
/// Existing start overlaps remain unresolved, not certified clear.
pub fn suggest_translation<'a>(
    session: &DocumentSession,
    moving: Uuid,
    fixed: Uuid,
    tolerance: ClearanceTolerance,
    lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<Correction, String> {
    let ReviewBounds {
        mut bounds,
        source_local: local,
        meshless_leaves,
    } = collect_bounds(session, moving, lookup)?;
    let draft = begin_translation(session, moving)?;
    let target_pair = ClearancePair::new(moving, fixed).map_err(|e| e.to_string())?;
    let index = bounds
        .iter()
        .position(|b| b.component_id == moving)
        .ok_or("Moving mesh missing.")?;
    let a = bounds[index].world_aabb;
    let b = bounds
        .iter()
        .find(|p| p.component_id == fixed)
        .ok_or("Other mesh missing.")?
        .world_aabb;
    let original = assess_broad_phase_clearance(&bounds, &[target_pair], tolerance)
        .map_err(|e| e.to_string())?
        .findings[0];
    if original.status == BroadPhaseStatus::MinimumClearanceEstablished {
        return Err("The selected pair already establishes the requested gap.".into());
    }
    let pairs = destination_pairs(&bounds, moving)?;
    let baseline =
        assess_broad_phase_clearance(&bounds, &pairs, tolerance).map_err(|e| e.to_string())?;
    let mut sweep_blocked = HashSet::new();
    // Numerical cushion only, not a prescribed engineering tolerance.
    let magnitude = a
        .min_m()
        .into_iter()
        .chain(a.max_m())
        .chain(b.min_m())
        .chain(b.max_m())
        .map(f64::abs)
        .fold(1.0, f64::max);
    let separation = tolerance.minimum_gap_m() + (magnitude * f64::EPSILON * 64.0).max(1e-9);
    let mut candidates = Vec::new();
    for axis in 0..3 {
        candidates.push((axis, b.min_m()[axis] - a.max_m()[axis] - separation));
        candidates.push((axis, b.max_m()[axis] - a.min_m()[axis] + separation));
    }
    candidates.sort_by(|a, b| {
        a.1.abs()
            .total_cmp(&b.1.abs())
            .then(a.0.cmp(&b.0))
            .then(a.1.total_cmp(&b.1))
    });
    for (axis, shift) in candidates {
        if !shift.is_finite() || shift.abs() > MAX_CORRECTION_M {
            continue;
        }
        let mut target_mm = draft.original_mm;
        target_mm[axis] += shift * 1000.0;
        let preview = preview_placement(session, &draft, target_mm, RotationAxis::Z, 0.0)?;
        let p = &preview.occurrences[0];
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        // Recompute the actual proposed world envelope from the same
        // immutable local bounds and placement transform as the editor.
        for mask in 0..8 {
            let point = p.transform_point(std::array::from_fn(|i| {
                if mask & (1 << i) == 0 {
                    local.min_m()[i]
                } else {
                    local.max_m()[i]
                }
            }));
            if point.iter().any(|v| !v.is_finite()) {
                return Err("Proposed mesh bounds are non-finite.".into());
            }
            for i in 0..3 {
                min[i] = min[i].min(point[i]);
                max[i] = max[i].max(point[i]);
            }
        }
        let Ok(proposed) = WorldAabb::new(min, max) else {
            continue;
        };
        bounds[index].world_aabb = proposed;
        let reviewed =
            assess_broad_phase_clearance(&bounds, &pairs, tolerance).map_err(|e| e.to_string())?;
        if reviewed
            .findings
            .iter()
            .any(|f| f.status != BroadPhaseStatus::MinimumClearanceEstablished)
        {
            continue;
        }
        let sweep = review_sweep(&bounds, index, a, proposed, &pairs, &baseline, tolerance)?;
        if !sweep.new_or_worsened_pairs.is_empty() {
            for pair in &sweep.new_or_worsened_pairs {
                if let Some(id) = pair.ids().into_iter().find(|&id| id != moving) {
                    sweep_blocked.insert(id);
                }
            }
            continue;
        }
        let after = reviewed
            .findings
            .iter()
            .find(|f| f.pair == target_pair)
            .ok_or("Target pair not reviewed.")?;
        let closest = reviewed
            .findings
            .iter()
            .map(|f| f.aabb_separation_m)
            .reduce(f64::min)
            .ok_or("No reviewed pairs.")?;
        return Ok(Correction {
            delta_mm: std::array::from_fn(|i| target_mm[i] - draft.original_mm[i]),
            draft,
            target_mm,
            pair_before_mm: original.aabb_separation_m * 1000.0,
            pair_after_mm: after.aabb_separation_m * 1000.0,
            required_gap_mm: tolerance.minimum_gap_m() * 1000.0,
            checked_pairs: pairs.len(),
            closest_after_mm: closest * 1000.0,
            meshless_leaves,
            sweep,
        });
    }
    if !sweep_blocked.is_empty() {
        let mut blockers: Vec<_> = session
            .document()
            .components
            .iter()
            .filter(|c| sweep_blocked.contains(&c.id))
            .map(|c| format!("{} ({})", c.name, &c.id.to_string()[..8]))
            .collect();
        blockers.sort();
        let total = blockers.len();
        blockers.truncate(4);
        return Err(format!(
            "Destination candidates introduce or worsen swept bound warnings at {}{}; review placement manually.",
            blockers.join(", "),
            if total > 4 {
                format!(" and {} more", total - 4)
            } else {
                String::new()
            }
        ));
    }
    Err("No single-axis move within 1000 mm establishes the requested gap to every mesh. Review placement manually.".into())
}

struct ReviewBounds {
    bounds: Vec<ComponentBounds>,
    source_local: WorldAabb,
    meshless_leaves: usize,
}

fn collect_bounds<'a>(
    session: &DocumentSession,
    moving: Uuid,
    mut lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<ReviewBounds, String> {
    let doc = session.document();
    if doc.components.len() > MAX_MEASUREMENT_COMPONENTS {
        return Err("Project exceeds the correction component budget.".into());
    }
    let by_id: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let part = by_id
        .get(&moving)
        .ok_or("Selected part no longer exists.")?;
    let parents: HashSet<_> = doc
        .components
        .iter()
        .filter_map(|c| c.parent_component_id)
        .collect();
    let asset = part
        .geometry_asset_id
        .ok_or("Select an imported mesh part.")?;
    if part.kind != ComponentKind::Part
        || part.parent_component_id.is_some()
        || parents.contains(&moving)
        || !doc.geometry_assets.iter().any(|g| g.id == asset)
        || doc.bodies.iter().any(|b| b.component_id == moving)
        || doc
            .import_lineages
            .iter()
            .flat_map(|l| &l.mappings)
            .any(|m| m.component_id == Some(moving))
    {
        return Err("Automatic suggestions are limited to loose root imported parts, not bodies, groups, managed imports or native features.".into());
    }
    let mesh_count = doc
        .components
        .iter()
        .filter(|c| c.geometry_asset_id.is_some())
        .count();
    if mesh_count > MAX_CLEARANCE_COMPONENTS {
        return Err("Too many mesh occurrences for a complete correction review.".into());
    }
    let world = build_world_transforms(doc, &by_id).map_err(|e| e.to_string())?;
    let digests: HashMap<_, _> = doc
        .geometry_assets
        .iter()
        .map(|g| (g.id, g.mesh_sha256.as_str()))
        .chain(
            doc.generated_geometry_assets
                .iter()
                .map(|g| (g.id, g.mesh_sha256.as_str())),
        )
        .collect();
    let mut bounds = Vec::with_capacity(mesh_count);
    let mut source_local = None;
    for c in &doc.components {
        let Some(id) = c.geometry_asset_id else {
            continue;
        };
        let data = lookup(id)
            .filter(|b| digests.get(&id).is_some_and(|d| *d == b.mesh_sha256))
            .ok_or_else(|| {
                format!(
                    "Full verified mesh bounds missing for {}. Load meshes and retry.",
                    c.name
                )
            })?;
        let local = WorldAabb::new(data.min_m, data.max_m).map_err(|e| e.to_string())?;
        if c.id == moving {
            source_local = Some(local);
        }
        bounds.push(ComponentBounds {
            component_id: c.id,
            world_aabb: world_bounds(local, world[&c.id]).map_err(|e| e.to_string())?,
        });
    }
    Ok(ReviewBounds {
        bounds,
        source_local: source_local.ok_or("Moving mesh missing.")?,
        meshless_leaves: doc
            .components
            .iter()
            .filter(|c| c.geometry_asset_id.is_none() && !parents.contains(&c.id))
            .count(),
    })
}

#[derive(Debug, Clone, PartialEq)]
pub struct DestinationReview {
    pub report: BroadPhaseClearanceReport,
    pub meshless_leaves: usize,
}

/// Recompute every moving-to-other mesh pair using the actual current authored
/// transforms, not the old proposal. Missing bounds are errors, never passes.
/// Valid for unsaved documents. No saved-file or exact surface certification.
pub fn review_destination<'a>(
    session: &DocumentSession,
    moving: Uuid,
    fixed: Uuid,
    tolerance: ClearanceTolerance,
    lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<DestinationReview, String> {
    let ReviewBounds {
        bounds,
        meshless_leaves,
        ..
    } = collect_bounds(session, moving, lookup)?;
    let target = ClearancePair::new(moving, fixed).map_err(|e| e.to_string())?;
    let pairs = destination_pairs(&bounds, moving)?;
    if !pairs.contains(&target) {
        return Err("Original warning partner missing.".into());
    }
    let report =
        assess_broad_phase_clearance(&bounds, &pairs, tolerance).map_err(|e| e.to_string())?;
    Ok(DestinationReview {
        report,
        meshless_leaves,
    })
}

fn destination_pairs(
    bounds: &[ComponentBounds],
    moving: Uuid,
) -> Result<Vec<ClearancePair>, String> {
    bounds
        .iter()
        .filter(|b| b.component_id != moving)
        .map(|b| ClearancePair::new(moving, b.component_id))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        Component, GeometryAsset, GeometryFormat, LengthUnit, ProjectDocument, Transform, UpAxis,
    };

    fn fixture() -> (ProjectDocument, [Uuid; 3]) {
        let mut doc = ProjectDocument::new("Correction");
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Box".into(),
            source_file_name: "box.obj".into(),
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
        let mut moving = Component::imported_part("Moving", asset.id, Transform::identity());
        moving.transform.position_m = [0.008, 0., 0.];
        let fixed = Component::imported_part("Fixed", asset.id, Transform::identity());
        let mut obstacle = Component::imported_part("Obstacle", asset.id, Transform::identity());
        obstacle.transform.position_m = [0.02, 0., 0.];
        let ids = [moving.id, fixed.id, obstacle.id];
        doc.geometry_assets.push(asset);
        doc.components = vec![moving, fixed, obstacle];
        (doc, ids)
    }
    fn mesh<'a>(doc: &'a ProjectDocument) -> CachedMeshBounds<'a> {
        CachedMeshBounds {
            mesh_sha256: &doc.geometry_assets[0].mesh_sha256,
            min_m: [0.; 3],
            max_m: [0.01; 3],
        }
    }

    #[test]
    fn destination_review_rejects_shortest_move_into_neighbor_and_keeps_source() {
        let (doc, [a, b, _]) = fixture();
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let tolerance = ClearanceTolerance::new(0.002).unwrap();
        let correction =
            suggest_translation(&session, a, b, tolerance, |_| Some(mesh(&doc))).unwrap();
        assert_eq!(correction.delta_mm[0], 0.);
        assert!(
            (correction.delta_mm[1].abs() - 12.).abs() < 1e-5
                || (correction.delta_mm[2].abs() - 12.).abs() < 1e-5
        );
        assert_eq!(correction.checked_pairs, 2);
        assert!(correction.closest_after_mm >= 2.);
        assert_eq!(correction.pair_before_mm, 0.);
        assert_eq!(session.document(), &doc);
        assert!(!session.is_dirty());
        // With no obstacle, shortest +X escape wins.
        let mut free = doc.clone();
        free.components.pop();
        let session = DocumentSession::new_clean(free.clone()).unwrap();
        let correction =
            suggest_translation(&session, a, b, tolerance, |_| Some(mesh(&free))).unwrap();
        assert!((correction.delta_mm[0] - 4.).abs() < 1e-5);
        assert_eq!(correction.delta_mm[1..], [0., 0.]);
        // Request beyond bounded automatic scope.
        assert!(
            suggest_translation(&session, a, b, ClearanceTolerance::new(2.).unwrap(), |_| {
                Some(mesh(&free))
            })
            .is_err()
        );
    }

    #[test]
    fn sweep_rejects_intervening_obstacle_despite_clear_destination() {
        let (mut doc, [a, b, c]) = fixture();
        doc.components[0].transform.position_m = [0.020, 0.090, 0.090];
        doc.components[1].transform.scale = [10., 20., 20.];
        doc.components[2].transform.position_m = [0.005, 0.090, 0.090];
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let tolerance = ClearanceTolerance::new(0.002).unwrap();
        let review = collect_bounds(&session, a, |_| Some(mesh(&doc))).unwrap();
        let start = review.bounds[0].world_aabb;
        let pairs = destination_pairs(&review.bounds, a).unwrap();
        let baseline = assess_broad_phase_clearance(&review.bounds, &pairs, tolerance).unwrap();
        let rejected = WorldAabb::new([-0.012001, 0.09, 0.09], [-0.002001, 0.10, 0.10]).unwrap();
        let mut destination = review.bounds.clone();
        destination[0].world_aabb = rejected;
        assert!(
            assess_broad_phase_clearance(&destination, &pairs, tolerance)
                .unwrap()
                .findings
                .iter()
                .all(|f| f.status == BroadPhaseStatus::MinimumClearanceEstablished)
        );
        let sweep = review_sweep(
            &destination,
            0,
            start,
            rejected,
            &pairs,
            &baseline,
            tolerance,
        )
        .unwrap();
        assert_eq!(
            sweep.new_or_worsened_pairs,
            vec![ClearancePair::new(a, c).unwrap()]
        );
        assert_eq!(sweep.start_warning_pairs, 1);
        let correction =
            suggest_translation(&session, a, b, tolerance, |_| Some(mesh(&doc))).unwrap();
        assert!((correction.delta_mm[0] - 82.).abs() < 1e-5);
        assert_eq!(correction.sweep.checked_pairs, 2);
        assert_eq!(correction.sweep.start_warning_pairs, 1);
        assert!(correction.sweep.new_or_worsened_pairs.is_empty());
        assert_eq!(session.document(), &doc);
    }

    #[test]
    fn no_eligible_straight_escape_names_intervening_mesh() {
        let (mut doc, [a, b, _]) = fixture();
        doc.components[0].transform.position_m = [0.020, 1.10, 1.10];
        doc.components[1].transform.scale = [200., 220., 220.];
        doc.components[2].transform.position_m = [0.005, 1.10, 1.10];
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let err = suggest_translation(
            &session,
            a,
            b,
            ClearanceTolerance::new(0.002).unwrap(),
            |_| Some(mesh(&doc)),
        )
        .unwrap_err();
        assert!(
            err.contains("swept bound warnings") && err.contains("Obstacle"),
            "{err}"
        );
        assert_eq!(session.document(), &doc);
    }

    #[test]
    fn sweep_rejects_margin_loss_without_touching_and_retains_start_overlap() {
        let ids = [Uuid::new_v4(), Uuid::new_v4(), Uuid::new_v4()];
        let make = |id, min, max| ComponentBounds {
            component_id: id,
            world_aabb: WorldAabb::new(min, max).unwrap(),
        };
        let bounds = vec![
            make(ids[0], [0., 0., 0.], [0.01, 0.01, 0.01]),
            make(ids[1], [0.02, 0.011, 0.], [0.03, 0.021, 0.01]),
            make(ids[2], [0., 0., 0.], [0.01, 0.01, 0.01]),
        ];
        let pairs = destination_pairs(&bounds, ids[0]).unwrap();
        let tolerance = ClearanceTolerance::new(0.002).unwrap();
        let baseline = assess_broad_phase_clearance(&bounds, &pairs, tolerance).unwrap();
        let end = WorldAabb::new([0.04, 0., 0.], [0.05, 0.01, 0.01]).unwrap();
        let sweep = review_sweep(
            &bounds,
            0,
            bounds[0].world_aabb,
            end,
            &pairs,
            &baseline,
            tolerance,
        )
        .unwrap();
        assert_eq!(sweep.start_warning_pairs, 1);
        assert_eq!(
            sweep.new_or_worsened_pairs,
            vec![ClearancePair::new(ids[0], ids[1]).unwrap()]
        );
    }

    #[test]
    fn actual_review_uses_committed_transform_not_previous_proposal() {
        let (doc, [a, b, _]) = fixture();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let tolerance = ClearanceTolerance::new(0.002).unwrap();
        let initial = review_destination(&session, a, b, tolerance, |_| Some(mesh(&doc))).unwrap();
        assert!(
            initial
                .report
                .findings
                .iter()
                .any(|f| f.status == BroadPhaseStatus::PossibleInterference)
        );
        let correction =
            suggest_translation(&session, a, b, tolerance, |_| Some(mesh(&doc))).unwrap();
        crate::component_placement::apply_translation(
            &mut session,
            &correction.draft,
            correction.target_mm,
        )
        .unwrap();
        let after = review_destination(&session, a, b, tolerance, |_| Some(mesh(&doc))).unwrap();
        assert_eq!(after.report.findings.len(), 2);
        assert!(
            after
                .report
                .findings
                .iter()
                .all(|f| f.status == BroadPhaseStatus::MinimumClearanceEstablished)
        );
        assert!(review_destination(&session, a, b, tolerance, |_| None).is_err());
        session.undo(session.revision()).unwrap();
        assert_eq!(
            review_destination(&session, a, b, tolerance, |_| Some(mesh(&doc))).unwrap(),
            initial
        );
    }

    #[test]
    fn refuses_missing_stale_or_nonloose_inputs_and_already_clear_pair() {
        let (doc, [a, b, c]) = fixture();
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let tolerance = ClearanceTolerance::new(0.001).unwrap();
        assert!(suggest_translation(&session, a, b, tolerance, |_| None).is_err());
        assert!(
            suggest_translation(&session, a, b, tolerance, |_| Some(CachedMeshBounds {
                mesh_sha256: "stale",
                ..mesh(&doc)
            }))
            .is_err()
        );
        assert!(
            suggest_translation(&session, a, c, tolerance, |_| Some(mesh(&doc)))
                .unwrap_err()
                .contains("already")
        );
        let mut grouped = doc.clone();
        let group = Component::assembly("Group", Transform::identity());
        grouped.components[0].parent_component_id = Some(group.id);
        grouped.components.push(group);
        let session = DocumentSession::new_clean(grouped.clone()).unwrap();
        assert!(
            suggest_translation(&session, a, b, tolerance, |_| Some(mesh(&grouped)))
                .unwrap_err()
                .contains("loose root")
        );
        assert_eq!(session.document(), &grouped);
    }
}
