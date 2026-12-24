//! Read-only broad-phase review of proposed imported CAD occurrences.
//! Mesh AABBs bound the decoded geometry, not the exact B-rep or real assembly.
use crate::{
    DocumentSession,
    clearance::{
        BroadPhaseStatus, ClearancePair, ClearanceTolerance, ComponentBounds,
        MAX_CLEARANCE_COMPONENTS, MAX_CLEARANCE_PAIRS, WorldAabb, assess_broad_phase_clearance,
    },
    component_duplicate::{DuplicateDraft, MAX_PATTERN_COPIES},
    component_placement::PlacementPreview,
    geometry_query::build_world_transforms,
    live_measurement::{CachedMeshBounds, MAX_MEASUREMENT_COMPONENTS},
    saved_clearance::world_bounds,
};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

#[derive(Debug, Clone, PartialEq)]
pub struct PatternFitFinding {
    pub first: String,
    pub second: String,
    pub status: BroadPhaseStatus,
    pub gap_m: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PatternFitReview {
    pub checked_pairs: usize,
    pub expected_pairs: usize,
    pub existing_mesh_occurrences: usize,
    pub unavailable_mesh_occurrences: usize,
    pub meshless_leaves: usize,
    pub possible_interference_pairs: usize,
    pub margin_not_established_pairs: usize,
    pub closest_gap_m: Option<f64>,
    /// Temporary preview IDs; never persistent occurrence IDs or pick targets.
    pub warning_ids: HashSet<Uuid>,
    /// At most eight representative warnings, sorted by importance and labels.
    pub examples: Vec<PatternFitFinding>,
}

/// The caller supplies the current preview created from the same revision-bound draft.
/// Review every new-to-existing mesh pair and new-to-new pair, excluding
/// existing-to-existing pairs. Unavailable meshes are counted, never treated
/// as clear. Assembly containers are not compared as duplicate union boxes.
pub fn review_pattern_fit<'a>(
    session: &DocumentSession,
    draft: &DuplicateDraft,
    preview: &PlacementPreview,
    tolerance: ClearanceTolerance,
    mut lookup: impl FnMut(Uuid) -> Option<CachedMeshBounds<'a>>,
) -> Result<PatternFitReview, String> {
    if !draft.is_current(session) {
        return Err("Document changed; refresh the pattern.".into());
    }
    let doc = session.document();
    if doc.components.len() > MAX_MEASUREMENT_COMPONENTS {
        return Err("Project exceeds the pattern review component budget.".into());
    }
    let n = preview.occurrences.len();
    if n == 0 || n > MAX_PATTERN_COPIES || n != preview.total_occurrences {
        return Err("Incomplete or oversized pattern preview.".into());
    }
    let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
    let existing: Vec<_> = doc
        .components
        .iter()
        .filter(|c| c.geometry_asset_id.is_some())
        .collect();
    let parents: HashSet<_> = doc
        .components
        .iter()
        .filter_map(|c| c.parent_component_id)
        .collect();
    let meshless_leaves = doc
        .components
        .iter()
        .filter(|c| c.geometry_asset_id.is_none() && !parents.contains(&c.id))
        .count();
    let expected_pairs = n * existing.len() + n * (n - 1) / 2;
    if n + existing.len() > MAX_CLEARANCE_COMPONENTS || expected_pairs > MAX_CLEARANCE_PAIRS {
        return Err(format!(
            "Pattern review exceeds its bounded scope ({expected_pairs} pairs; limit {MAX_CLEARANCE_PAIRS})."
        ));
    }
    let by_asset: HashMap<_, _> = doc
        .geometry_assets
        .iter()
        .map(|a| (a.id, a.mesh_sha256.as_str()))
        .chain(
            doc.generated_geometry_assets
                .iter()
                .map(|a| (a.id, a.mesh_sha256.as_str())),
        )
        .collect();
    let mut local_cache: HashMap<Uuid, Option<WorldAabb>> = HashMap::new();
    let mut local = |id: Uuid| {
        *local_cache.entry(id).or_insert_with(|| {
            let expected = by_asset.get(&id)?;
            let b = lookup(id)?;
            if b.mesh_sha256 != *expected {
                return None;
            }
            WorldAabb::new(b.min_m, b.max_m).ok()
        })
    };
    let source = components
        .get(&draft.component_id)
        .ok_or("Pattern source missing.")?;
    if source.geometry_asset_id != Some(draft.asset_id) {
        return Err("Pattern source asset changed.".into());
    }
    let source_bounds = local(draft.asset_id).ok_or(
        "Complete source mesh bounds unavailable or stale. Load the source mesh and review again.",
    )?;
    let world = build_world_transforms(doc, &components).map_err(|e| e.to_string())?;
    let mut bounds = Vec::with_capacity(existing.len() + n);
    let mut labels = HashMap::new();
    let mut known_existing = Vec::new();
    for c in &existing {
        if let Some(b) =
            local(c.geometry_asset_id.unwrap()).and_then(|b| world_bounds(b, world[&c.id]).ok())
        {
            known_existing.push(c.id);
            labels.insert(c.id, format!("{} ({})", c.name, &c.id.to_string()[..8]));
            bounds.push(ComponentBounds {
                component_id: c.id,
                world_aabb: b,
            });
        }
    }
    let mut proposed = Vec::with_capacity(n);
    let mut new_ids = HashSet::new();
    for (i, p) in preview.occurrences.iter().enumerate() {
        if p.asset_id != Some(draft.asset_id)
            || p.component_id.is_nil()
            || components.contains_key(&p.component_id)
            || !new_ids.insert(p.component_id)
        {
            return Err("Invalid proposed occurrence identity or asset.".into());
        }
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for mask in 0..8 {
            let corner = std::array::from_fn(|axis| {
                if mask & (1 << axis) == 0 {
                    source_bounds.min_m()[axis]
                } else {
                    source_bounds.max_m()[axis]
                }
            });
            let point = p.transform_point(corner);
            if point.iter().any(|v| !v.is_finite()) {
                return Err("Proposed mesh bounds are non-finite.".into());
            }
            for axis in 0..3 {
                min[axis] = min[axis].min(point[axis]);
                max[axis] = max[axis].max(point[axis]);
            }
        }
        bounds.push(ComponentBounds {
            component_id: p.component_id,
            world_aabb: WorldAabb::new(min, max).map_err(|e| e.to_string())?,
        });
        labels.insert(p.component_id, format!("Copy {}", i + 1));
        proposed.push(p.component_id);
    }
    let mut pairs = Vec::with_capacity(expected_pairs);
    for (i, &id) in proposed.iter().enumerate() {
        for &other in known_existing.iter().chain(proposed[..i].iter()) {
            pairs.push(ClearancePair::new(id, other).map_err(|e| e.to_string())?);
        }
    }
    let report =
        assess_broad_phase_clearance(&bounds, &pairs, tolerance).map_err(|e| e.to_string())?;
    let mut result = PatternFitReview {
        checked_pairs: report.findings.len(),
        expected_pairs,
        existing_mesh_occurrences: existing.len(),
        unavailable_mesh_occurrences: existing.len() - known_existing.len(),
        meshless_leaves,
        possible_interference_pairs: 0,
        margin_not_established_pairs: 0,
        closest_gap_m: None,
        warning_ids: HashSet::new(),
        examples: vec![],
    };
    let mut examples = Vec::new();
    for f in report.findings {
        result.closest_gap_m = Some(
            result
                .closest_gap_m
                .map_or(f.aabb_separation_m, |m| m.min(f.aabb_separation_m)),
        );
        match f.status {
            BroadPhaseStatus::MinimumClearanceEstablished => continue,
            BroadPhaseStatus::PossibleInterference => result.possible_interference_pairs += 1,
            BroadPhaseStatus::MinimumClearanceNotEstablished => {
                result.margin_not_established_pairs += 1
            }
        }
        let [a, b] = f.pair.ids();
        for id in [a, b] {
            if new_ids.contains(&id) {
                result.warning_ids.insert(id);
            }
        }
        let (first, second) = if labels[&a] <= labels[&b] {
            (labels[&a].clone(), labels[&b].clone())
        } else {
            (labels[&b].clone(), labels[&a].clone())
        };
        examples.push(PatternFitFinding {
            first,
            second,
            status: f.status,
            gap_m: f.aabb_separation_m,
        });
    }
    examples.sort_by(|a, b| {
        a.gap_m
            .total_cmp(&b.gap_m)
            .then_with(|| a.first.cmp(&b.first))
            .then_with(|| a.second.cmp(&b.second))
    });
    examples.truncate(8);
    result.examples = examples;
    Ok(result)
}
