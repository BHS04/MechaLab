//! Bounded broad-phase clearance checks over explicitly selected component pairs.
//!
//! The caller supplies conservative world-space AABBs in metres, from the same
//! project snapshot and coordinate basis. AABB distance is a lower bound on
//! separation of the enclosed shapes. A small lower bound or overlapping boxes
//! does not prove that the underlying geometry is too close or intersecting.
//! No exact collision, pose inference, geometry loading, or mutation is done.

use std::collections::{BTreeMap, BTreeSet};
use thiserror::Error;
use uuid::Uuid;

pub const MAX_CLEARANCE_COMPONENTS: usize = 512;
pub const MAX_CLEARANCE_PAIRS: usize = 8192;
/// Numeric guardrail, not an engineering design recommendation. Working near
/// the origin gives better precision for small gaps.
pub const MAX_ABS_WORLD_COORDINATE_M: f64 = 1.0e9;

#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum ClearanceError {
    #[error("the world-space bounds contain a non-finite value on axis {axis}")]
    NonFiniteBounds { axis: usize },
    #[error("the world-space bounds exceed the supported coordinate range on axis {axis}")]
    BoundsOutOfRange { axis: usize },
    #[error("the world-space minimum exceeds its maximum on axis {axis}")]
    InvertedBounds { axis: usize },
    #[error("the minimum clearance must be finite, non-negative, and within the supported range")]
    InvalidTolerance,
    #[error("component IDs must not be nil")]
    NilComponentId,
    #[error("component {component_id} cannot be paired with itself")]
    SameComponent { component_id: Uuid },
    #[error("at least one component pair must be selected")]
    NoPairs,
    #[error("received {actual} component bounds; the limit is {limit}")]
    TooManyComponents { actual: usize, limit: usize },
    #[error("received {actual} component pairs; the limit is {limit}")]
    TooManyPairs { actual: usize, limit: usize },
    #[error("more than one bounds record was supplied for component {component_id}")]
    DuplicateComponent { component_id: Uuid },
    #[error("no bounds were supplied for selected component {component_id}")]
    MissingComponent { component_id: Uuid },
    #[error("component pair {first} / {second} was selected more than once")]
    DuplicatePair { first: Uuid, second: Uuid },
}

/// Conservative axis-aligned extents in a common right-handed, SI world space.
/// Degenerate (zero-thickness) boxes are valid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldAabb {
    min_m: [f64; 3],
    max_m: [f64; 3],
}

impl WorldAabb {
    pub fn new(min_m: [f64; 3], max_m: [f64; 3]) -> Result<Self, ClearanceError> {
        for axis in 0..3 {
            let min = min_m[axis];
            let max = max_m[axis];
            if !min.is_finite() || !max.is_finite() {
                return Err(ClearanceError::NonFiniteBounds { axis });
            }
            if min.abs() > MAX_ABS_WORLD_COORDINATE_M || max.abs() > MAX_ABS_WORLD_COORDINATE_M {
                return Err(ClearanceError::BoundsOutOfRange { axis });
            }
            if min > max {
                return Err(ClearanceError::InvertedBounds { axis });
            }
        }
        Ok(Self { min_m, max_m })
    }

    pub const fn min_m(self) -> [f64; 3] {
        self.min_m
    }

    pub const fn max_m(self) -> [f64; 3] {
        self.max_m
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ComponentBounds {
    pub component_id: Uuid,
    pub world_aabb: WorldAabb,
}

/// Intended minimum surface separation in metres, not an overlap epsilon.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ClearanceTolerance {
    minimum_gap_m: f64,
}

impl ClearanceTolerance {
    pub fn new(minimum_gap_m: f64) -> Result<Self, ClearanceError> {
        if !minimum_gap_m.is_finite()
            || !(0.0..=MAX_ABS_WORLD_COORDINATE_M).contains(&minimum_gap_m)
        {
            return Err(ClearanceError::InvalidTolerance);
        }
        Ok(Self {
            minimum_gap_m: if minimum_gap_m == 0.0 {
                0.0
            } else {
                minimum_gap_m
            },
        })
    }

    pub const fn minimum_gap_m(self) -> f64 {
        self.minimum_gap_m
    }
}

/// An unordered pair, stored in ascending UUID order for stable IDs and output.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct ClearancePair {
    first: Uuid,
    second: Uuid,
}

impl ClearancePair {
    pub fn new(a: Uuid, b: Uuid) -> Result<Self, ClearanceError> {
        if a.is_nil() || b.is_nil() {
            return Err(ClearanceError::NilComponentId);
        }
        if a == b {
            return Err(ClearanceError::SameComponent { component_id: a });
        }
        let (first, second) = if a < b { (a, b) } else { (b, a) };
        Ok(Self { first, second })
    }

    pub const fn ids(self) -> [Uuid; 2] {
        [self.first, self.second]
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BroadPhaseStatus {
    /// A positive AABB separation is at least the requested minimum. Provided
    /// the boxes enclose the shapes, this establishes that much separation.
    MinimumClearanceEstablished,
    /// The boxes are disjoint, but their distance does not establish the
    /// requested margin. This does not prove an exact-geometry violation.
    MinimumClearanceNotEstablished,
    /// The closed AABBs touch or overlap. Exact intersection is unevaluated.
    PossibleInterference,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClearanceFinding {
    pub pair: ClearancePair,
    pub status: BroadPhaseStatus,
    /// Euclidean distance between the two world-space boxes, in metres.
    pub aabb_separation_m: f64,
    /// Non-negative distance on each world-space axis.
    pub axis_gap_m: [f64; 3],
    /// For touching or overlapping boxes only: common extents on the three
    /// world axes. A zero extent denotes contact on at least one axis.
    pub axis_overlap_m: Option<[f64; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BroadPhaseClearanceReport {
    pub tolerance: ClearanceTolerance,
    /// Only the selected pairs, ordered by canonical component IDs.
    pub findings: Vec<ClearanceFinding>,
}

/// Check only explicitly selected pairs; never performs an implicit all-pairs
/// scan. Input size is checked before allocation. Invalid selection or
/// duplicate component metadata returns an error without a partial report.
pub fn assess_broad_phase_clearance(
    component_bounds: &[ComponentBounds],
    selected_pairs: &[ClearancePair],
    tolerance: ClearanceTolerance,
) -> Result<BroadPhaseClearanceReport, ClearanceError> {
    if component_bounds.len() > MAX_CLEARANCE_COMPONENTS {
        return Err(ClearanceError::TooManyComponents {
            actual: component_bounds.len(),
            limit: MAX_CLEARANCE_COMPONENTS,
        });
    }
    if selected_pairs.len() > MAX_CLEARANCE_PAIRS {
        return Err(ClearanceError::TooManyPairs {
            actual: selected_pairs.len(),
            limit: MAX_CLEARANCE_PAIRS,
        });
    }
    if selected_pairs.is_empty() {
        return Err(ClearanceError::NoPairs);
    }

    let mut boxes = BTreeMap::new();
    for component in component_bounds {
        let id = component.component_id;
        if id.is_nil() {
            return Err(ClearanceError::NilComponentId);
        }
        if boxes.insert(id, component.world_aabb).is_some() {
            return Err(ClearanceError::DuplicateComponent { component_id: id });
        }
    }

    let mut seen = BTreeSet::new();
    let mut findings = Vec::with_capacity(selected_pairs.len());
    for &pair in selected_pairs {
        let [first, second] = pair.ids();
        if !seen.insert(pair) {
            return Err(ClearanceError::DuplicatePair { first, second });
        }
        let a = boxes.get(&first).ok_or(ClearanceError::MissingComponent {
            component_id: first,
        })?;
        let b = boxes.get(&second).ok_or(ClearanceError::MissingComponent {
            component_id: second,
        })?;
        // Along each axis, signed overlap is positive for common interior,
        // exactly zero at contact, and negative by the size of a gap.
        let signed_overlap: [f64; 3] = std::array::from_fn(|axis| {
            a.max_m[axis].min(b.max_m[axis]) - a.min_m[axis].max(b.min_m[axis])
        });
        let axis_gap_m = signed_overlap.map(|overlap| (-overlap).max(0.0));
        let aabb_separation_m = axis_gap_m[0].hypot(axis_gap_m[1]).hypot(axis_gap_m[2]);
        let (status, axis_overlap_m) = if axis_gap_m == [0.0; 3] {
            (BroadPhaseStatus::PossibleInterference, Some(signed_overlap))
        } else if aabb_separation_m >= tolerance.minimum_gap_m() {
            (BroadPhaseStatus::MinimumClearanceEstablished, None)
        } else {
            (BroadPhaseStatus::MinimumClearanceNotEstablished, None)
        };
        findings.push(ClearanceFinding {
            pair,
            status,
            aabb_separation_m,
            axis_gap_m,
            axis_overlap_m,
        });
    }
    findings.sort_unstable_by_key(|finding| finding.pair);
    Ok(BroadPhaseClearanceReport {
        tolerance,
        findings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(value: u128) -> Uuid {
        Uuid::from_u128(value)
    }

    fn component(value: u128, min_m: [f64; 3], max_m: [f64; 3]) -> ComponentBounds {
        ComponentBounds {
            component_id: id(value),
            world_aabb: WorldAabb::new(min_m, max_m).unwrap(),
        }
    }

    fn pair(a: u128, b: u128) -> ClearancePair {
        ClearancePair::new(id(a), id(b)).unwrap()
    }

    #[test]
    fn establishes_minimum_at_exact_diagonal_aabb_gap() {
        let components = [
            component(1, [0.0; 3], [1.0; 3]),
            component(2, [4.0, 5.0, 0.0], [5.0, 6.0, 1.0]),
        ];
        let tolerance = ClearanceTolerance::new(5.0).unwrap();
        let report = assess_broad_phase_clearance(&components, &[pair(2, 1)], tolerance).unwrap();
        assert_eq!(report.tolerance, tolerance);
        let finding = report.findings[0];
        assert_eq!(finding.pair.ids(), [id(1), id(2)]);
        assert_eq!(
            finding.status,
            BroadPhaseStatus::MinimumClearanceEstablished
        );
        assert_eq!(finding.axis_gap_m, [3.0, 4.0, 0.0]);
        assert_eq!(finding.aabb_separation_m, 5.0);
        assert_eq!(finding.axis_overlap_m, None);
    }

    #[test]
    fn insufficient_lower_bound_is_not_an_exact_interference_result() {
        let components = [
            component(1, [0.0; 3], [1.0; 3]),
            component(2, [2.0, 0.0, 0.0], [3.0, 1.0, 1.0]),
        ];
        let report = assess_broad_phase_clearance(
            &components,
            &[pair(1, 2)],
            ClearanceTolerance::new(2.0).unwrap(),
        )
        .unwrap();
        let finding = report.findings[0];
        assert_eq!(
            finding.status,
            BroadPhaseStatus::MinimumClearanceNotEstablished
        );
        assert_eq!(finding.aabb_separation_m, 1.0);
        assert!(finding.axis_overlap_m.is_none());
    }

    #[test]
    fn containment_and_zero_thickness_contact_only_flag_possible_interference() {
        let components = [
            component(1, [0.0; 3], [2.0; 3]),
            component(2, [0.5; 3], [1.5; 3]),
            component(3, [2.0, 0.0, 0.0], [2.0, 1.0, 1.0]),
        ];
        let report = assess_broad_phase_clearance(
            &components,
            &[pair(3, 1), pair(1, 2)],
            ClearanceTolerance::default(),
        )
        .unwrap();
        assert_eq!(report.findings.len(), 2);
        assert_eq!(report.findings[0].pair, pair(1, 2));
        assert_eq!(report.findings[0].axis_overlap_m, Some([1.0; 3]));
        assert_eq!(report.findings[1].pair, pair(1, 3));
        assert_eq!(report.findings[1].axis_overlap_m, Some([0.0, 1.0, 1.0]));
        for finding in report.findings {
            assert_eq!(finding.status, BroadPhaseStatus::PossibleInterference);
            assert_eq!(finding.aabb_separation_m, 0.0);
        }
    }

    #[test]
    fn rejects_invalid_bounds_and_tolerance() {
        assert_eq!(
            WorldAabb::new([0.0, f64::NAN, 0.0], [1.0; 3]),
            Err(ClearanceError::NonFiniteBounds { axis: 1 })
        );
        assert_eq!(
            WorldAabb::new([0.0; 3], [1.0, 1.0, MAX_ABS_WORLD_COORDINATE_M * 2.0]),
            Err(ClearanceError::BoundsOutOfRange { axis: 2 })
        );
        assert_eq!(
            WorldAabb::new([1.0, 0.0, 0.0], [0.0; 3]),
            Err(ClearanceError::InvertedBounds { axis: 0 })
        );
        for invalid in [
            -0.1,
            f64::NAN,
            f64::INFINITY,
            MAX_ABS_WORLD_COORDINATE_M * 2.0,
        ] {
            assert_eq!(
                ClearanceTolerance::new(invalid),
                Err(ClearanceError::InvalidTolerance)
            );
        }
    }

    #[test]
    fn rejects_invalid_component_and_pair_identity() {
        let a = component(1, [0.0; 3], [1.0; 3]);
        let b = component(2, [2.0; 3], [3.0; 3]);
        let tolerance = ClearanceTolerance::default();
        assert_eq!(
            ClearancePair::new(id(0), id(1)),
            Err(ClearanceError::NilComponentId)
        );
        assert_eq!(
            ClearancePair::new(id(1), id(1)),
            Err(ClearanceError::SameComponent {
                component_id: id(1)
            })
        );
        assert_eq!(
            assess_broad_phase_clearance(&[a], &[pair(1, 2)], tolerance),
            Err(ClearanceError::MissingComponent {
                component_id: id(2)
            })
        );
        assert_eq!(
            assess_broad_phase_clearance(&[a, b, a], &[pair(1, 2)], tolerance),
            Err(ClearanceError::DuplicateComponent {
                component_id: id(1)
            })
        );
        assert_eq!(
            assess_broad_phase_clearance(&[a, b], &[pair(1, 2), pair(2, 1)], tolerance),
            Err(ClearanceError::DuplicatePair {
                first: id(1),
                second: id(2)
            })
        );
        let nil = component(0, [0.0; 3], [1.0; 3]);
        assert_eq!(
            assess_broad_phase_clearance(&[a, b, nil], &[pair(1, 2)], tolerance),
            Err(ClearanceError::NilComponentId)
        );
        assert_eq!(
            assess_broad_phase_clearance(&[a, b], &[], tolerance),
            Err(ClearanceError::NoPairs)
        );
    }

    #[test]
    fn bounds_work_before_processing_entries() {
        let a = component(1, [0.0; 3], [1.0; 3]);
        let b = component(2, [2.0; 3], [3.0; 3]);
        let tolerance = ClearanceTolerance::default();
        assert_eq!(
            assess_broad_phase_clearance(
                &vec![a; MAX_CLEARANCE_COMPONENTS + 1],
                &[pair(1, 2)],
                tolerance
            ),
            Err(ClearanceError::TooManyComponents {
                actual: MAX_CLEARANCE_COMPONENTS + 1,
                limit: MAX_CLEARANCE_COMPONENTS,
            })
        );
        assert_eq!(
            assess_broad_phase_clearance(
                &[a, b],
                &vec![pair(1, 2); MAX_CLEARANCE_PAIRS + 1],
                tolerance
            ),
            Err(ClearanceError::TooManyPairs {
                actual: MAX_CLEARANCE_PAIRS + 1,
                limit: MAX_CLEARANCE_PAIRS,
            })
        );
    }
}
