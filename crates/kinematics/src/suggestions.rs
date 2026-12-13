//! Deterministic, evidence-based geometric joint-candidate screening.
//!
//! This module does not create joints or infer source identity. It compares
//! analytic cylindrical features supplied by a CAD adapter and returns ranked
//! coaxial-alignment hypotheses for explicit user review. Feature IDs are
//! ephemeral and must be scoped to the exact source asset and definition.

use crate::JointKind;
use std::{cmp::Ordering, collections::BinaryHeap};
use thiserror::Error;
use uuid::Uuid;

const AXIS_UNIT_TOLERANCE: f64 = 1.0e-6;
const JOINT_CANDIDATE_KINDS: [JointKind; 3] = [
    JointKind::Revolute,
    JointKind::Prismatic,
    JointKind::Cylindrical,
];

/// One cylindrical face/feature expressed in the MechaLab assembly frame.
///
/// `axial_extent_m` is measured along `axis_direction` from
/// `axis_origin_m`. The feature ID is not a persistent identity across source
/// revisions; it is meaningful only within its source definition and digest.
#[derive(Clone, Debug, PartialEq)]
pub struct CylindricalAxisFeature {
    pub component_id: Uuid,
    pub source_asset_sha256: String,
    pub source_occurrence_id: String,
    pub source_definition_id: String,
    pub source_feature_id: String,
    pub axis_origin_m: [f64; 3],
    pub axis_direction: [f64; 3],
    pub radius_m: f64,
    pub axial_extent_m: [f64; 2],
}

/// Explicit screening tolerances. These are not solver tolerances and do not
/// prove contact, fit, or a mechanical joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointSuggestionTolerance {
    pub max_axis_angle_rad: f64,
    pub max_axis_offset_m: f64,
    pub max_radius_difference_m: f64,
    pub min_axial_overlap_m: f64,
}

impl JointSuggestionTolerance {
    #[must_use]
    pub const fn new(
        max_axis_angle_rad: f64,
        max_axis_offset_m: f64,
        max_radius_difference_m: f64,
        min_axial_overlap_m: f64,
    ) -> Self {
        Self {
            max_axis_angle_rad,
            max_axis_offset_m,
            max_radius_difference_m,
            min_axial_overlap_m,
        }
    }

    fn validate(self) -> Result<(), JointSuggestionError> {
        if !self.max_axis_angle_rad.is_finite()
            || !(0.0..=std::f64::consts::FRAC_PI_2).contains(&self.max_axis_angle_rad)
            || !self.max_axis_offset_m.is_finite()
            || self.max_axis_offset_m < 0.0
            || !self.max_radius_difference_m.is_finite()
            || self.max_radius_difference_m < 0.0
            || !self.min_axial_overlap_m.is_finite()
            || self.min_axial_overlap_m <= 0.0
        {
            return Err(JointSuggestionError::InvalidTolerance);
        }
        Ok(())
    }
}

/// Hard work limits for pairwise feature screening.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct JointSuggestionLimits {
    pub max_features: usize,
    pub max_pair_evaluations: usize,
    pub max_candidates: usize,
}

impl Default for JointSuggestionLimits {
    fn default() -> Self {
        Self {
            max_features: 4_096,
            max_pair_evaluations: 2_000_000,
            max_candidates: 10_000,
        }
    }
}

/// Evidence retained with each candidate. Residuals are measured in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoaxialAlignmentEvidence {
    pub axis_angle_rad: f64,
    pub axis_offset_m: f64,
    pub radius_difference_m: f64,
    pub axial_overlap_m: f64,
    pub tolerance: JointSuggestionTolerance,
}

/// A ranked hypothesis, not an imported or committed joint.
///
/// The possible joint kinds are deliberately a set: cylindrical geometry alone
/// cannot distinguish revolute, prismatic, and cylindrical freedom.
#[derive(Clone, Debug, PartialEq)]
pub struct JointSuggestion {
    pub component_a_id: Uuid,
    pub component_b_id: Uuid,
    pub source_asset_sha256_a: String,
    pub source_asset_sha256_b: String,
    pub occurrence_a_id: String,
    pub occurrence_b_id: String,
    pub definition_a_id: String,
    pub definition_b_id: String,
    pub feature_a_id: String,
    pub feature_b_id: String,
    pub candidate_joint_kinds: Vec<JointKind>,
    pub evidence: CoaxialAlignmentEvidence,
    /// Largest normalized residual across angular, axis-offset and radius tests.
    /// Lower is better; this is not a probability or confidence percentage.
    pub normalized_worst_residual: f64,
    /// Sum of the three normalized residuals. Lower is better.
    pub normalized_total_residual: f64,
}

#[derive(Clone, Debug, Error, PartialEq)]
pub enum JointSuggestionError {
    #[error("joint suggestion tolerances are invalid")]
    InvalidTolerance,
    #[error("joint suggestion limits are invalid")]
    InvalidLimits,
    #[error(
        "cylindrical feature {feature_id:?} on occurrence {occurrence_id:?} is invalid: {reason}"
    )]
    InvalidFeature {
        component_id: Uuid,
        occurrence_id: String,
        feature_id: String,
        reason: &'static str,
    },
    #[error("duplicate cylindrical feature {feature_id:?} on occurrence {occurrence_id:?}")]
    DuplicateFeature {
        component_id: Uuid,
        occurrence_id: String,
        feature_id: String,
    },
    #[error("joint suggestion pair budget exceeded: {actual} pairs > {limit}")]
    PairBudgetExceeded { actual: usize, limit: usize },
}

/// Return deterministic coaxial-cylinder alignment candidates.
///
/// Feature coordinates must already be transformed into one common MechaLab
/// assembly frame, in meters. Features owned by the same persisted project component UUID are never paired.
/// The result only identifies compatible axis evidence; the caller must ask the
/// user to choose a joint kind and mating-frame placement.
pub fn suggest_coaxial_joint_candidates(
    features: &[CylindricalAxisFeature],
    tolerance: JointSuggestionTolerance,
    limits: JointSuggestionLimits,
) -> Result<Vec<JointSuggestion>, JointSuggestionError> {
    tolerance.validate()?;
    if limits.max_features == 0
        || limits.max_pair_evaluations == 0
        || features.len() > limits.max_features
    {
        return Err(JointSuggestionError::InvalidLimits);
    }

    let pair_count = features
        .len()
        .checked_mul(features.len().saturating_sub(1))
        .and_then(|count| count.checked_div(2))
        .ok_or(JointSuggestionError::InvalidLimits)?;
    if pair_count > limits.max_pair_evaluations {
        return Err(JointSuggestionError::PairBudgetExceeded {
            actual: pair_count,
            limit: limits.max_pair_evaluations,
        });
    }

    let mut ordered: Vec<&CylindricalAxisFeature> = features.iter().collect();
    for feature in &ordered {
        validate_feature(feature)?;
    }
    ordered.sort_by(|a, b| {
        a.component_id
            .cmp(&b.component_id)
            .then_with(|| a.source_asset_sha256.cmp(&b.source_asset_sha256))
            .then_with(|| a.source_occurrence_id.cmp(&b.source_occurrence_id))
            .then_with(|| a.source_feature_id.cmp(&b.source_feature_id))
            .then_with(|| a.source_definition_id.cmp(&b.source_definition_id))
    });
    for pair in ordered.windows(2) {
        if pair[0].component_id == pair[1].component_id
            && pair[0].source_asset_sha256 == pair[1].source_asset_sha256
            && pair[0].source_feature_id == pair[1].source_feature_id
        {
            return Err(JointSuggestionError::DuplicateFeature {
                component_id: pair[0].component_id,
                occurrence_id: pair[0].source_occurrence_id.clone(),
                feature_id: pair[0].source_feature_id.clone(),
            });
        }
    }

    if limits.max_candidates == 0 {
        return Ok(Vec::new());
    }
    let mut best = BinaryHeap::with_capacity(limits.max_candidates.min(pair_count));
    for (index_a, a) in ordered.iter().enumerate() {
        for b in ordered.iter().skip(index_a + 1) {
            if a.component_id == b.component_id {
                continue;
            }
            if let Some(suggestion) = compare_features(a, b, tolerance) {
                let ranked = RankedSuggestion(suggestion);
                if best.len() < limits.max_candidates {
                    best.push(ranked);
                } else if best.peek().is_some_and(|worst| ranked < *worst) {
                    best.pop();
                    best.push(ranked);
                }
            }
        }
    }

    let mut suggestions: Vec<_> = best.into_iter().map(|ranked| ranked.0).collect();
    suggestions.sort_by(compare_suggestions);
    Ok(suggestions)
}

fn compare_suggestions(a: &JointSuggestion, b: &JointSuggestion) -> Ordering {
    a.normalized_worst_residual
        .total_cmp(&b.normalized_worst_residual)
        .then_with(|| {
            a.normalized_total_residual
                .total_cmp(&b.normalized_total_residual)
        })
        .then_with(|| {
            b.evidence
                .axial_overlap_m
                .total_cmp(&a.evidence.axial_overlap_m)
        })
        .then_with(|| a.component_a_id.cmp(&b.component_a_id))
        .then_with(|| a.component_b_id.cmp(&b.component_b_id))
        .then_with(|| a.source_asset_sha256_a.cmp(&b.source_asset_sha256_a))
        .then_with(|| a.source_asset_sha256_b.cmp(&b.source_asset_sha256_b))
        .then_with(|| a.occurrence_a_id.cmp(&b.occurrence_a_id))
        .then_with(|| a.occurrence_b_id.cmp(&b.occurrence_b_id))
        .then_with(|| a.feature_a_id.cmp(&b.feature_a_id))
        .then_with(|| a.feature_b_id.cmp(&b.feature_b_id))
        .then_with(|| a.definition_a_id.cmp(&b.definition_a_id))
        .then_with(|| a.definition_b_id.cmp(&b.definition_b_id))
        .then_with(|| {
            a.evidence
                .axis_angle_rad
                .total_cmp(&b.evidence.axis_angle_rad)
        })
        .then_with(|| {
            a.evidence
                .axis_offset_m
                .total_cmp(&b.evidence.axis_offset_m)
        })
        .then_with(|| {
            a.evidence
                .radius_difference_m
                .total_cmp(&b.evidence.radius_difference_m)
        })
        .then_with(|| {
            a.evidence
                .tolerance
                .max_axis_angle_rad
                .total_cmp(&b.evidence.tolerance.max_axis_angle_rad)
        })
        .then_with(|| {
            a.evidence
                .tolerance
                .max_axis_offset_m
                .total_cmp(&b.evidence.tolerance.max_axis_offset_m)
        })
        .then_with(|| {
            a.evidence
                .tolerance
                .max_radius_difference_m
                .total_cmp(&b.evidence.tolerance.max_radius_difference_m)
        })
        .then_with(|| {
            a.evidence
                .tolerance
                .min_axial_overlap_m
                .total_cmp(&b.evidence.tolerance.min_axial_overlap_m)
        })
}

struct RankedSuggestion(JointSuggestion);

impl PartialEq for RankedSuggestion {
    fn eq(&self, other: &Self) -> bool {
        compare_suggestions(&self.0, &other.0) == Ordering::Equal
    }
}

impl Eq for RankedSuggestion {}

impl PartialOrd for RankedSuggestion {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for RankedSuggestion {
    fn cmp(&self, other: &Self) -> Ordering {
        compare_suggestions(&self.0, &other.0)
    }
}

fn validate_feature(feature: &CylindricalAxisFeature) -> Result<(), JointSuggestionError> {
    let invalid = |reason| JointSuggestionError::InvalidFeature {
        component_id: feature.component_id,
        occurrence_id: feature.source_occurrence_id.clone(),
        feature_id: feature.source_feature_id.clone(),
        reason,
    };
    if feature.component_id.is_nil() {
        return Err(invalid("project component UUID must not be nil"));
    }
    if feature.source_occurrence_id.trim().is_empty()
        || feature.source_definition_id.trim().is_empty()
        || feature.source_feature_id.trim().is_empty()
    {
        return Err(invalid(
            "source occurrence, definition, and feature IDs are required",
        ));
    }
    if feature.source_asset_sha256.len() != 64
        || !feature
            .source_asset_sha256
            .bytes()
            .all(|byte| byte.is_ascii_hexdigit() && !byte.is_ascii_uppercase())
    {
        return Err(invalid(
            "source asset SHA-256 must contain 64 hexadecimal characters",
        ));
    }
    if feature
        .axis_origin_m
        .iter()
        .chain(feature.axis_direction.iter())
        .any(|value| !value.is_finite())
    {
        return Err(invalid("axis coordinates must be finite"));
    }
    let direction_length = vector_length(feature.axis_direction);
    if (direction_length - 1.0).abs() > AXIS_UNIT_TOLERANCE {
        return Err(invalid("axis direction must be a unit vector"));
    }
    if !feature.radius_m.is_finite() || feature.radius_m <= 0.0 {
        return Err(invalid("cylinder radius must be finite and positive"));
    }
    if feature
        .axial_extent_m
        .iter()
        .any(|value| !value.is_finite())
        || feature.axial_extent_m[0] >= feature.axial_extent_m[1]
    {
        return Err(invalid("axial extent must be finite and increasing"));
    }
    Ok(())
}

fn compare_features(
    a: &CylindricalAxisFeature,
    b: &CylindricalAxisFeature,
    tolerance: JointSuggestionTolerance,
) -> Option<JointSuggestion> {
    let direction_dot = dot(a.axis_direction, b.axis_direction).clamp(-1.0, 1.0);
    let axis_angle_rad = direction_dot.abs().acos();
    let origin_delta = subtract(b.axis_origin_m, a.axis_origin_m);
    let axis_offset_m = vector_length(cross(origin_delta, a.axis_direction));
    let radius_difference_m = (a.radius_m - b.radius_m).abs();

    let a_start = dot(a.axis_origin_m, a.axis_direction) + a.axial_extent_m[0];
    let a_end = dot(a.axis_origin_m, a.axis_direction) + a.axial_extent_m[1];
    let b_start = dot(b.axis_origin_m, a.axis_direction) + direction_dot * b.axial_extent_m[0];
    let b_end = dot(b.axis_origin_m, a.axis_direction) + direction_dot * b.axial_extent_m[1];
    let overlap_m = a_end.min(b_start.max(b_end)) - a_start.max(b_start.min(b_end));

    if axis_angle_rad > tolerance.max_axis_angle_rad
        || axis_offset_m > tolerance.max_axis_offset_m
        || radius_difference_m > tolerance.max_radius_difference_m
        || overlap_m < tolerance.min_axial_overlap_m
    {
        return None;
    }

    let normalized_angle = normalized_residual(axis_angle_rad, tolerance.max_axis_angle_rad);
    let normalized_offset = normalized_residual(axis_offset_m, tolerance.max_axis_offset_m);
    let normalized_radius =
        normalized_residual(radius_difference_m, tolerance.max_radius_difference_m);
    let normalized_worst_residual = normalized_angle
        .max(normalized_offset)
        .max(normalized_radius);
    let normalized_total_residual = normalized_angle + normalized_offset + normalized_radius;

    Some(JointSuggestion {
        component_a_id: a.component_id,
        component_b_id: b.component_id,
        source_asset_sha256_a: a.source_asset_sha256.clone(),
        source_asset_sha256_b: b.source_asset_sha256.clone(),
        occurrence_a_id: a.source_occurrence_id.clone(),
        occurrence_b_id: b.source_occurrence_id.clone(),
        definition_a_id: a.source_definition_id.clone(),
        definition_b_id: b.source_definition_id.clone(),
        feature_a_id: a.source_feature_id.clone(),
        feature_b_id: b.source_feature_id.clone(),
        candidate_joint_kinds: JOINT_CANDIDATE_KINDS.to_vec(),
        evidence: CoaxialAlignmentEvidence {
            axis_angle_rad,
            axis_offset_m,
            radius_difference_m,
            axial_overlap_m: overlap_m,
            tolerance,
        },
        normalized_worst_residual,
        normalized_total_residual,
    })
}

fn normalized_residual(value: f64, tolerance: f64) -> f64 {
    if tolerance == 0.0 {
        0.0
    } else {
        value / tolerance
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn subtract(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vector_length(value: [f64; 3]) -> f64 {
    dot(value, value).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn owner(id: u128, occurrence: &str) -> (Uuid, &str) {
        (Uuid::from_u128(id), occurrence)
    }

    fn feature(
        owner: (Uuid, &str),
        definition: &str,
        feature: &str,
        origin: [f64; 3],
        direction: [f64; 3],
        radius: f64,
        extent: [f64; 2],
    ) -> CylindricalAxisFeature {
        CylindricalAxisFeature {
            component_id: owner.0,
            source_asset_sha256: "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
                .to_owned(),
            source_occurrence_id: owner.1.to_owned(),
            source_definition_id: definition.to_owned(),
            source_feature_id: feature.to_owned(),
            axis_origin_m: origin,
            axis_direction: direction,
            radius_m: radius,
            axial_extent_m: extent,
        }
    }

    fn tolerance() -> JointSuggestionTolerance {
        JointSuggestionTolerance::new(1.0_f64.to_radians(), 0.0001, 0.0001, 0.005)
    }

    #[test]
    fn suggests_coaxial_cylindrical_alignment_without_guessing_joint_kind() {
        let features = [
            feature(
                owner(1, "occurrence-a"),
                "definition-a",
                "cylinder-1",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(2, "occurrence-b"),
                "definition-b",
                "cylinder-2",
                [0.00002, 0.0, 0.005],
                [0.0, 0.0, -1.0],
                0.01005,
                [-0.015, 0.0],
            ),
        ];
        let suggestions = suggest_coaxial_joint_candidates(
            &features,
            tolerance(),
            JointSuggestionLimits::default(),
        )
        .unwrap();
        assert_eq!(suggestions.len(), 1);
        let suggestion = &suggestions[0];
        assert_eq!(suggestion.occurrence_a_id, "occurrence-a");
        assert_eq!(suggestion.occurrence_b_id, "occurrence-b");
        assert_eq!(
            suggestion.candidate_joint_kinds,
            [
                JointKind::Revolute,
                JointKind::Prismatic,
                JointKind::Cylindrical
            ]
        );
        assert!(suggestion.evidence.axis_angle_rad.abs() < 1.0e-12);
        assert!((suggestion.evidence.axis_offset_m - 0.00002).abs() < 1.0e-12);
        assert!((suggestion.evidence.axial_overlap_m - 0.015).abs() < 1.0e-12);
        assert!(suggestion.normalized_worst_residual <= 1.0);
    }

    #[test]
    fn ignores_features_on_the_same_occurrence_and_preserves_reused_definitions() {
        let features = [
            feature(
                owner(3, "same-instance"),
                "shared-part",
                "bore-a",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(3, "same-instance"),
                "shared-part",
                "bore-b",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(4, "second-instance"),
                "shared-part",
                "bore-a",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
        ];
        let suggestions = suggest_coaxial_joint_candidates(
            &features,
            tolerance(),
            JointSuggestionLimits::default(),
        )
        .unwrap();
        assert_eq!(suggestions.len(), 2);
        assert!(suggestions.iter().all(|item| {
            item.definition_a_id == "shared-part" && item.definition_b_id == "shared-part"
        }));
        assert!(
            suggestions
                .iter()
                .all(|item| item.occurrence_a_id != item.occurrence_b_id)
        );
    }

    #[test]
    fn rejects_axis_angle_offset_radius_and_insufficient_overlap() {
        let base = feature(
            owner(5, "a"),
            "da",
            "fa",
            [0.0; 3],
            [0.0, 0.0, 1.0],
            0.01,
            [0.0, 0.02],
        );
        let cases = [
            feature(
                owner(6, "b"),
                "db",
                "angle",
                [0.0; 3],
                [0.0, 0.1, 0.99_f64.sqrt()],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(6, "b"),
                "db",
                "offset",
                [0.001; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(6, "b"),
                "db",
                "radius",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.02,
                [0.0, 0.02],
            ),
            feature(
                owner(6, "b"),
                "db",
                "no-overlap",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.03, 0.05],
            ),
        ];
        for other in cases {
            assert!(
                suggest_coaxial_joint_candidates(
                    &[base.clone(), other],
                    tolerance(),
                    JointSuggestionLimits::default(),
                )
                .unwrap()
                .is_empty()
            );
        }
    }

    #[test]
    fn identical_source_occurrence_ids_from_separate_project_components_remain_distinct() {
        let mut first = feature(
            owner(8, "root/instance"),
            "definition",
            "cylinder",
            [0.0; 3],
            [0.0, 0.0, 1.0],
            0.01,
            [0.0, 0.02],
        );
        let mut second = first.clone();
        second.component_id = Uuid::from_u128(9);
        let suggestions = suggest_coaxial_joint_candidates(
            &[first.clone(), second.clone()],
            tolerance(),
            JointSuggestionLimits::default(),
        )
        .unwrap();
        assert_eq!(suggestions.len(), 1);
        assert_ne!(suggestions[0].component_a_id, suggestions[0].component_b_id);
        assert_eq!(
            suggestions[0].source_asset_sha256_a,
            suggestions[0].source_asset_sha256_b
        );
        first.source_asset_sha256 = "not-a-digest".to_owned();
        assert!(matches!(
            suggest_coaxial_joint_candidates(
                &[first],
                tolerance(),
                JointSuggestionLimits::default()
            ),
            Err(JointSuggestionError::InvalidFeature { .. })
        ));
    }

    #[test]
    fn output_order_is_independent_of_feature_input_order() {
        let a = feature(
            owner(5, "a"),
            "da",
            "fa",
            [0.0; 3],
            [0.0, 0.0, 1.0],
            0.01,
            [0.0, 0.02],
        );
        let b = feature(
            owner(6, "b"),
            "db",
            "fb",
            [0.0; 3],
            [0.0, 0.0, 1.0],
            0.01,
            [0.0, 0.02],
        );
        let c = feature(
            owner(7, "c"),
            "dc",
            "fc",
            [0.00001, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            0.01001,
            [0.0, 0.02],
        );
        let first = suggest_coaxial_joint_candidates(
            &[a.clone(), b.clone(), c.clone()],
            tolerance(),
            JointSuggestionLimits::default(),
        )
        .unwrap();
        let second = suggest_coaxial_joint_candidates(
            &[c, a, b],
            tolerance(),
            JointSuggestionLimits::default(),
        )
        .unwrap();
        assert_eq!(first, second);
    }

    #[test]
    fn candidate_limit_keeps_the_best_ranked_results_without_unbounded_storage() {
        let features = [
            feature(
                owner(5, "a"),
                "da",
                "fa",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(6, "b"),
                "db",
                "fb",
                [0.00005, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(7, "c"),
                "dc",
                "fc",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
        ];
        let all = suggest_coaxial_joint_candidates(
            &features,
            tolerance(),
            JointSuggestionLimits::default(),
        )
        .unwrap();
        let limited = suggest_coaxial_joint_candidates(
            &features,
            tolerance(),
            JointSuggestionLimits {
                max_features: 3,
                max_pair_evaluations: 3,
                max_candidates: 1,
            },
        )
        .unwrap();
        assert_eq!(limited.len(), 1);
        assert_eq!(limited[0], all[0]);
    }

    #[test]
    fn invalid_features_tolerances_and_pair_budgets_are_rejected() {
        let invalid = feature(
            owner(5, "a"),
            "da",
            "fa",
            [0.0; 3],
            [0.0, 0.0, 2.0],
            0.01,
            [0.0, 0.02],
        );
        assert!(matches!(
            suggest_coaxial_joint_candidates(
                &[invalid],
                tolerance(),
                JointSuggestionLimits::default()
            ),
            Err(JointSuggestionError::InvalidFeature { .. })
        ));
        assert_eq!(
            suggest_coaxial_joint_candidates(
                &[],
                JointSuggestionTolerance::new(f64::NAN, 0.0, 0.0, 0.01),
                JointSuggestionLimits::default()
            ),
            Err(JointSuggestionError::InvalidTolerance)
        );
        let features = [
            feature(
                owner(5, "a"),
                "da",
                "fa",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(6, "b"),
                "db",
                "fb",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
            feature(
                owner(7, "c"),
                "dc",
                "fc",
                [0.0; 3],
                [0.0, 0.0, 1.0],
                0.01,
                [0.0, 0.02],
            ),
        ];
        assert!(matches!(
            suggest_coaxial_joint_candidates(
                &features,
                tolerance(),
                JointSuggestionLimits {
                    max_features: 3,
                    max_pair_evaluations: 2,
                    max_candidates: 10,
                }
            ),
            Err(JointSuggestionError::PairBudgetExceeded {
                actual: 3,
                limit: 2
            })
        ));
    }
}
