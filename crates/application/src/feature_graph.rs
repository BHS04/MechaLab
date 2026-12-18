//! Deterministic dependency planning for persistent parametric features.
//!
//! This module deliberately does not evaluate geometry. It produces a stable
//! order that a background recompute coordinator can consume.

use mecha_domain::{ExtrudeFeature, ExtrudeOperation};
use std::collections::{BTreeSet, HashMap};
use thiserror::Error;
use uuid::Uuid;

#[derive(Clone, Debug, Error, Eq, PartialEq)]
pub enum FeatureGraphError {
    #[error("duplicate feature identity {0}")]
    DuplicateFeature(Uuid),
    #[error("feature {feature_id} depends on missing target feature {target_feature_id}")]
    MissingDependency {
        feature_id: Uuid,
        target_feature_id: Uuid,
    },
    #[error("parametric feature dependency cycle includes feature {0}")]
    DependencyCycle(Uuid),
}

/// A deterministic upstream-before-downstream evaluation order.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FeatureEvaluationPlan {
    pub ordered_feature_ids: Vec<Uuid>,
}

impl FeatureEvaluationPlan {
    /// Build a topological evaluation plan. Independent features are ordered by
    /// UUID, so source vector order and hash-map iteration cannot affect results.
    pub fn build(features: &[ExtrudeFeature]) -> Result<Self, FeatureGraphError> {
        let mut by_id = HashMap::with_capacity(features.len());
        for feature in features {
            if by_id.insert(feature.id, feature).is_some() {
                return Err(FeatureGraphError::DuplicateFeature(feature.id));
            }
        }

        let mut indegree = HashMap::with_capacity(features.len());
        let mut dependencies = HashMap::with_capacity(features.len());
        let mut dependents: HashMap<Uuid, Vec<Uuid>> =
            HashMap::with_capacity(features.len());
        for feature in features {
            let dependency = match feature.operation {
                ExtrudeOperation::NewSolid => None,
                ExtrudeOperation::Pocket { target_feature_id } => Some(target_feature_id),
            };
            indegree.insert(feature.id, if dependency.is_some() { 1 } else { 0 });
            dependencies.insert(feature.id, dependency);
            if let Some(target_feature_id) = dependency {
                if !by_id.contains_key(&target_feature_id) {
                    return Err(FeatureGraphError::MissingDependency {
                        feature_id: feature.id,
                        target_feature_id,
                    });
                }
                dependents
                    .entry(target_feature_id)
                    .or_default()
                    .push(feature.id);
            }
        }

        for children in dependents.values_mut() {
            children.sort_unstable();
        }

        let mut ready = BTreeSet::new();
        for feature in features {
            if indegree[&feature.id] == 0 {
                ready.insert(feature.id);
            }
        }

        let mut ordered_feature_ids = Vec::with_capacity(features.len());
        while let Some(next) = ready.pop_first() {
            ordered_feature_ids.push(next);
            if let Some(children) = dependents.get(&next) {
                for child in children {
                    let degree = indegree
                        .get_mut(child)
                        .expect("every dependent is a known feature");
                    *degree -= 1;
                    if *degree == 0 {
                        ready.insert(*child);
                    }
                }
            }
        }

        if ordered_feature_ids.len() != features.len() {
            let residual: BTreeSet<_> = features
                .iter()
                .filter(|feature| indegree[&feature.id] > 0)
                .map(|feature| feature.id)
                .collect();
            let mut cycle_id = None;
            for start in &residual {
                let mut path = Vec::new();
                let mut positions = HashMap::new();
                let mut current = *start;
                loop {
                    if let Some(position) = positions.get(&current).copied() {
                        cycle_id = path.get(position).copied();
                        break;
                    }
                    positions.insert(current, path.len());
                    path.push(current);
                    let Some(next) = dependencies.get(&current).copied().flatten() else {
                        break;
                    };
                    if !residual.contains(&next) {
                        break;
                    }
                    current = next;
                }
                if cycle_id.is_some() {
                    break;
                }
            }
            return Err(FeatureGraphError::DependencyCycle(
                cycle_id.expect("Kahn's residual graph must contain a cycle"),
            ));
        }

        Ok(Self {
            ordered_feature_ids,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::ExtrudeFeature;

    fn feature(id: u128, operation: ExtrudeOperation) -> ExtrudeFeature {
        let mut feature = ExtrudeFeature::new(
            format!("Feature {id}"),
            Uuid::from_u128(1000 + id),
            None,
            Vec::new(),
            "0".repeat(64),
            0.01,
        );
        feature.id = Uuid::from_u128(id);
        feature.operation = operation;
        feature
    }

    #[test]
    fn upstream_target_is_ordered_before_pocket_even_when_input_is_reversed() {
        let target = feature(1, ExtrudeOperation::NewSolid);
        let pocket = feature(
            2,
            ExtrudeOperation::Pocket {
                target_feature_id: target.id,
            },
        );
        let plan = FeatureEvaluationPlan::build(&[pocket, target.clone()]).unwrap();
        assert_eq!(plan.ordered_feature_ids, vec![target.id, Uuid::from_u128(2)]);
    }

    #[test]
    fn independent_features_have_stable_uuid_order() {
        let high = feature(20, ExtrudeOperation::NewSolid);
        let low = feature(10, ExtrudeOperation::NewSolid);
        let first = FeatureEvaluationPlan::build(&[high.clone(), low.clone()]).unwrap();
        let second = FeatureEvaluationPlan::build(&[low.clone(), high.clone()]).unwrap();
        assert_eq!(first, second);
        assert_eq!(
            first.ordered_feature_ids,
            vec![low.id, high.id]
        );
    }

    #[test]
    fn rejects_missing_dependency() {
        let pocket = feature(
            2,
            ExtrudeOperation::Pocket {
                target_feature_id: Uuid::from_u128(99),
            },
        );
        assert!(matches!(
            FeatureEvaluationPlan::build(&[pocket]),
            Err(FeatureGraphError::MissingDependency { .. })
        ));
    }

    #[test]
    fn rejects_dependency_cycles() {
        let first = feature(
            1,
            ExtrudeOperation::Pocket {
                target_feature_id: Uuid::from_u128(2),
            },
        );
        let second = feature(
            2,
            ExtrudeOperation::Pocket {
                target_feature_id: Uuid::from_u128(1),
            },
        );
        assert!(matches!(
            FeatureEvaluationPlan::build(&[first, second]),
            Err(FeatureGraphError::DependencyCycle(_))
        ));
    }

    #[test]
    fn cycle_diagnostic_does_not_mistake_a_downstream_node_for_the_cycle() {
        let first = feature(
            10,
            ExtrudeOperation::Pocket {
                target_feature_id: Uuid::from_u128(20),
            },
        );
        let second = feature(
            20,
            ExtrudeOperation::Pocket {
                target_feature_id: Uuid::from_u128(10),
            },
        );
        let downstream = feature(
            1,
            ExtrudeOperation::Pocket {
                target_feature_id: Uuid::from_u128(10),
            },
        );
        assert_eq!(
            FeatureEvaluationPlan::build(&[downstream, first, second]),
            Err(FeatureGraphError::DependencyCycle(Uuid::from_u128(10)))
        );
    }

    #[test]
    fn rejects_duplicate_feature_ids() {
        let first = feature(1, ExtrudeOperation::NewSolid);
        let duplicate = feature(1, ExtrudeOperation::NewSolid);
        assert_eq!(
            FeatureEvaluationPlan::build(&[first, duplicate]),
            Err(FeatureGraphError::DuplicateFeature(Uuid::from_u128(1)))
        );
    }
}
