//! Deterministic entity-to-constraint connectivity for planar sketches.
//!
//! This graph is deliberately independent of the numerical backend. It is the
//! stable partitioning boundary for the later component-local solver.

use std::collections::HashMap;

use mecha_domain::{Sketch, SketchConstraintKind};
use thiserror::Error;
use uuid::Uuid;

/// One connected constraint component, preserving source sketch ordering.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SketchConstraintComponent {
    /// Geometry entities participating in this component, in sketch order.
    pub entity_ids: Vec<Uuid>,
    /// Constraints touching this component, in sketch order.
    pub constraint_ids: Vec<Uuid>,
}

/// Invalid entity identity or reference while constructing a sketch graph.
#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum SketchDependencyError {
    #[error("sketch contains duplicate entity identity {0}")]
    DuplicateEntity(Uuid),
    #[error("constraint references missing sketch entity {0}")]
    MissingEntity(Uuid),
    #[error("sketch contains duplicate constraint identity {0}")]
    DuplicateConstraint(Uuid),
}

/// Partition a sketch into independent entity/constraint components.
///
/// Every entity appears exactly once, including unconstrained singleton
/// entities. A multi-entity constraint joins all entities it references.
/// Ordering is deterministic and follows the source sketch arrays; hash-map
/// iteration order is never observable.
pub fn partition_sketch_constraints(
    sketch: &Sketch,
) -> Result<Vec<SketchConstraintComponent>, SketchDependencyError> {
    let mut entity_indices = HashMap::with_capacity(sketch.entities.len());
    for (index, entity) in sketch.entities.iter().enumerate() {
        if entity_indices.insert(entity.id, index).is_some() {
            return Err(SketchDependencyError::DuplicateEntity(entity.id));
        }
    }

    let mut constraint_ids = HashMap::with_capacity(sketch.constraints.len());
    for constraint in &sketch.constraints {
        if constraint_ids.insert(constraint.id, ()).is_some() {
            return Err(SketchDependencyError::DuplicateConstraint(constraint.id));
        }
    }

    let mut parents = (0..sketch.entities.len()).collect::<Vec<_>>();
    let mut constraint_entities = Vec::with_capacity(sketch.constraints.len());

    for constraint in &sketch.constraints {
        let referenced = match &constraint.definition {
            SketchConstraintKind::Coincident { first, second }
            | SketchConstraintKind::Distance { first, second, .. }
            | SketchConstraintKind::HorizontalDistance { first, second, .. }
            | SketchConstraintKind::VerticalDistance { first, second, .. } => {
                vec![first.entity_id, second.entity_id]
            }
            SketchConstraintKind::Horizontal { entity_id }
            | SketchConstraintKind::Vertical { entity_id }
            | SketchConstraintKind::Radius { entity_id, .. }
            | SketchConstraintKind::Fixed { entity_id, .. } => vec![*entity_id],
            SketchConstraintKind::Parallel {
                first_entity_id,
                second_entity_id,
            }
            | SketchConstraintKind::Perpendicular {
                first_entity_id,
                second_entity_id,
            }
            | SketchConstraintKind::Equal {
                first_entity_id,
                second_entity_id,
            }
            | SketchConstraintKind::Angle {
                first_entity_id,
                second_entity_id,
                ..
            } => vec![*first_entity_id, *second_entity_id],
        };

        let mut indices = Vec::with_capacity(referenced.len());
        for entity_id in referenced {
            let index = *entity_indices
                .get(&entity_id)
                .ok_or(SketchDependencyError::MissingEntity(entity_id))?;
            indices.push(index);
        }
        if let Some((&first, rest)) = indices.split_first() {
            for &other in rest {
                union(&mut parents, first, other);
            }
        }
        constraint_entities.push(indices[0]);
    }

    let mut component_positions = HashMap::with_capacity(sketch.entities.len());
    let mut components: Vec<SketchConstraintComponent> = Vec::new();
    for (index, entity) in sketch.entities.iter().enumerate() {
        let root = find(&mut parents, index);
        let component_index = *component_positions.entry(root).or_insert_with(|| {
            components.push(SketchConstraintComponent {
                entity_ids: Vec::new(),
                constraint_ids: Vec::new(),
            });
            components.len() - 1
        });
        components[component_index].entity_ids.push(entity.id);
    }

    for (constraint, entity_index) in sketch.constraints.iter().zip(constraint_entities) {
        let root = find(&mut parents, entity_index);
        let component_index = component_positions[&root];
        components[component_index]
            .constraint_ids
            .push(constraint.id);
    }

    Ok(components)
}

fn find(parents: &mut [usize], mut index: usize) -> usize {
    let mut root = index;
    while parents[root] != root {
        root = parents[root];
    }
    while parents[index] != index {
        let next = parents[index];
        parents[index] = root;
        index = next;
    }
    root
}

fn union(parents: &mut [usize], first: usize, second: usize) {
    let first_root = find(parents, first);
    let second_root = find(parents, second);
    if first_root != second_root {
        // Always retain the earlier source entity as the representative.
        let (parent, child) = if first_root < second_root {
            (first_root, second_root)
        } else {
            (second_root, first_root)
        };
        parents[child] = parent;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        SketchConstraint, SketchEntity, SketchGeometry, SketchPointAnchor, SketchPointReference,
    };

    fn point() -> SketchEntity {
        SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        })
    }

    fn point_ref(entity_id: Uuid) -> SketchPointReference {
        SketchPointReference {
            entity_id,
            anchor: SketchPointAnchor::Point,
        }
    }

    #[test]
    fn disconnected_constraints_and_free_entities_form_stable_components() {
        let mut sketch = Sketch::new("Disconnected profiles", None);
        let a = point();
        let b = point();
        let c = point();
        let free = point();
        let ids = [a.id, b.id, c.id, free.id];
        sketch.entities.extend([a, b, c, free]);
        let ab = SketchConstraint::new(SketchConstraintKind::Coincident {
            first: point_ref(ids[0]),
            second: point_ref(ids[1]),
        });
        let bc = SketchConstraint::new(SketchConstraintKind::Distance {
            first: point_ref(ids[1]),
            second: point_ref(ids[2]),
            distance_m: 0.1,
        });
        let ab_id = ab.id;
        let bc_id = bc.id;
        sketch.constraints.extend([ab, bc]);

        let components = partition_sketch_constraints(&sketch).expect("valid dependency graph");
        assert_eq!(components.len(), 2);
        assert_eq!(components[0].entity_ids, ids[..3]);
        assert_eq!(components[0].constraint_ids, vec![ab_id, bc_id]);
        assert_eq!(components[1].entity_ids, vec![ids[3]]);
        assert!(components[1].constraint_ids.is_empty());
    }

    #[test]
    fn pair_constraints_join_entities_and_single_entity_constraints_stay_local() {
        let mut sketch = Sketch::new("Mixed constraints", None);
        let a = point();
        let b = point();
        let c = point();
        let ids = [a.id, b.id, c.id];
        sketch.entities.extend([a, b, c]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: ids[0],
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Parallel {
                first_entity_id: ids[0],
                second_entity_id: ids[1],
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: ids[2],
                reference_geometry: SketchGeometry::Point {
                    position_m: [0.0, 0.0],
                },
            }));

        let components =
            partition_sketch_constraints(&sketch).expect("valid dependency graph");
        assert_eq!(components.len(), 2);
        assert_eq!(components[0].entity_ids, ids[..2]);
        assert_eq!(components[0].constraint_ids.len(), 2);
        assert_eq!(components[1].entity_ids, vec![ids[2]]);
        assert_eq!(components[1].constraint_ids.len(), 1);
    }

    #[test]
    fn duplicate_constraint_identities_are_rejected() {
        let mut sketch = Sketch::new("Duplicate constraint identity", None);
        let entity = point();
        let entity_id = entity.id;
        sketch.entities.push(entity);
        let constraint = SketchConstraint::new(SketchConstraintKind::Fixed {
            entity_id,
            reference_geometry: SketchGeometry::Point {
                position_m: [0.0, 0.0],
            },
        });
        let duplicate_id = constraint.id;
        sketch.constraints.extend([constraint.clone(), constraint]);

        assert_eq!(
            partition_sketch_constraints(&sketch),
            Err(SketchDependencyError::DuplicateConstraint(duplicate_id))
        );
    }

    #[test]
    fn missing_references_fail_instead_of_silently_splitting_components() {
        let mut sketch = Sketch::new("Broken reference", None);
        let entity = point();
        let existing_id = entity.id;
        sketch.entities.push(entity);
        let missing_id = Uuid::new_v4();
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Coincident {
                first: point_ref(existing_id),
                second: point_ref(missing_id),
            }));

        assert_eq!(
            partition_sketch_constraints(&sketch),
            Err(SketchDependencyError::MissingEntity(missing_id))
        );
    }
}
