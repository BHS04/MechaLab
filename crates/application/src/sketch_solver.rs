//! Bounded nonlinear planar sketch constraint solving.
//!
//! The solver returns a proposed sketch and diagnostics. It never mutates a
//! project document or commits a command. Callers must preview and explicitly
//! apply the proposal through the revision-checked document session.

use std::collections::{HashMap, HashSet};

use crate::sketch_dependency::SketchDependencyError;
use crate::sketch_dependency::partition_sketch_constraints;

use crate::sketch::{
    SketchConstraintResidual, SketchQueryError, SketchQueryTolerance, SketchResidualUnit,
    evaluate_sketch_constraint, resolve_sketch_point_reference, sketch_translation_group,
    translated_sketch_entity,
};
use crate::{CommandReceipt, DocumentCommand, DocumentSession, SessionError};
use mecha_domain::{Sketch, SketchConstraint, SketchConstraintKind, SketchEntity, SketchGeometry};
use thiserror::Error;
use uuid::Uuid;

/// Numerical and convergence settings for a sketch solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchSolveSettings {
    /// Maximum accepted solver iterations.
    pub max_iterations: usize,
    /// Upper bound on scalar geometry parameters in the dense system.
    pub maximum_parameters: usize,
    /// Upper bound on scalar residual equations in the dense system.
    pub maximum_equations: usize,
    /// Initial Levenberg–Marquardt damping parameter.
    pub initial_damping: f64,
    pub maximum_damping: f64,
    pub finite_difference_step: f64,
    pub length_scale_m: f64,
    pub angle_scale_rad: f64,
    pub dimensionless_scale: f64,
    pub length_tolerance_m: f64,
    pub angle_tolerance_rad: f64,
    pub dimensionless_tolerance: f64,
    pub rank_tolerance: f64,
    pub step_tolerance: f64,
}

impl Default for SketchSolveSettings {
    fn default() -> Self {
        Self {
            max_iterations: 40,
            maximum_parameters: 128,
            maximum_equations: 512,
            initial_damping: 1.0e-3,
            maximum_damping: 1.0e12,
            finite_difference_step: 1.0e-6,
            length_scale_m: 0.01,
            angle_scale_rad: 1.0,
            dimensionless_scale: 1.0,
            length_tolerance_m: 1.0e-9,
            angle_tolerance_rad: 1.0e-9,
            dimensionless_tolerance: 1.0e-9,
            rank_tolerance: 1.0e-8,
            step_tolerance: 1.0e-10,
        }
    }
}

/// Final state of a solve attempt.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchSolveStatus {
    SolvedFullyConstrained,
    SolvedUnderconstrained,
    Stagnated,
    IterationLimit,
    NoConstraints,
}

/// One scalar equation before objective scaling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchSolveResidual {
    pub constraint_id: Uuid,
    pub component_index: usize,
    pub value: f64,
    pub unit: SketchResidualUnit,
    pub satisfied: bool,
}

/// A non-mutating solve proposal and numerical diagnostics.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchSolveResult {
    pub sketch: Sketch,
    pub status: SketchSolveStatus,
    pub iterations: usize,
    pub equation_count: usize,
    pub satisfied_equation_count: usize,
    pub jacobian_rank: usize,
    pub remaining_degrees_of_freedom: usize,
    pub redundant_equation_count: usize,
    pub scaled_residual_norm: f64,
    pub maximum_scaled_residual: f64,
    pub final_damping: f64,
    pub residuals: Vec<SketchSolveResidual>,
}

/// Invalid settings or unsupported numerical state.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum SketchSolveError {
    #[error("sketch solver settings are invalid")]
    InvalidSettings,
    #[error("sketch parameter vector contains a non-finite value")]
    NonFiniteParameters,
    #[error("sketch constraint evaluation failed: {0}")]
    Query(#[from] SketchQueryError),
    #[error("sketch dependency graph is invalid: {0}")]
    Dependency(#[from] SketchDependencyError),
    #[error("sketch constraint system changed its equation count during evaluation")]
    UnstableEquationCount,
    #[error("selected entity is missing or belongs to a Fixed constraint group")]
    TranslationGroupLocked,
    #[error(
        "sketch solve resource limit exceeded: {parameters} parameters and {equations} equations (limits {maximum_parameters} and {maximum_equations})"
    )]
    ResourceLimitExceeded {
        parameters: usize,
        equations: usize,
        maximum_parameters: usize,
        maximum_equations: usize,
    },
}

/// A solve proposal tied to the document revision it was computed from.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchSolvePreview {
    /// Sketch whose geometry was solved.
    pub sketch_id: Uuid,
    /// Document revision observed before solving.
    pub base_revision: u64,
    /// Non-mutating solver result.
    pub result: SketchSolveResult,
}

/// Failure while previewing or accepting a document-bound solve proposal.
#[derive(Debug, Error)]
pub enum SketchSessionSolveError {
    #[error("sketch {0} does not exist in the active document")]
    SketchNotFound(Uuid),
    #[error("solve proposal is not converged and cannot be accepted: {0:?}")]
    ProposalNotSolved(SketchSolveStatus),
    #[error("solve proposal contains a different sketch identity")]
    SketchIdentityMismatch,
    #[error(transparent)]
    Solve(#[from] SketchSolveError),
    #[error(transparent)]
    Session(#[from] SessionError),
}

/// Solve one sketch from an immutable document session snapshot.
pub fn preview_session_sketch_solve(
    session: &DocumentSession,
    sketch_id: Uuid,
    settings: SketchSolveSettings,
) -> Result<SketchSolvePreview, SketchSessionSolveError> {
    let sketch = session
        .document()
        .sketches
        .iter()
        .find(|sketch| sketch.id == sketch_id)
        .ok_or(SketchSessionSolveError::SketchNotFound(sketch_id))?;
    let base_revision = session.revision();
    let result = solve_sketch(sketch, settings)?;
    Ok(SketchSolvePreview {
        sketch_id,
        base_revision,
        result,
    })
}

/// Accept a solved preview through the normal revision-checked update command.
///
/// A stale preview is rejected by DocumentSession. Unsolved or non-converged
/// proposals cannot be accepted through this helper.
pub fn apply_session_sketch_solve(
    session: &mut DocumentSession,
    preview: SketchSolvePreview,
) -> Result<CommandReceipt, SketchSessionSolveError> {
    if preview.result.sketch.id != preview.sketch_id {
        return Err(SketchSessionSolveError::SketchIdentityMismatch);
    }
    if !matches!(
        preview.result.status,
        SketchSolveStatus::SolvedFullyConstrained | SketchSolveStatus::SolvedUnderconstrained
    ) {
        return Err(SketchSessionSolveError::ProposalNotSolved(
            preview.result.status,
        ));
    }
    Ok(session.execute(
        DocumentCommand::UpdateSketch {
            sketch: Box::new(preview.result.sketch),
        },
        preview.base_revision,
    )?)
}

#[derive(Clone, Copy)]
struct ParameterBlock {
    entity_id: Uuid,
    start: usize,
    length: usize,
}

/// Stable mapping from one dependency component into the source sketch's
/// flat parameter vector and constraint array.
#[derive(Clone, Debug, Eq, PartialEq)]
struct ComponentParameterLayout {
    entity_ids: Vec<Uuid>,
    parameter_indices: Vec<usize>,
    constraint_indices: Vec<usize>,
}

/// Build component-local index lists without copying or reordering geometry.
///
/// Entity and constraint indices follow the original sketch order. Parameter
/// indices are expanded from the existing geometry blocks, so mixed geometry
/// types and interleaved components are handled without assuming contiguity.
fn build_component_parameter_layout(
    sketch: &Sketch,
    blocks: &[ParameterBlock],
) -> Result<Vec<ComponentParameterLayout>, SketchSolveError> {
    let components = partition_sketch_constraints(sketch)?;
    let blocks_by_entity = blocks
        .iter()
        .map(|block| (block.entity_id, block))
        .collect::<HashMap<_, _>>();
    let constraint_indices = sketch
        .constraints
        .iter()
        .enumerate()
        .map(|(index, constraint)| (constraint.id, index))
        .collect::<HashMap<_, _>>();

    components
        .into_iter()
        .map(|component| {
            let mut parameter_indices = Vec::new();
            for entity_id in &component.entity_ids {
                let block = blocks_by_entity
                    .get(entity_id)
                    .ok_or(SketchSolveError::UnstableEquationCount)?;
                parameter_indices.extend(block.start..block.start + block.length);
            }
            let constraint_indices = component
                .constraint_ids
                .iter()
                .map(|constraint_id| {
                    constraint_indices
                        .get(constraint_id)
                        .copied()
                        .ok_or(SketchSolveError::UnstableEquationCount)
                })
                .collect::<Result<Vec<_>, _>>()?;

            Ok(ComponentParameterLayout {
                entity_ids: component.entity_ids,
                parameter_indices,
                constraint_indices,
            })
        })
        .collect()
}

#[derive(Clone, Copy, Debug)]
struct RawResidual {
    constraint_id: Uuid,
    component_index: usize,
    value: f64,
    unit: SketchResidualUnit,
}

/// A non-mutating sketch drag proposal with solver diagnostics.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchTranslationPreview {
    /// Candidate geometry after translating the selected entity's connected group.
    pub candidate_sketch: Sketch,
    /// IDs of all entities translated together.
    pub moved_entity_ids: Vec<Uuid>,
    /// Constraint evaluation for the candidate state.
    pub solve_result: SketchSolveResult,
    /// Whether the candidate passed the solver's convergence and residual checks.
    pub valid: bool,
}

/// A low-cost, non-solving preview for interactive sketch dragging.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchTranslationGeometryPreview {
    /// Candidate geometry after translating the selected entity's connected group.
    pub candidate_sketch: Sketch,
    /// IDs of all entities translated together.
    pub moved_entity_ids: Vec<Uuid>,
    /// Direct residual diagnostics evaluated against the displayed candidate.
    pub residuals: Vec<SketchConstraintResidual>,
    /// Whether every existing constraint is satisfied without running the nonlinear solver.
    pub valid: bool,
}

/// Build a translation ghost without invoking the nonlinear solver.
///
/// This is intended for pointer-move frames: it performs a single geometry
/// translation and one direct evaluation per constraint. The more expensive
/// solver-backed preview remains the authority at mouse release.
pub fn preview_sketch_translation_geometry(
    sketch: &Sketch,
    entity_id: Uuid,
    delta_m: [f64; 2],
) -> Result<SketchTranslationGeometryPreview, SketchSolveError> {
    let moved_entity_ids = sketch_translation_group(sketch, entity_id)
        .ok_or(SketchSolveError::TranslationGroupLocked)?;
    let moved_entity_set: HashSet<_> = moved_entity_ids.iter().copied().collect();
    let mut candidate_sketch = sketch.clone();
    for entity in &mut candidate_sketch.entities {
        if moved_entity_set.contains(&entity.id) {
            *entity = translated_sketch_entity(entity, delta_m)?;
        }
    }

    let tolerance = SketchQueryTolerance::default();
    let residuals = candidate_sketch
        .constraints
        .iter()
        .map(|constraint| evaluate_sketch_constraint(&candidate_sketch, constraint, tolerance))
        .collect::<Result<Vec<_>, _>>()?;
    let valid = residuals.iter().all(|residual| residual.satisfied);

    Ok(SketchTranslationGeometryPreview {
        candidate_sketch,
        moved_entity_ids,
        residuals,
        valid,
    })
}

/// Build and validate a translation proposal without mutating the source sketch.
///
/// The complete constraint-connected component is translated by the same delta.
/// A proposal is valid only when all constraints converge to their configured
/// tolerances. The solver result is diagnostic; the candidate geometry (not a
/// numerically adjusted solver copy) is what the caller may commit.
pub fn preview_sketch_translation(
    sketch: &Sketch,
    entity_id: Uuid,
    delta_m: [f64; 2],
    settings: SketchSolveSettings,
) -> Result<SketchTranslationPreview, SketchSolveError> {
    let moved_entity_ids = sketch_translation_group(sketch, entity_id)
        .ok_or(SketchSolveError::TranslationGroupLocked)?;
    let moved_entity_set: HashSet<_> = moved_entity_ids.iter().copied().collect();
    let mut candidate_sketch = sketch.clone();
    for entity in &mut candidate_sketch.entities {
        if moved_entity_set.contains(&entity.id) {
            *entity = translated_sketch_entity(entity, delta_m)?;
        }
    }

    let solve_result = solve_sketch(&candidate_sketch, settings)?;
    let valid = matches!(
        solve_result.status,
        SketchSolveStatus::SolvedFullyConstrained
            | SketchSolveStatus::SolvedUnderconstrained
            | SketchSolveStatus::NoConstraints
    ) && solve_result.sketch == candidate_sketch
        && solve_result
            .residuals
            .iter()
            .all(|residual| residual.satisfied);

    Ok(SketchTranslationPreview {
        candidate_sketch,
        moved_entity_ids,
        solve_result,
        valid,
    })
}

/// Numerical state of a connected group at its actual authored geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SketchConstraintState {
    Unconstrained,
    Underconstrained,
    FullyConstrained,
    Violated,
}
/// Evidence about one existing relation, not a recommendation to delete it.
#[derive(Clone, Debug, PartialEq)]
pub struct ExistingConstraintReview {
    pub constraint_id: Uuid,
    pub residuals: Vec<SketchSolveResidual>,
    /// Earlier equivalent definition (including safe reversed-reference forms).
    pub duplicate_of: Option<Uuid>,
    /// First other relation imposing an incompatible target on the same measure.
    pub incompatible_with: Option<Uuid>,
    /// Only estimated on satisfied groups, within the bounded rank budget.
    /// True means dropping this relation preserves the current local rank;
    /// it does not establish global equivalence or safe deletion.
    pub locally_rank_neutral: Option<bool>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DefinitionPair {
    Duplicate,
    IncompatibleTargets,
    Unclassified,
}

/// Compare only relations with provably identical measurement functions.
/// A target difference strictly exceeding two absolute residual tolerances
/// leaves no shared acceptable interval. Do not infer contradiction from
/// rank dependence or a failed nonlinear solve.
fn compare_constraint_definitions(
    a: &SketchConstraintKind,
    b: &SketchConstraintKind,
    settings: SketchSolveSettings,
) -> DefinitionPair {
    use SketchConstraintKind as K;
    if a == b {
        return DefinitionPair::Duplicate;
    }
    let same_pair = |a, b, c, d| (a == c && b == d) || (a == d && b == c);
    let same_entities = |a, b, c, d| (a == c && b == d) || (a == d && b == c);
    let targets = |x: f64, y: f64, tolerance: f64| {
        if x == y {
            DefinitionPair::Duplicate
        } else if (x - y).abs() > 2.0 * tolerance {
            DefinitionPair::IncompatibleTargets
        } else {
            DefinitionPair::Unclassified
        }
    };
    match (a, b) {
        (
            K::Coincident {
                first: a,
                second: b,
            },
            K::Coincident {
                first: c,
                second: d,
            },
        ) if same_pair(a, b, c, d) => DefinitionPair::Duplicate,
        (
            K::Parallel {
                first_entity_id: a,
                second_entity_id: b,
            },
            K::Parallel {
                first_entity_id: c,
                second_entity_id: d,
            },
        )
        | (
            K::Perpendicular {
                first_entity_id: a,
                second_entity_id: b,
            },
            K::Perpendicular {
                first_entity_id: c,
                second_entity_id: d,
            },
        )
        | (
            K::Equal {
                first_entity_id: a,
                second_entity_id: b,
            },
            K::Equal {
                first_entity_id: c,
                second_entity_id: d,
            },
        ) if same_entities(a, b, c, d) => DefinitionPair::Duplicate,
        (
            K::Angle {
                first_entity_id: a,
                second_entity_id: b,
                angle_rad: x,
            },
            K::Angle {
                first_entity_id: c,
                second_entity_id: d,
                angle_rad: y,
            },
        ) if same_entities(a, b, c, d) => targets(*x, *y, settings.angle_tolerance_rad),
        (
            K::Distance {
                first: a,
                second: b,
                distance_m: x,
            },
            K::Distance {
                first: c,
                second: d,
                distance_m: y,
            },
        ) if same_pair(a, b, c, d) => targets(*x, *y, settings.length_tolerance_m),
        (
            K::HorizontalDistance {
                first: a,
                second: b,
                distance_m: x,
            },
            K::HorizontalDistance {
                first: c,
                second: d,
                distance_m: y,
            },
        )
        | (
            K::VerticalDistance {
                first: a,
                second: b,
                distance_m: x,
            },
            K::VerticalDistance {
                first: c,
                second: d,
                distance_m: y,
            },
        ) => {
            // Same anchor order retains the sign; reversing both endpoints negates it.
            // When the two anchors are identical the same-order case wins.
            if a == c && b == d {
                targets(*x, *y, settings.length_tolerance_m)
            } else if a == d && b == c {
                targets(*x, -*y, settings.length_tolerance_m)
            } else {
                DefinitionPair::Unclassified
            }
        }
        (
            K::Radius {
                entity_id: a,
                radius_m: x,
            },
            K::Radius {
                entity_id: b,
                radius_m: y,
            },
        ) if a == b => targets(*x, *y, settings.length_tolerance_m),
        _ => DefinitionPair::Unclassified,
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstraintGroupReview {
    pub entity_ids: Vec<Uuid>,
    pub state: SketchConstraintState,
    pub remaining_dof: usize,
    /// Local projection of the group's linearized motion onto each entity.
    /// None means the individual estimate was withheld (violation, budget,
    /// or inconsistent numerical ranks). These counts are not additive.
    pub entity_dof: Vec<(Uuid, Option<usize>)>,
    pub dependent_equations: usize,
    pub violated_constraints: Vec<Uuid>,
    pub constraint_reviews: Vec<ExistingConstraintReview>,
}

impl SketchConstraintGroupReview {
    pub fn local_dof(&self, entity: Uuid) -> Option<usize> {
        self.entity_dof
            .iter()
            .find(|(id, _)| *id == entity)
            .and_then(|(_, dof)| *dof)
    }
}

/// For J = [J_entity J_other], the dimension of the nullspace projected
/// onto the entity parameters is n_entity - (rank(J) - rank(J_other)).
/// Reuse the group's absolute threshold, and withhold uncertain results
/// rather than interpreting a numerically inconsistent rank as freedom.
fn projected_entity_dof(
    jacobian: &[Vec<f64>],
    columns: usize,
    rank: usize,
    start: usize,
    length: usize,
    cutoff: f64,
) -> Option<usize> {
    let group_dof = columns.checked_sub(rank)?;
    if group_dof == 0 {
        return Some(0);
    }
    if rank == 0 {
        return Some(length);
    }
    if length == columns {
        return Some(group_dof);
    }
    // Bound the cost of repeated rank estimates when refreshing the UI.
    if columns > 48 || jacobian.len() > 128 {
        return None;
    }
    let other: Vec<Vec<f64>> = jacobian
        .iter()
        .map(|row| {
            row[..start]
                .iter()
                .chain(&row[start + length..])
                .copied()
                .collect()
        })
        .collect();
    let other_rank = numerical_rank_with_threshold(&other, cutoff);
    let dof = length.checked_sub(rank.checked_sub(other_rank)?)?;
    (dof <= group_dof).then_some(dof)
}

/// Read-only linearization at the authored geometry, not a solve proposal.
/// Use the same dense budget, residual tolerances, scaled Jacobian and global
/// rank cutoff as the solver. Individual mobility is a first-order estimate
/// at this pose, not a global rigidity proof. Violations do not prove conflict.
pub fn diagnose_sketch_constraints(
    sketch: &Sketch,
    settings: SketchSolveSettings,
) -> Result<Vec<SketchConstraintGroupReview>, SketchSolveError> {
    validate_settings(settings)?;
    let estimated_parameters = estimate_parameter_count(sketch);
    let estimated_equations = estimate_equation_count(sketch);
    if estimated_parameters > settings.maximum_parameters
        || estimated_equations > settings.maximum_equations
    {
        return Err(SketchSolveError::ResourceLimitExceeded {
            parameters: estimated_parameters,
            equations: estimated_equations,
            maximum_parameters: settings.maximum_parameters,
            maximum_equations: settings.maximum_equations,
        });
    }
    let (parameters, blocks) = encode_parameters(sketch);
    if parameters.iter().any(|v| !v.is_finite()) {
        return Err(SketchSolveError::NonFiniteParameters);
    }
    let layouts = build_component_parameter_layout(sketch, &blocks)?;
    let residuals = evaluate_system(sketch, &parameters, &blocks, settings)?;
    if residuals.len() > settings.maximum_equations {
        return Err(SketchSolveError::ResourceLimitExceeded {
            parameters: parameters.len(),
            equations: residuals.len(),
            maximum_parameters: settings.maximum_parameters,
            maximum_equations: settings.maximum_equations,
        });
    }
    let jac = if residuals.is_empty() {
        Vec::new()
    } else {
        numerical_jacobian(
            sketch,
            &parameters,
            &blocks,
            &scale_residuals(&residuals, settings),
            settings,
        )?
    };
    if jac.iter().flatten().any(|v| !v.is_finite()) {
        return Err(SketchSolveError::NonFiniteParameters);
    }
    let cutoff = jac.iter().flatten().map(|v| v.abs()).fold(0., f64::max) * settings.rank_tolerance;
    let mut result = Vec::with_capacity(layouts.len());
    for layout in layouts {
        let ids: HashSet<_> = layout
            .constraint_indices
            .iter()
            .map(|&i| sketch.constraints[i].id)
            .collect();
        let rows = residuals
            .iter()
            .enumerate()
            .filter(|(_, r)| ids.contains(&r.constraint_id))
            .collect::<Vec<_>>();
        let local = rows
            .iter()
            .map(|(i, _)| {
                layout
                    .parameter_indices
                    .iter()
                    .map(|&col| jac[*i][col])
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        let rank = numerical_rank_with_threshold(&local, cutoff);
        let dof = layout.parameter_indices.len().saturating_sub(rank);
        let mut violated = rows
            .iter()
            .filter(|(_, r)| !residual_satisfied(**r, settings))
            .map(|(_, r)| r.constraint_id)
            .collect::<Vec<_>>();
        violated.sort();
        violated.dedup();
        let state = if !violated.is_empty() {
            SketchConstraintState::Violated
        } else if ids.is_empty() {
            SketchConstraintState::Unconstrained
        } else if dof == 0 {
            SketchConstraintState::FullyConstrained
        } else {
            SketchConstraintState::Underconstrained
        };
        let entity_dof = layout
            .entity_ids
            .iter()
            .map(|&id| {
                let block = blocks.iter().find(|b| b.entity_id == id);
                let local_dof = if state == SketchConstraintState::Violated {
                    None
                } else {
                    block.and_then(|b| {
                        let start = layout
                            .parameter_indices
                            .iter()
                            .position(|&i| i == b.start)?;
                        projected_entity_dof(
                            &local,
                            layout.parameter_indices.len(),
                            rank,
                            start,
                            b.length,
                            cutoff,
                        )
                    })
                };
                (id, local_dof)
            })
            .collect();
        // This review uses the already-built Jacobian and authored residuals;
        // it neither edits the sketch nor attempts an expensive solve per relation.
        let constraints: Vec<_> = layout
            .constraint_indices
            .iter()
            .map(|&i| &sketch.constraints[i])
            .collect();
        let mut constraint_reviews: Vec<_> = constraints
            .iter()
            .map(|c| {
                let relation_rows: Vec<_> = rows
                    .iter()
                    .filter(|(_, r)| r.constraint_id == c.id)
                    .map(|(_, r)| SketchSolveResidual {
                        constraint_id: r.constraint_id,
                        component_index: r.component_index,
                        value: r.value,
                        unit: r.unit,
                        satisfied: residual_satisfied(**r, settings),
                    })
                    .collect();
                let neutral = if state != SketchConstraintState::Violated
                    && rows.len() > rank
                    && layout.parameter_indices.len() <= 48
                    && rows.len() <= 128
                {
                    let remaining: Vec<_> = local
                        .iter()
                        .zip(&rows)
                        .filter(|(_, (_, r))| r.constraint_id != c.id)
                        .map(|(row, _)| row.clone())
                        .collect();
                    let reduced_rank = numerical_rank_with_threshold(&remaining, cutoff);
                    // A row subset cannot have higher exact rank than the original.
                    (reduced_rank <= rank).then_some(reduced_rank == rank)
                } else {
                    None
                };
                ExistingConstraintReview {
                    constraint_id: c.id,
                    residuals: relation_rows,
                    duplicate_of: None,
                    incompatible_with: None,
                    locally_rank_neutral: neutral,
                }
            })
            .collect();
        // Input order supplies a deterministic first witness. For incompatible
        // targets mark both relations regardless of which one is currently satisfied.
        for i in 0..constraints.len() {
            for j in 0..i {
                match compare_constraint_definitions(
                    &constraints[j].definition,
                    &constraints[i].definition,
                    settings,
                ) {
                    DefinitionPair::Duplicate => {
                        constraint_reviews[i]
                            .duplicate_of
                            .get_or_insert(constraints[j].id);
                    }
                    DefinitionPair::IncompatibleTargets => {
                        constraint_reviews[i]
                            .incompatible_with
                            .get_or_insert(constraints[j].id);
                        constraint_reviews[j]
                            .incompatible_with
                            .get_or_insert(constraints[i].id);
                    }
                    DefinitionPair::Unclassified => {}
                }
            }
        }
        result.push(SketchConstraintGroupReview {
            entity_dof,
            entity_ids: layout.entity_ids,
            state,
            remaining_dof: dof,
            dependent_equations: rows.len().saturating_sub(rank),
            violated_constraints: violated,
            constraint_reviews,
        });
    }
    Ok(result)
}

#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstraintSuggestion {
    pub label: String,
    pub constraint: SketchConstraint,
    pub before_dof: usize,
    pub after_dof: usize,
}

/// Offer compatible, already-satisfied constraints that actually reduce
/// the selected group's estimated DOF. No new dimensions are invented;
/// current geometry supplies the measured size. Fixed is a last-resort option.
pub fn suggest_sketch_constraints(
    sketch: &Sketch,
    entity_id: Uuid,
    settings: SketchSolveSettings,
) -> Result<Vec<SketchConstraintSuggestion>, SketchSolveError> {
    use mecha_domain::{SketchPointAnchor, SketchPointReference};
    let baseline = diagnose_sketch_constraints(sketch, settings)?;
    let Some(group) = baseline.iter().find(|g| g.entity_ids.contains(&entity_id)) else {
        return Ok(vec![]);
    };
    if group.state == SketchConstraintState::Violated
        || group.remaining_dof == 0
        || group.local_dof(entity_id) == Some(0)
    {
        return Ok(vec![]);
    }
    let Some(entity) = sketch.entities.iter().find(|e| e.id == entity_id) else {
        return Ok(vec![]);
    };
    let mut candidates = Vec::<(String, SketchConstraintKind)>::new();
    match &entity.geometry {
        SketchGeometry::LineSegment { start_m, end_m } => {
            let len = (end_m[0] - start_m[0]).hypot(end_m[1] - start_m[1]);
            candidates.push((
                "Horizontal (if already aligned)".into(),
                SketchConstraintKind::Horizontal { entity_id },
            ));
            candidates.push((
                "Vertical (if already aligned)".into(),
                SketchConstraintKind::Vertical { entity_id },
            ));
            if len > 0. && len.is_finite() {
                candidates.push((
                    format!("Keep current length: {:.3} mm", len * 1000.),
                    SketchConstraintKind::Distance {
                        first: SketchPointReference {
                            entity_id,
                            anchor: SketchPointAnchor::Start,
                        },
                        second: SketchPointReference {
                            entity_id,
                            anchor: SketchPointAnchor::End,
                        },
                        distance_m: len,
                    },
                ));
            }
        }
        SketchGeometry::Circle { radius_m, .. } | SketchGeometry::Arc { radius_m, .. } => {
            candidates.push((
                format!("Keep current radius: {:.3} mm", radius_m * 1000.),
                SketchConstraintKind::Radius {
                    entity_id,
                    radius_m: *radius_m,
                },
            ));
        }
        SketchGeometry::Point { .. } => {}
    }
    candidates.push((
        "Fix current geometry (locks available motion)".into(),
        SketchConstraintKind::Fixed {
            entity_id,
            reference_geometry: entity.geometry.clone(),
        },
    ));
    let mut result = Vec::new();
    for (label, definition) in candidates {
        if sketch
            .constraints
            .iter()
            .any(|c| c.definition == definition)
        {
            continue;
        }
        let constraint = SketchConstraint::new(definition);
        let mut copy = sketch.clone();
        copy.constraints.push(constraint.clone());
        let Ok(review) = diagnose_sketch_constraints(&copy, settings) else {
            continue;
        };
        let Some(after) = review.iter().find(|g| g.entity_ids == group.entity_ids) else {
            continue;
        };
        if after.state != SketchConstraintState::Violated
            && after.remaining_dof < group.remaining_dof
            && after.dependent_equations <= group.dependent_equations
        {
            result.push(SketchConstraintSuggestion {
                label,
                constraint,
                before_dof: group.remaining_dof,
                after_dof: after.remaining_dof,
            });
        }
    }
    Ok(result)
}

/// Suggest pair relations for explicitly selected entities and anchors. Keep
/// current authored geometry; no snapping or guessed design dimensions. For
/// a relation joining two previously separate groups compare the merged
/// group's DOF with the sum of both original groups (counting a shared group
/// once). Reject new dependent equations and incidental changes elsewhere.
pub fn suggest_sketch_pair_constraints(
    sketch: &Sketch,
    first: mecha_domain::SketchPointReference,
    second: mecha_domain::SketchPointReference,
    settings: SketchSolveSettings,
) -> Result<Vec<SketchConstraintSuggestion>, SketchSolveError> {
    if first.entity_id == second.entity_id {
        return Ok(vec![]);
    }
    let baseline = diagnose_sketch_constraints(sketch, settings)?;
    let groups = baseline
        .iter()
        .filter(|g| {
            g.entity_ids.contains(&first.entity_id) || g.entity_ids.contains(&second.entity_id)
        })
        .collect::<Vec<_>>();
    let members: HashSet<_> = groups
        .iter()
        .flat_map(|g| g.entity_ids.iter().copied())
        .collect();
    if !members.contains(&first.entity_id)
        || !members.contains(&second.entity_id)
        || groups
            .iter()
            .any(|g| g.state == SketchConstraintState::Violated)
    {
        return Ok(vec![]);
    }
    let before_dof: usize = groups.iter().map(|g| g.remaining_dof).sum();
    let before_dependent: usize = groups.iter().map(|g| g.dependent_equations).sum();
    if before_dof == 0 {
        return Ok(vec![]);
    }
    let a = first.entity_id;
    let b = second.entity_id;
    let mut candidates = Vec::<(String, SketchConstraintKind)>::new();
    if let (Ok(dir_a), Ok(dir_b)) = (
        normalized_direction(sketch, a),
        normalized_direction(sketch, b),
    ) {
        candidates.push((
            "Keep parallel directions".into(),
            SketchConstraintKind::Parallel {
                first_entity_id: a,
                second_entity_id: b,
            },
        ));
        candidates.push((
            "Keep perpendicular directions".into(),
            SketchConstraintKind::Perpendicular {
                first_entity_id: a,
                second_entity_id: b,
            },
        ));
        candidates.push((
            "Keep equal line lengths".into(),
            SketchConstraintKind::Equal {
                first_entity_id: a,
                second_entity_id: b,
            },
        ));
        let angle = cross(dir_a, dir_b).abs().atan2(dot(dir_a, dir_b));
        // Near 0/pi the unsigned-angle derivative is singular; parallel is the
        // appropriate relation. Perpendicular remains available separately.
        if angle.is_finite() && angle > 1e-6 && angle < std::f64::consts::PI - 1e-6 {
            candidates.push((
                format!("Keep current angle: {:.3}°", angle.to_degrees()),
                SketchConstraintKind::Angle {
                    first_entity_id: a,
                    second_entity_id: b,
                    angle_rad: angle,
                },
            ));
        }
    }
    if let (Ok(p), Ok(q)) = (
        resolve_sketch_point_reference(sketch, first),
        resolve_sketch_point_reference(sketch, second),
    ) {
        candidates.push((
            "Keep coincident selected anchors".into(),
            SketchConstraintKind::Coincident { first, second },
        ));
        let len = distance(p, q);
        // Same representable dimensional range as project sketch validation.
        if len > 0. && len <= 1e12 {
            candidates.push((
                format!("Keep anchor distance: {:.3} mm", len * 1000.),
                SketchConstraintKind::Distance {
                    first,
                    second,
                    distance_m: len,
                },
            ));
        }
        let dx = q[0] - p[0];
        let dy = q[1] - p[1];
        if dx.abs() <= 1e12 {
            candidates.push((
                format!("Keep signed horizontal offset: {:.3} mm", dx * 1000.),
                SketchConstraintKind::HorizontalDistance {
                    first,
                    second,
                    distance_m: dx,
                },
            ));
        }
        if dy.abs() <= 1e12 {
            candidates.push((
                format!("Keep signed vertical offset: {:.3} mm", dy * 1000.),
                SketchConstraintKind::VerticalDistance {
                    first,
                    second,
                    distance_m: dy,
                },
            ));
        }
    }
    let mut result = Vec::new();
    for (label, definition) in candidates {
        if sketch
            .constraints
            .iter()
            .any(|c| c.definition == definition)
        {
            continue;
        }
        let constraint = SketchConstraint::new(definition);
        // Fast authored-residual gate before constructing a dense Jacobian.
        let Ok(raw) = constraint_residuals(sketch, &constraint) else {
            continue;
        };
        if raw
            .iter()
            .enumerate()
            .any(|(component_index, &(value, unit))| {
                !value.is_finite()
                    || !residual_satisfied(
                        RawResidual {
                            constraint_id: constraint.id,
                            component_index,
                            value,
                            unit,
                        },
                        settings,
                    )
            })
        {
            continue;
        }
        let mut copy = sketch.clone();
        copy.constraints.push(constraint.clone());
        let Ok(review) = diagnose_sketch_constraints(&copy, settings) else {
            continue;
        };
        let Some(after) = review.iter().find(|g| {
            g.entity_ids.len() == members.len()
                && g.entity_ids.iter().all(|id| members.contains(id))
        }) else {
            continue;
        };
        let unrelated_unchanged = baseline
            .iter()
            .filter(|g| !g.entity_ids.iter().any(|id| members.contains(id)))
            .all(|old| review.iter().find(|new| new.entity_ids == old.entity_ids) == Some(old));
        if unrelated_unchanged
            && after.state != SketchConstraintState::Violated
            && after.remaining_dof < before_dof
            && after.dependent_equations <= before_dependent
        {
            result.push(SketchConstraintSuggestion {
                label,
                constraint,
                before_dof,
                after_dof: after.remaining_dof,
            });
        }
    }
    Ok(result)
}

/// Solve the sketch from its current geometry using damped Gauss–Newton
/// (Levenberg–Marquardt), central finite differences, and a pivoted dense
/// linear solve. This implementation targets small-to-medium planar sketches;
/// larger documents will need sparse Jacobian assembly.
///
/// The returned sketch is a proposal only. The caller must explicitly preview
/// and commit it through a normal revision-checked document command.
pub fn solve_sketch(
    sketch: &Sketch,
    settings: SketchSolveSettings,
) -> Result<SketchSolveResult, SketchSolveError> {
    validate_settings(settings)?;
    // Preflight the dense allocation budget using geometry metadata only. Do
    // not allocate the parameter vector or parameter blocks until both limits
    // have been checked.
    let estimated_parameters = estimate_parameter_count(sketch);
    let estimated_equations = estimate_equation_count(sketch);
    if estimated_parameters > settings.maximum_parameters
        || estimated_equations > settings.maximum_equations
    {
        return Err(SketchSolveError::ResourceLimitExceeded {
            parameters: estimated_parameters,
            equations: estimated_equations,
            maximum_parameters: settings.maximum_parameters,
            maximum_equations: settings.maximum_equations,
        });
    }

    let (mut parameters, blocks) = encode_parameters(sketch);
    if parameters.iter().any(|value| !value.is_finite()) {
        return Err(SketchSolveError::NonFiniteParameters);
    }

    if sketch.constraints.is_empty() {
        return Ok(SketchSolveResult {
            sketch: sketch.clone(),
            status: SketchSolveStatus::NoConstraints,
            iterations: 0,
            equation_count: 0,
            satisfied_equation_count: 0,
            jacobian_rank: 0,
            remaining_degrees_of_freedom: parameters.len(),
            redundant_equation_count: 0,
            scaled_residual_norm: 0.0,
            maximum_scaled_residual: 0.0,
            final_damping: settings.initial_damping,
            residuals: Vec::new(),
        });
    }

    let mut residuals = evaluate_system(sketch, &parameters, &blocks, settings)?;
    let equation_count = residuals.len();
    if equation_count == 0 {
        return Err(SketchSolveError::UnstableEquationCount);
    }
    if equation_count > settings.maximum_equations {
        return Err(SketchSolveError::ResourceLimitExceeded {
            parameters: parameters.len(),
            equations: equation_count,
            maximum_parameters: settings.maximum_parameters,
            maximum_equations: settings.maximum_equations,
        });
    }
    let mut scaled = scale_residuals(&residuals, settings);
    let mut objective = squared_norm(&scaled);
    let mut damping = settings.initial_damping;
    let mut iterations = 0;
    let mut terminal_status = None;

    for iteration in 0..settings.max_iterations {
        if all_satisfied(&residuals, settings) {
            break;
        }

        let jacobian = numerical_jacobian(sketch, &parameters, &blocks, &scaled, settings)?;
        let (normal, gradient) = normal_equations(&jacobian, &scaled);
        let diagonal = normal
            .iter()
            .enumerate()
            .map(|(index, row)| row[index].abs().max(1.0e-12))
            .collect::<Vec<_>>();
        let mut damped = normal;
        for index in 0..damped.len() {
            damped[index][index] += damping * diagonal[index];
        }

        let rhs = gradient.iter().map(|value| -*value).collect::<Vec<_>>();
        let Some(step) = solve_linear_system(damped, rhs) else {
            damping *= 10.0;
            if damping > settings.maximum_damping {
                terminal_status = Some(SketchSolveStatus::Stagnated);
                break;
            }
            continue;
        };

        let step_norm = euclidean_norm(&step);
        let parameter_norm = euclidean_norm(&parameters).max(1.0);
        if step_norm <= settings.step_tolerance * parameter_norm {
            terminal_status = Some(SketchSolveStatus::Stagnated);
            break;
        }

        let candidate_parameters = parameters
            .iter()
            .zip(&step)
            .map(|(value, delta)| value + delta)
            .collect::<Vec<_>>();
        if candidate_parameters.iter().any(|value| !value.is_finite()) {
            return Err(SketchSolveError::NonFiniteParameters);
        }
        let candidate_residuals =
            evaluate_system(sketch, &candidate_parameters, &blocks, settings)?;
        if candidate_residuals.len() != equation_count {
            return Err(SketchSolveError::UnstableEquationCount);
        }
        let candidate_scaled = scale_residuals(&candidate_residuals, settings);
        let candidate_objective = squared_norm(&candidate_scaled);

        if candidate_objective < objective {
            parameters = candidate_parameters;
            residuals = candidate_residuals;
            scaled = candidate_scaled;
            objective = candidate_objective;
            damping = (damping * 0.3).max(1.0e-12);
            iterations = iteration + 1;
        } else {
            damping *= 10.0;
            if damping > settings.maximum_damping {
                terminal_status = Some(SketchSolveStatus::Stagnated);
                break;
            }
        }
    }

    let candidate_sketch = apply_parameters(sketch, &parameters, &blocks)?;
    let final_residuals = evaluate_system(sketch, &parameters, &blocks, settings)?;
    let final_scaled = scale_residuals(&final_residuals, settings);
    let jacobian = numerical_jacobian(sketch, &parameters, &blocks, &final_scaled, settings)?;
    let rank = numerical_rank(&jacobian, settings.rank_tolerance);
    let remaining_dof = parameters.len().saturating_sub(rank);
    let satisfied_count = final_residuals
        .iter()
        .filter(|residual| residual_satisfied(**residual, settings))
        .count();
    let all_ok = all_satisfied(&final_residuals, settings);
    let status = if all_ok && remaining_dof == 0 {
        SketchSolveStatus::SolvedFullyConstrained
    } else if all_ok {
        SketchSolveStatus::SolvedUnderconstrained
    } else {
        terminal_status.unwrap_or(SketchSolveStatus::IterationLimit)
    };

    let reported_residuals = final_residuals
        .iter()
        .map(|residual| SketchSolveResidual {
            constraint_id: residual.constraint_id,
            component_index: residual.component_index,
            value: residual.value,
            unit: residual.unit,
            satisfied: residual_satisfied(*residual, settings),
        })
        .collect::<Vec<_>>();
    let maximum_scaled_residual = final_scaled
        .iter()
        .map(|value| value.abs())
        .fold(0.0, f64::max);

    Ok(SketchSolveResult {
        sketch: candidate_sketch,
        status,
        iterations,
        equation_count,
        satisfied_equation_count: satisfied_count,
        jacobian_rank: rank,
        remaining_degrees_of_freedom: remaining_dof,
        redundant_equation_count: equation_count.saturating_sub(rank),
        scaled_residual_norm: euclidean_norm(&final_scaled),
        maximum_scaled_residual,
        final_damping: damping,
        residuals: reported_residuals,
    })
}

fn validate_settings(settings: SketchSolveSettings) -> Result<(), SketchSolveError> {
    if settings.max_iterations == 0
        || settings.max_iterations > 200
        || settings.maximum_parameters == 0
        || settings.maximum_parameters > 512
        || settings.maximum_equations == 0
        || settings.maximum_equations > 2048
        || !settings.initial_damping.is_finite()
        || settings.initial_damping <= 0.0
        || !settings.maximum_damping.is_finite()
        || settings.maximum_damping <= settings.initial_damping
        || !settings.finite_difference_step.is_finite()
        || settings.finite_difference_step <= 0.0
        || !settings.length_scale_m.is_finite()
        || settings.length_scale_m <= 0.0
        || !settings.angle_scale_rad.is_finite()
        || settings.angle_scale_rad <= 0.0
        || !settings.dimensionless_scale.is_finite()
        || settings.dimensionless_scale <= 0.0
        || !settings.length_tolerance_m.is_finite()
        || settings.length_tolerance_m <= 0.0
        || !settings.angle_tolerance_rad.is_finite()
        || settings.angle_tolerance_rad <= 0.0
        || !settings.dimensionless_tolerance.is_finite()
        || settings.dimensionless_tolerance <= 0.0
        || !settings.rank_tolerance.is_finite()
        || settings.rank_tolerance <= 0.0
        || !settings.step_tolerance.is_finite()
        || settings.step_tolerance <= 0.0
    {
        return Err(SketchSolveError::InvalidSettings);
    }
    Ok(())
}

fn estimate_parameter_count(sketch: &Sketch) -> usize {
    sketch.entities.iter().fold(0usize, |total, entity| {
        let count = match &entity.geometry {
            SketchGeometry::Point { .. } => 2,
            SketchGeometry::LineSegment { .. } => 4,
            SketchGeometry::Circle { .. } => 3,
            SketchGeometry::Arc { .. } => 5,
        };
        total.saturating_add(count)
    })
}

fn estimate_equation_count(sketch: &Sketch) -> usize {
    sketch.constraints.iter().fold(0usize, |total, constraint| {
        let count = match &constraint.definition {
            SketchConstraintKind::Coincident { .. } => 2,
            SketchConstraintKind::Fixed {
                reference_geometry, ..
            } => match reference_geometry {
                SketchGeometry::Point { .. } => 2,
                SketchGeometry::LineSegment { .. } => 4,
                SketchGeometry::Circle { .. } => 3,
                SketchGeometry::Arc { .. } => 5,
            },
            _ => 1,
        };
        total.saturating_add(count)
    })
}

fn encode_parameters(sketch: &Sketch) -> (Vec<f64>, Vec<ParameterBlock>) {
    let mut parameters = Vec::new();
    let mut blocks = Vec::with_capacity(sketch.entities.len());
    for entity in &sketch.entities {
        let start = parameters.len();
        match &entity.geometry {
            SketchGeometry::Point { position_m } => parameters.extend(position_m),
            SketchGeometry::LineSegment { start_m, end_m } => {
                parameters.extend(start_m);
                parameters.extend(end_m);
            }
            SketchGeometry::Circle { center_m, radius_m } => {
                parameters.extend(center_m);
                parameters.push(*radius_m);
            }
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                parameters.extend(center_m);
                parameters.push(*radius_m);
                parameters.push(*start_angle_rad);
                parameters.push(*sweep_angle_rad);
            }
        }
        blocks.push(ParameterBlock {
            entity_id: entity.id,
            start,
            length: parameters.len() - start,
        });
    }
    (parameters, blocks)
}

fn apply_parameters(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
) -> Result<Sketch, SketchSolveError> {
    if parameters.iter().any(|value| !value.is_finite()) {
        return Err(SketchSolveError::NonFiniteParameters);
    }
    let mut candidate = source.clone();
    for block in blocks {
        let entity = candidate
            .entities
            .iter_mut()
            .find(|entity| entity.id == block.entity_id)
            .ok_or(SketchSolveError::UnstableEquationCount)?;
        let values = &parameters[block.start..block.start + block.length];
        entity.geometry = match &entity.geometry {
            SketchGeometry::Point { .. } => SketchGeometry::Point {
                position_m: [values[0], values[1]],
            },
            SketchGeometry::LineSegment { .. } => SketchGeometry::LineSegment {
                start_m: [values[0], values[1]],
                end_m: [values[2], values[3]],
            },
            SketchGeometry::Circle { .. } => SketchGeometry::Circle {
                center_m: [values[0], values[1]],
                radius_m: values[2],
            },
            SketchGeometry::Arc { .. } => SketchGeometry::Arc {
                center_m: [values[0], values[1]],
                radius_m: values[2],
                start_angle_rad: values[3],
                sweep_angle_rad: values[4],
            },
        };
    }
    Ok(candidate)
}

fn evaluate_system(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
    _settings: SketchSolveSettings,
) -> Result<Vec<RawResidual>, SketchSolveError> {
    let candidate = apply_parameters(source, parameters, blocks)?;
    let mut residuals = Vec::new();
    for constraint in &candidate.constraints {
        let values = constraint_residuals(&candidate, constraint)?;
        for (component_index, (value, unit)) in values.into_iter().enumerate() {
            if !value.is_finite() {
                return Err(SketchSolveError::NonFiniteParameters);
            }
            residuals.push(RawResidual {
                constraint_id: constraint.id,
                component_index,
                value,
                unit,
            });
        }
    }
    Ok(residuals)
}

/// Evaluate only the constraints belonging to one dependency component.
/// The candidate still uses the complete source sketch so reference resolution
/// and entity metadata retain exactly the same semantics as the dense path.
#[cfg(test)]
fn evaluate_component_system(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
    layout: &ComponentParameterLayout,
) -> Result<Vec<RawResidual>, SketchSolveError> {
    let candidate = apply_parameters(source, parameters, blocks)?;
    let mut residuals = Vec::new();
    for &constraint_index in &layout.constraint_indices {
        let constraint = candidate
            .constraints
            .get(constraint_index)
            .ok_or(SketchSolveError::UnstableEquationCount)?;
        let values = constraint_residuals(&candidate, constraint)?;
        for (component_index, (value, unit)) in values.into_iter().enumerate() {
            if !value.is_finite() {
                return Err(SketchSolveError::NonFiniteParameters);
            }
            residuals.push(RawResidual {
                constraint_id: constraint.id,
                component_index,
                value,
                unit,
            });
        }
    }
    Ok(residuals)
}

/// Assemble a component-local finite-difference Jacobian. Only the component's
/// parameter columns are perturbed and only its residual rows are evaluated.
/// The base vector is already scaled using the same policy as the dense solver.
#[cfg(test)]
fn numerical_component_jacobian(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
    layout: &ComponentParameterLayout,
    base: &[f64],
    settings: SketchSolveSettings,
) -> Result<Vec<Vec<f64>>, SketchSolveError> {
    let mut jacobian = vec![vec![0.0; layout.parameter_indices.len()]; base.len()];
    for (local_column, &parameter_index) in layout.parameter_indices.iter().enumerate() {
        let step = settings.finite_difference_step * parameters[parameter_index].abs().max(1.0e-4);
        let mut plus = parameters.to_vec();
        let mut minus = parameters.to_vec();
        plus[parameter_index] += step;
        minus[parameter_index] -= step;
        let plus_raw = evaluate_component_system(source, &plus, blocks, layout)?;
        let minus_raw = evaluate_component_system(source, &minus, blocks, layout)?;
        if plus_raw.len() != base.len() || minus_raw.len() != base.len() {
            return Err(SketchSolveError::UnstableEquationCount);
        }
        let plus_values = scale_residuals(&plus_raw, settings);
        let minus_values = scale_residuals(&minus_raw, settings);
        for row in 0..base.len() {
            jacobian[row][local_column] = (plus_values[row] - minus_values[row]) / (2.0 * step);
        }
    }
    Ok(jacobian)
}

fn constraint_residuals(
    sketch: &Sketch,
    constraint: &SketchConstraint,
) -> Result<Vec<(f64, SketchResidualUnit)>, SketchSolveError> {
    use SketchConstraintKind as Kind;
    let length = SketchResidualUnit::Meters;
    let dimensionless = SketchResidualUnit::Dimensionless;
    let angle = SketchResidualUnit::Radians;

    let values = match &constraint.definition {
        Kind::Coincident { first, second } => {
            let a = resolve_sketch_point_reference(sketch, *first)?;
            let b = resolve_sketch_point_reference(sketch, *second)?;
            vec![(a[0] - b[0], length), (a[1] - b[1], length)]
        }
        Kind::Horizontal { entity_id } => {
            let (start, end) = line_endpoints(sketch, *entity_id)?;
            vec![(end[1] - start[1], length)]
        }
        Kind::Vertical { entity_id } => {
            let (start, end) = line_endpoints(sketch, *entity_id)?;
            vec![(end[0] - start[0], length)]
        }
        Kind::Parallel {
            first_entity_id,
            second_entity_id,
        } => {
            let a = normalized_direction(sketch, *first_entity_id)?;
            let b = normalized_direction(sketch, *second_entity_id)?;
            vec![(cross(a, b), dimensionless)]
        }
        Kind::Perpendicular {
            first_entity_id,
            second_entity_id,
        } => {
            let a = normalized_direction(sketch, *first_entity_id)?;
            let b = normalized_direction(sketch, *second_entity_id)?;
            vec![(dot(a, b), dimensionless)]
        }
        Kind::Equal {
            first_entity_id,
            second_entity_id,
        } => vec![(
            line_length(sketch, *first_entity_id)? - line_length(sketch, *second_entity_id)?,
            length,
        )],
        Kind::Angle {
            first_entity_id,
            second_entity_id,
            angle_rad,
        } => {
            let a = normalized_direction(sketch, *first_entity_id)?;
            let b = normalized_direction(sketch, *second_entity_id)?;
            vec![(cross(a, b).abs().atan2(dot(a, b)) - *angle_rad, angle)]
        }
        Kind::Distance {
            first,
            second,
            distance_m,
        } => {
            let a = resolve_sketch_point_reference(sketch, *first)?;
            let b = resolve_sketch_point_reference(sketch, *second)?;
            vec![(distance(a, b) - *distance_m, length)]
        }
        Kind::HorizontalDistance {
            first,
            second,
            distance_m,
        } => {
            let a = resolve_sketch_point_reference(sketch, *first)?;
            let b = resolve_sketch_point_reference(sketch, *second)?;
            vec![(b[0] - a[0] - *distance_m, length)]
        }
        Kind::VerticalDistance {
            first,
            second,
            distance_m,
        } => {
            let a = resolve_sketch_point_reference(sketch, *first)?;
            let b = resolve_sketch_point_reference(sketch, *second)?;
            vec![(b[1] - a[1] - *distance_m, length)]
        }
        Kind::Radius {
            entity_id,
            radius_m,
        } => {
            let entity = find_entity(sketch, *entity_id)?;
            let current = match &entity.geometry {
                SketchGeometry::Circle { radius_m, .. } | SketchGeometry::Arc { radius_m, .. } => {
                    *radius_m
                }
                _ => {
                    return Err(SketchQueryError::WrongGeometryKind {
                        entity_id: *entity_id,
                        required: "circle or arc",
                    }
                    .into());
                }
            };
            vec![(current - *radius_m, length)]
        }
        Kind::Fixed {
            entity_id,
            reference_geometry,
        } => {
            let entity = find_entity(sketch, *entity_id)?;
            match (&entity.geometry, reference_geometry) {
                (
                    SketchGeometry::Point {
                        position_m: current,
                    },
                    SketchGeometry::Point {
                        position_m: reference,
                    },
                ) => vec![
                    (current[0] - reference[0], length),
                    (current[1] - reference[1], length),
                ],
                (
                    SketchGeometry::LineSegment {
                        start_m: current_start,
                        end_m: current_end,
                    },
                    SketchGeometry::LineSegment {
                        start_m: ref_start,
                        end_m: ref_end,
                    },
                ) => vec![
                    (current_start[0] - ref_start[0], length),
                    (current_start[1] - ref_start[1], length),
                    (current_end[0] - ref_end[0], length),
                    (current_end[1] - ref_end[1], length),
                ],
                (
                    SketchGeometry::Circle {
                        center_m: current_center,
                        radius_m: current_radius,
                    },
                    SketchGeometry::Circle {
                        center_m: ref_center,
                        radius_m: ref_radius,
                    },
                ) => vec![
                    (current_center[0] - ref_center[0], length),
                    (current_center[1] - ref_center[1], length),
                    (current_radius - *ref_radius, length),
                ],
                (
                    SketchGeometry::Arc {
                        center_m: current_center,
                        radius_m: current_radius,
                        start_angle_rad: current_start,
                        sweep_angle_rad: current_sweep,
                    },
                    SketchGeometry::Arc {
                        center_m: ref_center,
                        radius_m: ref_radius,
                        start_angle_rad: ref_start,
                        sweep_angle_rad: ref_sweep,
                    },
                ) => vec![
                    (current_center[0] - ref_center[0], length),
                    (current_center[1] - ref_center[1], length),
                    (current_radius - ref_radius, length),
                    (
                        shortest_angle_difference(*current_start, *ref_start) * *current_radius,
                        length,
                    ),
                    ((current_sweep - ref_sweep) * *current_radius, length),
                ],
                _ => return Err(SketchQueryError::FixedGeometryMismatch(*entity_id).into()),
            }
        }
    };
    Ok(values)
}

fn find_entity(sketch: &Sketch, id: Uuid) -> Result<&SketchEntity, SketchQueryError> {
    sketch
        .entities
        .iter()
        .find(|entity| entity.id == id)
        .ok_or(SketchQueryError::EntityNotFound(id))
}

fn line_endpoints(sketch: &Sketch, id: Uuid) -> Result<([f64; 2], [f64; 2]), SketchQueryError> {
    let entity = find_entity(sketch, id)?;
    match &entity.geometry {
        SketchGeometry::LineSegment { start_m, end_m } => Ok((*start_m, *end_m)),
        _ => Err(SketchQueryError::WrongGeometryKind {
            entity_id: id,
            required: "line segment",
        }),
    }
}

fn line_length(sketch: &Sketch, id: Uuid) -> Result<f64, SketchQueryError> {
    let (start, end) = line_endpoints(sketch, id)?;
    Ok(distance(start, end))
}

fn normalized_direction(sketch: &Sketch, id: Uuid) -> Result<[f64; 2], SketchQueryError> {
    let (start, end) = line_endpoints(sketch, id)?;
    let delta = [end[0] - start[0], end[1] - start[1]];
    let length = delta[0].hypot(delta[1]);
    if !length.is_finite() || length <= 1.0e-12 {
        return Err(SketchQueryError::InvalidGeometry(id));
    }
    Ok([delta[0] / length, delta[1] / length])
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn shortest_angle_difference(a: f64, b: f64) -> f64 {
    ((a - b + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI).abs()
}

fn scale_residuals(residuals: &[RawResidual], settings: SketchSolveSettings) -> Vec<f64> {
    residuals
        .iter()
        .map(|residual| {
            residual.value
                / match residual.unit {
                    SketchResidualUnit::Meters => settings.length_scale_m,
                    SketchResidualUnit::Radians => settings.angle_scale_rad,
                    SketchResidualUnit::Dimensionless => settings.dimensionless_scale,
                }
        })
        .collect()
}

fn residual_satisfied(residual: RawResidual, settings: SketchSolveSettings) -> bool {
    residual.value.abs()
        <= match residual.unit {
            SketchResidualUnit::Meters => settings.length_tolerance_m,
            SketchResidualUnit::Radians => settings.angle_tolerance_rad,
            SketchResidualUnit::Dimensionless => settings.dimensionless_tolerance,
        }
}

fn all_satisfied(residuals: &[RawResidual], settings: SketchSolveSettings) -> bool {
    residuals
        .iter()
        .all(|residual| residual_satisfied(*residual, settings))
}

fn numerical_jacobian(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
    base: &[f64],
    settings: SketchSolveSettings,
) -> Result<Vec<Vec<f64>>, SketchSolveError> {
    let mut jacobian = vec![vec![0.0; parameters.len()]; base.len()];
    for column in 0..parameters.len() {
        let step = settings.finite_difference_step * parameters[column].abs().max(1.0e-4);
        let mut plus = parameters.to_vec();
        let mut minus = parameters.to_vec();
        plus[column] += step;
        minus[column] -= step;
        let plus_raw = evaluate_system(source, &plus, blocks, settings)?;
        let minus_raw = evaluate_system(source, &minus, blocks, settings)?;
        if plus_raw.len() != base.len() || minus_raw.len() != base.len() {
            return Err(SketchSolveError::UnstableEquationCount);
        }
        let plus_values = scale_residuals(&plus_raw, settings);
        let minus_values = scale_residuals(&minus_raw, settings);
        for row in 0..base.len() {
            jacobian[row][column] = (plus_values[row] - minus_values[row]) / (2.0 * step);
        }
    }
    Ok(jacobian)
}

/// Per-component damped-solve inputs. Parameter indices map the local
/// matrix/vector back to the source sketch without constructing a global dense
/// Jacobian or normal matrix.
#[derive(Clone, Debug, PartialEq)]
#[cfg(test)]
struct ComponentLinearSystem {
    parameter_indices: Vec<usize>,
    jacobian: Vec<Vec<f64>>,
    normal: Vec<Vec<f64>>,
    gradient: Vec<f64>,
    objective: f64,
}

#[cfg(test)]
fn build_component_linear_systems(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
    layouts: &[ComponentParameterLayout],
    settings: SketchSolveSettings,
) -> Result<Vec<ComponentLinearSystem>, SketchSolveError> {
    layouts
        .iter()
        .map(|layout| {
            let raw = evaluate_component_system(source, parameters, blocks, layout)?;
            let scaled = scale_residuals(&raw, settings);
            let jacobian = numerical_component_jacobian(
                source, parameters, blocks, layout, &scaled, settings,
            )?;
            let (normal, gradient) =
                component_normal_equations(&jacobian, &scaled, layout.parameter_indices.len())?;
            Ok(ComponentLinearSystem {
                parameter_indices: layout.parameter_indices.clone(),
                jacobian,
                normal,
                gradient,
                objective: squared_norm(&scaled),
            })
        })
        .collect()
}

/// Assemble a local JᵀJ and Jᵀr pair, retaining the requested column count
/// even when a component has no constraints (its system is exactly zero).
#[cfg(test)]
fn component_normal_equations(
    jacobian: &[Vec<f64>],
    residuals: &[f64],
    parameter_count: usize,
) -> Result<(Vec<Vec<f64>>, Vec<f64>), SketchSolveError> {
    if jacobian.len() != residuals.len() || jacobian.iter().any(|row| row.len() != parameter_count)
    {
        return Err(SketchSolveError::UnstableEquationCount);
    }
    let mut normal = vec![vec![0.0; parameter_count]; parameter_count];
    let mut gradient = vec![0.0; parameter_count];
    for (row_index, row) in jacobian.iter().enumerate() {
        for column in 0..parameter_count {
            gradient[column] += row[column] * residuals[row_index];
            for other in 0..parameter_count {
                normal[column][other] += row[column] * row[other];
            }
        }
    }
    if normal
        .iter()
        .flatten()
        .chain(&gradient)
        .any(|value| !value.is_finite())
    {
        return Err(SketchSolveError::NonFiniteParameters);
    }
    Ok((normal, gradient))
}

fn normal_equations(jacobian: &[Vec<f64>], residuals: &[f64]) -> (Vec<Vec<f64>>, Vec<f64>) {
    let columns = jacobian.first().map_or(0, Vec::len);
    let mut normal = vec![vec![0.0; columns]; columns];
    let mut gradient = vec![0.0; columns];
    for (row_index, row) in jacobian.iter().enumerate() {
        for column in 0..columns {
            gradient[column] += row[column] * residuals[row_index];
            for other in 0..columns {
                normal[column][other] += row[column] * row[other];
            }
        }
    }
    (normal, gradient)
}

/// Solve one component's damped normal system using the same diagonal
/// regularization policy as the dense reference implementation.
#[cfg(test)]
fn solve_component_step(system: &ComponentLinearSystem, damping: f64) -> Option<Vec<f64>> {
    if !damping.is_finite() || damping <= 0.0 {
        return None;
    }
    // An unconstrained singleton has parameters but no residual rows. It is a
    // valid zero-step component, not a singular system that should force every
    // other component to retry with larger global damping.
    if system.jacobian.is_empty() && system.gradient.iter().all(|value| *value == 0.0) {
        return Some(vec![0.0; system.gradient.len()]);
    }
    if system.normal.len() != system.gradient.len()
        || system
            .normal
            .iter()
            .any(|row| row.len() != system.gradient.len())
    {
        return None;
    }
    let mut damped = system.normal.clone();
    for (index, row) in damped.iter_mut().enumerate() {
        let diagonal = row[index].abs().max(1.0e-12);
        row[index] += damping * diagonal;
    }
    let rhs = system.gradient.iter().map(|value| -*value).collect();
    solve_linear_system(damped, rhs)
}

/// Build and scatter one shared-damping proposal from independent component systems.
/// A singular local system rejects the proposal so the caller can increase the
/// same global damping value, matching the dense solver's retry policy.
#[cfg(test)]
#[derive(Clone, Debug)]
struct PartitionedIterationOutcome {
    candidate_parameters: Option<Vec<f64>>,
    candidate_residuals: Vec<RawResidual>,
    candidate_objective: f64,
    damping: f64,
    step_norm: f64,
    accepted: bool,
    singular: bool,
    stagnated: bool,
}

/// Accept a partitioned proposal only when the complete sketch objective
/// strictly decreases. Equality is deliberately a rejection, matching the
/// dense solver's Levenberg–Marquardt acceptance rule.
#[cfg(test)]
fn candidate_objective_improves(current: f64, candidate: f64) -> bool {
    candidate < current
}

/// Execute one test-only partitioned LM iteration while preserving the dense
/// solver's global acceptance rule and shared damping schedule.
#[cfg(test)]
fn partitioned_iteration(
    source: &Sketch,
    parameters: &[f64],
    blocks: &[ParameterBlock],
    layouts: &[ComponentParameterLayout],
    settings: SketchSolveSettings,
    damping: f64,
) -> Result<PartitionedIterationOutcome, SketchSolveError> {
    let current_raw = evaluate_system(source, parameters, blocks, settings)?;
    let equation_count = current_raw.len();
    let current_objective = squared_norm(&scale_residuals(&current_raw, settings));
    let systems = build_component_linear_systems(source, parameters, blocks, layouts, settings)?;
    let Some(candidate_parameters) = component_step_candidate(parameters, &systems, damping)?
    else {
        return Ok(PartitionedIterationOutcome {
            candidate_parameters: None,
            candidate_residuals: Vec::new(),
            candidate_objective: current_objective,
            damping: damping * 10.0,
            step_norm: 0.0,
            accepted: false,
            singular: true,
            stagnated: false,
        });
    };

    let step = candidate_parameters
        .iter()
        .zip(parameters)
        .map(|(candidate, current)| candidate - current)
        .collect::<Vec<_>>();
    let step_norm = euclidean_norm(&step);
    let parameter_norm = euclidean_norm(parameters).max(1.0);
    if step_norm <= settings.step_tolerance * parameter_norm {
        return Ok(PartitionedIterationOutcome {
            candidate_parameters: Some(candidate_parameters),
            candidate_residuals: Vec::new(),
            candidate_objective: current_objective,
            damping,
            step_norm,
            accepted: false,
            singular: false,
            stagnated: true,
        });
    }

    let candidate_residuals = evaluate_system(source, &candidate_parameters, blocks, settings)?;
    if candidate_residuals.len() != equation_count {
        return Err(SketchSolveError::UnstableEquationCount);
    }
    let candidate_objective = squared_norm(&scale_residuals(&candidate_residuals, settings));
    let accepted = candidate_objective_improves(current_objective, candidate_objective);
    Ok(PartitionedIterationOutcome {
        candidate_parameters: Some(candidate_parameters),
        candidate_residuals,
        candidate_objective,
        damping: if accepted {
            (damping * 0.3).max(1.0e-12)
        } else {
            damping * 10.0
        },
        step_norm,
        accepted,
        singular: false,
        stagnated: false,
    })
}

#[cfg(test)]
fn component_step_candidate(
    parameters: &[f64],
    systems: &[ComponentLinearSystem],
    damping: f64,
) -> Result<Option<Vec<f64>>, SketchSolveError> {
    let Some(steps) = systems
        .iter()
        .map(|system| solve_component_step(system, damping))
        .collect::<Option<Vec<_>>>()
    else {
        return Ok(None);
    };
    apply_component_steps(parameters, systems, &steps).map(Some)
}

/// Scatter independent component steps into the original parameter order.
/// Overlapping component columns are rejected rather than silently summed.
#[cfg(test)]
fn apply_component_steps(
    parameters: &[f64],
    systems: &[ComponentLinearSystem],
    steps: &[Vec<f64>],
) -> Result<Vec<f64>, SketchSolveError> {
    if systems.len() != steps.len() {
        return Err(SketchSolveError::UnstableEquationCount);
    }
    let mut candidate = parameters.to_vec();
    let mut assigned = vec![false; parameters.len()];
    for (system, step) in systems.iter().zip(steps) {
        if system.parameter_indices.len() != step.len() {
            return Err(SketchSolveError::UnstableEquationCount);
        }
        for (&parameter_index, &delta) in system.parameter_indices.iter().zip(step) {
            if parameter_index >= candidate.len() || assigned[parameter_index] {
                return Err(SketchSolveError::UnstableEquationCount);
            }
            if !delta.is_finite() {
                return Err(SketchSolveError::NonFiniteParameters);
            }
            assigned[parameter_index] = true;
            candidate[parameter_index] += delta;
            if !candidate[parameter_index].is_finite() {
                return Err(SketchSolveError::NonFiniteParameters);
            }
        }
    }
    Ok(candidate)
}

fn solve_linear_system(mut matrix: Vec<Vec<f64>>, mut rhs: Vec<f64>) -> Option<Vec<f64>> {
    let size = rhs.len();
    if matrix.len() != size || matrix.iter().any(|row| row.len() != size) {
        return None;
    }
    for pivot_column in 0..size {
        let pivot_row = (pivot_column..size).max_by(|left, right| {
            matrix[*left][pivot_column]
                .abs()
                .total_cmp(&matrix[*right][pivot_column].abs())
        })?;
        if matrix[pivot_row][pivot_column].abs() <= 1.0e-24 {
            return None;
        }
        matrix.swap(pivot_column, pivot_row);
        rhs.swap(pivot_column, pivot_row);

        let pivot = matrix[pivot_column][pivot_column];
        for value in matrix[pivot_column].iter_mut().skip(pivot_column) {
            *value /= pivot;
        }
        rhs[pivot_column] /= pivot;

        for row in 0..size {
            if row == pivot_column {
                continue;
            }
            let factor = matrix[row][pivot_column];
            if factor == 0.0 {
                continue;
            }
            for column in pivot_column..size {
                matrix[row][column] -= factor * matrix[pivot_column][column];
            }
            rhs[row] -= factor * rhs[pivot_column];
        }
    }
    rhs.iter().all(|value| value.is_finite()).then_some(rhs)
}

/// Compute each independent component's rank using one threshold derived
/// from the maximum absolute entry across all component Jacobians. This is
/// numerically equivalent to the dense solver's global threshold policy.
#[cfg(test)]
fn component_jacobian_ranks(jacobians: &[Vec<Vec<f64>>], tolerance: f64) -> Vec<usize> {
    let maximum = jacobians
        .iter()
        .flat_map(|jacobian| jacobian.iter().flatten())
        .map(|value| value.abs())
        .fold(0.0, f64::max);
    let threshold = maximum * tolerance;
    jacobians
        .iter()
        .map(|jacobian| numerical_rank_with_threshold(jacobian, threshold))
        .collect()
}

#[cfg(test)]
fn component_system_ranks(systems: &[ComponentLinearSystem], tolerance: f64) -> Vec<usize> {
    let maximum = systems
        .iter()
        .flat_map(|system| system.jacobian.iter().flatten())
        .map(|value| value.abs())
        .fold(0.0, f64::max);
    let threshold = maximum * tolerance;
    systems
        .iter()
        .map(|system| numerical_rank_with_threshold(&system.jacobian, threshold))
        .collect()
}

fn numerical_rank(jacobian: &[Vec<f64>], tolerance: f64) -> usize {
    let maximum = jacobian
        .iter()
        .flatten()
        .map(|value| value.abs())
        .fold(0.0, f64::max);
    numerical_rank_with_threshold(jacobian, maximum * tolerance)
}

/// Compute rank against an absolute threshold shared by every component.
///
/// The dense reference solver derives one threshold from the maximum entry in
/// the complete Jacobian. Component-local rank calculations must reuse that
/// same threshold; deriving a fresh relative threshold per component changes
/// the reported global rank when disconnected components have different
/// numerical scales.
fn numerical_rank_with_threshold(jacobian: &[Vec<f64>], threshold: f64) -> usize {
    if jacobian.is_empty() || jacobian[0].is_empty() {
        return 0;
    }
    let mut matrix = jacobian.to_vec();
    let rows = matrix.len();
    let columns = matrix[0].len();
    let mut pivot_row = 0;
    for column in 0..columns {
        if pivot_row >= rows {
            break;
        }
        let Some(best_row) = (pivot_row..rows).max_by(|left, right| {
            matrix[*left][column]
                .abs()
                .total_cmp(&matrix[*right][column].abs())
        }) else {
            break;
        };
        if matrix[best_row][column].abs() <= threshold {
            continue;
        }
        matrix.swap(pivot_row, best_row);
        let pivot = matrix[pivot_row][column];
        for row in (pivot_row + 1)..rows {
            let factor = matrix[row][column] / pivot;
            for inner in column..columns {
                matrix[row][inner] -= factor * matrix[pivot_row][inner];
            }
        }
        pivot_row += 1;
    }
    pivot_row
}

fn squared_norm(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum()
}

fn euclidean_norm(values: &[f64]) -> f64 {
    squared_norm(values).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{SketchPointAnchor, SketchPointReference};

    fn line(start_m: [f64; 2], end_m: [f64; 2]) -> SketchEntity {
        SketchEntity::new(SketchGeometry::LineSegment { start_m, end_m })
    }

    fn session_with_horizontal_sketch() -> (DocumentSession, Uuid) {
        let mut project = mecha_domain::ProjectDocument::new("Sketch solver session");
        let mut sketch = Sketch::new("Profile", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.01],
            end_m: [0.05, 0.03],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: line_id,
            }));
        let sketch_id = sketch.id;
        project.sketches.push(sketch);
        (
            DocumentSession::new_unsaved(project).expect("valid sketch session"),
            sketch_id,
        )
    }

    #[test]
    fn session_preview_apply_and_undo_use_document_revision_commands() {
        let (mut session, sketch_id) = session_with_horizontal_sketch();
        let original = session.document().sketches[0].clone();
        let preview =
            preview_session_sketch_solve(&session, sketch_id, SketchSolveSettings::default())
                .expect("preview solve");
        assert_eq!(preview.base_revision, 0);
        assert_eq!(session.document().sketches[0], original);

        apply_session_sketch_solve(&mut session, preview).expect("accept solve proposal");
        assert_eq!(session.revision(), 1);
        assert!(session.is_dirty());
        match session.document().sketches[0].entities[0].geometry {
            SketchGeometry::LineSegment { start_m, end_m } => {
                assert!((start_m[1] - end_m[1]).abs() < 1.0e-9);
            }
            _ => panic!("line geometry should remain a line"),
        }

        session
            .undo(session.revision())
            .expect("undo accepted solve");
        assert_eq!(session.document().sketches[0], original);
    }

    #[test]
    fn stale_solve_preview_cannot_overwrite_newer_sketch_edits() {
        let (mut session, sketch_id) = session_with_horizontal_sketch();
        let preview =
            preview_session_sketch_solve(&session, sketch_id, SketchSolveSettings::default())
                .expect("preview solve");

        let mut newer = session.document().sketches[0].clone();
        newer.name = "Newer profile".to_owned();
        session
            .execute(
                DocumentCommand::UpdateSketch {
                    sketch: Box::new(newer),
                },
                session.revision(),
            )
            .expect("commit newer edit");

        assert!(matches!(
            apply_session_sketch_solve(&mut session, preview),
            Err(SketchSessionSolveError::Session(
                SessionError::StaleRevision {
                    expected: 0,
                    actual: 1
                }
            ))
        ));
        assert_eq!(session.document().sketches[0].name, "Newer profile");
    }

    #[test]
    fn unsolved_preview_cannot_be_accepted() {
        let mut project = mecha_domain::ProjectDocument::new("No constraints");
        let sketch = Sketch::new("Free", None);
        let sketch_id = sketch.id;
        project.sketches.push(sketch);
        let mut session = DocumentSession::new_unsaved(project).expect("valid session");
        let preview =
            preview_session_sketch_solve(&session, sketch_id, SketchSolveSettings::default())
                .expect("preview no-constraint sketch");

        assert!(matches!(
            apply_session_sketch_solve(&mut session, preview),
            Err(SketchSessionSolveError::ProposalNotSolved(
                SketchSolveStatus::NoConstraints
            ))
        ));
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn translation_preview_validates_constraints_without_mutating_source() {
        let mut sketch = Sketch::new("Translation preview", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.0],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: line_id,
            }));
        let original = sketch.clone();

        let preview = preview_sketch_translation(
            &sketch,
            line_id,
            [0.01, 0.02],
            SketchSolveSettings::default(),
        )
        .expect("translation preview");

        assert!(preview.valid);
        assert_eq!(preview.moved_entity_ids, vec![line_id]);
        assert_eq!(sketch, original);
        assert_eq!(
            preview.solve_result.status,
            SketchSolveStatus::SolvedUnderconstrained
        );
        match preview.candidate_sketch.entities[0].geometry {
            SketchGeometry::LineSegment { start_m, end_m } => {
                assert!((start_m[0] - 0.01).abs() < 1.0e-12);
                assert!((start_m[1] - 0.02).abs() < 1.0e-12);
                assert!((end_m[1] - 0.02).abs() < 1.0e-12);
            }
            _ => panic!("line geometry should remain a line"),
        }
    }

    #[test]
    fn lightweight_translation_preview_reports_constraints_without_solving() {
        let mut sketch = Sketch::new("Live drag", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.0],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: line_id,
            }));

        let preview = preview_sketch_translation_geometry(&sketch, line_id, [0.02, 0.03])
            .expect("lightweight translation preview");

        assert!(preview.valid);
        assert_eq!(preview.moved_entity_ids, vec![line_id]);
        assert_eq!(preview.residuals.len(), 1);
        assert!(preview.residuals[0].satisfied);
        assert_eq!(
            sketch.entities[0].geometry,
            SketchGeometry::LineSegment {
                start_m: [0.0, 0.0],
                end_m: [0.05, 0.0],
            }
        );
    }

    #[test]
    fn lightweight_translation_preview_reports_violated_constraints() {
        let mut sketch = Sketch::new("Invalid live drag", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.02],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: line_id,
            }));

        let preview = preview_sketch_translation_geometry(&sketch, line_id, [0.01, 0.0])
            .expect("lightweight translation preview");

        assert!(!preview.valid);
        assert_eq!(preview.residuals.len(), 1);
        assert!(!preview.residuals[0].satisfied);
        match &preview.candidate_sketch.entities[0].geometry {
            SketchGeometry::LineSegment { start_m, end_m } => {
                assert!((start_m[0] - 0.01).abs() < 1.0e-12);
                assert!(start_m[1].abs() < 1.0e-12);
                assert!((end_m[0] - 0.06).abs() < 1.0e-12);
                assert!((end_m[1] - 0.02).abs() < 1.0e-12);
            }
            _ => panic!("preview should preserve line geometry"),
        }
        assert_eq!(
            sketch.entities[0].geometry,
            SketchGeometry::LineSegment {
                start_m: [0.0, 0.0],
                end_m: [0.05, 0.02],
            }
        );
    }

    #[test]
    fn translation_preview_rejects_a_candidate_that_solver_would_need_to_repair() {
        let mut sketch = Sketch::new("Already inconsistent", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.02],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: line_id,
            }));

        let preview = preview_sketch_translation(
            &sketch,
            line_id,
            [0.01, 0.0],
            SketchSolveSettings::default(),
        )
        .expect("translation preview should report diagnostics");

        assert!(!preview.valid);
        assert_ne!(preview.candidate_sketch, preview.solve_result.sketch);
        assert!(
            preview
                .solve_result
                .residuals
                .iter()
                .all(|residual| residual.satisfied)
        );
    }

    #[test]
    fn translation_preview_rejects_fixed_constraint_group() {
        let mut sketch = Sketch::new("Fixed translation", None);
        let point = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let point_id = point.id;
        let reference_geometry = point.geometry.clone();
        sketch.entities.push(point);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: point_id,
                reference_geometry,
            }));

        assert!(matches!(
            preview_sketch_translation(
                &sketch,
                point_id,
                [0.01, 0.0],
                SketchSolveSettings::default(),
            ),
            Err(SketchSolveError::TranslationGroupLocked)
        ));
        assert!(matches!(
            preview_sketch_translation_geometry(&sketch, point_id, [0.01, 0.0]),
            Err(SketchSolveError::TranslationGroupLocked)
        ));
    }

    #[test]
    fn solves_horizontal_line_without_mutating_source_sketch() {
        let mut sketch = Sketch::new("Horizontal", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.01],
            end_m: [0.05, 0.03],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: line_id,
            }));
        let original = sketch.clone();

        let result =
            solve_sketch(&sketch, SketchSolveSettings::default()).expect("solve horizontal line");

        assert_eq!(sketch, original);
        assert_eq!(result.status, SketchSolveStatus::SolvedUnderconstrained);
        match result.sketch.entities[0].geometry {
            SketchGeometry::LineSegment { start_m, end_m } => {
                assert!((start_m[1] - end_m[1]).abs() < 1.0e-9);
            }
            _ => panic!("line geometry should remain a line"),
        }
        assert!(result.remaining_degrees_of_freedom >= 3);
    }

    #[test]
    fn duplicate_constraints_are_reported_as_redundant_equations() {
        let mut sketch = Sketch::new("Redundant horizontal constraints", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.01],
            end_m: [0.05, 0.03],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        for _ in 0..2 {
            sketch
                .constraints
                .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                    entity_id: line_id,
                }));
        }

        let result = solve_sketch(&sketch, SketchSolveSettings::default())
            .expect("solve duplicate constraints");
        let repeated = solve_sketch(&sketch, SketchSolveSettings::default())
            .expect("repeat duplicate-constraint solve");
        assert_eq!(result, repeated);

        assert_eq!(result.status, SketchSolveStatus::SolvedUnderconstrained);
        assert_eq!(result.equation_count, 2);
        assert_eq!(result.jacobian_rank, 1);
        assert_eq!(result.redundant_equation_count, 1);
        assert_eq!(result.remaining_degrees_of_freedom, 3);
        assert!(result.residuals.iter().all(|residual| residual.satisfied));
    }

    #[test]
    fn solves_coincident_points_with_one_fixed_point_and_reports_full_rank() {
        let mut sketch = Sketch::new("Coincident points", None);
        let first = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let first_id = first.id;
        let second = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.02, -0.01],
        });
        let second_id = second.id;
        let fixed_geometry = first.geometry.clone();
        sketch.entities.extend([first, second]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: first_id,
                reference_geometry: fixed_geometry,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: first_id,
                    anchor: SketchPointAnchor::Point,
                },
                second: SketchPointReference {
                    entity_id: second_id,
                    anchor: SketchPointAnchor::Point,
                },
            }));

        let result =
            solve_sketch(&sketch, SketchSolveSettings::default()).expect("solve coincident points");
        assert_eq!(result.status, SketchSolveStatus::SolvedFullyConstrained);
        assert_eq!(result.remaining_degrees_of_freedom, 0);
        match result.sketch.entities[1].geometry {
            SketchGeometry::Point { position_m } => {
                assert!(position_m[0].abs() < 1.0e-8);
                assert!(position_m[1].abs() < 1.0e-8);
            }
            _ => panic!("point geometry should remain a point"),
        }
    }

    #[test]
    fn empty_constraint_system_is_explicitly_not_solved() {
        let sketch = Sketch::new("Free sketch", None);
        let result =
            solve_sketch(&sketch, SketchSolveSettings::default()).expect("empty constraint system");
        assert_eq!(result.status, SketchSolveStatus::NoConstraints);
        assert_eq!(result.iterations, 0);
        assert_eq!(result.equation_count, 0);
        assert_eq!(result.remaining_degrees_of_freedom, 0);
    }

    #[test]
    fn authored_group_diagnostics_distinguish_free_partial_full_and_violated() {
        let mut sketch = Sketch::new("Constraint markers", None);
        let free = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let partial = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.02, 0.],
        });
        let full = SketchEntity::new(SketchGeometry::Circle {
            center_m: [0.03, 0.03],
            radius_m: 0.01,
        });
        let violated = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.02, 0.01],
        });
        let ids = [free.id, partial.id, full.id, violated.id];
        sketch.constraints = vec![
            SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: partial.id,
            }),
            SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: full.id,
                reference_geometry: full.geometry.clone(),
            }),
            SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: violated.id,
            }),
        ];
        sketch.entities = vec![free, partial, full, violated];
        let before = sketch.clone();
        let review = diagnose_sketch_constraints(&sketch, SketchSolveSettings::default()).unwrap();
        let group = |id| review.iter().find(|g| g.entity_ids.contains(&id)).unwrap();
        assert_eq!(
            (group(ids[0]).state, group(ids[0]).remaining_dof),
            (SketchConstraintState::Unconstrained, 2)
        );
        assert_eq!(
            (group(ids[1]).state, group(ids[1]).remaining_dof),
            (SketchConstraintState::Underconstrained, 3)
        );
        assert_eq!(
            (group(ids[2]).state, group(ids[2]).remaining_dof),
            (SketchConstraintState::FullyConstrained, 0)
        );
        assert_eq!(group(ids[3]).state, SketchConstraintState::Violated);
        assert_eq!(group(ids[3]).violated_constraints.len(), 1);
        let choices =
            suggest_sketch_constraints(&sketch, ids[1], SketchSolveSettings::default()).unwrap();
        assert!(choices.iter().any(|c| matches!(
            c.constraint.definition,
            SketchConstraintKind::Distance { .. }
        ) && c.before_dof == 3
            && c.after_dof == 2));
        assert!(choices.iter().all(|c| !matches!(
            c.constraint.definition,
            SketchConstraintKind::Horizontal { .. } | SketchConstraintKind::Vertical { .. }
        )));
        assert!(
            suggest_sketch_constraints(&sketch, ids[3], SketchSolveSettings::default())
                .unwrap()
                .is_empty()
        );
        assert!(
            suggest_sketch_constraints(&sketch, ids[2], SketchSolveSettings::default())
                .unwrap()
                .is_empty()
        );
        let mut candidate = sketch.clone();
        candidate.constraints.push(choices[0].constraint.clone());
        let updated =
            diagnose_sketch_constraints(&candidate, SketchSolveSettings::default()).unwrap();
        assert!(
            updated
                .iter()
                .find(|g| g.entity_ids.contains(&ids[1]))
                .unwrap()
                .remaining_dof
                < 3
        );
        assert_eq!(sketch, before);
        let mut limited = SketchSolveSettings::default();
        limited.maximum_parameters = 1;
        assert!(matches!(
            diagnose_sketch_constraints(&sketch, limited),
            Err(SketchSolveError::ResourceLimitExceeded { .. })
        ));
    }
    #[test]
    fn connected_group_local_rank_matches_dense_and_dependency_warning_is_not_conflict() {
        use mecha_domain::{SketchPointAnchor, SketchPointReference};
        let mut sketch = Sketch::new("Connected", None);
        let a = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let b = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let ids = [a.id, b.id];
        let link = SketchConstraintKind::Coincident {
            first: SketchPointReference {
                entity_id: a.id,
                anchor: SketchPointAnchor::Point,
            },
            second: SketchPointReference {
                entity_id: b.id,
                anchor: SketchPointAnchor::Point,
            },
        };
        sketch.entities = vec![a, b];
        sketch.constraints = vec![
            SketchConstraint::new(link.clone()),
            SketchConstraint::new(link),
        ];
        let groups = diagnose_sketch_constraints(&sketch, SketchSolveSettings::default()).unwrap();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].entity_ids, ids);
        assert_eq!(groups[0].state, SketchConstraintState::Underconstrained);
        assert_eq!(groups[0].remaining_dof, 2);
        assert_eq!(groups[0].local_dof(ids[0]), Some(2));
        assert_eq!(groups[0].local_dof(ids[1]), Some(2));
        assert_eq!(groups[0].dependent_equations, 2);
        let dense = solve_sketch(&sketch, SketchSolveSettings::default()).unwrap();
        assert_eq!(groups[0].remaining_dof, dense.remaining_degrees_of_freedom);
    }

    #[test]
    fn existing_relation_review_distinguishes_duplicate_conflict_and_violation() {
        let settings = SketchSolveSettings::default();
        let mut sketch = Sketch::new("Review relations", None);
        let a = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let b = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.02, 0.],
        });
        let c = line([0., 0.], [0.02, 0.01]);
        let a_ref = SketchPointReference {
            entity_id: a.id,
            anchor: SketchPointAnchor::Point,
        };
        let b_ref = SketchPointReference {
            entity_id: b.id,
            anchor: SketchPointAnchor::Point,
        };
        let first = SketchConstraint::new(SketchConstraintKind::HorizontalDistance {
            first: a_ref,
            second: b_ref,
            distance_m: 0.02,
        });
        let reverse = SketchConstraint::new(SketchConstraintKind::HorizontalDistance {
            first: b_ref,
            second: a_ref,
            distance_m: -0.02,
        });
        let conflict = SketchConstraint::new(SketchConstraintKind::HorizontalDistance {
            first: b_ref,
            second: a_ref,
            distance_m: -0.03,
        });
        let repairable =
            SketchConstraint::new(SketchConstraintKind::Horizontal { entity_id: c.id });
        let (first_id, reverse_id, conflict_id, repairable_id) =
            (first.id, reverse.id, conflict.id, repairable.id);
        sketch.entities = vec![a, b, c];
        sketch.constraints = vec![first, reverse, repairable];
        let review = diagnose_sketch_constraints(&sketch, settings).unwrap();
        let group = &review[0];
        assert_eq!(group.constraint_reviews[0].locally_rank_neutral, Some(true));
        assert_eq!(group.constraint_reviews[1].duplicate_of, Some(first_id));
        assert_eq!(group.constraint_reviews[1].locally_rank_neutral, Some(true));
        assert_eq!(group.constraint_reviews[0].incompatible_with, None);
        let ordinary_violation = &review[1].constraint_reviews[0];
        assert_eq!(ordinary_violation.constraint_id, repairable_id);
        assert!(!ordinary_violation.residuals[0].satisfied);
        assert_eq!(ordinary_violation.incompatible_with, None);
        assert_eq!(ordinary_violation.locally_rank_neutral, None);
        sketch.constraints.push(conflict);
        let original = sketch.clone();
        let review = diagnose_sketch_constraints(&sketch, settings).unwrap();
        let rows = &review[0].constraint_reviews;
        assert_eq!(review[0].state, SketchConstraintState::Violated);
        assert_eq!(rows[0].constraint_id, first_id);
        assert!(rows[0].residuals[0].satisfied);
        assert_eq!(rows[0].incompatible_with, Some(conflict_id));
        assert_eq!(rows[1].constraint_id, reverse_id);
        assert_eq!(rows[1].duplicate_of, Some(first_id));
        assert_eq!(rows[2].constraint_id, conflict_id);
        assert_eq!(rows[2].incompatible_with, Some(first_id));
        assert!(!rows[2].residuals[0].satisfied);
        assert!(rows.iter().all(|r| r.locally_rank_neutral.is_none()));
        assert_eq!(sketch, original);
    }

    #[test]
    fn target_conflict_requires_same_measurement_and_disjoint_tolerances() {
        let settings = SketchSolveSettings::default();
        let entity = Uuid::new_v4();
        let other = Uuid::new_v4();
        let radius = |entity_id, radius_m| SketchConstraintKind::Radius {
            entity_id,
            radius_m,
        };
        let a = radius(entity, 0.02);
        assert_eq!(
            compare_constraint_definitions(
                &a,
                &radius(entity, 0.02 + settings.length_tolerance_m),
                settings
            ),
            DefinitionPair::Unclassified
        );
        assert_eq!(
            compare_constraint_definitions(&a, &radius(entity, 0.03), settings),
            DefinitionPair::IncompatibleTargets
        );
        assert_eq!(
            compare_constraint_definitions(&a, &radius(other, 0.03), settings),
            DefinitionPair::Unclassified
        );
        let angle = |first_entity_id, second_entity_id, angle_rad| SketchConstraintKind::Angle {
            first_entity_id,
            second_entity_id,
            angle_rad,
        };
        assert_eq!(
            compare_constraint_definitions(
                &angle(entity, other, 0.8),
                &angle(other, entity, 0.8),
                settings
            ),
            DefinitionPair::Duplicate
        );
        assert_eq!(
            compare_constraint_definitions(
                &angle(entity, other, 0.8),
                &angle(other, entity, 1.1),
                settings
            ),
            DefinitionPair::IncompatibleTargets
        );
        let a_ref = SketchPointReference {
            entity_id: entity,
            anchor: SketchPointAnchor::Start,
        };
        let b_ref = SketchPointReference {
            entity_id: other,
            anchor: SketchPointAnchor::End,
        };
        let distance = |first, second, distance_m| SketchConstraintKind::Distance {
            first,
            second,
            distance_m,
        };
        assert_eq!(
            compare_constraint_definitions(
                &distance(a_ref, b_ref, 0.02),
                &distance(b_ref, a_ref, 0.02),
                settings
            ),
            DefinitionPair::Duplicate
        );
        assert_eq!(
            compare_constraint_definitions(
                &distance(a_ref, b_ref, 0.02),
                &distance(b_ref, a_ref, 0.021),
                settings
            ),
            DefinitionPair::IncompatibleTargets
        );
        assert_eq!(
            compare_constraint_definitions(
                &distance(a_ref, b_ref, 0.02),
                &distance(
                    a_ref,
                    SketchPointReference {
                        anchor: SketchPointAnchor::Start,
                        ..b_ref
                    },
                    0.021
                ),
                settings
            ),
            DefinitionPair::Unclassified
        );
    }

    #[test]
    fn local_mobility_distinguishes_fixed_point_from_connected_line() {
        let mut sketch = Sketch::new("Mixed mobility", None);
        let a = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let b = line([0., 0.], [0.02, 0.]);
        let (a_id, b_id) = (a.id, b.id);
        sketch.constraints = vec![
            SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: a.id,
                reference_geometry: a.geometry.clone(),
            }),
            SketchConstraint::new(SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: a.id,
                    anchor: SketchPointAnchor::Point,
                },
                second: SketchPointReference {
                    entity_id: b.id,
                    anchor: SketchPointAnchor::Start,
                },
            }),
        ];
        sketch.entities = vec![b, a]; // Deliberately reverse entity order.
        let settings = SketchSolveSettings::default();
        let before = sketch.clone();
        let groups = diagnose_sketch_constraints(&sketch, settings).unwrap();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].remaining_dof, 2);
        assert_eq!(groups[0].local_dof(a_id), Some(0));
        assert_eq!(groups[0].local_dof(b_id), Some(2));
        assert!(
            suggest_sketch_constraints(&sketch, a_id, settings)
                .unwrap()
                .is_empty()
        );
        assert!(
            !suggest_sketch_constraints(&sketch, b_id, settings)
                .unwrap()
                .is_empty()
        );
        assert_eq!(sketch, before);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: b_id,
            }));
        let groups = diagnose_sketch_constraints(&sketch, settings).unwrap();
        assert_eq!(groups[0].remaining_dof, 1);
        assert_eq!(groups[0].local_dof(b_id), Some(1));
        if let SketchGeometry::LineSegment { end_m, .. } = &mut sketch.entities[0].geometry {
            end_m[1] = 0.01;
        }
        let groups = diagnose_sketch_constraints(&sketch, settings).unwrap();
        assert_eq!(groups[0].state, SketchConstraintState::Violated);
        assert_eq!(groups[0].local_dof(a_id), None);
        assert_eq!(groups[0].local_dof(b_id), None);
    }

    #[test]
    fn projected_mobility_has_bounded_work_and_rejects_inconsistent_rank() {
        assert_eq!(
            projected_entity_dof(&[vec![1., 0.]], 2, 1, 0, 1, 1e-9),
            Some(0)
        );
        assert_eq!(
            projected_entity_dof(&[vec![1., -1.]], 2, 1, 0, 1, 1e-9),
            Some(1)
        );
        assert_eq!(
            projected_entity_dof(&[vec![1.; 50]], 50, 1, 0, 2, 1e-9),
            None
        );
        assert_eq!(
            projected_entity_dof(&vec![vec![1., 0.]; 129], 2, 1, 0, 1, 1e-9),
            None
        );
        assert_eq!(projected_entity_dof(&[], 2, 3, 0, 1, 1e-9), None);
    }

    #[test]
    fn pair_suggestions_merge_groups_and_reject_duplicate_or_violated_relations() {
        use mecha_domain::{SketchPointAnchor, SketchPointReference};
        let settings = SketchSolveSettings::default();
        let mut sketch = Sketch::new("Pair constraints", None);
        let a = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.02, 0.],
        });
        let b = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.02, 0.],
            end_m: [0.04, 0.],
        });
        let refs = [
            SketchPointReference {
                entity_id: a.id,
                anchor: SketchPointAnchor::End,
            },
            SketchPointReference {
                entity_id: b.id,
                anchor: SketchPointAnchor::Start,
            },
        ];
        sketch.entities = vec![a, b];
        let before = sketch.clone();
        let choices = suggest_sketch_pair_constraints(&sketch, refs[0], refs[1], settings).unwrap();
        assert!(choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Parallel { .. }
        ) && s.before_dof == 8
            && s.after_dof == 7));
        assert!(
            choices
                .iter()
                .any(|s| matches!(s.constraint.definition, SketchConstraintKind::Equal { .. }))
        );
        assert!(!choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Perpendicular { .. }
        )));
        let coincidence = choices
            .iter()
            .find(|s| {
                matches!(
                    s.constraint.definition,
                    SketchConstraintKind::Coincident { .. }
                )
            })
            .unwrap();
        assert_eq!((coincidence.before_dof, coincidence.after_dof), (8, 6));
        assert_eq!(sketch, before);
        sketch.constraints.push(coincidence.constraint.clone());
        let group = diagnose_sketch_constraints(&sketch, settings).unwrap();
        assert_eq!(group.len(), 1);
        assert_eq!(group[0].remaining_dof, 6);
        let choices = suggest_sketch_pair_constraints(&sketch, refs[1], refs[0], settings).unwrap();
        assert!(choices.iter().all(|s| s.before_dof == 6 && s.after_dof < 6));
        assert!(!choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Coincident { .. }
                | SketchConstraintKind::HorizontalDistance { .. }
                | SketchConstraintKind::VerticalDistance { .. }
        )));
        // The source is now inconsistent at the same endpoints: do not offer
        // additional "fixes" to either affected group.
        if let SketchGeometry::LineSegment { start_m, .. } = &mut sketch.entities[1].geometry {
            start_m[1] = 0.001;
        }
        assert!(
            suggest_sketch_pair_constraints(&sketch, refs[0], refs[1], settings)
                .unwrap()
                .is_empty()
        );
    }
    #[test]
    fn pair_suggestions_use_signed_anchor_offsets_and_fixed_reference() {
        use mecha_domain::{SketchPointAnchor, SketchPointReference};
        let settings = SketchSolveSettings::default();
        let mut sketch = Sketch::new("Reference and movable point", None);
        let a = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.03, 0.],
        });
        let b = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.01, 0.01],
        });
        let refs = [
            SketchPointReference {
                entity_id: a.id,
                anchor: SketchPointAnchor::Point,
            },
            SketchPointReference {
                entity_id: b.id,
                anchor: SketchPointAnchor::Point,
            },
        ];
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: a.id,
                reference_geometry: a.geometry.clone(),
            }));
        sketch.entities = vec![a, b];
        let choices = suggest_sketch_pair_constraints(&sketch, refs[0], refs[1], settings).unwrap();
        assert!(choices.iter().any(|s|matches!(s.constraint.definition,SketchConstraintKind::HorizontalDistance{distance_m,..} if (distance_m+0.02).abs()<1e-12)&&s.before_dof==2&&s.after_dof==1));
        assert!(choices.iter().any(|s|matches!(s.constraint.definition,SketchConstraintKind::VerticalDistance{distance_m,..} if (distance_m-0.01).abs()<1e-12)));
        assert!(choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Distance { .. }
        )));
        assert!(!choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Coincident { .. }
        )));
        assert!(
            suggest_sketch_pair_constraints(&sketch, refs[0], refs[0], settings)
                .unwrap()
                .is_empty()
        );
        let invalid = SketchPointReference {
            anchor: SketchPointAnchor::Center,
            ..refs[1]
        };
        assert!(
            suggest_sketch_pair_constraints(&sketch, refs[0], invalid, settings)
                .unwrap()
                .is_empty()
        );
    }
    #[test]
    fn non_orthogonal_pair_angle_uses_current_geometry_and_perpendicular_is_offered_when_satisfied()
    {
        use mecha_domain::{SketchPointAnchor, SketchPointReference};
        let mut sketch = Sketch::new("Angle", None);
        let a = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.02, 0.],
        });
        let b = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.01, 0.01],
        });
        let refs = [
            SketchPointReference {
                entity_id: a.id,
                anchor: SketchPointAnchor::Start,
            },
            SketchPointReference {
                entity_id: b.id,
                anchor: SketchPointAnchor::Start,
            },
        ];
        sketch.entities = vec![a, b];
        let choices = suggest_sketch_pair_constraints(
            &sketch,
            refs[0],
            refs[1],
            SketchSolveSettings::default(),
        )
        .unwrap();
        assert!(choices.iter().any(|s|matches!(s.constraint.definition,SketchConstraintKind::Angle{angle_rad,..} if (angle_rad-std::f64::consts::FRAC_PI_4).abs()<1e-9)));
        assert!(!choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Parallel { .. } | SketchConstraintKind::Perpendicular { .. }
        )));
        sketch.entities[1].geometry = SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0., 0.02],
        };
        let choices = suggest_sketch_pair_constraints(
            &sketch,
            refs[0],
            refs[1],
            SketchSolveSettings::default(),
        )
        .unwrap();
        assert!(choices.iter().any(|s| matches!(
            s.constraint.definition,
            SketchConstraintKind::Perpendicular { .. }
        )));
    }

    #[test]
    fn component_rank_uses_the_global_dense_threshold_across_scales() {
        // Independent relative thresholds would count both components. The
        // dense reference system derives one threshold from the full matrix.
        let large_component = vec![vec![1.0e8]];
        let small_component = vec![vec![1.0e-4]];
        let global_threshold = 1.0e8 * 1.0e-8;

        assert_eq!(numerical_rank(&large_component, 1.0e-8), 1);
        assert_eq!(numerical_rank(&small_component, 1.0e-8), 1);
        assert_eq!(
            numerical_rank_with_threshold(&large_component, global_threshold)
                + numerical_rank_with_threshold(&small_component, global_threshold),
            1
        );
    }

    #[test]
    fn component_parameter_layout_preserves_source_indices_and_free_entities() {
        let mut sketch = Sketch::new("Interleaved components", None);
        let first = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let isolated = SketchEntity::new(SketchGeometry::Arc {
            center_m: [0.0, 0.0],
            radius_m: 0.5,
            start_angle_rad: 0.0,
            sweep_angle_rad: 1.0,
        });
        let second = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [1.0, 0.0],
        });
        let first_id = first.id;
        let second_id = second.id;
        let isolated_id = isolated.id;
        sketch.entities.extend([first, isolated, second]);
        let constraint = SketchConstraint::new(SketchConstraintKind::Coincident {
            first: SketchPointReference {
                entity_id: first_id,
                anchor: SketchPointAnchor::Point,
            },
            second: SketchPointReference {
                entity_id: second_id,
                anchor: SketchPointAnchor::Start,
            },
        });
        let constraint_id = constraint.id;
        sketch.constraints.push(constraint);

        let (_, blocks) = encode_parameters(&sketch);
        let layouts = build_component_parameter_layout(&sketch, &blocks)
            .expect("valid component parameter mapping");

        assert_eq!(layouts.len(), 2);
        assert_eq!(layouts[0].entity_ids, vec![first_id, second_id]);
        assert_eq!(layouts[0].parameter_indices, vec![0, 1, 7, 8, 9, 10]);
        assert_eq!(layouts[0].constraint_indices, vec![0]);
        assert_eq!(layouts[1].entity_ids, vec![isolated_id]);
        assert_eq!(layouts[1].parameter_indices, vec![2, 3, 4, 5, 6]);
        assert!(layouts[1].constraint_indices.is_empty());
        assert_eq!(sketch.constraints[0].id, constraint_id);
    }

    #[test]
    fn component_local_residuals_and_jacobian_match_dense_rows_and_columns() {
        let mut sketch = Sketch::new("Component-local evaluation", None);
        let first = line([0.0, 0.0], [1.0, 0.2]);
        let second = line([2.0, 0.0], [3.0, 0.0]);
        let isolated = SketchEntity::new(SketchGeometry::Circle {
            center_m: [5.0, 1.0],
            radius_m: 0.5,
        });
        let first_id = first.id;
        let second_id = second.id;
        sketch.entities.extend([first, isolated, second]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: first_id,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Vertical {
                entity_id: second_id,
            }));

        let settings = SketchSolveSettings::default();
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        assert_eq!(layouts.len(), 3);

        let dense_raw =
            evaluate_system(&sketch, &parameters, &blocks, settings).expect("dense residuals");
        for layout in &layouts {
            let local_raw = evaluate_component_system(&sketch, &parameters, &blocks, layout)
                .expect("local residuals");
            let mut expected = Vec::new();
            for &index in &layout.constraint_indices {
                let constraint_id = sketch.constraints[index].id;
                expected.extend(
                    dense_raw
                        .iter()
                        .filter(|residual| residual.constraint_id == constraint_id)
                        .copied(),
                );
            }
            assert_eq!(local_raw.len(), expected.len());
            for (actual, expected) in local_raw.iter().zip(expected) {
                assert_eq!(actual.constraint_id, expected.constraint_id);
                assert_eq!(actual.component_index, expected.component_index);
                assert_eq!(actual.value, expected.value);
                assert_eq!(actual.unit, expected.unit);
            }
            let base = scale_residuals(&local_raw, settings);
            let jacobian = numerical_component_jacobian(
                &sketch,
                &parameters,
                &blocks,
                layout,
                &base,
                settings,
            )
            .expect("component Jacobian");
            assert_eq!(jacobian.len(), base.len());
            assert!(
                jacobian
                    .iter()
                    .all(|row| row.len() == layout.parameter_indices.len())
            );
        }
        assert!(layouts[1].constraint_indices.is_empty());
        assert_eq!(layouts[1].parameter_indices.len(), 3);
    }

    #[test]
    fn component_damped_steps_match_dense_reference_and_scatter_safely() {
        let mut sketch = Sketch::new("Component damped steps", None);
        let first = line([0.0, 0.0], [1.0, 0.2]);
        let second = line([2.0, 0.0], [3.0, 0.4]);
        let free = SketchEntity::new(SketchGeometry::Circle {
            center_m: [5.0, 1.0],
            radius_m: 0.5,
        });
        let first_id = first.id;
        let second_id = second.id;
        sketch.entities.extend([first, free, second]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: first_id,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Vertical {
                entity_id: second_id,
            }));

        let settings = SketchSolveSettings::default();
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let raw =
            evaluate_system(&sketch, &parameters, &blocks, settings).expect("dense residuals");
        let scaled = scale_residuals(&raw, settings);
        let jacobian = numerical_jacobian(&sketch, &parameters, &blocks, &scaled, settings)
            .expect("dense Jacobian");
        let (normal, gradient) = normal_equations(&jacobian, &scaled);
        let systems =
            build_component_linear_systems(&sketch, &parameters, &blocks, &layouts, settings)
                .expect("local systems");
        let damping = settings.initial_damping;
        let mut dense_damped = normal.clone();
        for (index, row) in dense_damped.iter_mut().enumerate() {
            row[index] += damping * row[index].abs().max(1.0e-12);
        }
        let dense_rhs = gradient.iter().map(|value| -*value).collect();
        let dense_step =
            solve_linear_system(dense_damped, dense_rhs).expect("dense damped reference step");
        let local_steps = systems
            .iter()
            .map(|system| solve_component_step(system, damping).expect("local damped step"))
            .collect::<Vec<_>>();
        for (system, step) in systems.iter().zip(&local_steps) {
            for (&global_index, &local_delta) in system.parameter_indices.iter().zip(step) {
                assert!((local_delta - dense_step[global_index]).abs() < 1.0e-8);
            }
        }
        let candidate = component_step_candidate(&parameters, &systems, damping)
            .expect("component proposal assembly")
            .expect("all local systems solvable");
        for (index, value) in candidate.iter().enumerate() {
            assert!((*value - (parameters[index] + dense_step[index])).abs() < 1.0e-8);
        }

        // The partitioned proposal must be judged against the same complete
        // residual vector as the dense solver, not by summing stale local
        // linearization objectives from the pre-step state.
        let candidate_sketch =
            apply_parameters(&sketch, &candidate, &blocks).expect("candidate sketch");
        let dense_candidate = evaluate_system(&candidate_sketch, &candidate, &blocks, settings)
            .expect("dense candidate residuals");
        let dense_candidate_objective = squared_norm(&scale_residuals(&dense_candidate, settings));
        let component_candidate_objective = layouts
            .iter()
            .map(|layout| {
                let raw = evaluate_component_system(&candidate_sketch, &candidate, &blocks, layout)
                    .expect("component candidate residuals");
                squared_norm(&scale_residuals(&raw, settings))
            })
            .sum::<f64>();
        assert!(
            (component_candidate_objective - dense_candidate_objective).abs() < 1.0e-12,
            "component candidate objective must match the complete dense objective"
        );
    }

    #[test]
    fn component_scatter_rejects_overlapping_and_out_of_range_columns() {
        let first = ComponentLinearSystem {
            parameter_indices: vec![0],
            jacobian: vec![vec![1.0]],
            normal: vec![vec![1.0]],
            gradient: vec![1.0],
            objective: 1.0,
        };
        let overlapping = ComponentLinearSystem {
            parameter_indices: vec![0],
            ..first.clone()
        };
        assert!(matches!(
            apply_component_steps(
                &[0.0],
                &[first.clone(), overlapping],
                &[vec![1.0], vec![2.0]]
            ),
            Err(SketchSolveError::UnstableEquationCount)
        ));

        let out_of_range = ComponentLinearSystem {
            parameter_indices: vec![1],
            ..first.clone()
        };
        assert!(matches!(
            apply_component_steps(&[0.0], &[out_of_range], &[vec![1.0]]),
            Err(SketchSolveError::UnstableEquationCount)
        ));
    }

    #[test]
    fn component_scatter_rejects_non_finite_and_mismatched_steps() {
        let system = ComponentLinearSystem {
            parameter_indices: vec![0],
            jacobian: vec![vec![1.0]],
            normal: vec![vec![1.0]],
            gradient: vec![1.0],
            objective: 1.0,
        };
        assert!(matches!(
            apply_component_steps(&[0.0], std::slice::from_ref(&system), &[vec![f64::NAN]]),
            Err(SketchSolveError::NonFiniteParameters)
        ));
        assert!(matches!(
            apply_component_steps(&[0.0], std::slice::from_ref(&system), &[]),
            Err(SketchSolveError::UnstableEquationCount)
        ));
        assert!(matches!(
            apply_component_steps(&[0.0], &[system], &[vec![1.0, 2.0]]),
            Err(SketchSolveError::UnstableEquationCount)
        ));
    }

    #[test]
    fn component_normal_equations_reject_malformed_and_non_finite_inputs() {
        assert!(matches!(
            component_normal_equations(&[vec![1.0, 2.0]], &[], 2),
            Err(SketchSolveError::UnstableEquationCount)
        ));
        assert!(matches!(
            component_normal_equations(&[vec![1.0]], &[1.0], 2),
            Err(SketchSolveError::UnstableEquationCount)
        ));
        assert!(matches!(
            component_normal_equations(&[vec![f64::INFINITY]], &[1.0], 1),
            Err(SketchSolveError::NonFiniteParameters)
        ));
    }

    #[test]
    fn partitioned_iteration_rejects_a_worsening_nonlinear_angle_proposal() {
        let mut sketch = Sketch::new("Rejected nonlinear angle proposal", None);
        let first = line([0.0, 0.0], [(-2.8_f64).cos(), (-2.8_f64).sin()]);
        let first_id = first.id;
        let second = line([3.0, 0.0], [3.0 + (-2.8_f64).cos(), (-2.8_f64).sin()]);
        let second_id = second.id;
        let third = line([6.0, 0.0], [6.0 + (-2.0_f64).cos(), (-2.0_f64).sin()]);
        let third_id = third.id;
        sketch.entities.extend([first, second, third]);

        // These three individually valid angle targets form an inconsistent
        // cycle. The local least-squares model proposes a finite step, but
        // rotating the shared middle line moves the first pair across the
        // nonlinear angle objective's branch and makes the complete objective
        // worse. Acceptance must therefore use freshly evaluated global
        // residuals rather than the local quadratic prediction.
        for (first_entity_id, second_entity_id, angle_rad) in [
            (first_id, second_id, 0.1),
            (second_id, third_id, 0.1),
            (first_id, third_id, 1.5),
        ] {
            sketch
                .constraints
                .push(SketchConstraint::new(SketchConstraintKind::Angle {
                    first_entity_id,
                    second_entity_id,
                    angle_rad,
                }));
        }

        let settings = SketchSolveSettings::default();
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let current =
            evaluate_system(&sketch, &parameters, &blocks, settings).expect("current residuals");
        let current_objective = squared_norm(&scale_residuals(&current, settings));
        let outcome = partitioned_iteration(
            &sketch,
            &parameters,
            &blocks,
            &layouts,
            settings,
            settings.initial_damping,
        )
        .expect("partitioned iteration");

        assert!(!outcome.accepted);
        assert!(!outcome.singular);
        assert!(!outcome.stagnated);
        assert!(outcome.step_norm > 0.0);
        assert!(outcome.candidate_objective > current_objective);
        assert_eq!(outcome.damping, settings.initial_damping * 10.0);
        assert!(outcome.candidate_parameters.is_some());
        assert_eq!(outcome.candidate_residuals.len(), current.len());
    }

    #[test]
    fn component_ranks_share_the_dense_global_threshold() {
        let components = vec![
            vec![vec![1.0e-4, 0.0], vec![0.0, 1.0e-4]],
            vec![vec![1.0, 0.0], vec![0.0, 1.0e-12]],
        ];
        let dense = vec![
            vec![1.0e-4, 0.0, 0.0, 0.0],
            vec![0.0, 1.0e-4, 0.0, 0.0],
            vec![0.0, 0.0, 1.0, 0.0],
            vec![0.0, 0.0, 0.0, 1.0e-12],
        ];
        let tolerance = 1.0e-9;
        let ranks = component_jacobian_ranks(&components, tolerance);
        assert_eq!(ranks, vec![2, 1]);
        assert_eq!(
            ranks.iter().sum::<usize>(),
            numerical_rank(&dense, tolerance)
        );
    }

    #[test]
    fn component_normal_equations_match_dense_reference_blocks() {
        let mut sketch = Sketch::new("Component normal equations", None);
        let first = line([0.0, 0.0], [1.0, 0.2]);
        let second = line([2.0, 0.0], [3.0, 0.4]);
        let free = SketchEntity::new(SketchGeometry::Circle {
            center_m: [5.0, 1.0],
            radius_m: 0.5,
        });
        let first_id = first.id;
        let second_id = second.id;
        sketch.entities.extend([first, free, second]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: first_id,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Vertical {
                entity_id: second_id,
            }));

        let settings = SketchSolveSettings::default();
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let dense_raw =
            evaluate_system(&sketch, &parameters, &blocks, settings).expect("dense residuals");
        let dense_scaled = scale_residuals(&dense_raw, settings);
        let dense_jacobian =
            numerical_jacobian(&sketch, &parameters, &blocks, &dense_scaled, settings)
                .expect("dense reference Jacobian");
        let (dense_normal, dense_gradient) = normal_equations(&dense_jacobian, &dense_scaled);

        let systems =
            build_component_linear_systems(&sketch, &parameters, &blocks, &layouts, settings)
                .expect("component linear systems");
        assert_eq!(systems.len(), layouts.len());
        let component_objective = systems.iter().map(|system| system.objective).sum::<f64>();
        assert!(
            (component_objective - squared_norm(&dense_scaled)).abs() < 1.0e-12,
            "component objectives must sum to the dense global objective"
        );
        let component_ranks = component_system_ranks(&systems, settings.rank_tolerance);
        assert_eq!(
            component_ranks.iter().sum::<usize>(),
            numerical_rank(&dense_jacobian, settings.rank_tolerance)
        );
        for (system, layout) in systems.iter().zip(&layouts) {
            let indices = &system.parameter_indices;
            let expected_rows = layout
                .constraint_indices
                .iter()
                .flat_map(|constraint_index| {
                    let constraint_id = sketch.constraints[*constraint_index].id;
                    dense_raw
                        .iter()
                        .enumerate()
                        .filter(move |(_, residual)| residual.constraint_id == constraint_id)
                        .map(|(row_index, _)| row_index)
                })
                .collect::<Vec<_>>();
            assert_eq!(system.jacobian.len(), expected_rows.len());
            assert!(system.jacobian.iter().all(|row| row.len() == indices.len()));
            for (local_row, &dense_row) in expected_rows.iter().enumerate() {
                for (local_column, &global_column) in indices.iter().enumerate() {
                    assert!(
                        (system.jacobian[local_row][local_column]
                            - dense_jacobian[dense_row][global_column])
                            .abs()
                            < 1.0e-8
                    );
                }
            }
            for (local_row, &global_row) in indices.iter().enumerate() {
                assert!((system.gradient[local_row] - dense_gradient[global_row]).abs() < 1.0e-8);
                for (local_column, &global_column) in indices.iter().enumerate() {
                    assert!(
                        (system.normal[local_row][local_column]
                            - dense_normal[global_row][global_column])
                            .abs()
                            < 1.0e-8
                    );
                }
            }
        }
        let free_system = systems
            .iter()
            .find(|system| system.parameter_indices.len() == 3)
            .expect("free circle system");
        assert!(
            free_system
                .normal
                .iter()
                .flatten()
                .all(|value| *value == 0.0)
        );
        assert!(free_system.gradient.iter().all(|value| *value == 0.0));
    }

    #[test]
    fn component_parameter_layout_rejects_duplicate_entity_ids() {
        let mut sketch = Sketch::new("Duplicate entity", None);
        let entity = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        sketch.entities.extend([entity.clone(), entity]);
        let (_, blocks) = encode_parameters(&sketch);

        assert!(matches!(
            build_component_parameter_layout(&sketch, &blocks),
            Err(SketchSolveError::Dependency(
                SketchDependencyError::DuplicateEntity(_)
            ))
        ));
    }

    #[test]
    fn parameter_budget_estimate_covers_every_geometry_representation() {
        let mut sketch = Sketch::new("Parameter budget", None);
        sketch.entities.extend([
            SketchEntity::new(SketchGeometry::Point {
                position_m: [0.0, 0.0],
            }),
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: [0.0, 0.0],
                end_m: [1.0, 0.0],
            }),
            SketchEntity::new(SketchGeometry::Circle {
                center_m: [0.0, 0.0],
                radius_m: 1.0,
            }),
            SketchEntity::new(SketchGeometry::Arc {
                center_m: [0.0, 0.0],
                radius_m: 1.0,
                start_angle_rad: 0.0,
                sweep_angle_rad: 1.0,
            }),
        ]);

        assert_eq!(estimate_parameter_count(&sketch), 14);
    }

    #[test]
    fn dense_solver_rejects_sketches_above_configured_resource_limits() {
        let mut sketch = Sketch::new("Large sketch", None);
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Point {
                position_m: [0.0, 0.0],
            }));
        let result = solve_sketch(
            &sketch,
            SketchSolveSettings {
                maximum_parameters: 1,
                ..SketchSolveSettings::default()
            },
        );
        assert!(matches!(
            result,
            Err(SketchSolveError::ResourceLimitExceeded {
                parameters: 2,
                maximum_parameters: 1,
                ..
            })
        ));
    }

    #[test]
    fn dense_solver_rejects_equation_budget_before_solving() {
        let mut sketch = Sketch::new("Equation budget", None);
        let first = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let second = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.1, 0.0],
        });
        let first_id = first.id;
        let second_id = second.id;
        sketch.entities.extend([first, second]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: first_id,
                    anchor: SketchPointAnchor::Point,
                },
                second: SketchPointReference {
                    entity_id: second_id,
                    anchor: SketchPointAnchor::Point,
                },
            }));

        assert!(matches!(
            solve_sketch(
                &sketch,
                SketchSolveSettings {
                    maximum_equations: 1,
                    ..SketchSolveSettings::default()
                }
            ),
            Err(SketchSolveError::ResourceLimitExceeded {
                parameters: 4,
                equations: 2,
                maximum_equations: 1,
                ..
            })
        ));
    }

    #[test]
    fn invalid_iteration_limit_is_rejected() {
        let sketch = Sketch::new("Invalid settings", None);
        assert_eq!(
            solve_sketch(
                &sketch,
                SketchSolveSettings {
                    max_iterations: 0,
                    ..SketchSolveSettings::default()
                }
            ),
            Err(SketchSolveError::InvalidSettings)
        );
    }
    #[test]
    fn positive_damping_regularizes_zero_component_system() {
        let system = ComponentLinearSystem {
            parameter_indices: vec![0],
            jacobian: vec![vec![0.0]],
            normal: vec![vec![0.0]],
            gradient: vec![0.0],
            objective: 0.0,
        };

        let step = solve_component_step(&system, 1.0e-3)
            .expect("positive damping regularizes an unconstrained local direction");
        assert_eq!(step, vec![0.0]);
    }

    #[test]
    fn partitioned_objective_acceptance_requires_strict_global_improvement() {
        let current_objective = 2.5;

        assert!(candidate_objective_improves(current_objective, 2.0));
        assert!(!candidate_objective_improves(
            current_objective,
            current_objective
        ));
        assert!(!candidate_objective_improves(current_objective, 3.0));
    }

    #[test]
    fn partitioned_iteration_preserves_dense_relative_step_stagnation_rule() {
        let mut sketch = Sketch::new("Partitioned stagnation", None);
        let entity = line([0.0, 0.0], [1.0, 0.2]);
        let entity_id = entity.id;
        sketch.entities.push(entity);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id,
            }));

        let settings = SketchSolveSettings {
            step_tolerance: 1.0e6,
            ..SketchSolveSettings::default()
        };
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let outcome = partitioned_iteration(
            &sketch,
            &parameters,
            &blocks,
            &layouts,
            settings,
            settings.initial_damping,
        )
        .expect("partitioned iteration");

        assert!(!outcome.accepted);
        assert!(!outcome.singular);
        assert!(outcome.stagnated);
        assert!(outcome.step_norm > 0.0);
        assert_eq!(outcome.damping, settings.initial_damping);
        assert!(outcome.candidate_residuals.is_empty());
        assert!(outcome.candidate_parameters.is_some());
    }

    #[test]
    fn partitioned_iteration_uses_global_objective_and_preserves_residual_identity_order() {
        let mut sketch = Sketch::new("Partitioned iteration", None);
        let entity = line([0.0, 0.0], [1.0, 0.2]);
        let entity_id = entity.id;
        sketch.entities.push(entity);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id,
            }));

        let settings = SketchSolveSettings::default();
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let current = evaluate_system(&sketch, &parameters, &blocks, settings)
            .expect("current dense residuals");
        let current_objective = squared_norm(&scale_residuals(&current, settings));
        let damping = settings.initial_damping;
        let outcome =
            partitioned_iteration(&sketch, &parameters, &blocks, &layouts, settings, damping)
                .expect("partitioned iteration");

        assert!(outcome.accepted, "the horizontal residual should improve");
        assert!(outcome.step_norm > 0.0);
        assert!(!outcome.singular);
        assert!(!outcome.stagnated);
        assert!(outcome.candidate_objective < current_objective);
        assert_eq!(outcome.damping, (damping * 0.3).max(1.0e-12));
        let candidate = outcome
            .candidate_parameters
            .as_ref()
            .expect("accepted candidate parameters");
        let dense_candidate = evaluate_system(&sketch, candidate, &blocks, settings)
            .expect("global candidate evaluation");
        assert_eq!(outcome.candidate_residuals.len(), dense_candidate.len());
        for (actual, expected) in outcome.candidate_residuals.iter().zip(&dense_candidate) {
            assert_eq!(actual.constraint_id, expected.constraint_id);
            assert_eq!(actual.component_index, expected.component_index);
            assert_eq!(actual.unit, expected.unit);
            assert_eq!(actual.value, expected.value);
        }
        assert!(
            (outcome.candidate_objective
                - squared_norm(&scale_residuals(&dense_candidate, settings)))
            .abs()
                < 1.0e-12
        );
    }

    #[test]
    fn partitioned_iteration_loop_matches_dense_solver_on_disconnected_components() {
        let mut sketch = Sketch::new("Partitioned disconnected loop parity", None);
        let first_line = line([0.0, 0.0], [1.0, 0.2]);
        let first_line_id = first_line.id;
        let second_line = line([2.0, -1.0], [2.8, -0.45]);
        let second_line_id = second_line.id;
        let circle = SketchEntity::new(SketchGeometry::Circle {
            center_m: [4.0, 2.0],
            radius_m: 0.3,
        });
        let circle_id = circle.id;
        let vertical_line = line([6.0, 0.0], [6.3, 0.7]);
        let vertical_line_id = vertical_line.id;
        let first_point = SketchEntity::new(SketchGeometry::Point {
            position_m: [8.0, 1.0],
        });
        let first_point_id = first_point.id;
        let second_point = SketchEntity::new(SketchGeometry::Point {
            position_m: [8.2, 1.3],
        });
        let second_point_id = second_point.id;
        sketch.entities.extend([
            first_line,
            second_line,
            circle,
            vertical_line,
            first_point,
            second_point,
        ]);
        // Deliberately reverse constraint order relative to entity order and
        // mix orientation, dimension, and point-coincidence components. The
        // component layout must preserve identity and heterogeneous widths.
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: first_point_id,
                    anchor: SketchPointAnchor::Point,
                },
                second: SketchPointReference {
                    entity_id: second_point_id,
                    anchor: SketchPointAnchor::Point,
                },
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Vertical {
                entity_id: vertical_line_id,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Radius {
                entity_id: circle_id,
                radius_m: 0.5,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: second_line_id,
            }));
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: first_line_id,
            }));

        let settings = SketchSolveSettings::default();
        let dense = solve_sketch(&sketch, settings).expect("dense reference solve");
        let (mut parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let mut damping = settings.initial_damping;
        let mut accepted_iterations = 0;
        let mut terminal_status = None;

        for iteration in 0..settings.max_iterations {
            let current = evaluate_system(&sketch, &parameters, &blocks, settings)
                .expect("current residuals");
            if all_satisfied(&current, settings) {
                break;
            }
            let outcome =
                partitioned_iteration(&sketch, &parameters, &blocks, &layouts, settings, damping)
                    .expect("partitioned iteration");
            if outcome.stagnated {
                terminal_status = Some(SketchSolveStatus::Stagnated);
                break;
            }
            if outcome.singular {
                damping = outcome.damping;
                if damping > settings.maximum_damping {
                    terminal_status = Some(SketchSolveStatus::Stagnated);
                    break;
                }
                continue;
            }
            if outcome.accepted {
                parameters = outcome
                    .candidate_parameters
                    .expect("accepted candidate parameters");
                damping = outcome.damping;
                accepted_iterations = iteration + 1;
            } else {
                damping = outcome.damping;
                if damping > settings.maximum_damping {
                    terminal_status = Some(SketchSolveStatus::Stagnated);
                    break;
                }
            }
        }

        let partitioned_residuals =
            evaluate_system(&sketch, &parameters, &blocks, settings).expect("final residuals");
        let (dense_parameters, _) = encode_parameters(&dense.sketch);
        assert_eq!(accepted_iterations, dense.iterations);
        assert_eq!(damping, dense.final_damping);
        assert_eq!(parameters.len(), dense_parameters.len());
        for (actual, expected) in parameters.iter().zip(&dense_parameters) {
            assert!((actual - expected).abs() < 1.0e-10);
        }
        assert_eq!(partitioned_residuals.len(), dense.residuals.len());
        for (actual, expected) in partitioned_residuals.iter().zip(&dense.residuals) {
            assert_eq!(actual.constraint_id, expected.constraint_id);
            assert_eq!(actual.component_index, expected.component_index);
            assert_eq!(actual.unit, expected.unit);
            assert!((actual.value - expected.value).abs() < 1.0e-10);
        }

        // Rebuild the final local Jacobians and compare every aggregate public
        // diagnostic with the dense reference, including the shared rank cutoff.
        let final_systems =
            build_component_linear_systems(&sketch, &parameters, &blocks, &layouts, settings)
                .expect("final component systems");
        let aggregate_rank: usize = component_system_ranks(&final_systems, settings.rank_tolerance)
            .into_iter()
            .sum();
        let final_scaled = scale_residuals(&partitioned_residuals, settings);
        let satisfied_count = partitioned_residuals
            .iter()
            .filter(|residual| residual_satisfied(**residual, settings))
            .count();
        let maximum_scaled_residual = final_scaled
            .iter()
            .map(|value| value.abs())
            .fold(0.0, f64::max);
        assert_eq!(partitioned_residuals.len(), dense.equation_count);
        assert_eq!(satisfied_count, dense.satisfied_equation_count);
        assert_eq!(aggregate_rank, dense.jacobian_rank);
        assert_eq!(
            parameters.len().saturating_sub(aggregate_rank),
            dense.remaining_degrees_of_freedom
        );
        assert_eq!(
            partitioned_residuals.len().saturating_sub(aggregate_rank),
            dense.redundant_equation_count
        );
        assert!((euclidean_norm(&final_scaled) - dense.scaled_residual_norm).abs() < 1.0e-10);
        assert!((maximum_scaled_residual - dense.maximum_scaled_residual).abs() < 1.0e-10);

        assert_eq!(
            dense.status,
            if all_satisfied(&partitioned_residuals, settings) {
                if dense.remaining_degrees_of_freedom == 0 {
                    SketchSolveStatus::SolvedFullyConstrained
                } else {
                    SketchSolveStatus::SolvedUnderconstrained
                }
            } else {
                terminal_status.unwrap_or(SketchSolveStatus::IterationLimit)
            }
        );
    }

    #[test]
    fn unconstrained_singleton_is_a_zero_step_during_partitioned_iteration() {
        let mut sketch = Sketch::new("Free singleton", None);
        let constrained_line = line([0.0, 0.0], [1.0, 0.2]);
        let constrained_line_id = constrained_line.id;
        sketch.entities.push(constrained_line);
        let free_point = SketchEntity::new(SketchGeometry::Point {
            position_m: [4.0, -3.0],
        });
        let free_point_id = free_point.id;
        sketch.entities.push(free_point);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: constrained_line_id,
            }));

        let settings = SketchSolveSettings::default();
        let (parameters, blocks) = encode_parameters(&sketch);
        let layouts =
            build_component_parameter_layout(&sketch, &blocks).expect("component layouts");
        let outcome = partitioned_iteration(
            &sketch,
            &parameters,
            &blocks,
            &layouts,
            settings,
            settings.initial_damping,
        )
        .expect("partitioned iteration");

        assert!(!outcome.singular);
        assert!(outcome.accepted);
        let candidate = outcome.candidate_parameters.expect("candidate parameters");
        let point_block = blocks
            .iter()
            .find(|block| block.entity_id == free_point_id)
            .expect("free point parameter block");
        assert_eq!(
            &candidate[point_block.start..point_block.start + point_block.length],
            &[4.0, -3.0]
        );
    }
}
