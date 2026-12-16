//! Deterministic analytic queries for persistent planar sketch geometry.
//!
//! These services operate on the native 2D entities directly. They do not
//! tessellate curves, mutate sketches, or solve constraint systems.

use std::collections::{HashMap, HashSet};

use mecha_domain::{
    Sketch, SketchConstraint, SketchConstraintKind, SketchEntity, SketchGeometry,
    SketchPointAnchor, SketchPointReference,
};
use crate::workplane::snap_workplane_coordinates;
use thiserror::Error;
use uuid::Uuid;

const GEOMETRY_EPSILON: f64 = 1.0e-12;
const TAU: f64 = std::f64::consts::TAU;

/// Axis-aligned bounds in sketch-local SI coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchBounds {
    /// Minimum U and V values in metres.
    pub minimum_m: [f64; 2],
    /// Maximum U and V values in metres.
    pub maximum_m: [f64; 2],
}

impl SketchBounds {
    fn from_point(point: [f64; 2]) -> Self {
        Self {
            minimum_m: point,
            maximum_m: point,
        }
    }

    fn include(&mut self, point: [f64; 2]) {
        for axis in 0..2 {
            self.minimum_m[axis] = self.minimum_m[axis].min(point[axis]);
            self.maximum_m[axis] = self.maximum_m[axis].max(point[axis]);
        }
    }
}

/// Units associated with a scalar constraint residual.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchResidualUnit {
    /// Linear error in metres.
    Meters,
    /// Angular error in radians.
    Radians,
    /// Normalized geometric error without a physical unit.
    Dimensionless,
}

/// Tolerances used only to report whether an existing constraint is satisfied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchQueryTolerance {
    /// Linear tolerance in metres.
    pub length_m: f64,
    /// Angular tolerance in radians.
    pub angle_rad: f64,
    /// Tolerance for normalized direction relations.
    pub dimensionless: f64,
}

impl Default for SketchQueryTolerance {
    fn default() -> Self {
        Self {
            length_m: 1.0e-9,
            angle_rad: 1.0e-9,
            dimensionless: 1.0e-9,
        }
    }
}

/// Scalar residual for one persistent sketch constraint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchConstraintResidual {
    /// Persistent constraint identifier.
    pub constraint_id: Uuid,
    /// Signed difference from the target, or non-negative error for coincidence/fixed geometry.
    pub value: f64,
    /// Physical unit of the residual.
    pub unit: SketchResidualUnit,
    /// Whether the residual is within the caller's tolerance.
    pub satisfied: bool,
}

/// Failure while querying an invalid or incomplete sketch.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum SketchQueryError {
    #[error("sketch entity {0} does not exist")]
    EntityNotFound(Uuid),
    #[error("anchor {anchor:?} is not supported by sketch entity {entity_id}")]
    InvalidAnchor {
        entity_id: Uuid,
        anchor: SketchPointAnchor,
    },
    #[error("sketch entity {0} has invalid geometry")]
    InvalidGeometry(Uuid),
    #[error("sketch entity {entity_id} must be a {required}")]
    WrongGeometryKind {
        entity_id: Uuid,
        required: &'static str,
    },
    #[error("constraint {0} contains a non-finite or invalid parameter")]
    InvalidConstraintParameter(Uuid),
    #[error("sketch query tolerances must be finite and positive")]
    InvalidTolerance,
    #[error("fixed constraint {0} does not match the referenced entity geometry")]
    FixedGeometryMismatch(Uuid),
    #[error("translation for sketch entity {0} is non-finite or outside the supported range")]
    InvalidTranslation(Uuid),
}

/// Resolve a persistent entity anchor to an exact sketch-local point.
pub fn resolve_sketch_point_reference(
    sketch: &Sketch,
    reference: SketchPointReference,
) -> Result<[f64; 2], SketchQueryError> {
    let entity = find_entity(sketch, reference.entity_id)?;
    if !valid_geometry(&entity.geometry) {
        return Err(SketchQueryError::InvalidGeometry(entity.id));
    }
    resolve_anchor(&entity.geometry, reference.anchor).ok_or(SketchQueryError::InvalidAnchor {
        entity_id: entity.id,
        anchor: reference.anchor,
    })
}

/// Return a translated copy of one native sketch entity.
///
/// Translation changes only positional coordinates. Entity identity,
/// construction status, dimensions, and arc angular parameters are preserved.
/// The input is never mutated; callers can persist the returned entity through
/// the revision-checked document command pipeline.
pub fn translated_sketch_entity(
    entity: &SketchEntity,
    delta_m: [f64; 2],
) -> Result<SketchEntity, SketchQueryError> {
    if !valid_geometry(&entity.geometry)
        || delta_m
            .iter()
            .any(|value| !value.is_finite() || value.abs() > 1.0e12)
    {
        return Err(SketchQueryError::InvalidTranslation(entity.id));
    }

    let translate = |point: [f64; 2]| [point[0] + delta_m[0], point[1] + delta_m[1]];
    let mut translated = entity.clone();
    translated.geometry = match &entity.geometry {
        SketchGeometry::Point { position_m } => SketchGeometry::Point {
            position_m: translate(*position_m),
        },
        SketchGeometry::LineSegment { start_m, end_m } => SketchGeometry::LineSegment {
            start_m: translate(*start_m),
            end_m: translate(*end_m),
        },
        SketchGeometry::Circle { center_m, radius_m } => SketchGeometry::Circle {
            center_m: translate(*center_m),
            radius_m: *radius_m,
        },
        SketchGeometry::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => SketchGeometry::Arc {
            center_m: translate(*center_m),
            radius_m: *radius_m,
            start_angle_rad: *start_angle_rad,
            sweep_angle_rad: *sweep_angle_rad,
        },
    };
    if !valid_geometry(&translated.geometry) {
        return Err(SketchQueryError::InvalidTranslation(entity.id));
    }
    Ok(translated)
}

/// Compute a sketch drag translation, optionally quantized to a physical grid interval.
///
/// The grid is applied to the movement delta rather than the cursor's absolute
/// position, preserving the original mouse-to-geometry offset throughout a drag.
#[must_use]
pub fn sketch_drag_translation_delta(
    start_m: [f64; 2],
    end_m: [f64; 2],
    snap_interval_m: Option<f64>,
) -> Option<[f64; 2]> {
    if start_m
        .iter()
        .chain(end_m.iter())
        .any(|value| !value.is_finite())
    {
        return None;
    }
    let delta_m = [end_m[0] - start_m[0], end_m[1] - start_m[1]];
    if delta_m.iter().any(|value| !value.is_finite()) {
        return None;
    }
    match snap_interval_m {
        Some(interval_m) => snap_workplane_coordinates(delta_m, interval_m),
        None => Some(delta_m),
    }
}

/// Return the translation-invariant constraint-connected component containing an entity.
///
/// Every non-fixed sketch relation is invariant under a common XY translation.
/// A component containing a Fixed relation is rejected so a drag cannot silently
/// violate an absolute geometric anchor. The returned IDs are in sketch entity order.
#[must_use]
pub fn sketch_translation_group(sketch: &Sketch, entity_id: Uuid) -> Option<Vec<Uuid>> {
    let entity_ids: HashSet<_> = sketch.entities.iter().map(|entity| entity.id).collect();
    if !entity_ids.contains(&entity_id) {
        return None;
    }

    let mut adjacency: HashMap<Uuid, Vec<Uuid>> = HashMap::new();
    let mut fixed_entities = HashSet::new();
    for constraint in &sketch.constraints {
        let ids = constraint_entity_ids(&constraint.definition);
        if let SketchConstraintKind::Fixed {
            entity_id: fixed_id,
            ..
        } = &constraint.definition
        {
            fixed_entities.insert(*fixed_id);
            continue;
        }

        for &id in &ids {
            if !entity_ids.contains(&id) {
                continue;
            }
            adjacency.entry(id).or_default().extend(
                ids.iter()
                    .copied()
                    .filter(|other| *other != id && entity_ids.contains(other)),
            );
        }
    }

    let mut connected = HashSet::from([entity_id]);
    let mut pending = vec![entity_id];
    while let Some(current) = pending.pop() {
        if fixed_entities.contains(&current) {
            return None;
        }
        if let Some(neighbors) = adjacency.get(&current) {
            for &neighbor in neighbors {
                if connected.insert(neighbor) {
                    pending.push(neighbor);
                }
            }
        }
    }

    if connected.iter().any(|id| fixed_entities.contains(id)) {
        return None;
    }

    Some(
        sketch
            .entities
            .iter()
            .filter(|entity| connected.contains(&entity.id))
            .map(|entity| entity.id)
            .collect(),
    )
}

fn constraint_entity_ids(definition: &SketchConstraintKind) -> Vec<Uuid> {
    match definition {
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
    }
}

/// Return whether a sketch entity is explicitly locked by a fixed constraint.
#[must_use]
pub fn sketch_entity_is_fixed(sketch: &Sketch, entity_id: Uuid) -> bool {
    sketch.constraints.iter().any(|constraint| {
        matches!(
            &constraint.definition,
            SketchConstraintKind::Fixed {
                entity_id: fixed_entity_id,
                ..
            } if *fixed_entity_id == entity_id
        )
    })
}

/// Find the nearest native sketch entity to a workplane point within a tolerance.
///
/// Distances are measured in sketch-local metres against analytic geometry,
/// not tessellated display curves. Invalid points/tolerances and invalid
/// entities are ignored. Equal-distance ties preserve document entity order.
#[must_use]
pub fn hit_test_sketch_entities(
    sketch: &Sketch,
    point_m: [f64; 2],
    tolerance_m: f64,
) -> Option<Uuid> {
    if point_m.iter().any(|value| !value.is_finite())
        || !tolerance_m.is_finite()
        || tolerance_m <= 0.0
    {
        return None;
    }

    let mut nearest: Option<(Uuid, f64)> = None;
    for entity in &sketch.entities {
        if !valid_geometry(&entity.geometry) {
            continue;
        }
        let distance = match &entity.geometry {
            SketchGeometry::Point { position_m } => distance_2d(point_m, *position_m),
            SketchGeometry::LineSegment { start_m, end_m } => {
                distance_to_segment(point_m, *start_m, *end_m)
            }
            SketchGeometry::Circle { center_m, radius_m } => {
                (distance_2d(point_m, *center_m) - *radius_m).abs()
            }
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let dx = point_m[0] - center_m[0];
                let dy = point_m[1] - center_m[1];
                let angle = dy.atan2(dx);
                if angle_on_sweep(*start_angle_rad, *sweep_angle_rad, angle) {
                    (dx.hypot(dy) - *radius_m).abs()
                } else {
                    distance_2d(point_m, arc_point(*center_m, *radius_m, *start_angle_rad)).min(
                        distance_2d(
                            point_m,
                            arc_point(*center_m, *radius_m, *start_angle_rad + *sweep_angle_rad),
                        ),
                    )
                }
            }
        };
        if distance <= tolerance_m
            && nearest.is_none_or(|(_, best_distance)| distance < best_distance)
        {
            nearest = Some((entity.id, distance));
        }
    }
    nearest.map(|(entity_id, _)| entity_id)
}

fn distance_to_segment(point: [f64; 2], start: [f64; 2], end: [f64; 2]) -> f64 {
    let direction = [end[0] - start[0], end[1] - start[1]];
    let length_squared = direction[0] * direction[0] + direction[1] * direction[1];
    let projection = (((point[0] - start[0]) * direction[0]
        + (point[1] - start[1]) * direction[1])
        / length_squared)
        .clamp(0.0, 1.0);
    distance_2d(
        point,
        [
            start[0] + projection * direction[0],
            start[1] + projection * direction[1],
        ],
    )
}

/// Compute exact axis-aligned bounds for a native point, line, circle, or arc.
#[must_use]
pub fn sketch_entity_bounds(entity: &SketchEntity) -> Option<SketchBounds> {
    let geometry = &entity.geometry;
    if !valid_geometry(geometry) {
        return None;
    }

    match geometry {
        SketchGeometry::Point { position_m } => Some(SketchBounds::from_point(*position_m)),
        SketchGeometry::LineSegment { start_m, end_m } => {
            let mut bounds = SketchBounds::from_point(*start_m);
            bounds.include(*end_m);
            Some(bounds)
        }
        SketchGeometry::Circle { center_m, radius_m } => Some(SketchBounds {
            minimum_m: [center_m[0] - radius_m, center_m[1] - radius_m],
            maximum_m: [center_m[0] + radius_m, center_m[1] + radius_m],
        }),
        SketchGeometry::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => {
            let start = arc_point(*center_m, *radius_m, *start_angle_rad);
            let end = arc_point(*center_m, *radius_m, *start_angle_rad + *sweep_angle_rad);
            let mut bounds = SketchBounds::from_point(start);
            bounds.include(end);
            for angle in [
                0.0,
                std::f64::consts::FRAC_PI_2,
                std::f64::consts::PI,
                3.0 * std::f64::consts::FRAC_PI_2,
            ] {
                if angle_on_sweep(*start_angle_rad, *sweep_angle_rad, angle) {
                    bounds.include(arc_point(*center_m, *radius_m, angle));
                }
            }
            Some(bounds)
        }
    }
}

/// Evaluate one geometric or dimensional constraint without modifying geometry.
///
/// The result is a scalar residual in metres, radians, or normalized units.
/// This is a diagnostic/query service, not a nonlinear constraint solver.
pub fn evaluate_sketch_constraint(
    sketch: &Sketch,
    constraint: &SketchConstraint,
    tolerance: SketchQueryTolerance,
) -> Result<SketchConstraintResidual, SketchQueryError> {
    if !tolerance.length_m.is_finite()
        || tolerance.length_m <= 0.0
        || !tolerance.angle_rad.is_finite()
        || tolerance.angle_rad <= 0.0
        || !tolerance.dimensionless.is_finite()
        || tolerance.dimensionless <= 0.0
    {
        return Err(SketchQueryError::InvalidTolerance);
    }

    let (value, unit) = match &constraint.definition {
        SketchConstraintKind::Coincident { first, second } => (
            distance_2d(
                resolve_sketch_point_reference(sketch, *first)?,
                resolve_sketch_point_reference(sketch, *second)?,
            ),
            SketchResidualUnit::Meters,
        ),
        SketchConstraintKind::Horizontal { entity_id } => {
            let (start, end) = line_endpoints(sketch, *entity_id)?;
            (end[1] - start[1], SketchResidualUnit::Meters)
        }
        SketchConstraintKind::Vertical { entity_id } => {
            let (start, end) = line_endpoints(sketch, *entity_id)?;
            (end[0] - start[0], SketchResidualUnit::Meters)
        }
        SketchConstraintKind::Parallel {
            first_entity_id,
            second_entity_id,
        } => {
            let first = normalized_line_direction(sketch, *first_entity_id)?;
            let second = normalized_line_direction(sketch, *second_entity_id)?;
            (cross_2d(first, second), SketchResidualUnit::Dimensionless)
        }
        SketchConstraintKind::Perpendicular {
            first_entity_id,
            second_entity_id,
        } => {
            let first = normalized_line_direction(sketch, *first_entity_id)?;
            let second = normalized_line_direction(sketch, *second_entity_id)?;
            (dot_2d(first, second), SketchResidualUnit::Dimensionless)
        }
        SketchConstraintKind::Equal {
            first_entity_id,
            second_entity_id,
        } => {
            let first = line_length(sketch, *first_entity_id)?;
            let second = line_length(sketch, *second_entity_id)?;
            (first - second, SketchResidualUnit::Meters)
        }
        SketchConstraintKind::Angle {
            first_entity_id,
            second_entity_id,
            angle_rad,
        } => {
            if !angle_rad.is_finite() || *angle_rad <= 0.0 || *angle_rad > std::f64::consts::PI {
                return Err(SketchQueryError::InvalidConstraintParameter(constraint.id));
            }
            let first = normalized_line_direction(sketch, *first_entity_id)?;
            let second = normalized_line_direction(sketch, *second_entity_id)?;
            let actual = cross_2d(first, second).abs().atan2(dot_2d(first, second));
            (actual - angle_rad, SketchResidualUnit::Radians)
        }
        SketchConstraintKind::Distance {
            first,
            second,
            distance_m,
        } => {
            if !valid_positive_length(*distance_m) {
                return Err(SketchQueryError::InvalidConstraintParameter(constraint.id));
            }
            let first = resolve_sketch_point_reference(sketch, *first)?;
            let second = resolve_sketch_point_reference(sketch, *second)?;
            (
                distance_2d(first, second) - distance_m,
                SketchResidualUnit::Meters,
            )
        }
        SketchConstraintKind::HorizontalDistance {
            first,
            second,
            distance_m,
        } => {
            if !distance_m.is_finite() {
                return Err(SketchQueryError::InvalidConstraintParameter(constraint.id));
            }
            let first = resolve_sketch_point_reference(sketch, *first)?;
            let second = resolve_sketch_point_reference(sketch, *second)?;
            (
                second[0] - first[0] - distance_m,
                SketchResidualUnit::Meters,
            )
        }
        SketchConstraintKind::VerticalDistance {
            first,
            second,
            distance_m,
        } => {
            if !distance_m.is_finite() {
                return Err(SketchQueryError::InvalidConstraintParameter(constraint.id));
            }
            let first = resolve_sketch_point_reference(sketch, *first)?;
            let second = resolve_sketch_point_reference(sketch, *second)?;
            (
                second[1] - first[1] - distance_m,
                SketchResidualUnit::Meters,
            )
        }
        SketchConstraintKind::Radius {
            entity_id,
            radius_m,
        } => {
            if !valid_positive_length(*radius_m) {
                return Err(SketchQueryError::InvalidConstraintParameter(constraint.id));
            }
            let entity = find_entity(sketch, *entity_id)?;
            let current = match &entity.geometry {
                SketchGeometry::Circle { radius_m, .. } | SketchGeometry::Arc { radius_m, .. } => {
                    *radius_m
                }
                _ => {
                    return Err(SketchQueryError::WrongGeometryKind {
                        entity_id: *entity_id,
                        required: "circle or arc",
                    });
                }
            };
            (current - radius_m, SketchResidualUnit::Meters)
        }
        SketchConstraintKind::Fixed {
            entity_id,
            reference_geometry,
        } => {
            let entity = find_entity(sketch, *entity_id)?;
            if !valid_geometry(reference_geometry)
                || std::mem::discriminant(&entity.geometry)
                    != std::mem::discriminant(reference_geometry)
            {
                return Err(SketchQueryError::FixedGeometryMismatch(*entity_id));
            }
            (
                fixed_geometry_error(&entity.geometry, reference_geometry),
                SketchResidualUnit::Meters,
            )
        }
    };

    if !value.is_finite() {
        return Err(SketchQueryError::InvalidConstraintParameter(constraint.id));
    }
    let threshold = match unit {
        SketchResidualUnit::Meters => tolerance.length_m,
        SketchResidualUnit::Radians => tolerance.angle_rad,
        SketchResidualUnit::Dimensionless => tolerance.dimensionless,
    };
    Ok(SketchConstraintResidual {
        constraint_id: constraint.id,
        value,
        unit,
        satisfied: value.abs() <= threshold,
    })
}

fn find_entity(sketch: &Sketch, entity_id: Uuid) -> Result<&SketchEntity, SketchQueryError> {
    sketch
        .entities
        .iter()
        .find(|entity| entity.id == entity_id)
        .ok_or(SketchQueryError::EntityNotFound(entity_id))
}

fn resolve_anchor(geometry: &SketchGeometry, anchor: SketchPointAnchor) -> Option<[f64; 2]> {
    match (geometry, anchor) {
        (SketchGeometry::Point { position_m }, SketchPointAnchor::Point) => Some(*position_m),
        (SketchGeometry::LineSegment { start_m, .. }, SketchPointAnchor::Start) => Some(*start_m),
        (SketchGeometry::LineSegment { end_m, .. }, SketchPointAnchor::End) => Some(*end_m),
        (SketchGeometry::Circle { center_m, .. }, SketchPointAnchor::Center)
        | (SketchGeometry::Arc { center_m, .. }, SketchPointAnchor::Center) => Some(*center_m),
        (
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                ..
            },
            SketchPointAnchor::ArcStart,
        ) => Some(arc_point(*center_m, *radius_m, *start_angle_rad)),
        (
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            },
            SketchPointAnchor::ArcEnd,
        ) => Some(arc_point(
            *center_m,
            *radius_m,
            *start_angle_rad + *sweep_angle_rad,
        )),
        _ => None,
    }
}

fn line_endpoints(
    sketch: &Sketch,
    entity_id: Uuid,
) -> Result<([f64; 2], [f64; 2]), SketchQueryError> {
    let entity = find_entity(sketch, entity_id)?;
    match &entity.geometry {
        SketchGeometry::LineSegment { start_m, end_m } if valid_geometry(&entity.geometry) => {
            Ok((*start_m, *end_m))
        }
        SketchGeometry::LineSegment { .. } => Err(SketchQueryError::InvalidGeometry(entity_id)),
        _ => Err(SketchQueryError::WrongGeometryKind {
            entity_id,
            required: "line segment",
        }),
    }
}

fn line_length(sketch: &Sketch, entity_id: Uuid) -> Result<f64, SketchQueryError> {
    let (start, end) = line_endpoints(sketch, entity_id)?;
    Ok(distance_2d(start, end))
}

fn normalized_line_direction(
    sketch: &Sketch,
    entity_id: Uuid,
) -> Result<[f64; 2], SketchQueryError> {
    let (start, end) = line_endpoints(sketch, entity_id)?;
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let length = dx.hypot(dy);
    Ok([dx / length, dy / length])
}

fn valid_geometry(geometry: &SketchGeometry) -> bool {
    let finite_point = |point: [f64; 2]| {
        point
            .iter()
            .all(|value| value.is_finite() && value.abs() <= 1.0e12)
    };
    match geometry {
        SketchGeometry::Point { position_m } => finite_point(*position_m),
        SketchGeometry::LineSegment { start_m, end_m } => {
            finite_point(*start_m)
                && finite_point(*end_m)
                && distance_2d(*start_m, *end_m) > GEOMETRY_EPSILON
        }
        SketchGeometry::Circle { center_m, radius_m } => {
            finite_point(*center_m) && valid_positive_length(*radius_m)
        }
        SketchGeometry::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => {
            finite_point(*center_m)
                && valid_positive_length(*radius_m)
                && start_angle_rad.is_finite()
                && sweep_angle_rad.is_finite()
                && sweep_angle_rad.abs() > GEOMETRY_EPSILON
                && sweep_angle_rad.abs() <= TAU
        }
    }
}

fn valid_positive_length(value: f64) -> bool {
    value.is_finite() && value > GEOMETRY_EPSILON && value <= 1.0e12
}

fn fixed_geometry_error(current: &SketchGeometry, reference: &SketchGeometry) -> f64 {
    match (current, reference) {
        (SketchGeometry::Point { position_m: a }, SketchGeometry::Point { position_m: b }) => {
            distance_2d(*a, *b)
        }
        (
            SketchGeometry::LineSegment {
                start_m: a_start,
                end_m: a_end,
            },
            SketchGeometry::LineSegment {
                start_m: b_start,
                end_m: b_end,
            },
        ) => distance_2d(*a_start, *b_start).max(distance_2d(*a_end, *b_end)),
        (
            SketchGeometry::Circle {
                center_m: a_center,
                radius_m: a_radius,
            },
            SketchGeometry::Circle {
                center_m: b_center,
                radius_m: b_radius,
            },
        ) => distance_2d(*a_center, *b_center) + (a_radius - b_radius).abs(),
        (
            SketchGeometry::Arc {
                center_m: a_center,
                radius_m: a_radius,
                start_angle_rad: a_start,
                sweep_angle_rad: a_sweep,
            },
            SketchGeometry::Arc {
                center_m: b_center,
                radius_m: b_radius,
                start_angle_rad: b_start,
                sweep_angle_rad: b_sweep,
            },
        ) => {
            distance_2d(*a_center, *b_center)
                + (a_radius - b_radius).abs()
                + a_radius.max(*b_radius)
                    * (shortest_angle_difference(*a_start, *b_start) + (a_sweep - b_sweep).abs())
        }
        _ => f64::INFINITY,
    }
}

fn arc_point(center: [f64; 2], radius: f64, angle: f64) -> [f64; 2] {
    [
        center[0] + radius * angle.cos(),
        center[1] + radius * angle.sin(),
    ]
}

fn angle_on_sweep(start: f64, sweep: f64, angle: f64) -> bool {
    if sweep >= 0.0 {
        (angle - start).rem_euclid(TAU) <= sweep + GEOMETRY_EPSILON
    } else {
        (start - angle).rem_euclid(TAU) <= -sweep + GEOMETRY_EPSILON
    }
}

fn shortest_angle_difference(a: f64, b: f64) -> f64 {
    ((a - b + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI).abs()
}

fn distance_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn dot_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn cross_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{SketchConstraint, SketchEntity, SketchGeometry};

    fn line(start_m: [f64; 2], end_m: [f64; 2]) -> SketchEntity {
        SketchEntity::new(SketchGeometry::LineSegment { start_m, end_m })
    }

    #[test]
    fn fixed_constraint_locks_only_its_referenced_entity() {
        let mut sketch = Sketch::new("Fixed entity", None);
        let fixed = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let fixed_id = fixed.id;
        let free = SketchEntity::new(SketchGeometry::Point {
            position_m: [1.0, 0.0],
        });
        let free_id = free.id;
        sketch.entities.extend([fixed, free]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: fixed_id,
                reference_geometry: SketchGeometry::Point {
                    position_m: [0.0, 0.0],
                },
            }));

        assert!(sketch_entity_is_fixed(&sketch, fixed_id));
        assert!(!sketch_entity_is_fixed(&sketch, free_id));
        assert!(!sketch_entity_is_fixed(&sketch, Uuid::new_v4()));
    }

    #[test]
    fn translation_group_moves_connected_entities_and_rejects_fixed_components() {
        let mut sketch = Sketch::new("Connected drag", None);
        let first = line([0.0, 0.0], [1.0, 0.0]);
        let first_id = first.id;
        let second = line([1.0, 0.0], [2.0, 0.0]);
        let second_id = second.id;
        let isolated = line([5.0, 0.0], [6.0, 0.0]);
        let isolated_id = isolated.id;
        sketch.entities.extend([first, second, isolated]);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: first_id,
                    anchor: SketchPointAnchor::End,
                },
                second: SketchPointReference {
                    entity_id: second_id,
                    anchor: SketchPointAnchor::Start,
                },
            }));

        assert_eq!(
            sketch_translation_group(&sketch, first_id),
            Some(vec![first_id, second_id])
        );
        assert_eq!(
            sketch_translation_group(&sketch, isolated_id),
            Some(vec![isolated_id])
        );

        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: second_id,
                reference_geometry: SketchGeometry::LineSegment {
                    start_m: [1.0, 0.0],
                    end_m: [2.0, 0.0],
                },
            }));
        assert_eq!(sketch_translation_group(&sketch, first_id), None);
    }

    #[test]
    fn analytic_hit_testing_selects_nearest_point_line_circle_and_arc() {
        let mut sketch = Sketch::new("Hit testing", None);
        let point = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let point_id = point.id;
        let line = line([1.0, 0.0], [2.0, 0.0]);
        let line_id = line.id;
        let circle = SketchEntity::new(SketchGeometry::Circle {
            center_m: [4.0, 0.0],
            radius_m: 1.0,
        });
        let circle_id = circle.id;
        let arc = SketchEntity::new(SketchGeometry::Arc {
            center_m: [7.0, 0.0],
            radius_m: 1.0,
            start_angle_rad: 0.0,
            sweep_angle_rad: std::f64::consts::FRAC_PI_2,
        });
        let arc_id = arc.id;
        sketch.entities.extend([point, line, circle, arc]);

        assert_eq!(
            hit_test_sketch_entities(&sketch, [0.01, 0.0], 0.02),
            Some(point_id)
        );
        assert_eq!(
            hit_test_sketch_entities(&sketch, [1.5, 0.01], 0.02),
            Some(line_id)
        );
        assert_eq!(
            hit_test_sketch_entities(&sketch, [5.01, 0.0], 0.02),
            Some(circle_id)
        );
        assert_eq!(
            hit_test_sketch_entities(&sketch, [7.0, 1.01], 0.02),
            Some(arc_id)
        );
        assert_eq!(hit_test_sketch_entities(&sketch, [6.0, 0.0], 0.02), None);
    }

    #[test]
    fn hit_testing_respects_tolerance_nearest_order_and_invalid_inputs() {
        let mut sketch = Sketch::new("Hit tolerance", None);
        let first = line([0.0, 0.0], [1.0, 0.0]);
        let first_id = first.id;
        let second = line([0.0, 0.01], [1.0, 0.01]);
        sketch.entities.extend([first, second]);

        assert_eq!(
            hit_test_sketch_entities(&sketch, [0.5, 0.004], 0.02),
            Some(first_id)
        );
        assert_eq!(hit_test_sketch_entities(&sketch, [0.5, 0.004], 0.001), None);
        assert_eq!(
            hit_test_sketch_entities(&sketch, [f64::NAN, 0.0], 1.0),
            None
        );
        assert_eq!(hit_test_sketch_entities(&sketch, [0.0, 0.0], 0.0), None);
    }

    #[test]
    fn sketch_drag_translation_delta_supports_free_and_physical_grid_motion() {
        let free_delta =
            sketch_drag_translation_delta([0.013, -0.024], [0.027, -0.040], None)
                .expect("finite free-form drag");
        assert!((free_delta[0] - 0.014).abs() < 1.0e-12);
        assert!((free_delta[1] + 0.016).abs() < 1.0e-12);
        let snapped =
            sketch_drag_translation_delta([0.013, -0.024], [0.027, -0.040], Some(0.01))
                .expect("valid physical snap interval");
        assert!((snapped[0] - 0.01).abs() < 1.0e-12);
        assert!((snapped[1] + 0.02).abs() < 1.0e-12);
        assert_eq!(
            sketch_drag_translation_delta([0.0, 0.0], [f64::INFINITY, 0.0], Some(0.01)),
            None
        );
        assert_eq!(
            sketch_drag_translation_delta([0.0, 0.0], [0.02, 0.03], Some(0.0)),
            None
        );
    }

    #[test]
    fn translation_preserves_identity_metadata_and_native_dimensions() {
        let mut entity = SketchEntity::new(SketchGeometry::Arc {
            center_m: [1.0, 2.0],
            radius_m: 0.75,
            start_angle_rad: 0.25,
            sweep_angle_rad: -1.5,
        });
        entity.construction = true;
        let translated = translated_sketch_entity(&entity, [0.5, -0.25])
            .expect("finite translation should succeed");

        assert_eq!(translated.id, entity.id);
        assert!(translated.construction);
        assert_eq!(
            translated.geometry,
            SketchGeometry::Arc {
                center_m: [1.5, 1.75],
                radius_m: 0.75,
                start_angle_rad: 0.25,
                sweep_angle_rad: -1.5,
            }
        );
        assert_eq!(
            entity.geometry,
            SketchGeometry::Arc {
                center_m: [1.0, 2.0],
                radius_m: 0.75,
                start_angle_rad: 0.25,
                sweep_angle_rad: -1.5,
            }
        );
    }

    #[test]
    fn translation_rejects_non_finite_and_out_of_range_results() {
        let entity = line([0.0, 0.0], [1.0, 0.0]);
        assert_eq!(
            translated_sketch_entity(&entity, [f64::NAN, 0.0]),
            Err(SketchQueryError::InvalidTranslation(entity.id))
        );
        assert_eq!(
            translated_sketch_entity(&entity, [1.0e12, 0.0]),
            Err(SketchQueryError::InvalidTranslation(entity.id))
        );
    }

    #[test]
    fn resolves_supported_entity_anchors_in_sketch_coordinates() {
        let mut sketch = Sketch::new("Anchors", None);
        let point = SketchEntity::new(SketchGeometry::Point {
            position_m: [1.0, 2.0],
        });
        let point_id = point.id;
        let arc = SketchEntity::new(SketchGeometry::Arc {
            center_m: [0.0, 0.0],
            radius_m: 2.0,
            start_angle_rad: 0.0,
            sweep_angle_rad: std::f64::consts::FRAC_PI_2,
        });
        let arc_id = arc.id;
        sketch.entities.extend([point, arc]);

        assert_eq!(
            resolve_sketch_point_reference(
                &sketch,
                SketchPointReference {
                    entity_id: point_id,
                    anchor: SketchPointAnchor::Point,
                },
            ),
            Ok([1.0, 2.0])
        );
        let arc_end = resolve_sketch_point_reference(
            &sketch,
            SketchPointReference {
                entity_id: arc_id,
                anchor: SketchPointAnchor::ArcEnd,
            },
        )
        .expect("arc end reference");
        assert!(arc_end[0].abs() < 1.0e-12);
        assert!((arc_end[1] - 2.0).abs() < 1.0e-12);
    }

    #[test]
    fn computes_exact_circle_and_wrapped_arc_bounds() {
        let circle = SketchEntity::new(SketchGeometry::Circle {
            center_m: [1.0, -1.0],
            radius_m: 2.0,
        });
        assert_eq!(
            sketch_entity_bounds(&circle),
            Some(SketchBounds {
                minimum_m: [-1.0, -3.0],
                maximum_m: [3.0, 1.0],
            })
        );

        let arc = SketchEntity::new(SketchGeometry::Arc {
            center_m: [0.0, 0.0],
            radius_m: 1.0,
            start_angle_rad: 5.5,
            sweep_angle_rad: 1.5,
        });
        let bounds = sketch_entity_bounds(&arc).expect("valid wrapped arc");
        assert!((bounds.minimum_m[0] - 5.5_f64.cos()).abs() < 1.0e-12);
        assert!((bounds.maximum_m[0] - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn evaluates_linear_angular_and_fixed_constraint_residuals() {
        let mut sketch = Sketch::new("Residuals", None);
        let horizontal = line([0.0, 0.0], [2.0, 0.1]);
        let horizontal_id = horizontal.id;
        let vertical = line([0.0, 0.0], [-0.15, 3.0]);
        let vertical_id = vertical.id;
        let circle = SketchEntity::new(SketchGeometry::Circle {
            center_m: [1.0, 1.0],
            radius_m: 0.5,
        });
        let circle_id = circle.id;
        let fixed_reference = circle.geometry.clone();
        sketch.entities.extend([horizontal, vertical, circle]);

        let constraints = [
            SketchConstraint::new(SketchConstraintKind::Horizontal {
                entity_id: horizontal_id,
            }),
            SketchConstraint::new(SketchConstraintKind::Perpendicular {
                first_entity_id: horizontal_id,
                second_entity_id: vertical_id,
            }),
            SketchConstraint::new(SketchConstraintKind::Radius {
                entity_id: circle_id,
                radius_m: 0.4,
            }),
            SketchConstraint::new(SketchConstraintKind::Fixed {
                entity_id: circle_id,
                reference_geometry: fixed_reference,
            }),
        ];

        let horizontal_result =
            evaluate_sketch_constraint(&sketch, &constraints[0], SketchQueryTolerance::default())
                .expect("evaluate horizontal residual");
        assert!(!horizontal_result.satisfied);
        assert!((horizontal_result.value - 0.1).abs() < 1.0e-12);

        let perpendicular_result =
            evaluate_sketch_constraint(&sketch, &constraints[1], SketchQueryTolerance::default())
                .expect("evaluate perpendicular residual");
        assert!(perpendicular_result.satisfied);

        let radius_result =
            evaluate_sketch_constraint(&sketch, &constraints[2], SketchQueryTolerance::default())
                .expect("evaluate radius residual");
        assert!((radius_result.value - 0.1).abs() < 1.0e-12);

        let fixed_result =
            evaluate_sketch_constraint(&sketch, &constraints[3], SketchQueryTolerance::default())
                .expect("evaluate fixed residual");
        assert!(fixed_result.satisfied);
    }

    #[test]
    fn reports_invalid_references_and_tolerances_without_panicking() {
        let sketch = Sketch::new("Empty", None);
        let constraint = SketchConstraint::new(SketchConstraintKind::Fixed {
            entity_id: Uuid::new_v4(),
            reference_geometry: SketchGeometry::Point {
                position_m: [0.0, 0.0],
            },
        });
        assert!(matches!(
            evaluate_sketch_constraint(&sketch, &constraint, SketchQueryTolerance::default()),
            Err(SketchQueryError::EntityNotFound(_))
        ));
        assert_eq!(
            evaluate_sketch_constraint(
                &sketch,
                &constraint,
                SketchQueryTolerance {
                    length_m: 0.0,
                    ..SketchQueryTolerance::default()
                }
            ),
            Err(SketchQueryError::InvalidTolerance)
        );
    }
}
