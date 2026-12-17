//! Kernel-independent topology preflight for planar sketch profiles.
//!
//! This module identifies structurally closed analytic wires. It deliberately
//! does not create solids, infer holes, or claim that a closed wire is a valid
//! extrusion profile: self-intersection and nested-loop analysis are later gates.

use std::collections::{HashMap, HashSet, VecDeque};

use mecha_domain::{Sketch, SketchEntity, SketchGeometry};
use thiserror::Error;
use uuid::Uuid;

/// Linear endpoint-welding tolerance in project SI units (metres).
///
/// The tolerance is a topology-query setting, not a document-wide geometric
/// tolerance and not a request to modify or move sketch geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchProfileTolerance {
    pub linear_m: f64,
}

impl Default for SketchProfileTolerance {
    fn default() -> Self {
        Self { linear_m: 1.0e-7 }
    }
}

/// Winding direction of a closed wire in sketch-local U/V coordinates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProfileLoopOrientation {
    CounterClockwise,
    Clockwise,
}

/// Topological role of a non-intersecting closed loop under the even/odd rule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProfileLoopRole {
    OuterBoundary,
    Hole,
    Island,
    Unclassified,
}

/// Geometric relationship found while comparing two analytic profile curves.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProfileIntersectionKind {
    Crossing,
    Tangent,
    EndpointTouch,
    Overlap,
}

/// A sketch entity used by a profile wire, with its traversal direction.
///
/// reversed == false follows the entity's native parameter direction.
/// reversed == true traverses it from its end back to its start.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct OrientedProfileEdge {
    pub entity_id: Uuid,
    pub reversed: bool,
}

/// One closed analytic wire. The signed area is in square metres.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchProfileLoop {
    pub edges: Vec<OrientedProfileEdge>,
    pub signed_area_m2: f64,
    pub role: ProfileLoopRole,
    pub parent_loop_index: Option<usize>,
    pub nesting_depth: usize,
}

impl SketchProfileLoop {
    #[must_use]
    pub fn orientation(&self) -> ProfileLoopOrientation {
        if self.signed_area_m2 >= 0.0 {
            ProfileLoopOrientation::CounterClockwise
        } else {
            ProfileLoopOrientation::Clockwise
        }
    }
}

/// Why one or more sketch boundaries cannot currently be treated as closed wires.
#[derive(Clone, Debug, PartialEq)]
pub enum SketchProfileDiagnostic {
    OpenBoundary {
        entity_ids: Vec<Uuid>,
        dangling_vertex_count: usize,
    },
    BranchedBoundary {
        entity_ids: Vec<Uuid>,
        vertex_m: [f64; 2],
        degree: usize,
    },
    InvalidCurve {
        entity_id: Uuid,
        reason: &'static str,
    },
    DegenerateLoop {
        entity_ids: Vec<Uuid>,
    },
    SelfIntersection {
        loop_index: usize,
        first_entity_id: Uuid,
        second_entity_id: Uuid,
        point_m: [f64; 2],
        kind: ProfileIntersectionKind,
    },
    LoopIntersection {
        first_loop_index: usize,
        second_loop_index: usize,
        first_entity_id: Uuid,
        second_entity_id: Uuid,
        point_m: [f64; 2],
        kind: ProfileIntersectionKind,
    },
    UnclassifiableLoop {
        loop_index: usize,
    },
}

/// Result of inspecting all non-construction sketch boundaries.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SketchProfileAnalysis {
    pub loops: Vec<SketchProfileLoop>,
    pub diagnostics: Vec<SketchProfileDiagnostic>,
}

impl SketchProfileAnalysis {
    /// True only when at least one wire was found and every inspected boundary
    /// was structurally closed and non-degenerate.
    ///
    /// This is not a complete extrusion-validity check: self-intersections,
    /// nested loops/holes, and kernel-specific face construction are not tested.
    #[must_use]
    pub fn has_closed_wires(&self) -> bool {
        !self.loops.is_empty() && self.diagnostics.is_empty()
    }

    #[must_use]
    pub fn closed_wire_count(&self) -> usize {
        self.loops.len()
    }

    #[must_use]
    pub fn has_valid_region_topology(&self) -> bool {
        !self.loops.is_empty()
            && self.diagnostics.is_empty()
            && self.loops.iter().all(|profile_loop| {
                profile_loop.role != ProfileLoopRole::Unclassified
            })
    }

    #[must_use]
    pub fn hole_count(&self) -> usize {
        self.loops
            .iter()
            .filter(|profile_loop| profile_loop.role == ProfileLoopRole::Hole)
            .count()
    }
}

#[derive(Debug, Error, PartialEq)]
pub enum SketchProfileError {
    #[error("profile endpoint tolerance must be finite and greater than zero")]
    InvalidTolerance,
    #[error(
        "profile endpoint coordinate is outside the supported spatial-index range for entity {entity_id}"
    )]
    EndpointIndexOutOfRange { entity_id: Uuid },
    #[error("profile topology analysis exceeded the {limit} analytic intersection-test budget")]
    IntersectionBudgetExceeded { limit: usize },
}

#[derive(Clone, Copy, Debug)]
enum BoundaryCurve {
    Line {
        start_m: [f64; 2],
        end_m: [f64; 2],
    },
    Arc {
        center_m: [f64; 2],
        radius_m: f64,
        start_angle_rad: f64,
        sweep_angle_rad: f64,
    },
}

#[derive(Clone, Copy, Debug)]
struct BoundaryEdge {
    entity_id: Uuid,
    start_node: usize,
    end_node: usize,
    curve: BoundaryCurve,
}

const ANGULAR_EPSILON: f64 = 1.0e-10;
const SPATIAL_INDEX_LIMIT: f64 = 9.0e18;

/// Find closed loops made from lines, circular arcs, and circles.
///
/// Construction geometry and point entities are ignored. Endpoints within the
/// supplied tolerance are connected for analysis only; the sketch is never
/// modified. Results and diagnostics are deterministic for a given set of
/// stable entity IDs and geometry.
pub fn analyze_sketch_profiles(
    sketch: &Sketch,
    tolerance: SketchProfileTolerance,
) -> Result<SketchProfileAnalysis, SketchProfileError> {
    let tolerance_m = tolerance.linear_m;
    if !tolerance_m.is_finite() || tolerance_m <= 0.0 {
        return Err(SketchProfileError::InvalidTolerance);
    }

    let mut entities: Vec<&SketchEntity> = sketch
        .entities
        .iter()
        .filter(|entity| !entity.construction)
        .collect();
    entities.sort_by_key(|entity| entity.id);

    let mut analysis = SketchProfileAnalysis::default();
    let mut nodes: Vec<[f64; 2]> = Vec::new();
    let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let mut edges: Vec<BoundaryEdge> = Vec::new();

    for entity in entities {
        match &entity.geometry {
            SketchGeometry::Point { .. } => {}
            SketchGeometry::LineSegment { start_m, end_m } => {
                if !finite_point(*start_m) || !finite_point(*end_m) {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "line endpoint is not finite",
                        });
                    continue;
                }
                if distance(*start_m, *end_m) <= tolerance_m {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "line length is at or below the profile tolerance",
                        });
                    continue;
                }
                let start_node = find_or_insert_node(
                    *start_m,
                    entity.id,
                    tolerance_m,
                    &mut nodes,
                    &mut buckets,
                )?;
                let end_node =
                    find_or_insert_node(*end_m, entity.id, tolerance_m, &mut nodes, &mut buckets)?;
                if start_node == end_node {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "line endpoints collapse to one profile vertex",
                        });
                    continue;
                }
                edges.push(BoundaryEdge {
                    entity_id: entity.id,
                    start_node,
                    end_node,
                    curve: BoundaryCurve::Line {
                        start_m: *start_m,
                        end_m: *end_m,
                    },
                });
            }
            SketchGeometry::Circle { center_m, radius_m } => {
                if !finite_point(*center_m) || !radius_m.is_finite() || *radius_m <= tolerance_m {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "circle center or radius is invalid",
                        });
                    continue;
                }
                let area = std::f64::consts::PI * radius_m * radius_m;
                if !area.is_finite() {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "circle area exceeds the supported numeric range",
                        });
                    continue;
                }
                analysis.loops.push(SketchProfileLoop {
                    edges: vec![OrientedProfileEdge {
                        entity_id: entity.id,
                        reversed: false,
                    }],
                    signed_area_m2: area,
                    role: ProfileLoopRole::Unclassified,
                    parent_loop_index: None,
                    nesting_depth: 0,
                });
            }
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                if !finite_point(*center_m)
                    || !radius_m.is_finite()
                    || *radius_m <= tolerance_m
                    || !start_angle_rad.is_finite()
                    || !sweep_angle_rad.is_finite()
                    || sweep_angle_rad.abs() <= ANGULAR_EPSILON
                    || sweep_angle_rad.abs() > std::f64::consts::TAU + ANGULAR_EPSILON
                {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "arc center, radius, or angular range is invalid",
                        });
                    continue;
                }
                let start = arc_point(*center_m, *radius_m, *start_angle_rad);
                let end = arc_point(*center_m, *radius_m, *start_angle_rad + *sweep_angle_rad);
                if !finite_point(start) || !finite_point(end) {
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::InvalidCurve {
                            entity_id: entity.id,
                            reason: "arc endpoint exceeds the supported numeric range",
                        });
                    continue;
                }

                let is_full_turn =
                    (sweep_angle_rad.abs() - std::f64::consts::TAU).abs() <= ANGULAR_EPSILON;
                if is_full_turn && distance(start, end) <= tolerance_m {
                    let area =
                        arc_signed_area(*center_m, *radius_m, *start_angle_rad, *sweep_angle_rad);
                    if !area.is_finite() {
                        analysis
                            .diagnostics
                            .push(SketchProfileDiagnostic::InvalidCurve {
                                entity_id: entity.id,
                                reason: "arc area exceeds the supported numeric range",
                            });
                    } else if area.abs() <= tolerance_m * tolerance_m {
                        analysis
                            .diagnostics
                            .push(SketchProfileDiagnostic::DegenerateLoop {
                                entity_ids: vec![entity.id],
                            });
                    } else {
                        analysis.loops.push(SketchProfileLoop {
                            edges: vec![OrientedProfileEdge {
                                entity_id: entity.id,
                                reversed: false,
                            }],
                            signed_area_m2: area,
                            role: ProfileLoopRole::Unclassified,
                            parent_loop_index: None,
                            nesting_depth: 0,
                        });
                    }
                    continue;
                }

                let start_node =
                    find_or_insert_node(start, entity.id, tolerance_m, &mut nodes, &mut buckets)?;
                let end_node =
                    find_or_insert_node(end, entity.id, tolerance_m, &mut nodes, &mut buckets)?;
                if start_node == end_node {
                    analysis.diagnostics.push(SketchProfileDiagnostic::InvalidCurve {
                        entity_id: entity.id,
                        reason: "non-full-turn arc endpoints collapse within the profile tolerance",
                    });
                    continue;
                }
                edges.push(BoundaryEdge {
                    entity_id: entity.id,
                    start_node,
                    end_node,
                    curve: BoundaryCurve::Arc {
                        center_m: *center_m,
                        radius_m: *radius_m,
                        start_angle_rad: *start_angle_rad,
                        sweep_angle_rad: *sweep_angle_rad,
                    },
                });
            }
        }
    }

    let mut adjacency: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
    for (edge_index, edge) in edges.iter().enumerate() {
        adjacency[edge.start_node].push(edge_index);
        adjacency[edge.end_node].push(edge_index);
    }
    for incident_edges in &mut adjacency {
        incident_edges.sort_by_key(|edge_index| edges[*edge_index].entity_id);
    }

    let edge_indices_by_id: HashMap<Uuid, usize> = edges
        .iter()
        .enumerate()
        .map(|(index, edge)| (edge.entity_id, index))
        .collect();

    let mut visited_nodes = vec![false; nodes.len()];
    let mut visited_edges = vec![false; edges.len()];

    for start_node in 0..nodes.len() {
        if visited_nodes[start_node] || adjacency[start_node].is_empty() {
            continue;
        }

        let mut queue = VecDeque::from([start_node]);
        let mut component_nodes = Vec::new();
        let mut component_edges = Vec::new();
        visited_nodes[start_node] = true;

        while let Some(node_index) = queue.pop_front() {
            component_nodes.push(node_index);
            for &edge_index in &adjacency[node_index] {
                if !visited_edges[edge_index] {
                    visited_edges[edge_index] = true;
                    component_edges.push(edge_index);
                }
                let edge = edges[edge_index];
                let neighbour = if edge.start_node == node_index {
                    edge.end_node
                } else {
                    edge.start_node
                };
                if !visited_nodes[neighbour] {
                    visited_nodes[neighbour] = true;
                    queue.push_back(neighbour);
                }
            }
        }

        component_edges.sort_by_key(|edge_index| edges[*edge_index].entity_id);
        let mut entity_ids: Vec<Uuid> = component_edges
            .iter()
            .map(|edge_index| edges[*edge_index].entity_id)
            .collect();
        entity_ids.sort_unstable();

        let dangling_vertex_count = component_nodes
            .iter()
            .filter(|node_index| adjacency[**node_index].len() == 1)
            .count();
        if dangling_vertex_count > 0 {
            analysis
                .diagnostics
                .push(SketchProfileDiagnostic::OpenBoundary {
                    entity_ids: entity_ids.clone(),
                    dangling_vertex_count,
                });
        }

        for &node_index in &component_nodes {
            let degree = adjacency[node_index].len();
            if degree > 2 {
                analysis
                    .diagnostics
                    .push(SketchProfileDiagnostic::BranchedBoundary {
                        entity_ids: entity_ids.clone(),
                        vertex_m: nodes[node_index],
                        degree,
                    });
            }
        }

        if dangling_vertex_count > 0
            || component_nodes
                .iter()
                .any(|node| adjacency[*node].len() != 2)
        {
            continue;
        }

        if let Some(profile_loop) = trace_closed_loop(&component_edges, &edges, &adjacency) {
            let area = profile_loop
                .iter()
                .map(|oriented| {
                    let edge_index = edge_indices_by_id[&oriented.entity_id];
                    oriented_edge_area(&edges[edge_index], oriented.reversed)
                })
                .sum::<f64>();

            if !area.is_finite() {
                analysis
                    .diagnostics
                    .push(SketchProfileDiagnostic::InvalidCurve {
                        entity_id: entity_ids[0],
                        reason: "profile area exceeds the supported numeric range",
                    });
            } else if area.abs() <= tolerance_m * tolerance_m {
                analysis
                    .diagnostics
                    .push(SketchProfileDiagnostic::DegenerateLoop { entity_ids });
            } else {
                analysis.loops.push(SketchProfileLoop {
                    edges: profile_loop,
                    signed_area_m2: area,
                    role: ProfileLoopRole::Unclassified,
                    parent_loop_index: None,
                    nesting_depth: 0,
                });
            }
        } else {
            analysis
                .diagnostics
                .push(SketchProfileDiagnostic::OpenBoundary {
                    entity_ids,
                    dangling_vertex_count: 0,
                });
        }
    }

    analysis.loops.sort_by_key(|profile_loop| {
        profile_loop
            .edges
            .iter()
            .map(|edge| edge.entity_id)
            .min()
            .unwrap_or_else(Uuid::nil)
    });
    analyze_region_topology(sketch, &mut analysis, tolerance_m)?;
    Ok(analysis)
}

fn trace_closed_loop(
    component_edges: &[usize],
    edges: &[BoundaryEdge],
    adjacency: &[Vec<usize>],
) -> Option<Vec<OrientedProfileEdge>> {
    let first_edge_index = *component_edges
        .iter()
        .min_by_key(|edge_index| edges[**edge_index].entity_id)?;
    let first_edge = edges[first_edge_index];
    let start_node = first_edge.start_node;
    let mut current_node = start_node;
    let mut current_edge_index = first_edge_index;
    let mut visited = HashSet::with_capacity(component_edges.len());
    let mut ordered = Vec::with_capacity(component_edges.len());

    loop {
        if !visited.insert(current_edge_index) {
            return None;
        }
        let edge = edges[current_edge_index];
        let reversed = if edge.start_node == current_node {
            false
        } else if edge.end_node == current_node {
            true
        } else {
            return None;
        };
        ordered.push(OrientedProfileEdge {
            entity_id: edge.entity_id,
            reversed,
        });

        current_node = if reversed {
            edge.start_node
        } else {
            edge.end_node
        };
        if current_node == start_node {
            break;
        }

        current_edge_index = *adjacency[current_node]
            .iter()
            .filter(|edge_index| !visited.contains(edge_index))
            .min_by_key(|edge_index| edges[**edge_index].entity_id)?;
    }

    (visited.len() == component_edges.len()).then_some(ordered)
}

fn oriented_edge_area(edge: &BoundaryEdge, reversed: bool) -> f64 {
    match edge.curve {
        BoundaryCurve::Line { start_m, end_m } => {
            if reversed {
                cross(end_m, start_m) * 0.5
            } else {
                cross(start_m, end_m) * 0.5
            }
        }
        BoundaryCurve::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => {
            if reversed {
                arc_signed_area(
                    center_m,
                    radius_m,
                    start_angle_rad + sweep_angle_rad,
                    -sweep_angle_rad,
                )
            } else {
                arc_signed_area(center_m, radius_m, start_angle_rad, sweep_angle_rad)
            }
        }
    }
}

fn arc_signed_area(
    center_m: [f64; 2],
    radius_m: f64,
    start_angle_rad: f64,
    sweep_angle_rad: f64,
) -> f64 {
    let end_angle = start_angle_rad + sweep_angle_rad;
    0.5 * (radius_m * center_m[0] * (end_angle.sin() - start_angle_rad.sin())
        + radius_m * center_m[1] * (start_angle_rad.cos() - end_angle.cos())
        + radius_m * radius_m * sweep_angle_rad)
}

fn find_or_insert_node(
    point_m: [f64; 2],
    entity_id: Uuid,
    tolerance_m: f64,
    nodes: &mut Vec<[f64; 2]>,
    buckets: &mut HashMap<(i64, i64), Vec<usize>>,
) -> Result<usize, SketchProfileError> {
    let cell = spatial_cell(point_m, tolerance_m)
        .ok_or(SketchProfileError::EndpointIndexOutOfRange { entity_id })?;
    let mut nearest: Option<(usize, f64)> = None;

    for dx in -1_i64..=1 {
        for dy in -1_i64..=1 {
            let Some(neighbour_cell) = cell.0.checked_add(dx).zip(cell.1.checked_add(dy)) else {
                continue;
            };
            if let Some(candidates) = buckets.get(&neighbour_cell) {
                for &candidate in candidates {
                    let candidate_distance = squared_distance(point_m, nodes[candidate]);
                    if candidate_distance <= tolerance_m * tolerance_m
                        && nearest.is_none_or(|(best_index, best_distance)| {
                            candidate_distance < best_distance
                                || (candidate_distance == best_distance && candidate < best_index)
                        })
                    {
                        nearest = Some((candidate, candidate_distance));
                    }
                }
            }
        }
    }

    if let Some((node_index, _)) = nearest {
        return Ok(node_index);
    }

    let node_index = nodes.len();
    nodes.push(point_m);
    buckets.entry(cell).or_default().push(node_index);
    Ok(node_index)
}

fn spatial_cell(point_m: [f64; 2], tolerance_m: f64) -> Option<(i64, i64)> {
    let x = (point_m[0] / tolerance_m).floor();
    let y = (point_m[1] / tolerance_m).floor();
    if !x.is_finite()
        || !y.is_finite()
        || x.abs() > SPATIAL_INDEX_LIMIT
        || y.abs() > SPATIAL_INDEX_LIMIT
    {
        return None;
    }
    Some((x as i64, y as i64))
}

fn finite_point(point_m: [f64; 2]) -> bool {
    point_m.iter().all(|coordinate| coordinate.is_finite())
}

fn squared_distance(first: [f64; 2], second: [f64; 2]) -> f64 {
    let du = first[0] - second[0];
    let dv = first[1] - second[1];
    du * du + dv * dv
}

fn distance(first: [f64; 2], second: [f64; 2]) -> f64 {
    squared_distance(first, second).sqrt()
}

fn cross(first: [f64; 2], second: [f64; 2]) -> f64 {
    first[0] * second[1] - first[1] * second[0]
}

fn arc_point(center_m: [f64; 2], radius_m: f64, angle_rad: f64) -> [f64; 2] {
    [
        center_m[0] + radius_m * angle_rad.cos(),
        center_m[1] + radius_m * angle_rad.sin(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::SketchEntity;

    fn line(start_m: [f64; 2], end_m: [f64; 2]) -> SketchEntity {
        SketchEntity::new(SketchGeometry::LineSegment { start_m, end_m })
    }

    fn rectangle(counter_clockwise: bool) -> Sketch {
        let mut sketch = Sketch::new("Rectangle", None);
        let points = if counter_clockwise {
            [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
        } else {
            [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]]
        };
        for index in 0..4 {
            sketch
                .entities
                .push(line(points[index], points[(index + 1) % 4]));
        }
        sketch
    }

    #[test]
    fn closed_rectangle_preserves_counter_clockwise_winding_and_area() {
        let result =
            analyze_sketch_profiles(&rectangle(true), SketchProfileTolerance::default()).unwrap();

        assert!(result.has_closed_wires());
        assert_eq!(result.closed_wire_count(), 1);
        assert!((result.loops[0].signed_area_m2 - 1.0).abs() < 1.0e-12);
        assert_eq!(
            result.loops[0].orientation(),
            ProfileLoopOrientation::CounterClockwise
        );
        assert_eq!(result.loops[0].edges.len(), 4);
    }

    #[test]
    fn closed_rectangle_preserves_clockwise_winding_and_area() {
        let result =
            analyze_sketch_profiles(&rectangle(false), SketchProfileTolerance::default()).unwrap();

        assert!(result.has_closed_wires());
        assert!((result.loops[0].signed_area_m2 + 1.0).abs() < 1.0e-12);
        assert_eq!(
            result.loops[0].orientation(),
            ProfileLoopOrientation::Clockwise
        );
    }

    #[test]
    fn circle_is_reported_as_one_analytic_closed_wire() {
        let mut sketch = Sketch::new("Circle", None);
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Circle {
                center_m: [0.0, 0.0],
                radius_m: 0.5,
            }));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_closed_wires());
        assert_eq!(result.closed_wire_count(), 1);
        assert!((result.loops[0].signed_area_m2 - std::f64::consts::PI * 0.25).abs() < 1.0e-12);
    }

    #[test]
    fn semicircle_and_chord_form_a_closed_profile() {
        let mut sketch = Sketch::new("Semicircle", None);
        sketch.entities.push(SketchEntity::new(SketchGeometry::Arc {
            center_m: [0.0, 0.0],
            radius_m: 1.0,
            start_angle_rad: 0.0,
            sweep_angle_rad: std::f64::consts::PI,
        }));
        sketch.entities.push(line([-1.0, 0.0], [1.0, 0.0]));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_closed_wires());
        assert_eq!(result.closed_wire_count(), 1);
        assert!((result.loops[0].signed_area_m2 - std::f64::consts::FRAC_PI_2).abs() < 1.0e-10);
    }

    #[test]
    fn full_turn_arc_is_closed_without_endpoint_graph_edges() {
        let mut sketch = Sketch::new("Full arc", None);
        sketch.entities.push(SketchEntity::new(SketchGeometry::Arc {
            center_m: [0.0, 0.0],
            radius_m: 0.25,
            start_angle_rad: 0.4,
            sweep_angle_rad: -std::f64::consts::TAU,
        }));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_closed_wires());
        assert_eq!(
            result.loops[0].orientation(),
            ProfileLoopOrientation::Clockwise
        );
    }

    #[test]
    fn disjoint_closed_wires_are_reported_separately() {
        let mut sketch = rectangle(true);
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Circle {
                center_m: [3.0, 0.0],
                radius_m: 0.25,
            }));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_closed_wires());
        assert_eq!(result.closed_wire_count(), 2);
    }

    #[test]
    fn open_chain_reports_dangling_vertices() {
        let mut sketch = Sketch::new("Open chain", None);
        sketch.entities.push(line([0.0, 0.0], [1.0, 0.0]));
        sketch.entities.push(line([1.0, 0.0], [1.0, 1.0]));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_closed_wires());
        assert!(result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::OpenBoundary {
                dangling_vertex_count: 2,
                ..
            }
        )));
    }

    #[test]
    fn branch_vertex_is_reported_instead_of_being_guessed_closed() {
        let mut sketch = Sketch::new("Branch", None);
        sketch.entities.push(line([0.0, 0.0], [1.0, 0.0]));
        sketch.entities.push(line([0.0, 0.0], [-1.0, 0.0]));
        sketch.entities.push(line([0.0, 0.0], [0.0, 1.0]));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_closed_wires());
        assert!(result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::BranchedBoundary { degree: 3, .. }
        )));
    }

    #[test]
    fn endpoints_within_tolerance_are_connected_for_analysis_only() {
        let mut sketch = Sketch::new("Welded rectangle", None);
        sketch.entities.push(line([0.0, 0.0], [1.0, 0.0]));
        sketch.entities.push(line([1.0 + 5.0e-8, 0.0], [1.0, 1.0]));
        sketch.entities.push(line([1.0, 1.0], [0.0, 1.0]));
        sketch.entities.push(line([0.0, 1.0], [0.0, 0.0]));

        let result =
            analyze_sketch_profiles(&sketch, SketchProfileTolerance { linear_m: 1.0e-7 }).unwrap();
        assert!(result.has_closed_wires());
        assert_eq!(sketch.entities.len(), 4);
        assert!(matches!(
            &sketch.entities[0].geometry,
            SketchGeometry::LineSegment { .. }
        ));
    }

    #[test]
    fn construction_geometry_and_points_do_not_contribute_to_profiles() {
        let mut sketch = rectangle(true);
        let mut construction = line([4.0, 0.0], [5.0, 0.0]);
        construction.construction = true;
        sketch.entities.push(construction);
        sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Point {
                position_m: [8.0, 8.0],
            }));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_closed_wires());
        assert_eq!(result.closed_wire_count(), 1);
    }

    #[test]
    fn degenerate_lines_and_invalid_tolerances_are_rejected() {
        let mut sketch = Sketch::new("Degenerate", None);
        sketch.entities.push(line([0.0, 0.0], [1.0e-9, 0.0]));

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_closed_wires());
        assert!(
            result.diagnostics.iter().any(|diagnostic| matches!(
                diagnostic,
                SketchProfileDiagnostic::InvalidCurve { .. }
            ))
        );
        assert_eq!(
            analyze_sketch_profiles(&sketch, SketchProfileTolerance { linear_m: 0.0 }),
            Err(SketchProfileError::InvalidTolerance)
        );
    }

    #[test]
    fn analysis_requires_at_least_one_closed_wire() {
        let sketch = Sketch::new("Empty", None);
        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_closed_wires());
        assert_eq!(result.closed_wire_count(), 0);
    }
}
