//! Kernel-independent topology preflight for planar sketch profiles.
//!
//! This module identifies structurally closed analytic wires, detects
//! self-intersections, and classifies nested loops. It does not create B-rep
//! faces or solids; an OCCT-backed application service consumes its validated
//! region results in the optional solid-kernel proof of concept.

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
    /// True only when at least one closed wire was found and no topology
    /// diagnostics (open boundaries, invalid curves, or intersections) remain.
    ///
    /// This is still only a profile preflight; it is not a kernel face/solid
    /// validity check. Use has_valid_region_topology for nested-loop roles.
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
            && self
                .loops
                .iter()
                .all(|profile_loop| profile_loop.role != ProfileLoopRole::Unclassified)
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
    #[error("profile topology analysis exceeded the {limit} containment-work budget")]
    ContainmentBudgetExceeded { limit: usize },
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

// The broadphase keeps analytic pair testing bounded for dense, imported sketches.
const MAX_PROFILE_INTERSECTION_TESTS: usize = 500_000;
/// Maximum number of curve contributions visited by all point-in-loop queries.
const MAX_PROFILE_CONTAINMENT_STEPS: usize = 5_000_000;
const TOPOLOGY_ANGLE_EPSILON: f64 = 1.0e-10;

#[derive(Clone, Copy, Debug)]
struct CurveBounds {
    minimum_m: [f64; 2],
    maximum_m: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
struct ProfileCurveRef {
    loop_index: usize,
    edge_index: usize,
    entity_id: Uuid,
    curve: BoundaryCurve,
    bounds: CurveBounds,
}

#[derive(Clone, Copy, Debug)]
struct CurveIntersection {
    point_m: [f64; 2],
    kind: ProfileIntersectionKind,
}

fn analyze_region_topology(
    sketch: &Sketch,
    analysis: &mut SketchProfileAnalysis,
    tolerance_m: f64,
) -> Result<(), SketchProfileError> {
    if analysis.loops.is_empty() {
        return Ok(());
    }

    let geometry_by_id: HashMap<Uuid, &SketchGeometry> = sketch
        .entities
        .iter()
        .filter(|entity| !entity.construction)
        .map(|entity| (entity.id, &entity.geometry))
        .collect();

    let mut curves = Vec::new();
    for (loop_index, profile_loop) in analysis.loops.iter().enumerate() {
        for (edge_index, edge) in profile_loop.edges.iter().enumerate() {
            let Some(geometry) = geometry_by_id.get(&edge.entity_id) else {
                continue;
            };
            let curve = boundary_curve_from_geometry(geometry, edge.reversed);
            curves.push(ProfileCurveRef {
                loop_index,
                edge_index,
                entity_id: edge.entity_id,
                curve,
                bounds: curve_bounds(curve),
            });
        }
    }

    // Sweep in U; the Y interval check removes most remaining candidate pairs.
    curves.sort_by(|first, second| {
        first.bounds.minimum_m[0]
            .total_cmp(&second.bounds.minimum_m[0])
            .then_with(|| first.bounds.minimum_m[1].total_cmp(&second.bounds.minimum_m[1]))
            .then_with(|| first.loop_index.cmp(&second.loop_index))
            .then_with(|| first.edge_index.cmp(&second.edge_index))
    });

    let mut intersection_tests = 0_usize;
    let mut found_intersection = false;

    for first_index in 0..curves.len() {
        let first = curves[first_index];
        for second in curves.iter().skip(first_index + 1) {
            if second.bounds.minimum_m[0] > first.bounds.maximum_m[0] + tolerance_m {
                break;
            }
            // Count every curve pair inspected by the sweep, including pairs
            // rejected by the second-axis bounds test.
            intersection_tests = intersection_tests.saturating_add(1);
            if intersection_tests > MAX_PROFILE_INTERSECTION_TESTS {
                return Err(SketchProfileError::IntersectionBudgetExceeded {
                    limit: MAX_PROFILE_INTERSECTION_TESTS,
                });
            }
            if !bounds_overlap(first.bounds, second.bounds, tolerance_m) {
                continue;
            }

            for intersection in intersect_curves(first.curve, second.curve, tolerance_m) {
                if first.loop_index == second.loop_index {
                    if is_expected_adjacent_endpoint(first, *second, &curves, tolerance_m)
                        && intersection.kind != ProfileIntersectionKind::Overlap
                        && is_expected_joint(
                            first,
                            *second,
                            intersection.point_m,
                            &curves,
                            tolerance_m,
                        )
                    {
                        continue;
                    }

                    found_intersection = true;
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::SelfIntersection {
                            loop_index: first.loop_index,
                            first_entity_id: first.entity_id,
                            second_entity_id: second.entity_id,
                            point_m: intersection.point_m,
                            kind: intersection.kind,
                        });
                } else {
                    found_intersection = true;
                    let (first_loop_index, second_loop_index, first_entity_id, second_entity_id) =
                        if first.loop_index < second.loop_index {
                            (
                                first.loop_index,
                                second.loop_index,
                                first.entity_id,
                                second.entity_id,
                            )
                        } else {
                            (
                                second.loop_index,
                                first.loop_index,
                                second.entity_id,
                                first.entity_id,
                            )
                        };
                    analysis
                        .diagnostics
                        .push(SketchProfileDiagnostic::LoopIntersection {
                            first_loop_index,
                            second_loop_index,
                            first_entity_id,
                            second_entity_id,
                            point_m: intersection.point_m,
                            kind: intersection.kind,
                        });
                }
            }
        }
    }

    if found_intersection {
        // Crossing/touching boundaries do not have an unambiguous material region.
        for profile_loop in &mut analysis.loops {
            profile_loop.role = ProfileLoopRole::Unclassified;
            profile_loop.parent_loop_index = None;
            profile_loop.nesting_depth = 0;
        }
        return Ok(());
    }

    classify_nested_loops(analysis, &geometry_by_id, tolerance_m)?;
    Ok(())
}

fn boundary_curve_from_geometry(geometry: &SketchGeometry, reversed: bool) -> BoundaryCurve {
    match geometry {
        SketchGeometry::Point { .. } => BoundaryCurve::Line {
            start_m: [0.0, 0.0],
            end_m: [0.0, 0.0],
        },
        SketchGeometry::LineSegment { start_m, end_m } => {
            if reversed {
                BoundaryCurve::Line {
                    start_m: *end_m,
                    end_m: *start_m,
                }
            } else {
                BoundaryCurve::Line {
                    start_m: *start_m,
                    end_m: *end_m,
                }
            }
        }
        SketchGeometry::Circle { center_m, radius_m } => BoundaryCurve::Arc {
            center_m: *center_m,
            radius_m: *radius_m,
            start_angle_rad: 0.0,
            sweep_angle_rad: if reversed {
                -std::f64::consts::TAU
            } else {
                std::f64::consts::TAU
            },
        },
        SketchGeometry::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => {
            if reversed {
                BoundaryCurve::Arc {
                    center_m: *center_m,
                    radius_m: *radius_m,
                    start_angle_rad: *start_angle_rad + *sweep_angle_rad,
                    sweep_angle_rad: -*sweep_angle_rad,
                }
            } else {
                BoundaryCurve::Arc {
                    center_m: *center_m,
                    radius_m: *radius_m,
                    start_angle_rad: *start_angle_rad,
                    sweep_angle_rad: *sweep_angle_rad,
                }
            }
        }
    }
}

fn curve_bounds(curve: BoundaryCurve) -> CurveBounds {
    match curve {
        BoundaryCurve::Line { start_m, end_m } => CurveBounds {
            minimum_m: [start_m[0].min(end_m[0]), start_m[1].min(end_m[1])],
            maximum_m: [start_m[0].max(end_m[0]), start_m[1].max(end_m[1])],
        },
        BoundaryCurve::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => {
            let mut bounds = CurveBounds {
                minimum_m: [f64::INFINITY; 2],
                maximum_m: [f64::NEG_INFINITY; 2],
            };
            bounds_include(&mut bounds, curve_point(curve, 0.0));
            bounds_include(&mut bounds, curve_point(curve, 1.0));
            for angle in [
                0.0,
                std::f64::consts::FRAC_PI_2,
                std::f64::consts::PI,
                3.0 * std::f64::consts::FRAC_PI_2,
            ] {
                if angle_on_sweep(start_angle_rad, sweep_angle_rad, angle) {
                    bounds_include(&mut bounds, arc_point(center_m, radius_m, angle));
                }
            }
            bounds
        }
    }
}

fn bounds_include(bounds: &mut CurveBounds, point_m: [f64; 2]) {
    for (axis, coordinate) in point_m.into_iter().enumerate() {
        bounds.minimum_m[axis] = bounds.minimum_m[axis].min(coordinate);
        bounds.maximum_m[axis] = bounds.maximum_m[axis].max(coordinate);
    }
}

fn bounds_overlap(first: CurveBounds, second: CurveBounds, tolerance_m: f64) -> bool {
    (0..2).all(|axis| {
        first.minimum_m[axis] <= second.maximum_m[axis] + tolerance_m
            && second.minimum_m[axis] <= first.maximum_m[axis] + tolerance_m
    })
}

fn curve_point(curve: BoundaryCurve, parameter: f64) -> [f64; 2] {
    match curve {
        BoundaryCurve::Line { start_m, end_m } => [
            start_m[0] + (end_m[0] - start_m[0]) * parameter,
            start_m[1] + (end_m[1] - start_m[1]) * parameter,
        ],
        BoundaryCurve::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => arc_point(
            center_m,
            radius_m,
            start_angle_rad + sweep_angle_rad * parameter,
        ),
    }
}

fn curve_tangent(curve: BoundaryCurve, parameter: f64) -> [f64; 2] {
    match curve {
        BoundaryCurve::Line { start_m, end_m } => [end_m[0] - start_m[0], end_m[1] - start_m[1]],
        BoundaryCurve::Arc {
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
            ..
        } => {
            let angle = start_angle_rad + sweep_angle_rad * parameter;
            [
                -radius_m * angle.sin() * sweep_angle_rad,
                radius_m * angle.cos() * sweep_angle_rad,
            ]
        }
    }
}

fn curve_length(curve: BoundaryCurve) -> f64 {
    match curve {
        BoundaryCurve::Line { start_m, end_m } => distance(start_m, end_m),
        BoundaryCurve::Arc {
            radius_m,
            sweep_angle_rad,
            ..
        } => radius_m * sweep_angle_rad.abs(),
    }
}

fn angle_on_sweep(start_angle_rad: f64, sweep_angle_rad: f64, angle_rad: f64) -> bool {
    if sweep_angle_rad >= 0.0 {
        (angle_rad - start_angle_rad).rem_euclid(std::f64::consts::TAU)
            <= sweep_angle_rad + TOPOLOGY_ANGLE_EPSILON
    } else {
        (start_angle_rad - angle_rad).rem_euclid(std::f64::consts::TAU)
            <= -sweep_angle_rad + TOPOLOGY_ANGLE_EPSILON
    }
}

fn arc_parameter_for_angle(
    start_angle_rad: f64,
    sweep_angle_rad: f64,
    angle_rad: f64,
) -> Option<f64> {
    if sweep_angle_rad > 0.0 {
        let parameter =
            (angle_rad - start_angle_rad).rem_euclid(std::f64::consts::TAU) / sweep_angle_rad;
        (parameter <= 1.0 + TOPOLOGY_ANGLE_EPSILON).then_some(parameter.min(1.0))
    } else if sweep_angle_rad < 0.0 {
        let parameter =
            (start_angle_rad - angle_rad).rem_euclid(std::f64::consts::TAU) / -sweep_angle_rad;
        (parameter <= 1.0 + TOPOLOGY_ANGLE_EPSILON).then_some(parameter.min(1.0))
    } else {
        None
    }
}

fn point_on_arc(point_m: [f64; 2], curve: BoundaryCurve, tolerance_m: f64) -> bool {
    let BoundaryCurve::Arc {
        center_m,
        radius_m,
        start_angle_rad,
        sweep_angle_rad,
    } = curve
    else {
        return false;
    };
    let dx = point_m[0] - center_m[0];
    let dy = point_m[1] - center_m[1];
    if (dx.hypot(dy) - radius_m).abs() > tolerance_m {
        return false;
    }
    angle_on_sweep(start_angle_rad, sweep_angle_rad, dy.atan2(dx))
}

fn intersect_curves(
    first: BoundaryCurve,
    second: BoundaryCurve,
    tolerance_m: f64,
) -> Vec<CurveIntersection> {
    match (first, second) {
        (BoundaryCurve::Line { .. }, BoundaryCurve::Line { .. }) => {
            intersect_line_line(first, second, tolerance_m)
        }
        (BoundaryCurve::Line { .. }, BoundaryCurve::Arc { .. }) => {
            intersect_line_arc(first, second, tolerance_m)
        }
        (BoundaryCurve::Arc { .. }, BoundaryCurve::Line { .. }) => {
            intersect_line_arc(second, first, tolerance_m)
        }
        (BoundaryCurve::Arc { .. }, BoundaryCurve::Arc { .. }) => {
            intersect_arc_arc(first, second, tolerance_m)
        }
    }
}

fn intersect_line_line(
    first: BoundaryCurve,
    second: BoundaryCurve,
    tolerance_m: f64,
) -> Vec<CurveIntersection> {
    let (
        BoundaryCurve::Line {
            start_m: p,
            end_m: p2,
        },
        BoundaryCurve::Line {
            start_m: q,
            end_m: q2,
        },
    ) = (first, second)
    else {
        return Vec::new();
    };
    let r = [p2[0] - p[0], p2[1] - p[1]];
    let s = [q2[0] - q[0], q2[1] - q[1]];
    let q_minus_p = [q[0] - p[0], q[1] - p[1]];
    let denominator = cross(r, s);
    let r_length = r[0].hypot(r[1]);
    let s_length = s[0].hypot(s[1]);
    let parallel_threshold = tolerance_m * (r_length + s_length).max(1.0e-12);

    if denominator.abs() <= parallel_threshold {
        if cross(q_minus_p, r).abs() > tolerance_m * r_length.max(1.0e-12) {
            return Vec::new();
        }
        let r_squared = r[0] * r[0] + r[1] * r[1];
        if r_squared <= tolerance_m * tolerance_m {
            return Vec::new();
        }
        let t0 = (q_minus_p[0] * r[0] + q_minus_p[1] * r[1]) / r_squared;
        let q2_minus_p = [q2[0] - p[0], q2[1] - p[1]];
        let t1 = (q2_minus_p[0] * r[0] + q2_minus_p[1] * r[1]) / r_squared;
        let lower = t0.min(t1).max(0.0);
        let upper = t0.max(t1).min(1.0);
        let parameter_tolerance = tolerance_m / r_length.max(tolerance_m);
        if upper < lower - parameter_tolerance {
            return Vec::new();
        }
        if upper - lower <= parameter_tolerance {
            let t = (lower + upper) * 0.5;
            return vec![CurveIntersection {
                point_m: [p[0] + r[0] * t, p[1] + r[1] * t],
                kind: ProfileIntersectionKind::EndpointTouch,
            }];
        }
        let t = (lower + upper) * 0.5;
        return vec![CurveIntersection {
            point_m: [p[0] + r[0] * t, p[1] + r[1] * t],
            kind: ProfileIntersectionKind::Overlap,
        }];
    }

    let t = cross(q_minus_p, s) / denominator;
    let u = cross(q_minus_p, r) / denominator;
    let t_tolerance = tolerance_m / r_length.max(tolerance_m);
    let u_tolerance = tolerance_m / s_length.max(tolerance_m);
    if t < -t_tolerance || t > 1.0 + t_tolerance || u < -u_tolerance || u > 1.0 + u_tolerance {
        return Vec::new();
    }
    let t = t.clamp(0.0, 1.0);
    let point_m = [p[0] + r[0] * t, p[1] + r[1] * t];
    let endpoint =
        t <= t_tolerance || t >= 1.0 - t_tolerance || u <= u_tolerance || u >= 1.0 - u_tolerance;
    vec![CurveIntersection {
        point_m,
        kind: if endpoint {
            ProfileIntersectionKind::EndpointTouch
        } else {
            ProfileIntersectionKind::Crossing
        },
    }]
}

fn intersect_line_arc(
    line: BoundaryCurve,
    arc: BoundaryCurve,
    tolerance_m: f64,
) -> Vec<CurveIntersection> {
    let (
        BoundaryCurve::Line { start_m, end_m },
        BoundaryCurve::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        },
    ) = (line, arc)
    else {
        return Vec::new();
    };
    let direction = [end_m[0] - start_m[0], end_m[1] - start_m[1]];
    let offset = [start_m[0] - center_m[0], start_m[1] - center_m[1]];
    let a = direction[0] * direction[0] + direction[1] * direction[1];
    let b = 2.0 * (offset[0] * direction[0] + offset[1] * direction[1]);
    let c = offset[0] * offset[0] + offset[1] * offset[1] - radius_m * radius_m;
    if a <= tolerance_m * tolerance_m {
        return Vec::new();
    }
    let discriminant = b * b - 4.0 * a * c;
    let discriminant_tolerance = 8.0 * tolerance_m * radius_m.max(tolerance_m) * a;
    if discriminant < -discriminant_tolerance {
        return Vec::new();
    }

    let tangent = discriminant.abs() <= discriminant_tolerance;
    let root = discriminant.max(0.0).sqrt();
    let parameters = if tangent {
        vec![-b / (2.0 * a)]
    } else {
        vec![(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)]
    };
    let line_length = a.sqrt();
    let parameter_tolerance = tolerance_m / line_length.max(tolerance_m);
    let mut intersections = Vec::new();

    for parameter in parameters {
        if parameter < -parameter_tolerance || parameter > 1.0 + parameter_tolerance {
            continue;
        }
        let parameter = parameter.clamp(0.0, 1.0);
        let point_m = [
            start_m[0] + direction[0] * parameter,
            start_m[1] + direction[1] * parameter,
        ];
        if !point_on_arc(point_m, arc, tolerance_m) {
            continue;
        }
        let angle = (point_m[1] - center_m[1]).atan2(point_m[0] - center_m[0]);
        let arc_parameter =
            arc_parameter_for_angle(start_angle_rad, sweep_angle_rad, angle).unwrap_or(0.5);
        let endpoint = parameter <= parameter_tolerance
            || parameter >= 1.0 - parameter_tolerance
            || arc_parameter <= TOPOLOGY_ANGLE_EPSILON
            || arc_parameter >= 1.0 - TOPOLOGY_ANGLE_EPSILON;
        let kind = if tangent {
            ProfileIntersectionKind::Tangent
        } else if endpoint {
            ProfileIntersectionKind::EndpointTouch
        } else {
            ProfileIntersectionKind::Crossing
        };
        if !intersections
            .iter()
            .any(|existing: &CurveIntersection| distance(existing.point_m, point_m) <= tolerance_m)
        {
            intersections.push(CurveIntersection { point_m, kind });
        }
    }
    intersections
}

fn intersect_arc_arc(
    first: BoundaryCurve,
    second: BoundaryCurve,
    tolerance_m: f64,
) -> Vec<CurveIntersection> {
    let (
        BoundaryCurve::Arc {
            center_m: first_center,
            radius_m: first_radius,
            start_angle_rad: first_start,
            sweep_angle_rad: first_sweep,
        },
        BoundaryCurve::Arc {
            center_m: second_center,
            radius_m: second_radius,
            start_angle_rad: second_start,
            sweep_angle_rad: second_sweep,
        },
    ) = (first, second)
    else {
        return Vec::new();
    };

    let center_delta = [
        second_center[0] - first_center[0],
        second_center[1] - first_center[1],
    ];
    let center_distance = center_delta[0].hypot(center_delta[1]);

    if center_distance <= tolerance_m && (first_radius - second_radius).abs() <= tolerance_m {
        let candidates = [
            curve_point(first, 0.0),
            curve_point(first, 0.5),
            curve_point(first, 1.0),
            curve_point(second, 0.0),
            curve_point(second, 0.5),
            curve_point(second, 1.0),
        ];
        let mut shared: Vec<[f64; 2]> = Vec::new();
        let mut interior_overlap = false;
        for point_m in candidates {
            if !point_on_arc(point_m, first, tolerance_m)
                || !point_on_arc(point_m, second, tolerance_m)
                || shared
                    .iter()
                    .any(|point| distance(*point, point_m) <= tolerance_m)
            {
                continue;
            }
            let first_angle = (point_m[1] - first_center[1]).atan2(point_m[0] - first_center[0]);
            let second_angle = (point_m[1] - second_center[1]).atan2(point_m[0] - second_center[0]);
            let first_t =
                arc_parameter_for_angle(first_start, first_sweep, first_angle).unwrap_or(0.0);
            let second_t =
                arc_parameter_for_angle(second_start, second_sweep, second_angle).unwrap_or(0.0);
            let first_is_interior =
                first_t > TOPOLOGY_ANGLE_EPSILON && first_t < 1.0 - TOPOLOGY_ANGLE_EPSILON;
            let second_is_interior =
                second_t > TOPOLOGY_ANGLE_EPSILON && second_t < 1.0 - TOPOLOGY_ANGLE_EPSILON;
            if first_is_interior || second_is_interior {
                interior_overlap = true;
            }
            shared.push(point_m);
        }
        if interior_overlap || shared.len() > 2 {
            return vec![CurveIntersection {
                point_m: shared.first().copied().unwrap_or(first_center),
                kind: ProfileIntersectionKind::Overlap,
            }];
        }
        return shared
            .into_iter()
            .map(|point_m| CurveIntersection {
                point_m,
                kind: ProfileIntersectionKind::EndpointTouch,
            })
            .collect();
    }

    if center_distance <= tolerance_m
        || center_distance > first_radius + second_radius + tolerance_m
        || center_distance < (first_radius - second_radius).abs() - tolerance_m
    {
        return Vec::new();
    }

    let along = (first_radius * first_radius - second_radius * second_radius
        + center_distance * center_distance)
        / (2.0 * center_distance);
    let height_squared = first_radius * first_radius - along * along;
    let height_tolerance = tolerance_m * (first_radius + second_radius).max(tolerance_m) * 2.0;
    if height_squared < -height_tolerance {
        return Vec::new();
    }
    let height = height_squared.max(0.0).sqrt();
    let unit = [
        center_delta[0] / center_distance,
        center_delta[1] / center_distance,
    ];
    let base = [
        first_center[0] + along * unit[0],
        first_center[1] + along * unit[1],
    ];
    let tangent = height <= tolerance_m;
    let points = if tangent {
        vec![base]
    } else {
        vec![
            [base[0] - height * unit[1], base[1] + height * unit[0]],
            [base[0] + height * unit[1], base[1] - height * unit[0]],
        ]
    };

    points
        .into_iter()
        .filter(|point| {
            point_on_arc(*point, first, tolerance_m) && point_on_arc(*point, second, tolerance_m)
        })
        .map(|point_m| {
            let first_angle = (point_m[1] - first_center[1]).atan2(point_m[0] - first_center[0]);
            let second_angle = (point_m[1] - second_center[1]).atan2(point_m[0] - second_center[0]);
            let first_t =
                arc_parameter_for_angle(first_start, first_sweep, first_angle).unwrap_or(0.5);
            let second_t =
                arc_parameter_for_angle(second_start, second_sweep, second_angle).unwrap_or(0.5);
            let endpoint = first_t <= TOPOLOGY_ANGLE_EPSILON
                || first_t >= 1.0 - TOPOLOGY_ANGLE_EPSILON
                || second_t <= TOPOLOGY_ANGLE_EPSILON
                || second_t >= 1.0 - TOPOLOGY_ANGLE_EPSILON;
            CurveIntersection {
                point_m,
                kind: if tangent {
                    ProfileIntersectionKind::Tangent
                } else if endpoint {
                    ProfileIntersectionKind::EndpointTouch
                } else {
                    ProfileIntersectionKind::Crossing
                },
            }
        })
        .collect()
}

fn is_expected_adjacent_endpoint(
    first: ProfileCurveRef,
    second: ProfileCurveRef,
    curves: &[ProfileCurveRef],
    _tolerance_m: f64,
) -> bool {
    if first.loop_index != second.loop_index {
        return false;
    }
    let count = curves
        .iter()
        .filter(|curve| curve.loop_index == first.loop_index)
        .count();
    first.edge_index.abs_diff(second.edge_index) == 1
        || (first.edge_index == 0 && second.edge_index + 1 == count)
        || (second.edge_index == 0 && first.edge_index + 1 == count)
}

fn is_expected_joint(
    first: ProfileCurveRef,
    second: ProfileCurveRef,
    point_m: [f64; 2],
    curves: &[ProfileCurveRef],
    tolerance_m: f64,
) -> bool {
    let count = curves
        .iter()
        .filter(|curve| curve.loop_index == first.loop_index)
        .count();
    if count == 2 {
        return distance(curve_point(first.curve, 0.0), point_m) <= tolerance_m
            || distance(curve_point(first.curve, 1.0), point_m) <= tolerance_m;
    }
    let expected = if first.edge_index + 1 == second.edge_index {
        curve_point(first.curve, 1.0)
    } else if second.edge_index + 1 == first.edge_index {
        curve_point(second.curve, 1.0)
    } else if first.edge_index == 0 && second.edge_index + 1 == count {
        curve_point(first.curve, 0.0)
    } else if second.edge_index == 0 && first.edge_index + 1 == count {
        curve_point(second.curve, 0.0)
    } else {
        return false;
    };
    distance(expected, point_m) <= tolerance_m
}

fn classify_nested_loops(
    analysis: &mut SketchProfileAnalysis,
    geometry_by_id: &HashMap<Uuid, &SketchGeometry>,
    tolerance_m: f64,
) -> Result<(), SketchProfileError> {
    let mut containment_steps = 0_usize;
    let mut samples = vec![None; analysis.loops.len()];
    for (loop_index, profile_loop) in analysis.loops.iter().enumerate() {
        samples[loop_index] = loop_interior_sample(
            profile_loop,
            geometry_by_id,
            tolerance_m,
            &mut containment_steps,
        )?;
        if samples[loop_index].is_none() {
            analysis
                .diagnostics
                .push(SketchProfileDiagnostic::UnclassifiableLoop { loop_index });
        }
    }

    let areas: Vec<f64> = analysis
        .loops
        .iter()
        .map(|profile_loop| profile_loop.signed_area_m2.abs())
        .collect();
    let mut parents = vec![None; analysis.loops.len()];

    for child_index in 0..analysis.loops.len() {
        let Some(sample) = samples[child_index] else {
            continue;
        };
        let mut best_parent: Option<(usize, f64)> = None;
        for candidate_index in 0..analysis.loops.len() {
            containment_steps = containment_steps.saturating_add(1);
            if containment_steps > MAX_PROFILE_CONTAINMENT_STEPS {
                return Err(SketchProfileError::ContainmentBudgetExceeded {
                    limit: MAX_PROFILE_CONTAINMENT_STEPS,
                });
            }
            if candidate_index == child_index
                || areas[candidate_index] <= areas[child_index] + tolerance_m * tolerance_m
            {
                continue;
            }
            let Some(candidate_curves) =
                loop_curves(&analysis.loops[candidate_index], geometry_by_id)
            else {
                continue;
            };
            if point_in_loop(
                sample,
                &candidate_curves,
                tolerance_m,
                &mut containment_steps,
            )? && best_parent.is_none_or(|(_, best_area)| areas[candidate_index] < best_area)
            {
                best_parent = Some((candidate_index, areas[candidate_index]));
            }
        }
        parents[child_index] = best_parent.map(|(index, _)| index);
    }

    // Resolve parent depths once and reuse them for every descendant. Parent
    // areas strictly increase, so this chain walk cannot contain a cycle.
    let mut resolved_depths = vec![None; analysis.loops.len()];
    for start_index in 0..analysis.loops.len() {
        let mut path = Vec::new();
        let mut current = Some(start_index);
        let mut base_depth = 0_usize;

        while let Some(loop_index) = current {
            if let Some(depth) = resolved_depths[loop_index] {
                base_depth = depth;
                break;
            }
            path.push(loop_index);
            current = parents[loop_index];
        }

        for loop_index in path.into_iter().rev() {
            base_depth = if parents[loop_index].is_some() {
                base_depth.saturating_add(1)
            } else {
                0
            };
            resolved_depths[loop_index] = Some(base_depth);
        }
    }

    for loop_index in 0..analysis.loops.len() {
        let depth = resolved_depths[loop_index].unwrap_or(0);
        let profile_loop = &mut analysis.loops[loop_index];
        profile_loop.parent_loop_index = parents[loop_index];
        profile_loop.nesting_depth = depth;
        profile_loop.role = if samples[loop_index].is_none() {
            ProfileLoopRole::Unclassified
        } else if depth == 0 {
            ProfileLoopRole::OuterBoundary
        } else if depth % 2 == 1 {
            ProfileLoopRole::Hole
        } else {
            ProfileLoopRole::Island
        };
    }
    Ok(())
}

fn loop_curves(
    profile_loop: &SketchProfileLoop,
    geometry_by_id: &HashMap<Uuid, &SketchGeometry>,
) -> Option<Vec<BoundaryCurve>> {
    profile_loop
        .edges
        .iter()
        .map(|edge| {
            geometry_by_id
                .get(&edge.entity_id)
                .map(|geometry| boundary_curve_from_geometry(geometry, edge.reversed))
        })
        .collect()
}

fn loop_interior_sample(
    profile_loop: &SketchProfileLoop,
    geometry_by_id: &HashMap<Uuid, &SketchGeometry>,
    tolerance_m: f64,
    containment_steps: &mut usize,
) -> Result<Option<[f64; 2]>, SketchProfileError> {
    let Some(curves) = loop_curves(profile_loop, geometry_by_id) else {
        return Ok(None);
    };
    if curves.is_empty() {
        return Ok(None);
    }
    if curves.len() == 1
        && let BoundaryCurve::Arc {
            center_m,
            sweep_angle_rad,
            ..
        } = curves[0]
        && sweep_angle_rad.abs() >= std::f64::consts::TAU - TOPOLOGY_ANGLE_EPSILON
    {
        return Ok(Some(center_m));
    }

    let mut bounds = CurveBounds {
        minimum_m: [f64::INFINITY; 2],
        maximum_m: [f64::NEG_INFINITY; 2],
    };
    for curve in &curves {
        let curve_box = curve_bounds(*curve);
        bounds_include(&mut bounds, curve_box.minimum_m);
        bounds_include(&mut bounds, curve_box.maximum_m);
    }
    let diagonal = distance(bounds.minimum_m, bounds.maximum_m);
    if !diagonal.is_finite() || diagonal <= tolerance_m {
        return Ok(None);
    }

    let inward_sign = if profile_loop.signed_area_m2 >= 0.0 {
        1.0
    } else {
        -1.0
    };
    for &curve in &curves {
        let point = curve_point(curve, 0.5);
        let tangent = curve_tangent(curve, 0.5);
        let tangent_length = tangent[0].hypot(tangent[1]);
        if tangent_length <= tolerance_m {
            continue;
        }
        let left_normal = [-tangent[1] / tangent_length, tangent[0] / tangent_length];
        let inward = [left_normal[0] * inward_sign, left_normal[1] * inward_sign];
        let initial_offset = (curve_length(curve) * 0.01)
            .min(diagonal * 1.0e-3)
            .max(tolerance_m * 4.0);

        for shrink in 0..10 {
            let offset = initial_offset * 0.25_f64.powi(shrink);
            if offset <= tolerance_m * 1.01 {
                break;
            }
            let candidate = [point[0] + inward[0] * offset, point[1] + inward[1] * offset];
            if point_in_loop(candidate, &curves, tolerance_m * 0.25, containment_steps)? {
                return Ok(Some(candidate));
            }
        }
    }

    let center = [
        (bounds.minimum_m[0] + bounds.maximum_m[0]) * 0.5,
        (bounds.minimum_m[1] + bounds.maximum_m[1]) * 0.5,
    ];
    if point_in_loop(center, &curves, tolerance_m, containment_steps)? {
        Ok(Some(center))
    } else {
        Ok(None)
    }
}

fn point_in_loop(
    point_m: [f64; 2],
    curves: &[BoundaryCurve],
    tolerance_m: f64,
    containment_steps: &mut usize,
) -> Result<bool, SketchProfileError> {
    *containment_steps = containment_steps.saturating_add(curves.len());
    if *containment_steps > MAX_PROFILE_CONTAINMENT_STEPS {
        return Err(SketchProfileError::ContainmentBudgetExceeded {
            limit: MAX_PROFILE_CONTAINMENT_STEPS,
        });
    }

    let mut winding_number = 0_i32;
    for curve in curves {
        match *curve {
            BoundaryCurve::Line { start_m, end_m } => {
                let upward = start_m[1] <= point_m[1] && end_m[1] > point_m[1];
                let downward = end_m[1] <= point_m[1] && start_m[1] > point_m[1];
                if upward || downward {
                    let x_intersection = start_m[0]
                        + (point_m[1] - start_m[1]) * (end_m[0] - start_m[0])
                            / (end_m[1] - start_m[1]);
                    if x_intersection > point_m[0] + tolerance_m {
                        winding_number += if upward { 1 } else { -1 };
                    }
                }
            }
            BoundaryCurve::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let normalized_y = (point_m[1] - center_m[1]) / radius_m;
                if normalized_y < -1.0 || normalized_y > 1.0 {
                    continue;
                }
                let principal = normalized_y.clamp(-1.0, 1.0).asin();
                for angle in [principal, std::f64::consts::PI - principal] {
                    let Some(parameter) =
                        arc_parameter_for_angle(start_angle_rad, sweep_angle_rad, angle)
                    else {
                        continue;
                    };
                    let actual_angle = start_angle_rad + sweep_angle_rad * parameter;
                    let derivative_y = radius_m * actual_angle.cos() * sweep_angle_rad;
                    if derivative_y.abs() <= tolerance_m * 1.0e-3 {
                        continue;
                    }

                    // Match the half-open segment rule: include a low endpoint
                    // and exclude a high endpoint. A full-turn arc is a single
                    // closed edge, so its coincident start/end is counted once.
                    let full_turn = (sweep_angle_rad.abs() - std::f64::consts::TAU).abs()
                        <= TOPOLOGY_ANGLE_EPSILON;
                    if !full_turn {
                        let at_start = parameter <= TOPOLOGY_ANGLE_EPSILON;
                        let at_end = parameter >= 1.0 - TOPOLOGY_ANGLE_EPSILON;
                        if (at_start && derivative_y < 0.0) || (at_end && derivative_y > 0.0) {
                            continue;
                        }
                    }
                    let x_intersection = center_m[0] + radius_m * actual_angle.cos();
                    if x_intersection > point_m[0] + tolerance_m {
                        winding_number += if derivative_y > 0.0 { 1 } else { -1 };
                    }
                }
            }
        }
    }
    Ok(winding_number != 0)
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
    fn star_polygon_reports_analytic_self_intersections() {
        let mut sketch = Sketch::new("Self-intersecting star", None);
        let points: Vec<[f64; 2]> = (0..5)
            .map(|index| {
                let angle =
                    -std::f64::consts::FRAC_PI_2 + index as f64 * std::f64::consts::TAU / 5.0;
                [angle.cos(), angle.sin()]
            })
            .collect();
        for index in 0..5 {
            let start = (index * 2) % 5;
            let end = ((index + 1) * 2) % 5;
            sketch.entities.push(line(points[start], points[end]));
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_valid_region_topology());
        assert!(result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::SelfIntersection {
                kind: ProfileIntersectionKind::Crossing,
                ..
            }
        )));
        assert!(
            result
                .loops
                .iter()
                .all(|profile_loop| { profile_loop.role == ProfileLoopRole::Unclassified })
        );
    }

    #[test]
    fn nested_rectangles_classify_outer_boundary_and_hole() {
        let mut sketch = Sketch::new("Outer and hole", None);
        for (minimum, maximum) in [([0.0, 0.0], [10.0, 10.0]), ([2.0, 2.0], [8.0, 8.0])] {
            let points = [
                minimum,
                [maximum[0], minimum[1]],
                maximum,
                [minimum[0], maximum[1]],
            ];
            for index in 0..4 {
                sketch
                    .entities
                    .push(line(points[index], points[(index + 1) % 4]));
            }
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_valid_region_topology());
        assert_eq!(result.hole_count(), 1);
        let outer = result
            .loops
            .iter()
            .find(|profile_loop| (profile_loop.signed_area_m2.abs() - 100.0).abs() < 1.0e-8)
            .unwrap();
        let hole = result
            .loops
            .iter()
            .find(|profile_loop| (profile_loop.signed_area_m2.abs() - 36.0).abs() < 1.0e-8)
            .unwrap();
        assert_eq!(outer.role, ProfileLoopRole::OuterBoundary);
        assert_eq!(outer.nesting_depth, 0);
        assert_eq!(hole.role, ProfileLoopRole::Hole);
        assert_eq!(hole.nesting_depth, 1);
        assert_eq!(
            hole.parent_loop_index,
            result
                .loops
                .iter()
                .position(|item| std::ptr::eq(item, outer))
        );
    }

    #[test]
    fn three_nested_circles_classify_outer_hole_and_island() {
        let mut sketch = Sketch::new("Nested circles", None);
        for radius_m in [3.0, 2.0, 1.0] {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m: [0.0, 0.0],
                    radius_m,
                }));
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_valid_region_topology());
        assert_eq!(result.hole_count(), 1);
        let role_for_radius = |radius: f64| {
            result
                .loops
                .iter()
                .find(|profile_loop| {
                    (profile_loop.signed_area_m2.abs() - std::f64::consts::PI * radius * radius)
                        .abs()
                        < 1.0e-8
                })
                .map(|profile_loop| (profile_loop.role, profile_loop.nesting_depth))
                .unwrap()
        };
        assert_eq!(role_for_radius(3.0), (ProfileLoopRole::OuterBoundary, 0));
        assert_eq!(role_for_radius(2.0), (ProfileLoopRole::Hole, 1));
        assert_eq!(role_for_radius(1.0), (ProfileLoopRole::Island, 2));
    }

    #[test]
    fn overlapping_closed_loops_report_loop_intersection() {
        let mut sketch = Sketch::new("Overlapping rectangles", None);
        for (minimum, maximum) in [([0.0, 0.0], [2.0, 2.0]), ([1.0, 1.0], [3.0, 3.0])] {
            let points = [
                minimum,
                [maximum[0], minimum[1]],
                maximum,
                [minimum[0], maximum[1]],
            ];
            for index in 0..4 {
                sketch
                    .entities
                    .push(line(points[index], points[(index + 1) % 4]));
            }
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_valid_region_topology());
        assert!(result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::LoopIntersection {
                kind: ProfileIntersectionKind::Crossing,
                ..
            }
        )));
    }

    #[test]
    fn tangent_circles_are_not_misclassified_as_disjoint_regions() {
        let mut sketch = Sketch::new("Tangent circles", None);
        for center_m in [[0.0, 0.0], [2.0, 0.0]] {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m,
                    radius_m: 1.0,
                }));
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(!result.has_valid_region_topology());
        assert!(result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::LoopIntersection {
                kind: ProfileIntersectionKind::Tangent,
                ..
            }
        )));
    }

    #[test]
    fn coincident_circles_report_overlapping_boundaries() {
        let mut sketch = Sketch::new("Coincident circles", None);
        for _ in 0..2 {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m: [0.0, 0.0],
                    radius_m: 1.0,
                }));
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::LoopIntersection {
                kind: ProfileIntersectionKind::Overlap,
                ..
            }
        )));
    }

    #[test]
    fn line_arc_and_arc_arc_crossings_are_reported() {
        let mut line_arc_sketch = Sketch::new("Line and circle crossing", None);
        let points = [[-1.0, -0.5], [1.0, -0.5], [1.0, 0.5], [-1.0, 0.5]];
        for index in 0..4 {
            line_arc_sketch
                .entities
                .push(line(points[index], points[(index + 1) % 4]));
        }
        line_arc_sketch
            .entities
            .push(SketchEntity::new(SketchGeometry::Circle {
                center_m: [0.0, 0.0],
                radius_m: 1.0,
            }));
        let line_arc_result =
            analyze_sketch_profiles(&line_arc_sketch, SketchProfileTolerance::default()).unwrap();
        assert!(
            line_arc_result
                .diagnostics
                .iter()
                .any(|diagnostic| matches!(
                    diagnostic,
                    SketchProfileDiagnostic::LoopIntersection {
                        kind: ProfileIntersectionKind::Crossing,
                        ..
                    }
                ))
        );

        let mut arc_arc_sketch = Sketch::new("Crossing circles", None);
        for center_m in [[0.0, 0.0], [1.0, 0.0]] {
            arc_arc_sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m,
                    radius_m: 1.0,
                }));
        }
        let arc_arc_result =
            analyze_sketch_profiles(&arc_arc_sketch, SketchProfileTolerance::default()).unwrap();
        assert!(arc_arc_result.diagnostics.iter().any(|diagnostic| matches!(
            diagnostic,
            SketchProfileDiagnostic::LoopIntersection {
                kind: ProfileIntersectionKind::Crossing,
                ..
            }
        )));
    }

    #[test]
    fn disjoint_loops_are_both_outer_boundaries() {
        let mut sketch = Sketch::new("Separate circles", None);
        for center_m in [[0.0, 0.0], [4.0, 0.0]] {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m,
                    radius_m: 1.0,
                }));
        }

        let result = analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()).unwrap();
        assert!(result.has_valid_region_topology());
        assert!(result.loops.iter().all(|profile_loop| {
            profile_loop.role == ProfileLoopRole::OuterBoundary
                && profile_loop.parent_loop_index.is_none()
                && profile_loop.nesting_depth == 0
        }));
    }

    #[test]
    fn intersection_sweep_comparison_budget_is_enforced() {
        let mut sketch = Sketch::new("Disjoint vertically stacked circles", None);
        for index in 0..1_002 {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m: [0.0, index as f64 * 3.0],
                    radius_m: 1.0,
                }));
        }

        assert_eq!(
            analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()),
            Err(SketchProfileError::IntersectionBudgetExceeded {
                limit: MAX_PROFILE_INTERSECTION_TESTS,
            })
        );
    }

    #[test]
    fn nested_loop_parent_candidate_budget_is_enforced() {
        let mut sketch = Sketch::new("Many separated circles", None);
        for index in 0..2_500 {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::Circle {
                    center_m: [index as f64 * 3.0, 0.0],
                    radius_m: 1.0,
                }));
        }

        assert_eq!(
            analyze_sketch_profiles(&sketch, SketchProfileTolerance::default()),
            Err(SketchProfileError::ContainmentBudgetExceeded {
                limit: MAX_PROFILE_CONTAINMENT_STEPS,
            })
        );
    }

    #[test]
    fn containment_query_stops_at_its_work_budget() {
        let mut steps = MAX_PROFILE_CONTAINMENT_STEPS;
        let curves = [BoundaryCurve::Line {
            start_m: [0.0, 0.0],
            end_m: [1.0, 0.0],
        }];

        assert_eq!(
            point_in_loop(
                [0.5, 0.5],
                &curves,
                SketchProfileTolerance::default().linear_m,
                &mut steps,
            ),
            Err(SketchProfileError::ContainmentBudgetExceeded {
                limit: MAX_PROFILE_CONTAINMENT_STEPS,
            })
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
