//! Renderer-independent geometric snapping services for engineering tools.
//!
//! Geometry adapters (CAD kernels, imported meshes, sketch solvers, and the
//! viewport) can provide world-space triangles to this query. When authoritative
//! B-rep topology is available, an adapter should provide those entities rather
//! than treating tessellation edges as persistent CAD edges.

use uuid::Uuid;

const DEFAULT_EDGE_CAP: usize = 512;

/// Geometric feature selected by a snapping query.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SnapFeatureKind {
    /// A mesh or topological vertex.
    Vertex,
    /// An intersection between two non-parallel edges.
    Intersection,
    /// The closest point on an edge segment.
    Edge,
    /// The midpoint of an edge segment.
    EdgeMidpoint,
    /// The centroid of a triangle.
    FaceCenter,
}

impl SnapFeatureKind {
    /// Stable tie-break priority after geometric distance.
    #[must_use]
    pub const fn priority(self) -> u8 {
        match self {
            Self::Vertex => 0,
            Self::Intersection => 1,
            Self::Edge => 2,
            Self::EdgeMidpoint => 3,
            Self::FaceCenter => 4,
        }
    }

    /// Human-readable description suitable for selection and status UI.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Vertex => "Mesh vertex",
            Self::Intersection => "Edge intersection",
            Self::Edge => "Mesh edge",
            Self::EdgeMidpoint => "Edge midpoint",
            Self::FaceCenter => "Triangle center",
        }
    }
}

/// Independently enables or disables candidate feature classes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SnapFeatureMask {
    /// Include vertices.
    pub vertices: bool,
    /// Include closest points on edges.
    pub edges: bool,
    /// Include edge-edge intersections.
    pub intersections: bool,
    /// Include edge midpoints.
    pub edge_midpoints: bool,
    /// Include triangle centroids.
    pub face_centers: bool,
}

impl Default for SnapFeatureMask {
    fn default() -> Self {
        Self {
            vertices: true,
            edges: true,
            intersections: true,
            edge_midpoints: true,
            face_centers: true,
        }
    }
}

impl SnapFeatureMask {
    /// Return true when no candidate feature class is enabled.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        !self.vertices
            && !self.edges
            && !self.intersections
            && !self.edge_midpoints
            && !self.face_centers
    }

    fn includes(self, kind: SnapFeatureKind) -> bool {
        match kind {
            SnapFeatureKind::Vertex => self.vertices,
            SnapFeatureKind::Intersection => self.intersections,
            SnapFeatureKind::Edge => self.edges,
            SnapFeatureKind::EdgeMidpoint => self.edge_midpoints,
            SnapFeatureKind::FaceCenter => self.face_centers,
        }
    }
}

/// Tolerance, display scale, feature filters, and resource limits for a query.
#[derive(Clone, Copy, Debug)]
pub struct SnapQuerySettings {
    /// Maximum perpendicular distance from the ray, measured in screen pixels.
    pub tolerance_pixels: f64,
    /// Screen pixels represented by one world-space unit.
    pub pixels_per_world_unit: f64,
    /// Candidate feature classes to consider.
    pub features: SnapFeatureMask,
    /// Bounds memory and pairwise intersection work for dense geometry.
    pub max_edges: usize,
}

impl Default for SnapQuerySettings {
    fn default() -> Self {
        Self {
            tolerance_pixels: 10.0,
            pixels_per_world_unit: 1.0,
            features: SnapFeatureMask::default(),
            max_edges: DEFAULT_EDGE_CAP,
        }
    }
}

/// A triangle expressed in world coordinates and associated with a component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnapTriangle {
    /// Owning component identifier.
    pub component_id: Uuid,
    /// Triangle vertices in world-space units.
    pub points: [[f64; 3]; 3],
}

/// The selected world-space snap candidate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnapCandidate {
    /// Component that supplied the candidate.
    pub component_id: Uuid,
    /// Candidate position in world coordinates.
    pub point: [f64; 3],
    /// Perpendicular distance from the query ray in screen pixels.
    pub distance_pixels: f64,
    /// Feature class represented by this candidate.
    pub kind: SnapFeatureKind,
}

impl SnapCandidate {
    /// Returns whether this candidate should precede another under the
    /// application-wide deterministic ranking policy.
    #[must_use]
    pub fn ranks_before(self, other: Self) -> bool {
        self.distance_pixels
            .total_cmp(&other.distance_pixels)
            .then_with(|| self.kind.priority().cmp(&other.kind.priority()))
            .then_with(|| self.component_id.cmp(&other.component_id))
            .is_lt()
    }
}

#[derive(Clone, Copy)]
struct Edge {
    component_id: Uuid,
    start: [f64; 3],
    end: [f64; 3],
}

/// Find the best snap candidate for a world-space ray.
///
/// The ray direction is normalized internally. Candidate distances are
/// perpendicular to the forward ray; candidates behind its origin are
/// rejected. Callers should cull input geometry to the relevant visible region
/// and use a spatial index for large models.
pub fn query_geometry_snap(
    triangles: &[SnapTriangle],
    ray_origin: [f64; 3],
    ray_direction: [f64; 3],
    settings: SnapQuerySettings,
) -> Option<SnapCandidate> {
    if settings.features.is_empty()
        || ray_origin
            .iter()
            .chain(ray_direction.iter())
            .any(|value| !value.is_finite())
        || !settings.tolerance_pixels.is_finite()
        || settings.tolerance_pixels <= 0.0
        || !settings.pixels_per_world_unit.is_finite()
        || settings.pixels_per_world_unit <= 0.0
    {
        return None;
    }

    let direction_length = dot(ray_direction, ray_direction).sqrt();
    if !direction_length.is_finite() || direction_length <= f64::MIN_POSITIVE {
        return None;
    }
    let direction = scale(ray_direction, 1.0 / direction_length);
    let mut best = None;
    let mut edges = Vec::with_capacity(settings.max_edges.min(DEFAULT_EDGE_CAP));

    for triangle in triangles {
        if triangle
            .points
            .iter()
            .flatten()
            .any(|value| !value.is_finite())
        {
            continue;
        }

        let world = triangle.points;
        if settings.features.vertices {
            for point in world {
                update_best(
                    &mut best,
                    triangle.component_id,
                    point,
                    point_ray_distance(point, ray_origin, direction),
                    SnapFeatureKind::Vertex,
                    settings,
                );
            }
        }

        for (start, end) in [
            (world[0], world[1]),
            (world[1], world[2]),
            (world[2], world[0]),
        ] {
            let (point, distance_world) = closest_segment_to_ray(start, end, ray_origin, direction);

            if settings.features.edges {
                update_best(
                    &mut best,
                    triangle.component_id,
                    point,
                    distance_world,
                    SnapFeatureKind::Edge,
                    settings,
                );
            }

            if settings.features.edge_midpoints {
                let midpoint = scale(add(start, end), 0.5);
                update_best(
                    &mut best,
                    triangle.component_id,
                    midpoint,
                    point_ray_distance(midpoint, ray_origin, direction),
                    SnapFeatureKind::EdgeMidpoint,
                    settings,
                );
            }

            if settings.features.intersections
                && edges.len() < settings.max_edges.min(DEFAULT_EDGE_CAP)
                && distance_world * settings.pixels_per_world_unit <= settings.tolerance_pixels
            {
                edges.push(Edge {
                    component_id: triangle.component_id,
                    start,
                    end,
                });
            }
        }

        if settings.features.face_centers {
            let center = scale(add(add(world[0], world[1]), world[2]), 1.0 / 3.0);
            update_best(
                &mut best,
                triangle.component_id,
                center,
                point_ray_distance(center, ray_origin, direction),
                SnapFeatureKind::FaceCenter,
                settings,
            );
        }
    }

    if settings.features.intersections {
        let world_tolerance = 0.5 / settings.pixels_per_world_unit;
        for i in 0..edges.len() {
            for j in (i + 1)..edges.len() {
                let a = edges[i];
                let b = edges[j];
                if parallel_edges(a, b) || shared_endpoint(a, b) {
                    continue;
                }

                let (point_a, point_b) =
                    closest_points_between_segments(a.start, a.end, b.start, b.end);
                if distance(point_a, point_b) > world_tolerance {
                    continue;
                }

                let point = scale(add(point_a, point_b), 0.5);
                update_best(
                    &mut best,
                    a.component_id,
                    point,
                    point_ray_distance(point, ray_origin, direction),
                    SnapFeatureKind::Intersection,
                    settings,
                );
            }
        }
    }

    best
}

fn update_best(
    best: &mut Option<SnapCandidate>,
    component_id: Uuid,
    point: [f64; 3],
    distance_world: f64,
    kind: SnapFeatureKind,
    settings: SnapQuerySettings,
) {
    let distance_pixels = distance_world * settings.pixels_per_world_unit;
    if !settings.features.includes(kind)
        || !distance_pixels.is_finite()
        || distance_pixels > settings.tolerance_pixels
        || point.iter().any(|value| !value.is_finite())
    {
        return;
    }

    let candidate = SnapCandidate {
        component_id,
        point,
        distance_pixels,
        kind,
    };
    let replace = best.is_none_or(|current: SnapCandidate| candidate.ranks_before(current));
    if replace {
        *best = Some(candidate);
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: [f64; 3], factor: f64) -> [f64; 3] {
    [a[0] * factor, a[1] * factor, a[2] * factor]
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    dot(sub(a, b), sub(a, b)).sqrt()
}

fn point_ray_distance(point: [f64; 3], origin: [f64; 3], direction: [f64; 3]) -> f64 {
    let offset = sub(point, origin);
    let depth = dot(offset, direction);
    if depth < 0.0 {
        return f64::INFINITY;
    }
    distance(point, add(origin, scale(direction, depth)))
}

fn closest_segment_to_ray(
    start: [f64; 3],
    end: [f64; 3],
    origin: [f64; 3],
    direction: [f64; 3],
) -> ([f64; 3], f64) {
    let edge = sub(end, start);
    let offset = sub(start, origin);
    let projected_edge = sub(edge, scale(direction, dot(edge, direction)));
    let projected_offset = sub(offset, scale(direction, dot(offset, direction)));
    let denominator = dot(projected_edge, projected_edge);
    let t = if denominator > f64::MIN_POSITIVE {
        (-dot(projected_offset, projected_edge) / denominator).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let point = add(start, scale(edge, t));
    (point, point_ray_distance(point, origin, direction))
}

fn closest_points_between_segments(
    p1: [f64; 3],
    q1: [f64; 3],
    p2: [f64; 3],
    q2: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let d1 = sub(q1, p1);
    let d2 = sub(q2, p2);
    let r = sub(p1, p2);
    let a = dot(d1, d1);
    let e = dot(d2, d2);
    let f = dot(d2, r);
    let (mut s, mut t);

    if a <= f64::EPSILON && e <= f64::EPSILON {
        return (p1, p2);
    }
    if a <= f64::EPSILON {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = dot(d1, r);
        if e <= f64::EPSILON {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = dot(d1, d2);
            let denominator = a * e - b * b;
            s = if denominator.abs() > f64::EPSILON {
                ((b * f - c * e) / denominator).clamp(0.0, 1.0)
            } else {
                0.0
            };
            t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
        }
    }

    (add(p1, scale(d1, s)), add(p2, scale(d2, t)))
}

fn parallel_edges(a: Edge, b: Edge) -> bool {
    let da = sub(a.end, a.start);
    let db = sub(b.end, b.start);
    let cross = [
        da[1] * db[2] - da[2] * db[1],
        da[2] * db[0] - da[0] * db[2],
        da[0] * db[1] - da[1] * db[0],
    ];
    dot(cross, cross) <= dot(da, da) * dot(db, db) * 1.0e-16
}

fn shared_endpoint(a: Edge, b: Edge) -> bool {
    [a.start, a.end]
        .iter()
        .any(|p| [b.start, b.end].iter().any(|q| distance(*p, *q) <= 1.0e-9))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn triangle(points: [[f64; 3]; 3]) -> SnapTriangle {
        SnapTriangle {
            component_id: Uuid::from_u128(7),
            points,
        }
    }

    #[test]
    fn query_selects_nearest_vertex_and_normalizes_ray() {
        let mesh = [triangle([
            [0.0, 0.0, 4.0],
            [1.0, 0.0, 4.0],
            [0.0, 1.0, 4.0],
        ])];
        let candidate = query_geometry_snap(
            &mesh,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 2.0],
            SnapQuerySettings::default(),
        )
        .unwrap();

        assert_eq!(candidate.kind, SnapFeatureKind::Vertex);
        assert_eq!(candidate.point, [0.0, 0.0, 4.0]);
    }

    #[test]
    fn feature_mask_can_disable_vertices_and_faces() {
        let mesh = [triangle([
            [0.0, 0.0, 4.0],
            [1.0, 0.0, 4.0],
            [0.0, 1.0, 4.0],
        ])];
        let settings = SnapQuerySettings {
            features: SnapFeatureMask {
                vertices: false,
                edges: true,
                intersections: false,
                edge_midpoints: false,
                face_centers: false,
            },
            ..SnapQuerySettings::default()
        };
        let candidate =
            query_geometry_snap(&mesh, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], settings).unwrap();

        assert_eq!(candidate.kind, SnapFeatureKind::Edge);
    }

    #[test]
    fn empty_feature_mask_skips_geometry_query() {
        let mask = SnapFeatureMask {
            vertices: false,
            edges: false,
            intersections: false,
            edge_midpoints: false,
            face_centers: false,
        };
        assert!(mask.is_empty());
        assert!(!SnapFeatureMask::default().is_empty());

        let mesh = [triangle([
            [0.0, 0.0, 4.0],
            [1.0, 0.0, 4.0],
            [0.0, 1.0, 4.0],
        ])];
        let settings = SnapQuerySettings {
            features: mask,
            ..SnapQuerySettings::default()
        };
        assert!(query_geometry_snap(&mesh, [0.0; 3], [0.0, 0.0, 1.0], settings).is_none());
    }

    #[test]
    fn query_does_not_snap_to_geometry_behind_the_ray_origin() {
        let mesh = [triangle([
            [0.0, 0.0, -2.0],
            [1.0, 0.0, -2.0],
            [0.0, 1.0, -2.0],
        ])];
        let settings = SnapQuerySettings {
            features: SnapFeatureMask {
                vertices: true,
                edges: false,
                intersections: false,
                edge_midpoints: false,
                face_centers: false,
            },
            ..SnapQuerySettings::default()
        };

        assert!(query_geometry_snap(&mesh, [0.0; 3], [0.0, 0.0, 1.0], settings).is_none());
    }

    #[test]
    fn candidate_ranking_uses_distance_then_feature_priority_then_component_id() {
        let nearest = SnapCandidate {
            component_id: Uuid::from_u128(9),
            point: [0.0; 3],
            distance_pixels: 2.0,
            kind: SnapFeatureKind::Edge,
        };
        let same_distance_vertex = SnapCandidate {
            kind: SnapFeatureKind::Vertex,
            ..nearest
        };
        let same_feature_lower_id = SnapCandidate {
            component_id: Uuid::from_u128(3),
            ..same_distance_vertex
        };

        assert!(same_distance_vertex.ranks_before(nearest));
        assert!(same_feature_lower_id.ranks_before(same_distance_vertex));
        assert!(!nearest.ranks_before(same_distance_vertex));
    }

    #[test]
    fn query_rejects_invalid_ray_and_tolerance() {
        let mesh = [triangle([
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [0.0, 1.0, 1.0],
        ])];
        assert!(
            query_geometry_snap(&mesh, [0.0; 3], [0.0; 3], SnapQuerySettings::default()).is_none()
        );
        assert!(
            query_geometry_snap(
                &mesh,
                [0.0; 3],
                [0.0, 0.0, 1.0],
                SnapQuerySettings {
                    tolerance_pixels: f64::NAN,
                    ..SnapQuerySettings::default()
                }
            )
            .is_none()
        );
    }

    #[test]
    fn query_enforces_intersection_edge_budget() {
        let mesh = [
            triangle([[-1.0, 0.0, 3.0], [1.0, 0.0, 3.0], [0.0, 1.0, 3.0]]),
            triangle([[0.0, -1.0, 3.0], [0.0, 1.0, 3.0], [1.0, 0.0, 3.0]]),
        ];
        let settings = SnapQuerySettings {
            max_edges: 0,
            features: SnapFeatureMask {
                vertices: false,
                edges: false,
                intersections: true,
                edge_midpoints: false,
                face_centers: false,
            },
            ..SnapQuerySettings::default()
        };

        assert!(query_geometry_snap(&mesh, [0.0; 3], [0.0, 0.0, 1.0], settings).is_none());
    }
}
