//! Truck adapter for MechaLab's backend-neutral geometry API.
//!
//! Native Truck topology is confined to the worker that owns this adapter.
//! Persistent shape payloads use Truck's serde-backed compressed-solid form;
//! display meshes are generated separately through Truck's tessellator.

use mecha_geometry::{
    BackendId, BackendShape, BooleanOperation, ExtrudeRequest, GeometryKernel, KernelCapability,
    KernelDescriptor, KernelError, PlaneFrame3, SerializedShape, ShapeValidation,
    TessellationOptions, TriangleMesh,
};
use truck_meshalgo::tessellation::{MeshableShape, MeshedShape};
use truck_modeling::{Face, Point3, Solid, Vector3, Vertex, Wire, builder};

const TRUCK_BACKEND_ID: &str = "truck";
const TRUCK_SHAPE_FORMAT: &str = "truck-solid-json-v1";
#[cfg(feature = "boolean-ops")]
const TRUCK_BACKEND_VERSION: &str =
    "truck-modeling/0.6.0;truck-shapeops/0.4.0;truck-meshalgo/0.4.0";
#[cfg(not(feature = "boolean-ops"))]
const TRUCK_BACKEND_VERSION: &str = "truck-modeling/0.6.0;truck-meshalgo/0.4.0";
#[cfg(feature = "boolean-ops")]
const TRUCK_BOOLEAN_TOLERANCE_M: f64 = 1.0e-6;

type TruckSolid = Solid;

// Truck 0.6 cannot check surface inclusion for IntersectionCurve. Two
// transverse planes intersect in an exact line. Use the absolute endpoints
// so both orientations of the shared topological edge agree.
fn resolve_intersections(solid: &TruckSolid) -> Result<(), KernelError> {
    use truck_modeling::{Curve, InnerSpace, Line, Surface};

    for edge in solid.edge_iter() {
        let Curve::IntersectionCurve(curve) = edge.curve() else {
            continue;
        };
        let surfaces = (curve.surface0(), curve.surface1());
        let (Surface::Plane(a), Surface::Plane(b)) = surfaces else {
            return Err(KernelError::BackendFailure(
                "Truck cannot validate non-planar intersection curves".to_owned(),
            ));
        };
        let direction = a.normal().cross(b.normal());
        let start = edge.absolute_front().point();
        let end = edge.absolute_back().point();
        if !direction.magnitude2().is_finite()
            || direction.magnitude2() <= f64::EPSILON
            || start == end
        {
            return Err(KernelError::InvalidKernelResult);
        }
        edge.set_curve(Curve::Line(Line(start, end)));
    }
    Ok(())
}

/// Geometry kernel adapter backed by the existing upstream Truck crates.
///
/// The adapter is worker-confined because native Truck topology is deliberately
/// not forced to implement `Send` or `Sync`. Construct it inside the geometry
/// worker and pass only serialized shapes or neutral meshes across queues.
pub struct TruckKernel {
    backend_id: BackendId,
    descriptor: KernelDescriptor,
}

impl Default for TruckKernel {
    fn default() -> Self {
        Self::new()
    }
}

impl TruckKernel {
    #[must_use]
    pub fn new() -> Self {
        let backend_id = BackendId::new(TRUCK_BACKEND_ID)
            .expect("the built-in Truck backend ID is a valid identifier");
        let capabilities = vec![
            KernelCapability::BoundaryRepresentation,
            KernelCapability::AnalyticCurves,
            KernelCapability::Extrusion,
            KernelCapability::PlacedExtrusion,
            KernelCapability::ShapeValidation,
            KernelCapability::TopologyInspection,
            KernelCapability::Tessellation,
        ];
        #[cfg(feature = "boolean-ops")]
        let capabilities = {
            let mut capabilities = capabilities;
            capabilities.extend([
                KernelCapability::BooleanUnion,
                KernelCapability::BooleanIntersection,
                KernelCapability::BooleanDifference,
            ]);
            capabilities
        };
        let descriptor = KernelDescriptor {
            api_version: mecha_geometry::GEOMETRY_API_VERSION,
            backend_id: backend_id.clone(),
            display_name: "Truck Rust CAD Kernel".to_owned(),
            backend_version: TRUCK_BACKEND_VERSION.to_owned(),
            capabilities,
        };
        debug_assert!(descriptor.validate().is_ok());
        Self {
            backend_id,
            descriptor,
        }
    }

    fn truck_shape<'a>(&self, shape: &'a BackendShape) -> Result<&'a TruckSolid, KernelError> {
        shape.ensure_backend(&self.backend_id)?;
        shape.downcast_ref::<TruckSolid>().ok_or_else(|| {
            KernelError::BackendFailure("shape handle does not contain a Truck solid".to_owned())
        })
    }
}

/// Build a closed Truck wire from the backend-neutral analytic profile.
///
/// Circular arcs are divided into pieces no larger than 180 degrees so that
/// a full circle never becomes a degenerate edge with identical endpoints.
fn build_wire(
    profile: &mecha_geometry::ProfileLoop2d,
    tolerance_m: f64,
    counter_clockwise: bool,
    plane: &PlaneFrame3,
) -> Result<Wire, KernelError> {
    profile.validate(tolerance_m)?;
    let segments = &profile.segments;
    let start_vertices: Vec<Vertex> = segments
        .iter()
        .map(|segment| {
            let (start, _) = segment.endpoints();
            let point = plane.map_point(start);
            builder::vertex(Point3::new(point[0], point[1], point[2]))
        })
        .collect();

    let mut edges = Vec::new();
    for (index, segment) in segments.iter().enumerate() {
        let next_index = (index + 1) % segments.len();
        match segment {
            mecha_geometry::ProfileSegment2d::Line { .. } => {
                edges.push(builder::line(
                    &start_vertices[index],
                    &start_vertices[next_index],
                ));
            }
            mecha_geometry::ProfileSegment2d::CircularArc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let pieces = (sweep_angle_rad.abs() / std::f64::consts::PI)
                    .ceil()
                    .max(1.0) as usize;
                let mut current = start_vertices[index].clone();
                for piece in 0..pieces {
                    let fraction0 = piece as f64 / pieces as f64;
                    let fraction1 = (piece + 1) as f64 / pieces as f64;
                    let angle0 = start_angle_rad + sweep_angle_rad * fraction0;
                    let angle1 = start_angle_rad + sweep_angle_rad * fraction1;
                    let end = if piece + 1 == pieces {
                        start_vertices[next_index].clone()
                    } else {
                        let point = plane.map_point([
                            center_m[0] + radius_m * angle1.cos(),
                            center_m[1] + radius_m * angle1.sin(),
                        ]);
                        builder::vertex(Point3::new(point[0], point[1], point[2]))
                    };
                    let middle_angle = (angle0 + angle1) * 0.5;
                    let transit_point = plane.map_point([
                        center_m[0] + radius_m * middle_angle.cos(),
                        center_m[1] + radius_m * middle_angle.sin(),
                    ]);
                    let transit = Point3::new(transit_point[0], transit_point[1], transit_point[2]);
                    edges.push(builder::circle_arc(&current, &end, transit));
                    current = end;
                }
            }
        }
    }

    let mut wire = Wire::from_iter(edges);
    let area = signed_area(profile);
    if area.abs() <= tolerance_m * tolerance_m {
        return Err(KernelError::InvalidRequest(
            "profile loop has negligible signed area".to_owned(),
        ));
    }
    if (area > 0.0) != counter_clockwise {
        wire.invert();
    }
    Ok(wire)
}

fn signed_area(profile: &mecha_geometry::ProfileLoop2d) -> f64 {
    let twice_area = profile
        .segments
        .iter()
        .map(|segment| match segment {
            mecha_geometry::ProfileSegment2d::Line { start_m, end_m } => {
                start_m[0] * end_m[1] - end_m[0] * start_m[1]
            }
            mecha_geometry::ProfileSegment2d::CircularArc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let end_angle = start_angle_rad + sweep_angle_rad;
                radius_m * center_m[0] * (end_angle.sin() - start_angle_rad.sin())
                    - radius_m * center_m[1] * (end_angle.cos() - start_angle_rad.cos())
                    + radius_m * radius_m * sweep_angle_rad
            }
        })
        .sum::<f64>();
    twice_area * 0.5
}

impl GeometryKernel for TruckKernel {
    fn descriptor(&self) -> &KernelDescriptor {
        &self.descriptor
    }

    fn create_extrusion(&self, request: &ExtrudeRequest) -> Result<BackendShape, KernelError> {
        self.create_extrusion_on_plane(request, &PlaneFrame3::IDENTITY)
    }

    fn create_extrusion_on_plane(
        &self,
        request: &ExtrudeRequest,
        plane: &PlaneFrame3,
    ) -> Result<BackendShape, KernelError> {
        request.validate()?;
        plane.validate()?;
        let mut boundaries = Vec::with_capacity(1 + request.hole_boundaries.len());
        boundaries.push(build_wire(
            &request.outer_boundary,
            request.linear_tolerance_m,
            true,
            plane,
        )?);
        for hole in &request.hole_boundaries {
            boundaries.push(build_wire(hole, request.linear_tolerance_m, false, plane)?);
        }

        let face: Face = builder::try_attach_plane(&boundaries).map_err(|error| {
            KernelError::InvalidRequest(format!(
                "Truck could not construct a planar profile face: {error}"
            ))
        })?;
        let direction_unit = plane.map_direction(request.direction_unit);
        let direction = Vector3::new(
            direction_unit[0] * request.distance_m,
            direction_unit[1] * request.distance_m,
            direction_unit[2] * request.distance_m,
        );
        let swept: TruckSolid = builder::tsweep(&face, direction);
        let solid = TruckSolid::try_new(swept.into_boundaries()).map_err(|error| {
            KernelError::BackendFailure(format!(
                "Truck extrusion did not produce a closed manifold solid: {error}"
            ))
        })?;
        if !solid.is_geometric_consistent() {
            return Err(KernelError::BackendFailure(
                "Truck extrusion produced geometrically inconsistent topology".to_owned(),
            ));
        }
        Ok(BackendShape::new(self.backend_id.clone(), solid))
    }

    fn boolean_operation(
        &self,
        operation: BooleanOperation,
        left: &BackendShape,
        right: &BackendShape,
    ) -> Result<BackendShape, KernelError> {
        #[cfg(feature = "boolean-ops")]
        {
            let left = self.truck_shape(left)?;
            let right = self.truck_shape(right)?;
            let result = match operation {
                BooleanOperation::Union => {
                    truck_shapeops::or(left, right, TRUCK_BOOLEAN_TOLERANCE_M)
                }
                BooleanOperation::Intersection => {
                    truck_shapeops::and(left, right, TRUCK_BOOLEAN_TOLERANCE_M)
                }
                BooleanOperation::Difference => {
                    let mut complement = right.clone();
                    complement.not();
                    truck_shapeops::and(left, &complement, TRUCK_BOOLEAN_TOLERANCE_M)
                }
            }
            .ok_or_else(|| {
                KernelError::BackendFailure(
                    "Truck Boolean operation failed. The upstream algorithm currently requires \
                     transversal face intersections; tangent/coincident cases are not supported."
                        .to_owned(),
                )
            })?;
            let result = TruckSolid::try_new(result.into_boundaries()).map_err(|error| {
                KernelError::BackendFailure(format!(
                    "Truck Boolean operation returned a non-manifold result: {error}"
                ))
            })?;
            resolve_intersections(&result)?;
            if !result.is_geometric_consistent() {
                return Err(KernelError::InvalidKernelResult);
            }
            Ok(BackendShape::new(self.backend_id.clone(), result))
        }
        #[cfg(not(feature = "boolean-ops"))]
        {
            let _ = (left, right);
            let capability = match operation {
                BooleanOperation::Union => KernelCapability::BooleanUnion,
                BooleanOperation::Intersection => KernelCapability::BooleanIntersection,
                BooleanOperation::Difference => KernelCapability::BooleanDifference,
            };
            Err(KernelError::UnsupportedCapability(capability))
        }
    }

    fn validate_shape(&self, shape: &BackendShape) -> Result<ShapeValidation, KernelError> {
        let solid = self.truck_shape(shape)?;
        let topologically_valid = !solid.boundaries().is_empty()
            && TruckSolid::try_new(solid.boundaries().clone()).is_ok();
        let geometrically_consistent = topologically_valid && solid.is_geometric_consistent();
        Ok(ShapeValidation {
            is_valid: geometrically_consistent,
            solid_count: u32::from(geometrically_consistent),
            volume_m3: None,
            bounds: None,
            diagnostics: if geometrically_consistent {
                Vec::new()
            } else {
                vec![
                    "Truck solid failed closed-manifold or geometric-consistency validation."
                        .to_owned(),
                ]
            },
        })
    }

    fn inspect_topology(
        &self,
        shape: &BackendShape,
    ) -> Result<mecha_geometry::topology::TopologyCatalog, KernelError> {
        use mecha_geometry::topology::{
            CurveKind, MAX_FACE_PICK_TRIANGLES, SurfaceKind, TopologyCatalog, TopologyEdge,
            TopologyEdgeUse, TopologyFace, TopologyShell,
        };
        use truck_modeling::{Curve, InnerSpace, ParametricCurve, Surface};
        let solid = self.truck_shape(shape)?;
        let compressed = solid.compress();
        // Preserve the exact compressed shell/face ordering. Truck's
        // compressed tessellator copies each face's oriented wire indices,
        // then triangulates its trimmed surface (including interior wires).
        // A failed/budget-exceeded optional mesh never invalidates topology.
        let bounded = compressed
            .boundaries
            .iter()
            .map(|s| s.faces.len())
            .sum::<usize>()
            <= 4096
            && compressed
                .boundaries
                .iter()
                .map(|s| s.edges.len())
                .sum::<usize>()
                <= 8192;
        let meshed = if bounded {
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                compressed.triangulation(5.0e-4)
            }))
            .ok()
        } else {
            None
        };
        let mut triangle_budget = MAX_FACE_PICK_TRIANGLES;
        let index = |i: usize| u32::try_from(i).map_err(|_| KernelError::InvalidKernelResult);
        let mut shells = Vec::with_capacity(compressed.boundaries.len());
        // Fixed display sampling is independent of topology identities and
        // never a substitute for a kernel distance or curve-length query.
        let mut sample_budget = 250_000usize;
        for (shell_index, shell) in compressed.boundaries.into_iter().enumerate() {
            let meshed_shell = meshed
                .as_ref()
                .and_then(|m| m.boundaries.get(shell_index))
                .filter(|m| m.faces.len() == shell.faces.len());
            let vertices_m: Vec<[f64; 3]> = shell
                .vertices
                .into_iter()
                .map(|p| [p.x, p.y, p.z])
                .collect();
            let edges = shell
                .edges
                .into_iter()
                .map(|edge| {
                    let kind = match &edge.curve {
                        Curve::Line(_) => CurveKind::Line,
                        Curve::BSplineCurve(_) | Curve::NurbsCurve(_) => CurveKind::Spline,
                        Curve::IntersectionCurve(_) => CurveKind::Intersection,
                    };
                    let start = *vertices_m
                        .get(edge.vertices.0)
                        .ok_or(KernelError::InvalidKernelResult)?;
                    let end = *vertices_m
                        .get(edge.vertices.1)
                        .ok_or(KernelError::InvalidKernelResult)?;
                    let display_samples_m = if kind != CurveKind::Line && sample_budget >= 33 {
                        sample_budget -= 33;
                        edge.curve.try_range_tuple().and_then(|(a, b)| {
                            if !a.is_finite() || !b.is_finite() || a >= b {
                                return None;
                            }
                            let mut samples: Vec<[f64; 3]> = (0..=32)
                                .map(|i| {
                                    let f = f64::from(i) / 32.;
                                    let p = edge.curve.subs(a * (1. - f) + b * f);
                                    [p.x, p.y, p.z]
                                })
                                .collect();
                            if samples.iter().flatten().any(|v| !v.is_finite()) {
                                return None;
                            }
                            let near = |a: [f64; 3], b: [f64; 3]| {
                                (0..3).all(|i| (a[i] - b[i]).abs() <= 1e-6)
                            };
                            if !near(samples[0], start) || !near(samples[32], end) {
                                return None;
                            }
                            samples[0] = start;
                            samples[32] = end;
                            Some(samples)
                        })
                    } else {
                        None
                    };
                    Ok(TopologyEdge {
                        vertices: [index(edge.vertices.0)?, index(edge.vertices.1)?],
                        curve: kind,
                        display_samples_m,
                    })
                })
                .collect::<Result<Vec<_>, KernelError>>()?;
            let faces = shell
                .faces
                .into_iter()
                .enumerate()
                .map(|(face_index, face)| {
                    let display_triangles_m = meshed_shell
                        .and_then(|s| s.faces.get(face_index))
                        .filter(|m| {
                            m.boundaries == face.boundaries && m.orientation == face.orientation
                        })
                        .and_then(|m| m.surface.as_ref())
                        .and_then(|poly| {
                            let tri_faces = poly.tri_faces();
                            if tri_faces.is_empty()
                                || tri_faces.len() > triangle_budget
                                || !poly.quad_faces().is_empty()
                                || !poly.other_faces().is_empty()
                            {
                                return None;
                            }
                            let mut triangles = Vec::with_capacity(tri_faces.len());
                            for tri in tri_faces {
                                let mut points = [[0.; 3]; 3];
                                for (i, vertex) in tri.iter().enumerate() {
                                    let p = poly.positions().get(vertex.pos)?;
                                    points[i] = [p.x, p.y, p.z];
                                }
                                if points.iter().flatten().any(|v| !v.is_finite()) {
                                    return None;
                                }
                                triangles.push(points);
                            }
                            triangle_budget -= triangles.len();
                            Some(triangles)
                        });
                    let wires = face
                        .boundaries
                        .into_iter()
                        .map(|wire| {
                            wire.into_iter()
                                .map(|edge| {
                                    Ok(TopologyEdgeUse {
                                        edge: index(edge.index)?,
                                        forward: edge.orientation,
                                    })
                                })
                                .collect::<Result<Vec<_>, KernelError>>()
                        })
                        .collect::<Result<Vec<_>, KernelError>>()?;
                    let planar_frame = if let Surface::Plane(plane) = &face.surface {
                        let o = plane.origin();
                        let x = plane.u_axis().normalize();
                        let n = plane.normal() * if face.orientation { 1.0 } else { -1.0 };
                        let y = n.cross(x);
                        let frame = PlaneFrame3 {
                            origin_m: [o.x, o.y, o.z],
                            x_axis_unit: [x.x, x.y, x.z],
                            y_axis_unit: [y.x, y.y, y.z],
                            normal_unit: [n.x, n.y, n.z],
                        };
                        frame.validate()?;
                        Some(frame)
                    } else {
                        None
                    };
                    Ok(TopologyFace {
                        surface: match face.surface {
                            Surface::Plane(_) => SurfaceKind::Plane,
                            Surface::BSplineSurface(_) | Surface::NurbsSurface(_) => {
                                SurfaceKind::Spline
                            }
                            Surface::RevolutedCurve(_) => SurfaceKind::Revolution,
                        },
                        forward: face.orientation,
                        wires,
                        planar_frame,
                        display_triangles_m,
                    })
                })
                .collect::<Result<Vec<_>, KernelError>>()?;
            shells.push(TopologyShell {
                vertices_m,
                edges,
                faces,
            });
        }
        let catalog = TopologyCatalog { shells };
        catalog.validate()?;
        Ok(catalog)
    }

    fn tessellate(
        &self,
        shape: &BackendShape,
        options: TessellationOptions,
    ) -> Result<TriangleMesh, KernelError> {
        options.validate()?;
        let solid = self.truck_shape(shape)?;
        // Truck's tessellator accepts a chordal-distance tolerance. Angular
        // deflection remains a neutral API hint but is not consumed by Truck 0.4.
        let polygon = solid
            .triangulation(options.chordal_deviation_m)
            .to_polygon();
        let triangle_count = polygon.tri_faces().len() as u64;
        if triangle_count > options.max_triangles {
            return Err(KernelError::InvalidRequest(format!(
                "Truck tessellation produced {triangle_count} triangles, exceeding the configured limit {}",
                options.max_triangles
            )));
        }
        let positions_m = polygon
            .positions()
            .iter()
            .map(|point| [point.x as f32, point.y as f32, point.z as f32])
            .collect();
        let mut indices = Vec::with_capacity(polygon.tri_faces().len() * 3);
        for face in polygon.tri_faces() {
            for vertex in face {
                indices
                    .push(u32::try_from(vertex.pos).map_err(|_| KernelError::InvalidKernelResult)?);
            }
        }
        let mesh = TriangleMesh {
            positions_m,
            indices,
        };
        mesh.validate()?;
        Ok(mesh)
    }

    fn serialize_shape(&self, shape: &BackendShape) -> Result<SerializedShape, KernelError> {
        let solid = self.truck_shape(shape)?;
        let bytes = serde_json::to_vec(solid).map_err(|error| {
            KernelError::BackendFailure(format!(
                "failed to serialize Truck's compressed solid: {error}"
            ))
        })?;
        let serialized = SerializedShape {
            backend_id: self.backend_id.clone(),
            format: TRUCK_SHAPE_FORMAT.to_owned(),
            backend_version: TRUCK_BACKEND_VERSION.to_owned(),
            bytes,
        };
        serialized.validate()?;
        Ok(serialized)
    }

    fn deserialize_shape(&self, serialized: &SerializedShape) -> Result<BackendShape, KernelError> {
        serialized.validate()?;
        if serialized.backend_id != self.backend_id {
            return Err(KernelError::BackendMismatch {
                expected: self.backend_id.clone(),
                actual: serialized.backend_id.clone(),
            });
        }
        if serialized.format != TRUCK_SHAPE_FORMAT
            || serialized.backend_version != TRUCK_BACKEND_VERSION
        {
            return Err(KernelError::InvalidSerializedShape);
        }
        // Truck's compressed extractor indexes vertices and edges directly.
        // Check addresses before extraction so a corrupt index is an error,
        // not an out-of-bounds panic on the CAD worker.
        let compressed: truck_topology::compress::CompressedSolid<
            Point3,
            truck_modeling::Curve,
            truck_modeling::Surface,
        > = serde_json::from_slice(&serialized.bytes).map_err(|error| {
            KernelError::BackendFailure(format!(
                "failed to deserialize Truck's compressed solid: {error}"
            ))
        })?;
        if compressed.boundaries.is_empty()
            || compressed.boundaries.iter().any(|shell| {
                shell
                    .vertices
                    .iter()
                    .any(|v| !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite())
                    || shell.edges.iter().any(|e| {
                        e.vertices.0 >= shell.vertices.len() || e.vertices.1 >= shell.vertices.len()
                    })
                    || shell.faces.iter().any(|face| {
                        face.boundaries
                            .iter()
                            .flatten()
                            .any(|e| e.index >= shell.edges.len())
                    })
            })
        {
            return Err(KernelError::InvalidSerializedShape);
        }
        let solid =
            TruckSolid::extract(compressed).map_err(|_| KernelError::InvalidSerializedShape)?;
        TruckSolid::try_new(solid.boundaries().clone())
            .map_err(|_| KernelError::InvalidSerializedShape)?;
        resolve_intersections(&solid)?;
        Ok(BackendShape::new(self.backend_id.clone(), solid))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_geometry::{ProfileLoop2d, ProfileSegment2d};

    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> ProfileLoop2d {
        ProfileLoop2d {
            segments: vec![
                ProfileSegment2d::Line {
                    start_m: [x0, y0],
                    end_m: [x1, y0],
                },
                ProfileSegment2d::Line {
                    start_m: [x1, y0],
                    end_m: [x1, y1],
                },
                ProfileSegment2d::Line {
                    start_m: [x1, y1],
                    end_m: [x0, y1],
                },
                ProfileSegment2d::Line {
                    start_m: [x0, y1],
                    end_m: [x0, y0],
                },
            ],
        }
    }

    fn request() -> ExtrudeRequest {
        ExtrudeRequest {
            outer_boundary: rectangle(0.0, 0.0, 1.0, 1.0),
            hole_boundaries: Vec::new(),
            direction_unit: [0.0, 0.0, 1.0],
            distance_m: 0.5,
            linear_tolerance_m: 1.0e-9,
        }
    }

    fn tessellation_options() -> TessellationOptions {
        TessellationOptions {
            chordal_deviation_m: 0.01,
            angular_deflection_rad: 0.35,
            max_triangles: 100_000,
        }
    }

    #[cfg(feature = "boolean-ops")]
    fn unit_cube_at(offset: Vector3) -> TruckSolid {
        let vertex = builder::vertex(Point3::new(offset.x, offset.y, offset.z));
        let edge = builder::tsweep(&vertex, Vector3::unit_x());
        let face: Face = builder::tsweep(&edge, Vector3::unit_y());
        builder::tsweep(&face, Vector3::unit_z())
    }

    #[test]
    fn truck_descriptor_declares_implemented_capabilities() {
        let kernel = TruckKernel::new();
        kernel.descriptor().validate().unwrap();
        assert_eq!(
            kernel
                .descriptor()
                .backend_version
                .contains("truck-shapeops"),
            cfg!(feature = "boolean-ops")
        );
        assert!(kernel.descriptor().supports(KernelCapability::Extrusion));
        assert!(
            kernel
                .descriptor()
                .supports(KernelCapability::PlacedExtrusion)
        );
        assert_eq!(
            kernel
                .descriptor()
                .supports(KernelCapability::BooleanDifference),
            cfg!(feature = "boolean-ops")
        );
    }

    #[test]
    fn rectangle_extrusion_validates_tessellates_and_round_trips() {
        let kernel = TruckKernel::new();
        let solid = kernel.create_extrusion(&request()).unwrap();
        assert!(kernel.validate_shape(&solid).unwrap().is_valid);

        let mesh = kernel.tessellate(&solid, tessellation_options()).unwrap();
        assert!(!mesh.indices.is_empty());
        assert_eq!(mesh.indices.len() % 3, 0);
        let minimum_z = mesh
            .positions_m
            .iter()
            .map(|point| point[2])
            .fold(f32::INFINITY, f32::min);
        let maximum_z = mesh
            .positions_m
            .iter()
            .map(|point| point[2])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!((maximum_z - minimum_z - 0.5).abs() < 1.0e-4);

        let serialized = kernel.serialize_shape(&solid).unwrap();
        let reopened = kernel.deserialize_shape(&serialized).unwrap();
        assert!(kernel.validate_shape(&reopened).unwrap().is_valid);
        let reopened_mesh = kernel
            .tessellate(&reopened, tessellation_options())
            .unwrap();
        assert_eq!(mesh.indices, reopened_mesh.indices);
        assert_eq!(mesh.positions_m, reopened_mesh.positions_m);
    }

    #[test]
    fn topology_uses_native_wires_not_tessellation_and_round_trips() {
        use mecha_geometry::topology::{
            CurveKind, SurfaceKind, TopologyAddress, TopologyElement, TopologyKind,
        };
        let kernel = TruckKernel::new();
        let shape = kernel.create_extrusion(&request()).unwrap();
        let before = kernel.inspect_topology(&shape).unwrap();
        assert_eq!(before.shells.len(), 1);
        let shell = &before.shells[0];
        assert_eq!(
            (shell.vertices_m.len(), shell.edges.len(), shell.faces.len()),
            (8, 12, 6)
        );
        assert!(shell.edges.iter().all(|e| e.curve == CurveKind::Line));
        assert!(shell.faces.iter().all(|f| f.surface == SurfaceKind::Plane
            && f.wires.len() == 1
            && f.wires[0].len() == 4));
        let center = std::array::from_fn::<_, 3, _>(|i| {
            shell.vertices_m.iter().map(|p| p[i]).sum::<f64>() / 8.0
        });
        for face in &shell.faces {
            let frame = face.planar_frame.expect("analytic planar frame");
            frame.validate().unwrap();
            let signed_distance = (0..3)
                .map(|i| (center[i] - frame.origin_m[i]) * frame.normal_unit[i])
                .sum::<f64>();
            assert!(
                signed_distance < -1.0e-6,
                "normal must face out of the solid"
            );
            for edge in face.wires.iter().flatten() {
                for vertex in shell.edges[edge.edge as usize].vertices {
                    let p = shell.vertices_m[vertex as usize];
                    assert!(
                        (0..3)
                            .map(|i| (p[i] - frame.origin_m[i]) * frame.normal_unit[i])
                            .sum::<f64>()
                            .abs()
                            < 1e-9
                    );
                }
            }
        }
        let address = TopologyAddress {
            shell: 0,
            kind: TopologyKind::Face,
            index: 2,
        };
        assert!(matches!(
            before.resolve(address),
            Some(TopologyElement::Face(_))
        ));
        assert!(
            before
                .resolve(TopologyAddress {
                    index: 6,
                    ..address
                })
                .is_none()
        );
        let payload = kernel.serialize_shape(&shape).unwrap();
        let reopened = kernel.deserialize_shape(&payload).unwrap();
        assert_eq!(kernel.inspect_topology(&reopened).unwrap(), before);
        let mut options = tessellation_options();
        options.chordal_deviation_m *= 0.5;
        kernel.tessellate(&reopened, options).unwrap();
        assert_eq!(kernel.inspect_topology(&reopened).unwrap(), before);
    }

    #[test]
    fn invalid_serialized_topology_indices_are_rejected_before_extraction() {
        let kernel = TruckKernel::new();
        let shape = kernel.create_extrusion(&request()).unwrap();
        let payload = kernel.serialize_shape(&shape).unwrap();
        for mutate_edge in [true, false] {
            let mut json: serde_json::Value = serde_json::from_slice(&payload.bytes).unwrap();
            if mutate_edge {
                json["boundaries"][0]["edges"][0]["vertices"][0] = serde_json::json!(999999);
            } else {
                json["boundaries"][0]["faces"][0]["boundaries"][0][0]["index"] =
                    serde_json::json!(999999);
            }
            let mut corrupt = payload.clone();
            corrupt.bytes = serde_json::to_vec(&json).unwrap();
            assert!(matches!(
                kernel.deserialize_shape(&corrupt),
                Err(KernelError::InvalidSerializedShape)
            ));
        }
    }

    #[test]
    fn placed_extrusion_respects_translated_and_rotated_sketch_plane() {
        let kernel = TruckKernel::new();
        let plane = PlaneFrame3 {
            origin_m: [0.0, 0.0, 2.0],
            x_axis_unit: [1.0, 0.0, 0.0],
            y_axis_unit: [0.0, 0.0, 1.0],
            normal_unit: [0.0, -1.0, 0.0],
        };
        let solid = kernel
            .create_extrusion_on_plane(&request(), &plane)
            .unwrap();
        assert!(kernel.validate_shape(&solid).unwrap().is_valid);
        let mesh = kernel.tessellate(&solid, tessellation_options()).unwrap();
        let bounds = |axis: usize| {
            let min = mesh
                .positions_m
                .iter()
                .map(|point| point[axis])
                .fold(f32::INFINITY, f32::min);
            let max = mesh
                .positions_m
                .iter()
                .map(|point| point[axis])
                .fold(f32::NEG_INFINITY, f32::max);
            (min, max)
        };
        let (min_x, max_x) = bounds(0);
        let (min_y, max_y) = bounds(1);
        let (min_z, max_z) = bounds(2);
        assert!((max_x - min_x - 1.0).abs() < 1.0e-4);
        assert!((max_y - min_y - 0.5).abs() < 1.0e-4);
        assert!((min_y + 0.5).abs() < 1.0e-4);
        assert!((max_y - 0.0).abs() < 1.0e-4);
        assert!((min_z - 2.0).abs() < 1.0e-4);
        assert!((max_z - 3.0).abs() < 1.0e-4);
    }

    #[test]
    fn placed_extrusion_supports_reversed_local_cut_direction() {
        let kernel = TruckKernel::new();
        let plane = PlaneFrame3 {
            origin_m: [0.0, 0.0, 1.0],
            x_axis_unit: [1.0, 0.0, 0.0],
            y_axis_unit: [0.0, 0.0, -1.0],
            normal_unit: [0.0, 1.0, 0.0],
        };
        let mut request = request();
        request.direction_unit = [0.0, 0.0, -1.0];
        let solid = kernel.create_extrusion_on_plane(&request, &plane).unwrap();
        let mesh = kernel.tessellate(&solid, tessellation_options()).unwrap();
        let min_y = mesh
            .positions_m
            .iter()
            .map(|point| point[1])
            .fold(f32::INFINITY, f32::min);
        let max_y = mesh
            .positions_m
            .iter()
            .map(|point| point[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!((min_y + 0.5).abs() < 1.0e-4);
        assert!(max_y.abs() < 1.0e-4);
    }

    #[test]
    fn placed_extrusion_rejects_non_orthonormal_plane_frames() {
        let kernel = TruckKernel::new();
        let plane = PlaneFrame3 {
            origin_m: [0.0; 3],
            x_axis_unit: [1.0, 0.0, 0.0],
            y_axis_unit: [1.0, 1.0, 0.0],
            normal_unit: [0.0, 0.0, 1.0],
        };
        assert!(
            kernel
                .create_extrusion_on_plane(&request(), &plane)
                .is_err()
        );
    }

    #[test]
    fn circular_arc_profiles_build_a_cylinder_without_polygonizing_the_input() {
        let kernel = TruckKernel::new();
        let mut request = request();
        request.outer_boundary = ProfileLoop2d {
            segments: vec![ProfileSegment2d::CircularArc {
                center_m: [0.0, 0.0],
                radius_m: 0.25,
                start_angle_rad: 0.0,
                sweep_angle_rad: std::f64::consts::TAU,
            }],
        };
        let solid = kernel.create_extrusion(&request).unwrap();
        assert!(kernel.validate_shape(&solid).unwrap().is_valid);
        assert!(
            !kernel
                .tessellate(&solid, tessellation_options())
                .unwrap()
                .indices
                .is_empty()
        );
    }

    #[test]
    fn extruded_profile_can_preserve_a_circular_hole() {
        let kernel = TruckKernel::new();
        let mut request = request();
        request.hole_boundaries.push(ProfileLoop2d {
            segments: vec![ProfileSegment2d::CircularArc {
                center_m: [0.5, 0.5],
                radius_m: 0.15,
                start_angle_rad: 0.0,
                sweep_angle_rad: -std::f64::consts::TAU,
            }],
        });
        let solid = kernel.create_extrusion(&request).unwrap();
        assert!(kernel.validate_shape(&solid).unwrap().is_valid);
        assert!(
            solid.downcast_ref::<TruckSolid>().unwrap().boundaries()[0]
                .iter()
                .any(|face| face.boundaries().len() == 2)
        );
        let native = kernel.serialize_shape(&solid).unwrap();
        let a = kernel
            .inspect_topology(&kernel.deserialize_shape(&native).unwrap())
            .unwrap();
        let b = kernel
            .inspect_topology(&kernel.deserialize_shape(&native).unwrap())
            .unwrap();
        assert_eq!(a, b);
        assert_eq!(
            a.shells[0]
                .faces
                .iter()
                .filter(|f| f.wires.len() == 2)
                .count(),
            2
        );
        assert!(
            a.shells[0]
                .edges
                .iter()
                .any(|e| e.curve == mecha_geometry::topology::CurveKind::Spline)
        );
        let curved = a.shells[0]
            .edges
            .iter()
            .find_map(|e| e.display_samples_m.as_ref())
            .expect("sampled native curve");
        assert_eq!(curved.len(), 33);
        let midpoint = curved[16];
        assert!((0..3).any(|i| (midpoint[i] - (curved[0][i] + curved[32][i]) * 0.5).abs() > 0.001));
    }

    #[cfg(feature = "boolean-ops")]
    #[test]
    fn boolean_union_intersection_and_difference_use_truck_shapeops() {
        let kernel = TruckKernel::new();
        let first = BackendShape::new(
            kernel.backend_id.clone(),
            unit_cube_at(Vector3::new(0.0, 0.0, 0.0)),
        );
        let second = BackendShape::new(
            kernel.backend_id.clone(),
            unit_cube_at(Vector3::new(0.2, 0.2, 0.2)),
        );
        for operation in [
            BooleanOperation::Union,
            BooleanOperation::Intersection,
            BooleanOperation::Difference,
        ] {
            let result = kernel
                .boolean_operation(operation, &first, &second)
                .unwrap();
            assert!(kernel.validate_shape(&result).unwrap().is_valid);
            let bytes = kernel.serialize_shape(&result).unwrap();
            let reopened = kernel.deserialize_shape(&bytes).unwrap();
            assert!(kernel.validate_shape(&reopened).unwrap().is_valid);
            let catalog = kernel.inspect_topology(&reopened).unwrap();
            assert_eq!(
                catalog,
                kernel
                    .inspect_topology(&kernel.deserialize_shape(&bytes).unwrap())
                    .unwrap()
            );
        }
    }

    #[test]
    fn non_truck_shape_handles_are_rejected() {
        let kernel = TruckKernel::new();
        let foreign = BackendShape::new(BackendId::new("occt").unwrap(), ());
        assert!(matches!(
            kernel.validate_shape(&foreign),
            Err(KernelError::BackendMismatch { .. })
        ));
    }
}
