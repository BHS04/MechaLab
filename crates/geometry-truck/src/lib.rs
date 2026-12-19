//! Truck adapter for MechaLab's backend-neutral geometry API.
//!
//! Native Truck topology is confined to the worker that owns this adapter.
//! Persistent shape payloads use Truck's serde-backed compressed-solid form;
//! display meshes are generated separately through Truck's tessellator.

use mecha_geometry::{
    AdjacentSurfaceFamily, BackendId, BackendShape, BooleanOperation, BoundaryCurveFamily,
    BoundaryEdgeDescriptor, BoundaryLoopDescriptor, ExtrudeRequest, FaceTopologySignature,
    GeometryKernel, KernelCapability, KernelDescriptor, KernelError, PlanarFaceDescriptor,
    PlaneFrame3, SerializedShape, ShapeValidation, SignedPlanarFaceDescriptor,
    TessellationOptions, TriangleMesh,
};
use truck_meshalgo::tessellation::{MeshableShape, MeshedShape};
use truck_modeling::{Curve, Face, Point3, Solid, Surface, Vector3, Vertex, Wire, builder};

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
            KernelCapability::Tessellation,
            KernelCapability::PlanarFaceQuery,
            KernelCapability::FaceTopologySignatureQuery,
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

const SIGNATURE_SAMPLE_INTERVALS: usize = 8;
const NANOMETRES_PER_METRE: f64 = 1_000_000_000.0;

fn quantize_coordinate_nm(value_m: f64) -> Result<i64, KernelError> {
    let scaled = value_m * NANOMETRES_PER_METRE;
    if !scaled.is_finite() || scaled < i64::MIN as f64 || scaled > i64::MAX as f64 {
        return Err(KernelError::InvalidKernelResult);
    }
    Ok(scaled.round() as i64)
}

fn curve_family(curve: &Curve) -> BoundaryCurveFamily {
    match curve {
        Curve::Line(_) => BoundaryCurveFamily::Line,
        Curve::BSplineCurve(_) | Curve::NurbsCurve(_) => BoundaryCurveFamily::Spline,
        Curve::IntersectionCurve(_) => BoundaryCurveFamily::Other,
    }
}

fn describe_boundary_loop(wire: &Wire) -> Result<BoundaryLoopDescriptor, KernelError> {
    let mut edges = Vec::with_capacity(wire.len());
    for edge in wire.iter() {
        let curve = edge.oriented_curve();
        let (start, end) = curve
            .try_range_tuple()
            .ok_or(KernelError::InvalidKernelResult)?;
        if !start.is_finite() || !end.is_finite() || end <= start {
            return Err(KernelError::InvalidKernelResult);
        }
        let points = (0..=SIGNATURE_SAMPLE_INTERVALS)
            .map(|sample| {
                let fraction = sample as f64 / SIGNATURE_SAMPLE_INTERVALS as f64;
                let point = curve.subs(start + (end - start) * fraction);
                Ok([
                    quantize_coordinate_nm(point.x)?,
                    quantize_coordinate_nm(point.y)?,
                    quantize_coordinate_nm(point.z)?,
                ])
            })
            .collect::<Result<Vec<_>, KernelError>>()?;
        edges.push(BoundaryEdgeDescriptor {
            curve_family: curve_family(&curve),
            sampled_points_nm: points,
        });
    }
    let descriptor = BoundaryLoopDescriptor { edges };
    descriptor.validate()?;
    Ok(descriptor)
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

    fn enumerate_planar_faces(
        &self,
        shape: &BackendShape,
    ) -> Result<Vec<PlanarFaceDescriptor>, KernelError> {
        let solid = self.truck_shape(shape)?;
        let mut descriptors = Vec::new();
        let mut traversal_hint = 0_u32;

        for shell in solid.boundaries() {
            for face in shell.iter() {
                let current_hint = traversal_hint;
                traversal_hint = traversal_hint
                    .checked_add(1)
                    .ok_or(KernelError::InvalidKernelResult)?;

                let Surface::Plane(plane) = face.oriented_surface() else {
                    continue;
                };

                let origin = plane.origin();
                let normal = plane.normal().normalize();
                let x_axis = plane.u_axis().normalize();
                let y_axis = normal.cross(x_axis).normalize();
                let plane_frame = PlaneFrame3 {
                    origin_m: [origin.x, origin.y, origin.z],
                    x_axis_unit: [x_axis.x, x_axis.y, x_axis.z],
                    y_axis_unit: [y_axis.x, y_axis.y, y_axis.z],
                    normal_unit: [normal.x, normal.y, normal.z],
                };

                let boundaries = face.boundaries();
                let boundary_loop_count = u32::try_from(boundaries.len())
                    .map_err(|_| KernelError::InvalidKernelResult)?;
                let boundary_edge_count =
                    u32::try_from(boundaries.iter().map(|wire| wire.len()).sum::<usize>())
                        .map_err(|_| KernelError::InvalidKernelResult)?;

                let descriptor = PlanarFaceDescriptor {
                    traversal_hint: current_hint,
                    plane: plane_frame,
                    boundary_loop_count,
                    boundary_edge_count,
                };
                descriptor.validate()?;
                descriptors.push(descriptor);
            }
        }

        Ok(descriptors)
    }

    fn enumerate_signed_planar_faces(
        &self,
        shape: &BackendShape,
    ) -> Result<Vec<SignedPlanarFaceDescriptor>, KernelError> {
        let solid = self.truck_shape(shape)?;
        let mut descriptors = Vec::new();
        let mut traversal_hint = 0_u32;

        for shell in solid.boundaries() {
            for face in shell.iter() {
                let current_hint = traversal_hint;
                traversal_hint = traversal_hint
                    .checked_add(1)
                    .ok_or(KernelError::InvalidKernelResult)?;
                let surface = face.oriented_surface();
                if !matches!(surface, Surface::Plane(_)) {
                    continue;
                }

                let origin = match &surface {
                    Surface::Plane(plane) => plane.origin(),
                    _ => unreachable!("planar surface was checked above"),
                };
                let plane = match &surface {
                    Surface::Plane(plane) => plane,
                    _ => unreachable!("planar surface was checked above"),
                };
                let normal = plane.normal().normalize();
                let x_axis = plane.u_axis().normalize();
                let y_axis = normal.cross(x_axis).normalize();
                let plane_frame = PlaneFrame3 {
                    origin_m: [origin.x, origin.y, origin.z],
                    x_axis_unit: [x_axis.x, x_axis.y, x_axis.z],
                    y_axis_unit: [y_axis.x, y_axis.y, y_axis.z],
                    normal_unit: [normal.x, normal.y, normal.z],
                };
                let boundaries = face.boundaries();
                let boundary_loop_count = u32::try_from(boundaries.len())
                    .map_err(|_| KernelError::InvalidKernelResult)?;
                let boundary_edge_count =
                    u32::try_from(boundaries.iter().map(|wire| wire.len()).sum::<usize>())
                        .map_err(|_| KernelError::InvalidKernelResult)?;
                let face_descriptor = PlanarFaceDescriptor {
                    traversal_hint: current_hint,
                    plane: plane_frame,
                    boundary_loop_count,
                    boundary_edge_count,
                };
                face_descriptor.validate()?;

                let loops = boundaries
                    .iter()
                    .map(describe_boundary_loop)
                    .collect::<Result<Vec<_>, _>>()?;
                // Truck's public face API does not currently expose a stable
                // edge-to-adjacent-face map. Keep adjacency empty rather than
                // fabricate it; the naming contract remains explicitly partial.
                let signature = FaceTopologySignature::new(&loops, &[])?;
                let descriptor = SignedPlanarFaceDescriptor {
                    face: face_descriptor,
                    signature,
                };
                descriptor.validate()?;
                descriptors.push(descriptor);
            }
        }
        Ok(descriptors)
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
        let solid: TruckSolid = serde_json::from_slice(&serialized.bytes).map_err(|error| {
            KernelError::BackendFailure(format!(
                "failed to deserialize Truck's compressed solid: {error}"
            ))
        })?;
        TruckSolid::try_new(solid.boundaries().clone())
            .map_err(|_| KernelError::InvalidSerializedShape)?;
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
    fn planar_face_query_enumerates_only_planar_faces_with_valid_frames() {
        let kernel = TruckKernel::new();
        let solid = kernel.create_extrusion(&request()).unwrap();
        let faces = kernel.enumerate_planar_faces(&solid).unwrap();

        assert_eq!(faces.len(), 6);
        let mut hints = faces
            .iter()
            .map(|face| face.traversal_hint)
            .collect::<Vec<_>>();
        hints.sort_unstable();
        hints.dedup();
        assert_eq!(hints.len(), faces.len());

        let face_count = faces.len();
        for face in &faces {
            face.validate().unwrap();
            assert!(face.boundary_loop_count >= 1);
            assert!(face.boundary_edge_count >= 4);
        }

        let serialized = kernel.serialize_shape(&solid).unwrap();
        let reopened = kernel.deserialize_shape(&serialized).unwrap();
        let reopened_faces = kernel.enumerate_planar_faces(&reopened).unwrap();
        assert_eq!(face_count, reopened_faces.len());
    }

    #[test]
    fn signed_planar_face_query_builds_closed_boundary_signatures() {
        let kernel = TruckKernel::new();
        assert!(
            kernel
                .descriptor()
                .supports(KernelCapability::FaceTopologySignatureQuery)
        );
        let solid = kernel.create_extrusion(&request()).unwrap();
        let signed_faces = kernel.enumerate_signed_planar_faces(&solid).unwrap();
        assert_eq!(signed_faces.len(), 6);
        for signed in &signed_faces {
            signed.validate().unwrap();
            assert_eq!(signed.signature.boundary_loops.len(), 1);
            assert_eq!(signed.signature.boundary_loops[0].len(), 4);
            assert!(signed.signature.adjacent_surface_families.is_empty());
        }

        let serialized = kernel.serialize_shape(&solid).unwrap();
        let reopened = kernel.deserialize_shape(&serialized).unwrap();
        let reopened_faces = kernel.enumerate_signed_planar_faces(&reopened).unwrap();
        let first = signed_faces
            .iter()
            .map(|face| &face.signature)
            .collect::<Vec<_>>();
        let second = reopened_faces
            .iter()
            .map(|face| &face.signature)
            .collect::<Vec<_>>();
        assert_eq!(first, second);
    }

    #[test]
    fn planar_face_query_excludes_cylindrical_side_surfaces() {
        let kernel = TruckKernel::new();
        let mut circular_request = request();
        circular_request.outer_boundary = ProfileLoop2d {
            segments: vec![ProfileSegment2d::CircularArc {
                center_m: [0.5, 0.5],
                radius_m: 0.25,
                start_angle_rad: 0.0,
                sweep_angle_rad: std::f64::consts::TAU,
            }],
        };
        let solid = kernel.create_extrusion(&circular_request).unwrap();
        let faces = kernel.enumerate_planar_faces(&solid).unwrap();
        assert_eq!(faces.len(), 2);
        assert!(faces.iter().all(|face| face.boundary_loop_count == 1));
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
