//! Backend-neutral geometry kernel contract.
//!
//! This crate deliberately contains no CAD kernel implementation. It defines
//! the owned data crossing the application/backend boundary and keeps native
//! kernel objects opaque and transient.

use serde::{Deserialize, Serialize};
use std::any::Any;
use thiserror::Error;

pub const GEOMETRY_API_VERSION: u32 = 2;

/// Stable lowercase identifier for a geometry backend, such as `truck` or `occt`.
#[derive(Clone, Debug, Eq, Hash, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct BackendId(String);

impl BackendId {
    pub fn new(value: impl Into<String>) -> Result<Self, KernelError> {
        let value = value.into();
        if !is_identifier(&value, 64) {
            return Err(KernelError::InvalidBackendId(value));
        }
        Ok(Self(value))
    }

    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }

    #[must_use]
    pub fn is_valid(&self) -> bool {
        is_identifier(&self.0, 64)
    }
}

impl std::fmt::Display for BackendId {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// A backend's supported operations. Capabilities are explicit so the UI and
/// application never infer support from a backend name or silently fall back.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KernelCapability {
    BoundaryRepresentation,
    AnalyticCurves,
    Extrusion,
    PlacedExtrusion,
    BooleanUnion,
    BooleanIntersection,
    BooleanDifference,
    ShapeValidation,
    Tessellation,
    /// Enumerate planar B-rep faces for interactive support selection.
    PlanarFaceQuery,
    /// Enumerate planar faces with structural boundary signatures.
    FaceTopologySignatureQuery,
}

/// Versioned information about one loaded kernel implementation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KernelDescriptor {
    pub api_version: u32,
    pub backend_id: BackendId,
    pub display_name: String,
    pub backend_version: String,
    pub capabilities: Vec<KernelCapability>,
}

impl KernelDescriptor {
    pub fn validate(&self) -> Result<(), KernelError> {
        if self.api_version != GEOMETRY_API_VERSION {
            return Err(KernelError::UnsupportedApiVersion {
                found: self.api_version,
                supported: GEOMETRY_API_VERSION,
            });
        }
        if !self.backend_id.is_valid()
            || self.display_name.trim().is_empty()
            || self.display_name.len() > 128
            || self.backend_version.trim().is_empty()
            || self.backend_version.len() > 128
        {
            return Err(KernelError::InvalidDescriptor);
        }
        let mut seen = Vec::with_capacity(self.capabilities.len());
        for capability in &self.capabilities {
            if seen.contains(capability) {
                return Err(KernelError::InvalidDescriptor);
            }
            seen.push(*capability);
        }
        Ok(())
    }

    #[must_use]
    pub fn supports(&self, capability: KernelCapability) -> bool {
        self.capabilities.contains(&capability)
    }
}

/// Opaque, process-local, worker-confined shape handle. Its inner value is
/// owned by one backend and must never enter a project manifest or cross an
/// FFI boundary. It is deliberately not required to be Send or Sync: native
/// CAD libraries may have thread-affine or non-thread-safe object handles.
pub struct BackendShape {
    backend_id: BackendId,
    inner: Box<dyn Any>,
}

impl BackendShape {
    #[must_use]
    pub fn new<T: Any>(backend_id: BackendId, inner: T) -> Self {
        Self {
            backend_id,
            inner: Box::new(inner),
        }
    }

    #[must_use]
    pub fn backend_id(&self) -> &BackendId {
        &self.backend_id
    }

    #[must_use]
    pub fn downcast_ref<T: Any>(&self) -> Option<&T> {
        self.inner.downcast_ref::<T>()
    }

    pub fn ensure_backend(&self, expected: &BackendId) -> Result<(), KernelError> {
        if &self.backend_id == expected {
            Ok(())
        } else {
            Err(KernelError::BackendMismatch {
                expected: expected.clone(),
                actual: self.backend_id.clone(),
            })
        }
    }
}

/// A serialized native B-rep payload suitable for content-addressed sidecar
/// storage. The backend and format are recorded independently; format strings
/// are versioned by the adapter, not interpreted by the project layer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SerializedShape {
    pub backend_id: BackendId,
    pub format: String,
    pub backend_version: String,
    pub bytes: Vec<u8>,
}

impl SerializedShape {
    pub fn validate(&self) -> Result<(), KernelError> {
        if !self.backend_id.is_valid()
            || !is_identifier(&self.format, 96)
            || self.backend_version.trim().is_empty()
            || self.backend_version.len() > 128
            || self.bytes.is_empty()
        {
            return Err(KernelError::InvalidSerializedShape);
        }
        Ok(())
    }
}

/// Two-dimensional line or circular-arc segment in a sketch-local XY plane.
/// A loop is an ordered list of segments; the final segment must meet the first.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ProfileSegment2d {
    Line {
        start_m: [f64; 2],
        end_m: [f64; 2],
    },
    CircularArc {
        center_m: [f64; 2],
        radius_m: f64,
        start_angle_rad: f64,
        sweep_angle_rad: f64,
    },
}

impl ProfileSegment2d {
    #[must_use]
    pub fn endpoints(&self) -> ([f64; 2], [f64; 2]) {
        match self {
            Self::Line { start_m, end_m } => (*start_m, *end_m),
            Self::CircularArc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let point = |angle: f64| {
                    [
                        center_m[0] + radius_m * angle.cos(),
                        center_m[1] + radius_m * angle.sin(),
                    ]
                };
                (
                    point(*start_angle_rad),
                    point(*start_angle_rad + *sweep_angle_rad),
                )
            }
        }
    }

    fn is_valid(&self, tolerance_m: f64) -> bool {
        match self {
            Self::Line { start_m, end_m } => {
                finite_point(*start_m)
                    && finite_point(*end_m)
                    && distance(*start_m, *end_m) > tolerance_m
            }
            Self::CircularArc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                finite_point(*center_m)
                    && radius_m.is_finite()
                    && *radius_m > tolerance_m
                    && start_angle_rad.is_finite()
                    && sweep_angle_rad.is_finite()
                    && sweep_angle_rad.abs() > 1.0e-12
                    && sweep_angle_rad.abs() <= std::f64::consts::TAU + 1.0e-9
            }
        }
    }
}

/// Closed profile wire made from ordered analytic segments.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileLoop2d {
    pub segments: Vec<ProfileSegment2d>,
}

impl ProfileLoop2d {
    pub fn validate(&self, tolerance_m: f64) -> Result<(), KernelError> {
        if !tolerance_m.is_finite() || tolerance_m <= 0.0 {
            return Err(KernelError::InvalidRequest(
                "profile tolerance must be finite and positive".to_owned(),
            ));
        }
        if self.segments.is_empty() || self.segments.len() > 1_000_000 {
            return Err(KernelError::InvalidRequest(
                "profile loop must contain between 1 and 1000000 segments".to_owned(),
            ));
        }
        for (index, segment) in self.segments.iter().enumerate() {
            if !segment.is_valid(tolerance_m) {
                return Err(KernelError::InvalidRequest(format!(
                    "profile segment {index} is invalid"
                )));
            }
            let (_, end) = segment.endpoints();
            let (next_start, _) = self.segments[(index + 1) % self.segments.len()].endpoints();
            if distance(end, next_start) > tolerance_m {
                return Err(KernelError::InvalidRequest(format!(
                    "profile loop is open between segments {index} and {}",
                    (index + 1) % self.segments.len()
                )));
            }
        }
        Ok(())
    }
}

/// Orthonormal right-handed sketch plane in target-solid-local coordinates.
/// Profile coordinates are mapped as origin + X*x + Y*y; the normal is X cross Y.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlaneFrame3 {
    pub origin_m: [f64; 3],
    pub x_axis_unit: [f64; 3],
    pub y_axis_unit: [f64; 3],
    pub normal_unit: [f64; 3],
}

impl PlaneFrame3 {
    pub const IDENTITY: Self = Self {
        origin_m: [0.0, 0.0, 0.0],
        x_axis_unit: [1.0, 0.0, 0.0],
        y_axis_unit: [0.0, 1.0, 0.0],
        normal_unit: [0.0, 0.0, 1.0],
    };

    pub fn validate(&self) -> Result<(), KernelError> {
        let vectors = [
            self.origin_m,
            self.x_axis_unit,
            self.y_axis_unit,
            self.normal_unit,
        ];
        if vectors.iter().flatten().any(|value| !value.is_finite()) {
            return Err(KernelError::InvalidRequest(
                "sketch plane contains non-finite values".to_owned(),
            ));
        }
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let norm = |v: [f64; 3]| dot(v, v).sqrt();
        let cross = [
            self.x_axis_unit[1] * self.y_axis_unit[2] - self.x_axis_unit[2] * self.y_axis_unit[1],
            self.x_axis_unit[2] * self.y_axis_unit[0] - self.x_axis_unit[0] * self.y_axis_unit[2],
            self.x_axis_unit[0] * self.y_axis_unit[1] - self.x_axis_unit[1] * self.y_axis_unit[0],
        ];
        let errors = [
            (norm(self.x_axis_unit) - 1.0).abs(),
            (norm(self.y_axis_unit) - 1.0).abs(),
            (norm(self.normal_unit) - 1.0).abs(),
            dot(self.x_axis_unit, self.y_axis_unit).abs(),
            dot(self.x_axis_unit, self.normal_unit).abs(),
            dot(self.y_axis_unit, self.normal_unit).abs(),
            (cross[0] - self.normal_unit[0]).abs(),
            (cross[1] - self.normal_unit[1]).abs(),
            (cross[2] - self.normal_unit[2]).abs(),
        ];
        if errors.iter().any(|error| *error > 1.0e-6) {
            return Err(KernelError::InvalidRequest(
                "sketch plane basis must be orthonormal and right-handed".to_owned(),
            ));
        }
        Ok(())
    }

    #[must_use]
    pub fn map_point(&self, point_m: [f64; 2]) -> [f64; 3] {
        [
            self.origin_m[0] + self.x_axis_unit[0] * point_m[0] + self.y_axis_unit[0] * point_m[1],
            self.origin_m[1] + self.x_axis_unit[1] * point_m[0] + self.y_axis_unit[1] * point_m[1],
            self.origin_m[2] + self.x_axis_unit[2] * point_m[0] + self.y_axis_unit[2] * point_m[1],
        ]
    }

    #[must_use]
    pub fn map_direction(&self, direction: [f64; 3]) -> [f64; 3] {
        [
            self.x_axis_unit[0] * direction[0]
                + self.y_axis_unit[0] * direction[1]
                + self.normal_unit[0] * direction[2],
            self.x_axis_unit[1] * direction[0]
                + self.y_axis_unit[1] * direction[1]
                + self.normal_unit[1] * direction[2],
            self.x_axis_unit[2] * direction[0]
                + self.y_axis_unit[2] * direction[1]
                + self.normal_unit[2] * direction[2],
        ]
    }
}

/// One-sided extrusion request. Profile coordinates and distance are SI metres;
/// the direction is a unit vector in the sketch-local 3D coordinate system.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtrudeRequest {
    pub outer_boundary: ProfileLoop2d,
    pub hole_boundaries: Vec<ProfileLoop2d>,
    pub direction_unit: [f64; 3],
    pub distance_m: f64,
    pub linear_tolerance_m: f64,
}

impl ExtrudeRequest {
    pub fn validate(&self) -> Result<(), KernelError> {
        if !self.distance_m.is_finite()
            || self.distance_m <= 0.0
            || !self.linear_tolerance_m.is_finite()
            || self.linear_tolerance_m <= 0.0
            || !self.direction_unit.iter().all(|value| value.is_finite())
        {
            return Err(KernelError::InvalidRequest(
                "extrusion distance, tolerance, or direction is invalid".to_owned(),
            ));
        }
        let direction_norm = self
            .direction_unit
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        if (direction_norm - 1.0).abs() > 1.0e-6 {
            return Err(KernelError::InvalidRequest(
                "extrusion direction must be a unit vector".to_owned(),
            ));
        }
        self.outer_boundary.validate(self.linear_tolerance_m)?;
        for (index, hole) in self.hole_boundaries.iter().enumerate() {
            hole.validate(self.linear_tolerance_m).map_err(|error| {
                KernelError::InvalidRequest(format!("hole profile {index}: {error}"))
            })?;
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BooleanOperation {
    Union,
    Intersection,
    Difference,
}

/// Tessellation settings in SI units and radians. Adapters may clamp settings
/// to documented backend limits but must report those clamps to their caller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TessellationOptions {
    pub chordal_deviation_m: f64,
    pub angular_deflection_rad: f64,
    pub max_triangles: u64,
}

impl TessellationOptions {
    pub fn validate(&self) -> Result<(), KernelError> {
        if !self.chordal_deviation_m.is_finite()
            || self.chordal_deviation_m <= 0.0
            || !self.angular_deflection_rad.is_finite()
            || self.angular_deflection_rad <= 0.0
            || self.angular_deflection_rad > std::f64::consts::PI
            || self.max_triangles == 0
        {
            return Err(KernelError::InvalidRequest(
                "tessellation settings are outside valid bounds".to_owned(),
            ));
        }
        Ok(())
    }
}

/// Lightweight render/collision representation. It is deliberately distinct
/// from the authoritative native B-rep and can be regenerated at another LOD.
#[derive(Clone, Debug, PartialEq)]
pub struct TriangleMesh {
    pub positions_m: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

impl TriangleMesh {
    pub fn validate(&self) -> Result<(), KernelError> {
        if self.positions_m.is_empty()
            || self.indices.is_empty()
            || !self.indices.len().is_multiple_of(3)
            || self
                .positions_m
                .iter()
                .flatten()
                .any(|value| !value.is_finite())
            || self
                .indices
                .iter()
                .any(|index| *index as usize >= self.positions_m.len())
        {
            return Err(KernelError::InvalidMesh);
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb3 {
    pub minimum_m: [f64; 3],
    pub maximum_m: [f64; 3],
}

impl Aabb3 {
    #[must_use]
    pub fn is_valid(&self) -> bool {
        (0..3).all(|axis| {
            self.minimum_m[axis].is_finite()
                && self.maximum_m[axis].is_finite()
                && self.minimum_m[axis] <= self.maximum_m[axis]
        })
    }
}

/// Backend-neutral planar face data for interactive selection and inspection.

/// `traversal_hint` is valid only for the exact in-memory shape snapshot that
/// produced this result. It is never a persistent face identity and must not
/// be serialized into a sketch attachment or reused after recompute.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlanarFaceDescriptor {
    pub traversal_hint: u32,
    pub plane: PlaneFrame3,
    pub boundary_loop_count: u32,
    pub boundary_edge_count: u32,
}

impl PlanarFaceDescriptor {
    pub fn validate(&self) -> Result<(), KernelError> {
        self.plane.validate()?;
        if self.boundary_loop_count == 0
            || self.boundary_edge_count < self.boundary_loop_count
            || self.boundary_edge_count > 1_000_000
        {
            return Err(KernelError::InvalidKernelResult);
        }
        Ok(())
    }
}

/// Analytic family recorded for one edge in a persistent-topology candidate.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoundaryCurveFamily {
    Line,
    Circle,
    Ellipse,
    Spline,
    Other,
}

/// Quantized, ordered samples along an edge. Coordinates are integer
/// nanometres in the owning shape's local frame; adapters choose and document
/// their quantization policy before constructing this backend-neutral value.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoundaryEdgeDescriptor {
    pub curve_family: BoundaryCurveFamily,
    pub sampled_points_nm: Vec<[i64; 3]>,
}

impl BoundaryEdgeDescriptor {
    pub fn validate(&self) -> Result<(), KernelError> {
        if self.sampled_points_nm.len() < 2 || self.sampled_points_nm.len() > 4096 {
            return Err(KernelError::InvalidKernelResult);
        }
        Ok(())
    }

    fn reversed(&self) -> Self {
        let mut reversed = self.clone();
        reversed.sampled_points_nm.reverse();
        reversed
    }
}

/// One closed boundary loop. Edge order follows the loop's traversal direction.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoundaryLoopDescriptor {
    pub edges: Vec<BoundaryEdgeDescriptor>,
}

impl BoundaryLoopDescriptor {
    pub fn validate(&self) -> Result<(), KernelError> {
        if self.edges.is_empty() || self.edges.len() > 1_000_000 {
            return Err(KernelError::InvalidKernelResult);
        }
        for (index, edge) in self.edges.iter().enumerate() {
            edge.validate()?;
            let next = &self.edges[(index + 1) % self.edges.len()];
            if edge.sampled_points_nm.last() != next.sampled_points_nm.first() {
                return Err(KernelError::InvalidKernelResult);
            }
        }
        Ok(())
    }

    fn canonical_edges(&self) -> Vec<BoundaryEdgeDescriptor> {
        let forward = self.edges.clone();
        let reverse = self
            .edges
            .iter()
            .rev()
            .map(BoundaryEdgeDescriptor::reversed)
            .collect();
        canonical_rotation(forward).min(canonical_rotation(reverse))
    }
}

/// Coarse analytic family of a face adjacent across one of its boundary edges.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AdjacentSurfaceFamily {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Spline,
    Other,
}

/// Deterministic structural face key, not a cryptographic digest or guaranteed
/// unique identifier. Duplicate keys must be reported as ambiguous.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaceTopologySignature {
    pub boundary_loops: Vec<Vec<BoundaryEdgeDescriptor>>,
    pub adjacent_surface_families: Vec<AdjacentSurfaceFamily>,
}

impl FaceTopologySignature {
    pub fn new(
        loops: &[BoundaryLoopDescriptor],
        adjacent_surface_families: &[AdjacentSurfaceFamily],
    ) -> Result<Self, KernelError> {
        if loops.is_empty() || loops.len() > 100_000 || adjacent_surface_families.len() > 1_000_000
        {
            return Err(KernelError::InvalidKernelResult);
        }
        let mut boundary_loops = Vec::with_capacity(loops.len());
        let mut total_samples = 0_usize;
        for boundary in loops {
            boundary.validate()?;
            for edge in &boundary.edges {
                total_samples = total_samples
                    .checked_add(edge.sampled_points_nm.len())
                    .ok_or(KernelError::InvalidKernelResult)?;
                if total_samples > 1_000_000 {
                    return Err(KernelError::InvalidKernelResult);
                }
            }
            boundary_loops.push(boundary.canonical_edges());
        }
        boundary_loops.sort();
        let mut adjacency = adjacent_surface_families.to_vec();
        adjacency.sort();
        Ok(Self {
            boundary_loops,
            adjacent_surface_families: adjacency,
        })
    }
}

/// Result of matching a saved structural signature against a recomputed shape.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FaceSignatureMatch {
    NotFound,
    Unique(usize),
    Ambiguous(usize),
}

/// Resolve only exact structural matches. Never silently pick the first
/// candidate: symmetric/repeated faces require a stronger naming context.
#[must_use]
pub fn resolve_face_signature(
    saved: &FaceTopologySignature,
    candidates: &[FaceTopologySignature],
) -> FaceSignatureMatch {
    let mut matches = candidates
        .iter()
        .enumerate()
        .filter_map(|(index, candidate)| (candidate == saved).then_some(index));
    let Some(first) = matches.next() else {
        return FaceSignatureMatch::NotFound;
    };
    if matches.next().is_some() {
        let count = 2 + matches.count();
        FaceSignatureMatch::Ambiguous(count)
    } else {
        FaceSignatureMatch::Unique(first)
    }
}

fn canonical_rotation<T: Clone + Ord>(items: Vec<T>) -> Vec<T> {
    let len = items.len();
    if len < 2 {
        return items;
    }

    // Booth's algorithm finds the lexicographically minimal cyclic rotation
    // in linear time, avoiding quadratic work on large B-rep boundary loops.
    let mut left = 0_usize;
    let mut right = 1_usize;
    let mut matched = 0_usize;
    while left < len && right < len && matched < len {
        let lhs = &items[(left + matched) % len];
        let rhs = &items[(right + matched) % len];
        match lhs.cmp(rhs) {
            std::cmp::Ordering::Equal => matched += 1,
            std::cmp::Ordering::Less => {
                right += matched + 1;
                if right <= left {
                    right = left + 1;
                }
                matched = 0;
            }
            std::cmp::Ordering::Greater => {
                left += matched + 1;
                if left <= right {
                    left = right + 1;
                }
                matched = 0;
            }
        }
    }
    let start = left.min(right);
    items[start..]
        .iter()
        .chain(items[..start].iter())
        .cloned()
        .collect()
}

/// Kernel-computed validity and neutral physical measurements.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeValidation {
    pub is_valid: bool,
    pub solid_count: u32,
    pub volume_m3: Option<f64>,
    pub bounds: Option<Aabb3>,
    pub diagnostics: Vec<String>,
}

impl ShapeValidation {
    pub fn validate(&self) -> Result<(), KernelError> {
        if self
            .volume_m3
            .is_some_and(|value| !value.is_finite() || value < 0.0)
            || self.bounds.is_some_and(|bounds| !bounds.is_valid())
            || self.diagnostics.len() > 4096
            || self.diagnostics.iter().any(|message| message.len() > 4096)
        {
            return Err(KernelError::InvalidKernelResult);
        }
        Ok(())
    }
}

/// Object-safe, worker-confined adapter boundary. Implementations own all
/// native topology and must reject shape handles created by another backend.
/// A kernel instance and its BackendShape values stay on the worker that owns
/// them; only owned neutral results and serialized bytes cross worker queues.
/// Backend-neutral planar face plus its structural boundary signature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedPlanarFaceDescriptor {
    pub face: PlanarFaceDescriptor,
    pub signature: FaceTopologySignature,
}

impl SignedPlanarFaceDescriptor {
    pub fn validate(&self) -> Result<(), KernelError> {
        self.face.validate()?;
        if self.signature.boundary_loops.len() != self.face.boundary_loop_count as usize {
            return Err(KernelError::InvalidKernelResult);
        }
        let mut edge_count = 0_usize;
        for boundary in &self.signature.boundary_loops {
            BoundaryLoopDescriptor {
                edges: boundary.clone(),
            }
            .validate()?;
            edge_count = edge_count
                .checked_add(boundary.len())
                .ok_or(KernelError::InvalidKernelResult)?;
        }
        if edge_count != self.face.boundary_edge_count as usize {
            return Err(KernelError::InvalidKernelResult);
        }
        Ok(())
    }
}

pub trait GeometryKernel {
    fn descriptor(&self) -> &KernelDescriptor;

    fn create_extrusion(&self, request: &ExtrudeRequest) -> Result<BackendShape, KernelError>;

    /// Create an extrusion on an explicit target-local sketch plane. Existing
    /// adapters remain source-compatible for the identity plane; non-identity
    /// placement must be implemented explicitly by each backend.
    fn create_extrusion_on_plane(
        &self,
        request: &ExtrudeRequest,
        plane: &PlaneFrame3,
    ) -> Result<BackendShape, KernelError> {
        plane.validate()?;
        if *plane != PlaneFrame3::IDENTITY {
            return Err(KernelError::UnsupportedCapability(
                KernelCapability::PlacedExtrusion,
            ));
        }
        self.create_extrusion(request)
    }

    fn boolean_operation(
        &self,
        operation: BooleanOperation,
        left: &BackendShape,
        right: &BackendShape,
    ) -> Result<BackendShape, KernelError>;

    fn validate_shape(&self, shape: &BackendShape) -> Result<ShapeValidation, KernelError>;

    /// Enumerate planar faces from one exact shape snapshot. The returned
    /// traversal hints are transient and must never become persistent IDs.
    fn enumerate_planar_faces(
        &self,
        _shape: &BackendShape,
    ) -> Result<Vec<PlanarFaceDescriptor>, KernelError> {
        Err(KernelError::UnsupportedCapability(
            KernelCapability::PlanarFaceQuery,
        ))
    }

    /// Enumerate planar faces and deterministic structural boundary signatures.
    fn enumerate_signed_planar_faces(
        &self,
        _shape: &BackendShape,
    ) -> Result<Vec<SignedPlanarFaceDescriptor>, KernelError> {
        Err(KernelError::UnsupportedCapability(
            KernelCapability::FaceTopologySignatureQuery,
        ))
    }

    fn tessellate(
        &self,
        shape: &BackendShape,
        options: TessellationOptions,
    ) -> Result<TriangleMesh, KernelError>;

    fn serialize_shape(&self, shape: &BackendShape) -> Result<SerializedShape, KernelError>;

    fn deserialize_shape(&self, serialized: &SerializedShape) -> Result<BackendShape, KernelError>;
}

#[derive(Debug, Error, PartialEq)]
pub enum KernelError {
    #[error("invalid geometry backend identifier: {0}")]
    InvalidBackendId(String),
    #[error("kernel API version {found} is unsupported; this build supports {supported}")]
    UnsupportedApiVersion { found: u32, supported: u32 },
    #[error("invalid kernel descriptor")]
    InvalidDescriptor,
    #[error("shape belongs to backend {actual}, not {expected}")]
    BackendMismatch {
        expected: BackendId,
        actual: BackendId,
    },
    #[error("kernel does not support capability {0:?}")]
    UnsupportedCapability(KernelCapability),
    #[error("invalid geometry request: {0}")]
    InvalidRequest(String),
    #[error("serialized native shape metadata or payload is invalid")]
    InvalidSerializedShape,
    #[error("kernel returned an invalid triangle mesh")]
    InvalidMesh,
    #[error("kernel returned invalid shape-validation data")]
    InvalidKernelResult,
    #[error("kernel backend failed: {0}")]
    BackendFailure(String),
}

fn is_identifier(value: &str, maximum_length: usize) -> bool {
    let bytes = value.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= maximum_length
        && bytes[0].is_ascii_lowercase()
        && bytes
            .iter()
            .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"._-".contains(byte))
}

fn finite_point(point: [f64; 2]) -> bool {
    point.iter().all(|value| value.is_finite())
}

fn distance(left: [f64; 2], right: [f64; 2]) -> f64 {
    (left[0] - right[0]).hypot(left[1] - right[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn triangle_loop() -> ProfileLoop2d {
        ProfileLoop2d {
            segments: vec![
                ProfileSegment2d::Line {
                    start_m: [0.0, 0.0],
                    end_m: [1.0, 0.0],
                },
                ProfileSegment2d::Line {
                    start_m: [1.0, 0.0],
                    end_m: [0.0, 1.0],
                },
                ProfileSegment2d::Line {
                    start_m: [0.0, 1.0],
                    end_m: [0.0, 0.0],
                },
            ],
        }
    }

    fn valid_extrude_request() -> ExtrudeRequest {
        ExtrudeRequest {
            outer_boundary: triangle_loop(),
            hole_boundaries: Vec::new(),
            direction_unit: [0.0, 0.0, 1.0],
            distance_m: 0.25,
            linear_tolerance_m: 1.0e-9,
        }
    }

    #[test]
    fn backend_ids_are_restricted_to_stable_lowercase_identifiers() {
        assert_eq!(BackendId::new("truck").unwrap().as_str(), "truck");
        assert!(BackendId::new("OCCT").is_err());
        assert!(BackendId::new("../occt").is_err());
        assert!(BackendId::new("").is_err());
    }

    #[test]
    fn shape_handles_are_opaque_and_backend_scoped() {
        let truck = BackendId::new("truck").unwrap();
        let occt = BackendId::new("occt").unwrap();
        let shape = BackendShape::new(truck.clone(), 42_u64);
        assert_eq!(shape.downcast_ref::<u64>(), Some(&42));
        assert!(shape.ensure_backend(&truck).is_ok());
        assert_eq!(
            shape.ensure_backend(&occt),
            Err(KernelError::BackendMismatch {
                expected: occt,
                actual: truck,
            })
        );
    }

    #[test]
    fn serialized_shape_records_backend_and_format_separately() {
        let shape = SerializedShape {
            backend_id: BackendId::new("truck").unwrap(),
            format: "truck-brep-v1".to_owned(),
            backend_version: "0.6.0".to_owned(),
            bytes: vec![1, 2, 3],
        };
        shape.validate().unwrap();
        let encoded = serde_json::to_string(&shape).unwrap();
        let decoded: SerializedShape = serde_json::from_str(&encoded).unwrap();
        assert_eq!(decoded, shape);
    }

    #[test]
    fn planar_face_descriptor_rejects_invalid_topology_counts() {
        let mut descriptor = PlanarFaceDescriptor {
            traversal_hint: 0,
            plane: PlaneFrame3::IDENTITY,
            boundary_loop_count: 1,
            boundary_edge_count: 4,
        };
        descriptor.validate().unwrap();
        descriptor.boundary_edge_count = 0;
        assert!(descriptor.validate().is_err());
    }

    fn boundary_edge(a: [i64; 3], b: [i64; 3]) -> BoundaryEdgeDescriptor {
        BoundaryEdgeDescriptor {
            curve_family: BoundaryCurveFamily::Line,
            sampled_points_nm: vec![a, b],
        }
    }

    fn triangle_boundary() -> BoundaryLoopDescriptor {
        BoundaryLoopDescriptor {
            edges: vec![
                boundary_edge([0, 0, 0], [1_000_000_000, 0, 0]),
                boundary_edge([1_000_000_000, 0, 0], [0, 1_000_000_000, 0]),
                boundary_edge([0, 1_000_000_000, 0], [0, 0, 0]),
            ],
        }
    }

    #[test]
    fn linear_canonical_rotation_matches_brute_force_reference() {
        fn check_sequences(prefix: &mut Vec<u8>, remaining: usize) {
            if remaining == 0 {
                let actual = canonical_rotation(prefix.clone());
                let expected = (0..prefix.len())
                    .map(|offset| {
                        prefix[offset..]
                            .iter()
                            .chain(prefix[..offset].iter())
                            .copied()
                            .collect::<Vec<_>>()
                    })
                    .min()
                    .unwrap_or_default();
                assert_eq!(actual, expected, "input: {prefix:?}");
                return;
            }
            for value in 0..3 {
                prefix.push(value);
                check_sequences(prefix, remaining - 1);
                prefix.pop();
            }
        }

        for length in 0..=7 {
            check_sequences(&mut Vec::new(), length);
        }
    }

    #[test]
    fn face_signature_is_invariant_to_loop_rotation_and_reversal() {
        let original = triangle_boundary();
        let rotated = BoundaryLoopDescriptor {
            edges: vec![
                original.edges[1].clone(),
                original.edges[2].clone(),
                original.edges[0].clone(),
            ],
        };
        let reversed = BoundaryLoopDescriptor {
            edges: original
                .edges
                .iter()
                .rev()
                .map(BoundaryEdgeDescriptor::reversed)
                .collect(),
        };
        let adjacency = [
            AdjacentSurfaceFamily::Plane,
            AdjacentSurfaceFamily::Cylinder,
        ];
        let first = FaceTopologySignature::new(&[original], &adjacency).unwrap();
        let second = FaceTopologySignature::new(&[rotated], &adjacency).unwrap();
        let third = FaceTopologySignature::new(&[reversed], &adjacency).unwrap();
        assert_eq!(first, second);
        assert_eq!(first, third);
    }

    #[test]
    fn face_signature_resolution_reports_missing_unique_and_ambiguous_matches() {
        let signature =
            FaceTopologySignature::new(&[triangle_boundary()], &[AdjacentSurfaceFamily::Plane])
                .unwrap();
        assert_eq!(
            resolve_face_signature(&signature, &[]),
            FaceSignatureMatch::NotFound
        );
        assert_eq!(
            resolve_face_signature(&signature, &[signature.clone()]),
            FaceSignatureMatch::Unique(0)
        );
        assert_eq!(
            resolve_face_signature(&signature, &[signature.clone(), signature.clone()]),
            FaceSignatureMatch::Ambiguous(2)
        );
    }

    #[test]
    fn face_signature_rejects_disconnected_boundary_edges() {
        let invalid = BoundaryLoopDescriptor {
            edges: vec![
                boundary_edge([0, 0, 0], [1, 0, 0]),
                boundary_edge([2, 0, 0], [0, 0, 0]),
            ],
        };
        assert!(FaceTopologySignature::new(&[invalid], &[]).is_err());
    }

    #[test]
    fn face_signature_rejects_edges_without_enough_samples() {
        let invalid = BoundaryLoopDescriptor {
            edges: vec![BoundaryEdgeDescriptor {
                curve_family: BoundaryCurveFamily::Spline,
                sampled_points_nm: vec![[0, 0, 0]],
            }],
        };
        assert!(FaceTopologySignature::new(&[invalid], &[]).is_err());
    }

    #[test]
    fn plane_frame_validates_right_handed_orthonormal_basis() {
        let plane = PlaneFrame3::IDENTITY;
        plane.validate().unwrap();
        assert_eq!(plane.map_point([0.25, 0.5]), [0.25, 0.5, 0.0]);
        assert_eq!(plane.map_direction([0.0, 0.0, -1.0]), [0.0, 0.0, -1.0]);
    }

    #[test]
    fn plane_frame_rejects_left_handed_non_orthogonal_and_non_finite_basis() {
        let mut plane = PlaneFrame3::IDENTITY;
        plane.normal_unit = [0.0, 0.0, -1.0];
        assert!(plane.validate().is_err());

        let mut plane = PlaneFrame3::IDENTITY;
        plane.y_axis_unit = [1.0, 1.0, 0.0];
        assert!(plane.validate().is_err());

        let mut plane = PlaneFrame3::IDENTITY;
        plane.origin_m[0] = f64::NAN;
        assert!(plane.validate().is_err());
    }

    #[test]
    fn extrusion_contract_accepts_a_closed_polygon() {
        valid_extrude_request().validate().unwrap();
    }

    #[test]
    fn extrusion_contract_rejects_an_open_profile_and_non_unit_direction() {
        let mut request = valid_extrude_request();
        request.outer_boundary.segments.pop();
        assert!(request.validate().is_err());

        let mut request = valid_extrude_request();
        request.direction_unit = [0.0, 0.0, 2.0];
        assert!(request.validate().is_err());
    }

    #[test]
    fn profile_loop_rejects_invalid_tolerances() {
        let profile = triangle_loop();
        assert!(profile.validate(0.0).is_err());
        assert!(profile.validate(f64::NAN).is_err());
        assert!(profile.validate(f64::INFINITY).is_err());
    }

    #[test]
    fn a_single_full_circle_is_a_valid_analytic_loop() {
        let profile = ProfileLoop2d {
            segments: vec![ProfileSegment2d::CircularArc {
                center_m: [0.0, 0.0],
                radius_m: 0.5,
                start_angle_rad: 0.0,
                sweep_angle_rad: std::f64::consts::TAU,
            }],
        };
        profile.validate(1.0e-9).unwrap();
    }

    #[test]
    fn tessellation_and_shape_validation_reject_invalid_results() {
        let mesh = TriangleMesh {
            positions_m: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            indices: vec![0, 1, 2],
        };
        mesh.validate().unwrap();

        let invalid = TriangleMesh {
            positions_m: vec![[0.0, 0.0, 0.0]],
            indices: vec![0, 1, 2],
        };
        assert_eq!(invalid.validate(), Err(KernelError::InvalidMesh));

        let report = ShapeValidation {
            is_valid: true,
            solid_count: 1,
            volume_m3: Some(1.0),
            bounds: Some(Aabb3 {
                minimum_m: [0.0, 0.0, 0.0],
                maximum_m: [1.0, 1.0, 1.0],
            }),
            diagnostics: Vec::new(),
        };
        report.validate().unwrap();
    }
}
