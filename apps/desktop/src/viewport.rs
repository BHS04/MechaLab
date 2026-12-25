use std::{
    collections::{HashMap, HashSet},
    sync::Arc,
    time::Instant,
};

use eframe::egui::{self, Align2, Color32, FontId, PointerButton, Stroke, Vec2};
use mecha_application::{
    SketchQueryTolerance, SketchResidualUnit, WorkplaneFrame, evaluate_sketch_constraint,
    resolve_sketch_point_reference, snap_workplane_coordinates,
};
#[cfg(test)]
use mecha_domain::SketchEntity;
use mecha_domain::{
    AssemblyBody, Component, GeometryAsset, GeometryFaceAppearance, ProjectDocument, Sketch,
    SketchConstraint, SketchConstraintKind, SketchGeometry, SketchPointReference, Transform,
};
use sha2::{Digest, Sha256};
use uuid::Uuid;

use crate::geometry_snap::{
    SnapCandidate, SnapFeatureMask, SnapQueryAccumulator, SnapQuerySettings, SnapTriangle,
};
use crate::viewport_gpu::{
    GpuMeshInstance, GpuMeshKey, GpuMeshUpload, GpuPickRequest, GpuViewportRenderer,
    ViewportDrawData,
};

const MESH_MAGIC: &[u8; 8] = b"MLMESH01";
const MESH_HEADER_BYTES: usize = 24;
const MAX_VIEWPORT_VERTICES: usize = 20_000_000;
const MAX_VIEWPORT_INDICES: usize = 60_000_000;
pub const MAX_VIEWPORT_TRIANGLES_PER_ASSET: usize = 100_000;
pub const MAX_VIEWPORT_CACHED_TRIANGLES: usize = 1_000_000;
pub const MAX_CPU_VIEWPORT_TRIANGLES_PER_FRAME: usize = 50_000;

pub(crate) fn least_recently_visible_asset(
    candidates: impl IntoIterator<Item = Uuid>,
    last_used_frame: &HashMap<Uuid, u64>,
    protected_asset_id: Option<Uuid>,
) -> Option<Uuid> {
    candidates
        .into_iter()
        .filter(|asset_id| Some(*asset_id) != protected_asset_id)
        .min_by_key(|asset_id| {
            (
                last_used_frame.get(asset_id).copied().unwrap_or(0),
                *asset_id,
            )
        })
}

pub fn viewport_mesh_target_triangle_budget(source_index_count: u64) -> usize {
    usize::try_from(source_index_count / 3)
        .unwrap_or(MAX_VIEWPORT_TRIANGLES_PER_ASSET)
        .min(MAX_VIEWPORT_TRIANGLES_PER_ASSET)
}

pub fn viewport_mesh_decode_budget(cached_triangles: usize, reserved_triangles: usize) -> usize {
    MAX_VIEWPORT_CACHED_TRIANGLES
        .saturating_sub(cached_triangles.saturating_add(reserved_triangles))
        .min(MAX_VIEWPORT_TRIANGLES_PER_ASSET)
}
const MAX_VIEWPORT_TRIANGLES_PER_FRAME: usize = crate::viewport_gpu::MAX_GPU_VIEWPORT_TRIANGLES;
const MAX_REFERENCE_FRAME_MARKERS: usize = 256;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum CpuPreviewQuality {
    Fast,
    #[default]
    Balanced,
    Detailed,
}

impl CpuPreviewQuality {
    const fn triangle_budget(self) -> usize {
        match self {
            Self::Fast => 10_000,
            Self::Balanced => 25_000,
            Self::Detailed => MAX_CPU_VIEWPORT_TRIANGLES_PER_FRAME,
        }
    }
}

fn viewport_triangle_budget(gpu_available: bool, cpu_quality: CpuPreviewQuality) -> usize {
    if gpu_available {
        MAX_VIEWPORT_TRIANGLES_PER_FRAME
    } else {
        cpu_quality
            .triangle_budget()
            .min(MAX_CPU_VIEWPORT_TRIANGLES_PER_FRAME)
    }
}

fn cpu_triangle_lod_for_budget(
    triangle_count: usize,
    remaining_budget: usize,
) -> Option<(usize, usize)> {
    if triangle_count == 0 || remaining_budget == 0 {
        return None;
    }
    let stride = triangle_count.div_ceil(remaining_budget).max(1);
    let display_triangle_count = triangle_count.div_ceil(stride).min(remaining_budget);
    Some((stride, display_triangle_count))
}

fn cpu_triangle_budget_share(remaining_budget: usize, remaining_targets: usize) -> Option<usize> {
    if remaining_budget == 0 || remaining_targets == 0 {
        return None;
    }
    Some(remaining_budget.div_ceil(remaining_targets).max(1))
}

#[derive(Clone, Copy, Debug)]
struct ViewportTriangle {
    points: [[f32; 3]; 3],
    base_color: Color32,
}

const BVH_LEAF_TRIANGLES: usize = 8;
const BVH_STACK_CAPACITY: usize = 64;

#[derive(Clone, Copy, Debug, Default)]
struct TriangleBvhNode {
    bounds_min: [f32; 3],
    bounds_max: [f32; 3],
    left_child: u32,
    right_child: u32,
    first_triangle: u32,
    triangle_count: u32,
    subtree_triangle_count: u32,
}

#[derive(Clone, Debug, Default)]
struct TriangleBvh {
    nodes: Vec<TriangleBvhNode>,
    triangle_order: Vec<u32>,
    build_time_ms: f64,
}

trait BvhTraversalObserver {
    fn node_visited(&mut self);
    fn triangle_tested(&mut self);
}

#[derive(Default)]
struct NoBvhTraversalObserver;

impl BvhTraversalObserver for NoBvhTraversalObserver {
    #[inline(always)]
    fn node_visited(&mut self) {}

    #[inline(always)]
    fn triangle_tested(&mut self) {}
}

#[derive(Clone, Copy, Debug, Default)]
struct BvhTraversalStats {
    nodes_visited: usize,
    triangles_tested: usize,
}

impl BvhTraversalObserver for BvhTraversalStats {
    fn node_visited(&mut self) {
        self.nodes_visited += 1;
    }

    fn triangle_tested(&mut self) {
        self.triangles_tested += 1;
    }
}

impl TriangleBvh {
    fn build(triangles: &[ViewportTriangle]) -> Self {
        let Ok(triangle_count) = u32::try_from(triangles.len()) else {
            return Self::default();
        };
        if triangle_count == 0 {
            return Self::default();
        }
        let build_started = Instant::now();

        fn triangle_centroid(triangle: &ViewportTriangle, axis: usize) -> f32 {
            triangle.points[0][axis] / 3.0
                + triangle.points[1][axis] / 3.0
                + triangle.points[2][axis] / 3.0
        }

        fn build_node(
            triangles: &[ViewportTriangle],
            triangle_order: &mut [u32],
            first_triangle: u32,
            nodes: &mut Vec<TriangleBvhNode>,
        ) -> u32 {
            let node_index = nodes.len() as u32;
            nodes.push(TriangleBvhNode::default());

            let mut bounds_min = [f32::INFINITY; 3];
            let mut bounds_max = [f32::NEG_INFINITY; 3];
            let mut centroid_min = [f32::INFINITY; 3];
            let mut centroid_max = [f32::NEG_INFINITY; 3];
            for &triangle_index in triangle_order.iter() {
                let triangle = &triangles[triangle_index as usize];
                for point in triangle.points {
                    for axis in 0..3 {
                        bounds_min[axis] = bounds_min[axis].min(point[axis]);
                        bounds_max[axis] = bounds_max[axis].max(point[axis]);
                    }
                }
                for axis in 0..3 {
                    let centroid = triangle_centroid(triangle, axis);
                    centroid_min[axis] = centroid_min[axis].min(centroid);
                    centroid_max[axis] = centroid_max[axis].max(centroid);
                }
            }

            let mut node = TriangleBvhNode {
                bounds_min,
                bounds_max,
                first_triangle,
                subtree_triangle_count: triangle_order.len() as u32,
                ..Default::default()
            };
            if triangle_order.len() <= BVH_LEAF_TRIANGLES {
                node.first_triangle = first_triangle;
                node.triangle_count = triangle_order.len() as u32;
            } else {
                let axis = (0..3)
                    .max_by(|&left, &right| {
                        (centroid_max[left] - centroid_min[left])
                            .total_cmp(&(centroid_max[right] - centroid_min[right]))
                    })
                    .unwrap_or(0);
                let midpoint = triangle_order.len() / 2;
                triangle_order.select_nth_unstable_by(midpoint, |left, right| {
                    triangle_centroid(&triangles[*left as usize], axis)
                        .total_cmp(&triangle_centroid(&triangles[*right as usize], axis))
                        .then_with(|| left.cmp(right))
                });
                let (left, right) = triangle_order.split_at_mut(midpoint);
                node.left_child = build_node(triangles, left, first_triangle, nodes);
                node.right_child =
                    build_node(triangles, right, first_triangle + midpoint as u32, nodes);
            }
            nodes[node_index as usize] = node;
            node_index
        }

        let mut triangle_order: Vec<u32> = (0..triangle_count).collect();
        let estimated_nodes = triangle_order.len().div_ceil(BVH_LEAF_TRIANGLES) * 2;
        let mut nodes = Vec::with_capacity(estimated_nodes);
        build_node(triangles, &mut triangle_order, 0, &mut nodes);
        Self {
            nodes,
            triangle_order,
            build_time_ms: build_started.elapsed().as_secs_f64() * 1_000.0,
        }
    }

    fn intersect_ray(
        &self,
        triangles: &[ViewportTriangle],
        ray_origin: [f64; 3],
        ray_direction: [f64; 3],
        triangle_stride: usize,
    ) -> Option<f64> {
        let mut observer = NoBvhTraversalObserver;
        self.intersect_ray_impl(
            triangles,
            ray_origin,
            ray_direction,
            triangle_stride,
            &mut observer,
        )
    }

    fn intersect_ray_with_stats(
        &self,
        triangles: &[ViewportTriangle],
        ray_origin: [f64; 3],
        ray_direction: [f64; 3],
        triangle_stride: usize,
    ) -> (Option<f64>, BvhTraversalStats) {
        let mut stats = BvhTraversalStats::default();
        let depth = self.intersect_ray_impl(
            triangles,
            ray_origin,
            ray_direction,
            triangle_stride,
            &mut stats,
        );
        (depth, stats)
    }

    fn intersect_ray_impl(
        &self,
        triangles: &[ViewportTriangle],
        ray_origin: [f64; 3],
        ray_direction: [f64; 3],
        triangle_stride: usize,
        observer: &mut impl BvhTraversalObserver,
    ) -> Option<f64> {
        if self.nodes.is_empty() || triangle_stride == 0 {
            return None;
        }

        let mut stack = [0_u32; BVH_STACK_CAPACITY];
        let mut stack_len = 1usize;
        let mut best_depth: Option<f64> = None;

        while stack_len > 0 {
            stack_len -= 1;
            let node_index = stack[stack_len] as usize;
            let Some(node) = self.nodes.get(node_index) else {
                continue;
            };
            if !bvh_node_has_lod_sample(node, triangle_stride) {
                continue;
            }
            observer.node_visited();
            let Some(bounds_far_depth) =
                ray_aabb_far_depth(ray_origin, ray_direction, node.bounds_min, node.bounds_max)
            else {
                continue;
            };
            if best_depth.is_some_and(|best| bounds_far_depth <= best) {
                continue;
            }

            if node.triangle_count > 0 {
                let end = node.first_triangle.saturating_add(node.triangle_count);
                for order_index in node.first_triangle..end {
                    let Some(&triangle_index) = self.triangle_order.get(order_index as usize)
                    else {
                        continue;
                    };
                    // LOD is sampled in the BVH's spatially grouped order,
                    // which is the same sequence used by the CPU painter.
                    if !(order_index as usize).is_multiple_of(triangle_stride) {
                        continue;
                    }
                    let Some(triangle) = triangles.get(triangle_index as usize) else {
                        continue;
                    };
                    observer.triangle_tested();
                    if let Some(depth) =
                        ray_triangle_depth(ray_origin, ray_direction, triangle.points)
                        && best_depth.is_none_or(|best| depth > best)
                    {
                        best_depth = Some(depth);
                    }
                }
                continue;
            }

            let left = node.left_child as usize;
            let right = node.right_child as usize;
            let left_far = self.nodes.get(left).and_then(|child| {
                bvh_node_has_lod_sample(child, triangle_stride).then(|| {
                    ray_aabb_far_depth(
                        ray_origin,
                        ray_direction,
                        child.bounds_min,
                        child.bounds_max,
                    )
                })?
            });
            let right_far = self.nodes.get(right).and_then(|child| {
                bvh_node_has_lod_sample(child, triangle_stride).then(|| {
                    ray_aabb_far_depth(
                        ray_origin,
                        ray_direction,
                        child.bounds_min,
                        child.bounds_max,
                    )
                })?
            });

            // Visit the child with the largest possible depth first. This
            // tightens the best hit early and improves subsequent AABB pruning.
            let ordered_children = match (left_far, right_far) {
                (Some(left_depth), Some(right_depth)) if left_depth >= right_depth => {
                    [Some(right as u32), Some(left as u32)]
                }
                (Some(_), Some(_)) => [Some(left as u32), Some(right as u32)],
                (Some(_), None) => [Some(left as u32), None],
                (None, Some(_)) => [Some(right as u32), None],
                (None, None) => [None, None],
            };
            for child in ordered_children.into_iter().flatten() {
                if stack_len < BVH_STACK_CAPACITY {
                    stack[stack_len] = child;
                    stack_len += 1;
                }
            }
        }

        best_depth
    }
}

fn bvh_node_has_lod_sample(node: &TriangleBvhNode, triangle_stride: usize) -> bool {
    if triangle_stride <= 1 {
        return node.subtree_triangle_count > 0;
    }
    if node.subtree_triangle_count == 0 {
        return false;
    }
    let first = node.first_triangle as usize;
    let end = first.saturating_add(node.subtree_triangle_count as usize);
    first
        .div_ceil(triangle_stride)
        .saturating_mul(triangle_stride)
        < end
}

fn ray_aabb_far_depth(
    ray_origin: [f64; 3],
    ray_direction: [f64; 3],
    bounds_min: [f32; 3],
    bounds_max: [f32; 3],
) -> Option<f64> {
    let mut near_depth = f64::NEG_INFINITY;
    let mut far_depth = f64::INFINITY;
    for axis in 0..3 {
        let origin = ray_origin[axis];
        let direction = ray_direction[axis];
        let min = f64::from(bounds_min[axis]);
        let max = f64::from(bounds_max[axis]);
        if direction == 0.0 {
            if origin < min || origin > max {
                return None;
            }
            continue;
        }
        let first = (min - origin) / direction;
        let second = (max - origin) / direction;
        near_depth = near_depth.max(first.min(second));
        far_depth = far_depth.min(first.max(second));
        if near_depth > far_depth {
            return None;
        }
    }
    far_depth.is_finite().then_some(far_depth)
}

fn ray_triangle_depth(
    ray_origin: [f64; 3],
    ray_direction: [f64; 3],
    points: [[f32; 3]; 3],
) -> Option<f64> {
    let a = points[0].map(f64::from);
    let b = points[1].map(f64::from);
    let c = points[2].map(f64::from);
    let edge_a = sub(b, a);
    let edge_b = sub(c, a);
    let p = cross(ray_direction, edge_b);
    let determinant = dot(edge_a, p);
    let determinant_scale = dot(edge_a, edge_a).sqrt()
        * dot(edge_b, edge_b).sqrt()
        * dot(ray_direction, ray_direction).sqrt();
    if !determinant.is_finite()
        || !determinant_scale.is_finite()
        || determinant_scale <= f64::MIN_POSITIVE
        || determinant.abs() <= determinant_scale * 1.0e-12
    {
        return None;
    }
    let inverse_determinant = 1.0 / determinant;
    let offset = sub(ray_origin, a);
    let u = dot(offset, p) * inverse_determinant;
    if !(-1.0e-9..=1.0 + 1.0e-9).contains(&u) {
        return None;
    }
    let q = cross(offset, edge_a);
    let v = dot(ray_direction, q) * inverse_determinant;
    if v < -1.0e-9 || u + v > 1.0 + 1.0e-9 {
        return None;
    }
    let depth = dot(edge_b, q) * inverse_determinant;
    depth.is_finite().then_some(depth)
}

#[derive(Clone, Debug)]
pub struct ViewportMesh {
    pub source_sha256: String,
    face_appearance_sha256: String,
    triangles: Vec<ViewportTriangle>,
    bvh: TriangleBvh,
    source_triangle_count: usize,
    display_lod_stride: usize,
    local_bounds_min: [f64; 3],
    local_bounds_max: [f64; 3],
}

impl ViewportMesh {
    /// Complete source vertex envelope, independent of display triangle LOD.
    pub fn measurement_bounds(&self) -> mecha_application::live_measurement::CachedMeshBounds<'_> {
        mecha_application::live_measurement::CachedMeshBounds {
            mesh_sha256: &self.source_sha256,
            min_m: self.local_bounds_min,
            max_m: self.local_bounds_max,
        }
    }

    /// Returns the allocated heap payload owned by the mesh and its BVH.
    /// This excludes HashMap buckets, allocator metadata, and GPU resources.
    fn estimated_heap_payload_bytes(&self) -> usize {
        self.triangles
            .capacity()
            .saturating_mul(std::mem::size_of::<ViewportTriangle>())
            .saturating_add(
                self.bvh
                    .nodes
                    .capacity()
                    .saturating_mul(std::mem::size_of::<TriangleBvhNode>()),
            )
            .saturating_add(
                self.bvh
                    .triangle_order
                    .capacity()
                    .saturating_mul(std::mem::size_of::<u32>()),
            )
            .saturating_add(self.source_sha256.capacity())
            .saturating_add(self.face_appearance_sha256.capacity())
    }

    #[cfg(test)]
    pub fn decode(asset: &GeometryAsset, bytes: &[u8]) -> Result<Self, String> {
        Self::decode_with_budget(asset, bytes, MAX_VIEWPORT_TRIANGLES_PER_ASSET)
    }

    pub fn decode_with_budget(
        asset: &GeometryAsset,
        bytes: &[u8],
        triangle_budget: usize,
    ) -> Result<Self, String> {
        Self::decode_metadata_with_budget(
            &asset.mesh_sha256,
            asset.mesh_byte_length,
            asset.vertex_count,
            asset.index_count,
            &asset.face_appearances,
            bytes,
            triangle_budget,
        )
    }

    pub fn decode_generated_with_budget(
        asset: &mecha_domain::GeneratedGeometryAsset,
        bytes: &[u8],
        triangle_budget: usize,
    ) -> Result<Self, String> {
        Self::decode_metadata_with_budget(
            &asset.mesh_sha256,
            asset.mesh_byte_length,
            asset.vertex_count,
            asset.index_count,
            &asset.face_appearances,
            bytes,
            triangle_budget,
        )
    }

    fn decode_metadata_with_budget(
        mesh_sha256: &str,
        mesh_byte_length: u64,
        vertex_count_expected: u64,
        index_count_expected: u64,
        face_appearances: &[mecha_domain::GeometryFaceAppearance],
        bytes: &[u8],
        triangle_budget: usize,
    ) -> Result<Self, String> {
        if triangle_budget == 0 {
            return Err("viewport triangle budget is zero".to_owned());
        }
        let triangle_budget = triangle_budget.min(MAX_VIEWPORT_TRIANGLES_PER_ASSET);
        if bytes.len() as u64 != mesh_byte_length {
            return Err(format!(
                "mesh {} has {} bytes; manifest expects {}",
                mesh_sha256,
                bytes.len(),
                mesh_byte_length
            ));
        }
        if bytes.get(..8) != Some(MESH_MAGIC) || bytes.len() < MESH_HEADER_BYTES {
            return Err("mesh header is invalid".to_owned());
        }

        let vertex_count = usize::try_from(read_u64(bytes, 8)?)
            .map_err(|_| "mesh vertex count exceeds addressable memory".to_owned())?;
        let index_count = usize::try_from(read_u64(bytes, 16)?)
            .map_err(|_| "mesh index count exceeds addressable memory".to_owned())?;
        if vertex_count == 0
            || index_count == 0
            || !index_count.is_multiple_of(3)
            || vertex_count > MAX_VIEWPORT_VERTICES
            || index_count > MAX_VIEWPORT_INDICES
            || vertex_count as u64 != vertex_count_expected
            || index_count as u64 != index_count_expected
        {
            return Err("mesh counts do not match the validated geometry asset".to_owned());
        }

        let vertex_bytes = vertex_count
            .checked_mul(12)
            .ok_or_else(|| "mesh vertex payload length overflow".to_owned())?;
        let index_bytes = index_count
            .checked_mul(4)
            .ok_or_else(|| "mesh index payload length overflow".to_owned())?;
        let index_start = MESH_HEADER_BYTES
            .checked_add(vertex_bytes)
            .ok_or_else(|| "mesh index offset overflow".to_owned())?;
        let expected_length = index_start
            .checked_add(index_bytes)
            .ok_or_else(|| "mesh payload length overflow".to_owned())?;
        if bytes.len() != expected_length {
            return Err(format!(
                "mesh payload has {} bytes; encoded counts require {expected_length}",
                bytes.len()
            ));
        }

        for appearance in face_appearances {
            if !appearance.is_valid(index_count_expected) {
                return Err(format!(
                    "geometry asset contains an invalid face-appearance range: {}",
                    appearance.source_id
                ));
            }
        }
        let mut appearance_ranges: Vec<_> = face_appearances.iter().collect();
        appearance_ranges.sort_unstable_by_key(|appearance| appearance.first_index);

        let source_triangle_count = index_count / 3;

        // Bounds must describe the complete source mesh, not only triangles
        // sampled into the current display LOD. Also reject non-finite source
        // vertices even when a low LOD would otherwise omit them.
        let mut local_bounds_min = [f64::INFINITY; 3];
        let mut local_bounds_max = [f64::NEG_INFINITY; 3];
        for vertex_index in 0..vertex_count {
            let vertex_offset = MESH_HEADER_BYTES + vertex_index * 12;
            for axis in 0..3 {
                let value = read_f32(bytes, vertex_offset + axis * 4)?;
                if !value.is_finite() {
                    return Err("mesh contains a non-finite vertex".to_owned());
                }
                local_bounds_min[axis] = local_bounds_min[axis].min(f64::from(value));
                local_bounds_max[axis] = local_bounds_max[axis].max(f64::from(value));
            }
        }

        let sampling_stride = source_triangle_count.div_ceil(triangle_budget).max(1);
        let sampled_triangle_count = source_triangle_count.div_ceil(sampling_stride);
        let default_color = srgba_color([0.72, 0.76, 0.82, 1.0]);
        let mut triangles = Vec::with_capacity(sampled_triangle_count);
        let mut appearance_index = 0usize;

        for triangle_index in (0..source_triangle_count).step_by(sampling_stride) {
            let first_index = triangle_index
                .checked_mul(3)
                .ok_or_else(|| "mesh triangle index overflow".to_owned())?;
            let first_index_u64 = first_index as u64;
            while appearance_index < appearance_ranges.len() {
                let appearance = appearance_ranges[appearance_index];
                let end = appearance
                    .first_index
                    .checked_add(appearance.index_count)
                    .ok_or_else(|| "face-appearance range overflow".to_owned())?;
                if first_index_u64 >= end {
                    appearance_index += 1;
                } else {
                    break;
                }
            }
            let color = appearance_ranges
                .get(appearance_index)
                .filter(|appearance| {
                    appearance.first_index <= first_index_u64
                        && first_index_u64 < appearance.first_index + appearance.index_count
                })
                .map(|appearance| srgba_color(appearance.base_color_srgba))
                .unwrap_or(default_color);

            let mut points = [[0.0_f32; 3]; 3];
            for (corner, point) in points.iter_mut().enumerate() {
                let index_offset = index_start + (first_index + corner) * 4;
                let vertex_index = read_u32(bytes, index_offset)? as usize;
                if vertex_index >= vertex_count {
                    return Err(format!(
                        "mesh index {vertex_index} is outside the vertex buffer"
                    ));
                }
                let vertex_offset = MESH_HEADER_BYTES + vertex_index * 12;
                for (axis, coordinate) in point.iter_mut().enumerate() {
                    let value = read_f32(bytes, vertex_offset + axis * 4)?;
                    if !value.is_finite() {
                        return Err("mesh contains a non-finite vertex".to_owned());
                    }
                    *coordinate = value;
                }
            }
            triangles.push(ViewportTriangle {
                points,
                base_color: color,
            });
        }

        let bvh = TriangleBvh::build(&triangles);
        Ok(Self {
            source_sha256: mesh_sha256.to_owned(),
            face_appearance_sha256: face_appearance_digest(face_appearances),
            triangles,
            bvh,
            source_triangle_count,
            display_lod_stride: sampling_stride,
            local_bounds_min,
            local_bounds_max,
        })
    }

    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    pub fn source_triangle_count(&self) -> usize {
        self.source_triangle_count
    }

    fn to_gpu_upload(&self, key: GpuMeshKey) -> Option<GpuMeshUpload> {
        let vertex_count = self.triangles.len().checked_mul(3)?;
        let vertex_count = u32::try_from(vertex_count).ok()?;
        let byte_count = self.triangles.len().checked_mul(3)?.checked_mul(40)?;
        let mut vertex_bytes = Vec::with_capacity(byte_count);

        for triangle in &self.triangles {
            let a = triangle.points[0];
            let b = triangle.points[1];
            let c = triangle.points[2];
            let edge_a = [
                f64::from(b[0] - a[0]),
                f64::from(b[1] - a[1]),
                f64::from(b[2] - a[2]),
            ];
            let edge_b = [
                f64::from(c[0] - a[0]),
                f64::from(c[1] - a[1]),
                f64::from(c[2] - a[2]),
            ];
            let normal = normalize(cross(edge_a, edge_b));
            for point in triangle.points {
                for coordinate in point {
                    vertex_bytes.extend_from_slice(&coordinate.to_le_bytes());
                }
                for coordinate in normal {
                    vertex_bytes.extend_from_slice(&(coordinate as f32).to_le_bytes());
                }
                for channel in triangle.base_color.to_srgba_unmultiplied() {
                    vertex_bytes.extend_from_slice(&(f32::from(channel) / 255.0).to_le_bytes());
                }
            }
        }

        Some(GpuMeshUpload {
            key,
            vertex_bytes,
            vertex_count,
        })
    }
}

fn face_appearance_digest(appearances: &[GeometryFaceAppearance]) -> String {
    let mut canonical: Vec<_> = appearances.iter().collect();
    canonical.sort_unstable_by(|left, right| {
        left.first_index
            .cmp(&right.first_index)
            .then_with(|| left.index_count.cmp(&right.index_count))
            .then_with(|| {
                left.base_color_srgba
                    .map(f32::to_bits)
                    .cmp(&right.base_color_srgba.map(f32::to_bits))
            })
    });

    let mut digest = Sha256::new();
    digest.update(b"mechalab-face-appearance-v1");
    for appearance in canonical {
        digest.update(appearance.first_index.to_le_bytes());
        digest.update(appearance.index_count.to_le_bytes());
        for channel in appearance.base_color_srgba {
            digest.update(channel.to_bits().to_le_bytes());
        }
    }
    format!("{:x}", digest.finalize())
}

fn read_u64(bytes: &[u8], offset: usize) -> Result<u64, String> {
    let slice = bytes
        .get(offset..offset + 8)
        .ok_or_else(|| "mesh header is truncated".to_owned())?;
    Ok(u64::from_le_bytes(
        slice
            .try_into()
            .map_err(|_| "mesh header is truncated".to_owned())?,
    ))
}

fn read_u32(bytes: &[u8], offset: usize) -> Result<u32, String> {
    let slice = bytes
        .get(offset..offset + 4)
        .ok_or_else(|| "mesh index payload is truncated".to_owned())?;
    Ok(u32::from_le_bytes(slice.try_into().map_err(|_| {
        "mesh index payload is truncated".to_owned()
    })?))
}

fn read_f32(bytes: &[u8], offset: usize) -> Result<f32, String> {
    let slice = bytes
        .get(offset..offset + 4)
        .ok_or_else(|| "mesh vertex is truncated".to_owned())?;
    Ok(f32::from_le_bytes(
        slice
            .try_into()
            .map_err(|_| "mesh vertex is truncated".to_owned())?,
    ))
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CameraPreset {
    Isometric,
    Top,
    Front,
    Right,
}

const PERFORMANCE_SAMPLE_CAPACITY: usize = 120;

#[derive(Clone, Copy, Debug)]
struct RollingTimings {
    values_ms: [f64; PERFORMANCE_SAMPLE_CAPACITY],
    len: usize,
    next: usize,
}

impl Default for RollingTimings {
    fn default() -> Self {
        Self {
            values_ms: [0.0; PERFORMANCE_SAMPLE_CAPACITY],
            len: 0,
            next: 0,
        }
    }
}

impl RollingTimings {
    fn push(&mut self, sample_ms: f64) {
        if !sample_ms.is_finite() || sample_ms < 0.0 {
            return;
        }
        self.values_ms[self.next] = sample_ms;
        self.next = (self.next + 1) % PERFORMANCE_SAMPLE_CAPACITY;
        self.len = (self.len + 1).min(PERFORMANCE_SAMPLE_CAPACITY);
    }

    fn percentile_ms(&self, percentile: usize) -> Option<f64> {
        if self.len == 0 {
            return None;
        }
        let mut ordered = self.values_ms;
        ordered[..self.len].sort_unstable_by(f64::total_cmp);
        let percentile = percentile.clamp(1, 100);
        let index = (self.len * percentile).div_ceil(100).saturating_sub(1);
        Some(ordered[index.min(self.len - 1)])
    }

    fn p95_ms(&self) -> Option<f64> {
        self.percentile_ms(95)
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct ViewportPerformanceStats {
    frame_time_ms: f64,
    frame_timings: RollingTimings,
    source_triangles: usize,
    display_triangles: usize,
    cached_bvh_build_ms: f64,
    cached_mesh_payload_bytes: usize,
    cpu_scratch_payload_bytes: usize,
    last_cpu_pick_ms: Option<f64>,
    cpu_pick_timings: RollingTimings,
    last_gpu_pick_ms: Option<f64>,
    last_bvh_nodes_visited: usize,
    last_bvh_triangles_tested: usize,
}

#[derive(Clone, Copy, Default)]
struct ViewportFrameMetrics {
    frame_started: Option<Instant>,
    source_triangles: usize,
    display_triangles: usize,
    cached_bvh_build_ms: f64,
    cached_mesh_payload_bytes: usize,
    cpu_scratch_payload_bytes: usize,
    last_cpu_pick_ms: Option<f64>,
    bvh_stats: BvhTraversalStats,
}

#[derive(Clone, Copy, Debug)]
pub struct ViewportCamera {
    pub yaw: f64,
    pub pitch: f64,
    pub zoom: f64,
    pub pan: [f32; 2],
    /// Select display fidelity for machines using the CPU preview.
    pub cpu_preview_quality: CpuPreviewQuality,
    /// Draw a hidden-line-safe outline from the current display triangles.
    pub show_mesh_edges: bool,
    /// Show persisted body-local reference frames as project-space axis triads.
    pub show_reference_frames: bool,
    /// Active view-only workplane; None selects the global XY ground plane.
    pub active_workplane: Option<Uuid>,
    /// Route primary-pointer drags to sketch editing instead of camera orbit.
    pub sketch_editing: bool,
    /// Show or hide the active view-only workplane grid.
    pub show_workplane_grid: bool,
    /// Enable physical workplane and geometry snapping for placement/edit tools.
    pub snap_enabled: bool,
    /// Geometry feature classes considered by viewport snap queries.
    pub snap_features: SnapFeatureMask,
    /// Maximum cursor-to-feature distance accepted by geometry snapping.
    pub snap_tolerance_pixels: f64,
    /// Physical snap interval in millimetres; independent of viewport zoom.
    pub snap_interval_mm: f64,
    /// Enable on-demand viewport timing and BVH traversal diagnostics.
    pub show_performance_overlay: bool,
    performance: ViewportPerformanceStats,
}

impl ViewportCamera {
    pub fn set_preset(&mut self, preset: CameraPreset) {
        let (yaw, pitch) = match preset {
            CameraPreset::Isometric => (0.78, 0.48),
            CameraPreset::Top => (0.0, std::f64::consts::FRAC_PI_2),
            CameraPreset::Front => (0.0, 0.0),
            CameraPreset::Right => (std::f64::consts::FRAC_PI_2, 0.0),
        };
        self.yaw = yaw;
        self.pitch = pitch;
        self.zoom = 1.0;
        self.pan = [0.0, 0.0];
    }
}

impl Default for ViewportCamera {
    fn default() -> Self {
        let mut camera = Self {
            yaw: 0.78,
            pitch: 0.48,
            zoom: 1.0,
            pan: [0.0, 0.0],
            cpu_preview_quality: CpuPreviewQuality::Balanced,
            show_mesh_edges: false,
            show_reference_frames: false,
            active_workplane: None,
            sketch_editing: false,
            show_workplane_grid: true,
            snap_enabled: false,
            snap_features: SnapFeatureMask::default(),
            snap_tolerance_pixels: 10.0,
            snap_interval_mm: 10.0,
            show_performance_overlay: false,
            performance: ViewportPerformanceStats::default(),
        };
        camera.set_preset(CameraPreset::Isometric);
        camera
    }
}

#[derive(Clone, Copy)]
struct ProjectedTriangle {
    points: [egui::Pos2; 3],
    depth: f64,
    draw_order: u32,
    color: Color32,
}

/// Geometry preview requested by the sketch workbench. It contains only the
/// committed anchor points; the moving endpoint is evaluated per viewport frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SketchPreviewKind {
    Point,
    Line,
    Circle,
    Arc,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchPlacementPreview {
    pub kind: SketchPreviewKind,
    pub anchor_m: Option<[f64; 2]>,
    pub arc_start_m: Option<[f64; 2]>,
    pub construction: bool,
}

#[derive(Clone, Copy)]
struct SketchViewportProjection {
    workplane: WorkplaneFrame,
    basis: CameraBasis,
    center: [f64; 2],
    scale: f32,
    screen_center: egui::Pos2,
}

#[derive(Clone, Copy)]
struct SketchEntityDrawOptions<'a> {
    selected_entity: Option<Uuid>,
    included_entities: Option<&'a HashSet<Uuid>>,
    excluded_entities: Option<&'a HashSet<Uuid>>,
    override_color: Option<Color32>,
}

/// Cursor actions exposed by the sketch workbench radial menu.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchRadialAction {
    Select,
    Point,
    Line,
    Circle,
    Arc,
    ToggleConstruction,
    ToggleGridSnap,
    ToggleConstraintAnnotations,
}

/// A non-committed sketch translation shown as a drag ghost.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchDragPreview {
    pub candidate_sketch: Sketch,
    pub moved_entity_ids: Vec<Uuid>,
    pub valid: bool,
    pub satisfied_constraint_count: usize,
    pub constraint_count: usize,
    pub grid_snap_enabled: bool,
}

#[derive(Clone, Copy, Debug)]
struct SketchRadialMenu {
    anchor: egui::Pos2,
}

/// Non-persistent geometry returned by an in-progress feature evaluation.
/// Triangles are expressed in project/world metres and are drawn as a translucent
/// overlay by both render paths; they never enter the document or mesh cache.
#[derive(Clone, Debug, PartialEq)]
pub struct ViewportTransientPreview {
    pub triangles: Vec<[[f64; 3]; 3]>,
    pub valid: bool,
    pub label: String,
}

/// Retained CPU-side viewport working memory. Keep one per desktop viewport so
/// large projected-triangle and hierarchy-cache allocations are reused across frames. Keep one per desktop viewport so
/// large projected-triangle and hierarchy-cache allocations are reused across frames.
#[derive(Default)]
pub struct ViewportScratch {
    projected_triangles: Vec<ProjectedTriangle>,
    cpu_render_targets: Vec<CpuRenderTarget>,
    cpu_pick_targets: Vec<CpuPickTarget>,
    snap_targets: Vec<CpuRenderTarget>,
    snap_query: Option<SnapQueryAccumulator>,
    /// One-frame primary-click position projected onto the active workplane.
    pub pointer_workplane_click: Option<[f64; 2]>,
    /// Geometry feature selected under the pointer, converted to active-workplane coordinates.
    pub pointer_geometry_snap_click: Option<WorkplaneSnapClick>,
    /// Current primary-button drag in active-workplane metres.
    pub pointer_workplane_drag_update: Option<([f64; 2], [f64; 2])>,
    /// Completed primary-button drag in active-workplane metres.
    pub pointer_workplane_drag: Option<([f64; 2], [f64; 2])>,
    /// Action selected from the radial sketch menu.
    pub pointer_sketch_radial_action: Option<SketchRadialAction>,
    /// Sketch-space selection tolerance corresponding to an eight-pixel target.
    pub workplane_pick_tolerance_m: f64,
    active_workplane_drag_start: Option<[f64; 2]>,
    /// Whether the Sketch Workbench owns the radial-menu shortcut.
    pub sketch_radial_menu_enabled: bool,
    /// Active sketch tool highlighted in the radial menu.
    pub sketch_active_tool: Option<SketchRadialAction>,
    /// Construction state used to label and highlight the radial-menu toggle.
    pub sketch_construction_enabled: bool,
    /// Physical grid-snap state used by the sketch radial menu and drag ghost.
    pub sketch_grid_snap_enabled: bool,
    /// Constraint annotation visibility state for the active sketch.
    pub sketch_constraints_visible: bool,
    pub(crate) sketch_constraint_marks: HashMap<Uuid,crate::sketch_constraint_review::Mark>,
    /// Current non-committed solid preview; independent of document history.
    pub transient_preview: Option<ViewportTransientPreview>,
    /// Revision-bound, display-only placement snapshot.
    pub placement_preview: Option<mecha_application::component_placement::PlacementPreview>,
    pub pattern_preview: Option<mecha_application::component_placement::PlacementPreview>,
    #[cfg(feature = "truck-kernel")]
    pub(crate) native_topology_overlay: Option<crate::native_topology_workbench::TopologyOverlay>,
    #[cfg(feature = "truck-kernel")]
    pub(crate) native_topology_pick_scene: Option<crate::native_topology_workbench::PickScene>,
    #[cfg(feature = "truck-kernel")]
    pub(crate) native_topology_pick_event: Option<crate::native_topology_workbench::PickEvent>,
    pub pattern_warning_ids: std::collections::HashSet<Uuid>,
    pub fit_warning_pair: Option<[Uuid;2]>,
    /// Monotonic token used to reject late geometry-worker preview results.
    #[cfg(test)]
    transient_preview_generation: u64,
    sketch_radial_menu: Option<SketchRadialMenu>,
    /// Persistent pointer-move ghost; cleared by the caller when the gesture ends.
    pub sketch_drag_preview: Option<SketchDragPreview>,
    /// Persistent request from the sketch workbench; cleared by the caller when inactive.
    pub sketch_preview: Option<SketchPlacementPreview>,
    /// Sketch whose native entities should be drawn in the viewport.
    pub selected_sketch: Option<Uuid>,
    /// Entity highlighted as selected in the active sketch.
    pub selected_sketch_entity: Option<Uuid>,
    visible_asset_ids: Vec<Uuid>,
    world_transform_cache: ComponentWorldTransformCache,
    transform_path: Vec<Uuid>,
    transform_root_ids: Vec<Uuid>,
    component_indices: HashMap<Uuid, usize>,
    asset_indices: HashMap<Uuid, usize>,
    cpu_outline_mesh: Arc<egui::epaint::Mesh>,
    cpu_render_mesh: Arc<egui::epaint::Mesh>,
}

fn mesh_digest_at(project: &ProjectDocument, index: usize) -> Option<&str> {
    if let Some(asset) = project.geometry_assets.get(index) {
        return Some(&asset.mesh_sha256);
    }
    project
        .generated_geometry_assets
        .get(index.checked_sub(project.geometry_assets.len())?)
        .map(|asset| asset.mesh_sha256.as_str())
}

impl ViewportScratch {
    fn index_assets(&mut self, project: &ProjectDocument) {
        let imported = project.geometry_assets.iter().map(|asset| asset.id);
        let generated = project
            .generated_geometry_assets
            .iter()
            .map(|asset| asset.id);
        self.asset_indices.extend(
            imported
                .chain(generated)
                .enumerate()
                .map(|(index, id)| (id, index)),
        );
    }

    /// Start a preview request. Any result carrying an older token is rejected.
    #[cfg(test)]
    pub fn begin_transient_preview(&mut self) -> u64 {
        self.transient_preview_generation = self.transient_preview_generation.wrapping_add(1);
        self.transient_preview = None;
        self.transient_preview_generation
    }

    /// Publish worker-produced world-space triangles only if the request is current.
    /// The cap prevents an interactive preview from monopolizing low-end CPUs.
    #[cfg(test)]
    pub fn publish_transient_preview(
        &mut self,
        generation: u64,
        triangles: Vec<[[f64; 3]; 3]>,
        valid: bool,
        label: impl Into<String>,
    ) -> bool {
        const MAX_TRANSIENT_PREVIEW_TRIANGLES: usize = 5_000;
        if generation != self.transient_preview_generation
            || triangles.is_empty()
            || triangles.len() > MAX_TRANSIENT_PREVIEW_TRIANGLES
            || triangles
                .iter()
                .flatten()
                .flatten()
                .any(|value| !value.is_finite())
        {
            return false;
        }
        self.transient_preview = Some(ViewportTransientPreview {
            triangles,
            valid,
            label: label.into(),
        });
        true
    }

    /// Cancel the active preview and invalidate every outstanding worker token.
    #[cfg(test)]
    pub fn cancel_transient_preview(&mut self) {
        self.transient_preview_generation = self.transient_preview_generation.wrapping_add(1);
        self.transient_preview = None;
    }

    /// Assets whose cached meshes intersected the viewport and were submitted
    /// for display in the most recently built frame.
    pub fn visible_asset_ids(&self) -> &[Uuid] {
        &self.visible_asset_ids
    }

    /// True only for a scene-mesh submission from the latest viewport draw,
    /// never for a grid, reference-frame annotation, or cached but unused mesh.
    pub(crate) fn smoke_submitted_scene_mesh(&self, gpu: bool) -> bool {
        if gpu {
            !self.visible_asset_ids.is_empty()
        } else {
            !self.projected_triangles.is_empty() && !self.cpu_render_mesh.indices.is_empty()
        }
    }

    fn estimated_heap_payload_bytes(&self) -> usize {
        // Retained element/buffer payload from Vec and HashMap capacity. This
        // excludes hash-table control bytes, allocator metadata, and egui/backend copies.
        let mesh_payload_bytes = |mesh: &egui::epaint::Mesh| {
            mesh.vertices
                .capacity()
                .saturating_mul(std::mem::size_of::<egui::epaint::Vertex>())
                .saturating_add(
                    mesh.indices
                        .capacity()
                        .saturating_mul(std::mem::size_of::<u32>()),
                )
        };
        [
            self.projected_triangles
                .capacity()
                .saturating_mul(std::mem::size_of::<ProjectedTriangle>()),
            self.cpu_render_targets
                .capacity()
                .saturating_mul(std::mem::size_of::<CpuRenderTarget>()),
            self.cpu_pick_targets
                .capacity()
                .saturating_mul(std::mem::size_of::<CpuPickTarget>()),
            self.snap_targets
                .capacity()
                .saturating_mul(std::mem::size_of::<CpuRenderTarget>()),
            self.snap_query
                .as_ref()
                .map_or(0, SnapQueryAccumulator::retained_capacity_bytes),
            self.visible_asset_ids
                .capacity()
                .saturating_mul(std::mem::size_of::<Uuid>()),
            self.transform_path
                .capacity()
                .saturating_mul(std::mem::size_of::<Uuid>()),
            self.transform_root_ids
                .capacity()
                .saturating_mul(std::mem::size_of::<Uuid>()),
            self.component_indices
                .capacity()
                .saturating_mul(std::mem::size_of::<(Uuid, usize)>()),
            self.asset_indices
                .capacity()
                .saturating_mul(std::mem::size_of::<(Uuid, usize)>()),
            self.world_transform_cache
                .entries
                .capacity()
                .saturating_mul(std::mem::size_of::<(Uuid, WorldTransformCacheEntry)>()),
            mesh_payload_bytes(&self.cpu_outline_mesh),
            mesh_payload_bytes(&self.cpu_render_mesh),
        ]
        .into_iter()
        .fold(0usize, usize::saturating_add)
    }

    fn trim_empty_cpu_paint_meshes(&mut self) {
        if Arc::strong_count(&self.cpu_outline_mesh) == 1 {
            prepare_retained_cpu_mesh(Arc::make_mut(&mut self.cpu_outline_mesh), 0, 0);
        }
        if Arc::strong_count(&self.cpu_render_mesh) == 1 {
            prepare_retained_cpu_mesh(Arc::make_mut(&mut self.cpu_render_mesh), 0, 0);
        }
    }

    fn clear_for_frame(&mut self) {
        // clear() retains the allocations so large CPU preview frames do not
        // repeatedly allocate the same projected-triangle and hierarchy buffers.
        self.projected_triangles.clear();
        self.cpu_render_targets.clear();
        self.cpu_pick_targets.clear();
        self.snap_targets.clear();
        #[cfg(feature = "truck-kernel")]
        { self.native_topology_pick_event = None; }
        self.pointer_workplane_click = None;
        self.pointer_geometry_snap_click = None;
        self.pointer_workplane_drag_update = None;
        self.pointer_workplane_drag = None;
        self.pointer_sketch_radial_action = None;
        self.visible_asset_ids.clear();
        self.world_transform_cache.clear();
        self.transform_path.clear();
        self.transform_root_ids.clear();
        self.component_indices.clear();
        self.asset_indices.clear();
        if Arc::strong_count(&self.cpu_outline_mesh) == 1 {
            let mesh = Arc::make_mut(&mut self.cpu_outline_mesh);
            mesh.vertices.clear();
            mesh.indices.clear();
        }
        if Arc::strong_count(&self.cpu_render_mesh) == 1 {
            let mesh = Arc::make_mut(&mut self.cpu_render_mesh);
            mesh.vertices.clear();
            mesh.indices.clear();
        }
    }
}

/// A geometry snap that can be consumed by a planar placement tool.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkplaneSnapClick {
    /// Candidate projected into the active workplane's local coordinates.
    pub coordinates_m: [f64; 2],
    /// Human-readable feature class shown by the viewport.
    pub feature_label: &'static str,
    /// Screen-space distance from the cursor to the selected feature.
    pub distance_pixels: f64,
}

fn draw_sketch_entities(
    painter: &egui::Painter,
    sketch: &Sketch,
    projection: SketchViewportProjection,
    options: SketchEntityDrawOptions<'_>,
) {
    let SketchViewportProjection {
        workplane,
        basis,
        center,
        scale,
        screen_center,
    } = projection;
    let SketchEntityDrawOptions {
        selected_entity,
        included_entities,
        excluded_entities,
        override_color,
    } = options;
    if !scale.is_finite() || scale <= 0.0 {
        return;
    }
    let screen_point = |coordinates: [f64; 2]| {
        let camera = project_camera_point(workplane.point(coordinates[0], coordinates[1]), basis);
        egui::pos2(
            screen_center.x + (camera[0] - center[0]) as f32 * scale,
            screen_center.y - (camera[1] - center[1]) as f32 * scale,
        )
    };

    for entity in &sketch.entities {
        if included_entities.is_some_and(|ids| !ids.contains(&entity.id))
            || excluded_entities.is_some_and(|ids| ids.contains(&entity.id))
        {
            continue;
        }
        let selected = selected_entity == Some(entity.id) && override_color.is_none();
        let color = override_color.unwrap_or_else(|| {
            if selected {
                Color32::from_rgb(255, 220, 90)
            } else if entity.construction {
                Color32::from_rgb(220, 155, 85)
            } else {
                Color32::from_rgb(100, 205, 225)
            }
        });
        let stroke = Stroke::new(
            if selected || override_color.is_some() {
                2.8
            } else {
                1.7
            },
            color,
        );
        match &entity.geometry {
            SketchGeometry::Point { position_m } => {
                let point = screen_point(*position_m);
                painter.circle_filled(point, if selected { 4.5 } else { 3.2 }, color);
                painter.line_segment(
                    [point + Vec2::new(-6.0, 0.0), point + Vec2::new(6.0, 0.0)],
                    stroke,
                );
                painter.line_segment(
                    [point + Vec2::new(0.0, -6.0), point + Vec2::new(0.0, 6.0)],
                    stroke,
                );
            }
            SketchGeometry::LineSegment { start_m, end_m } => {
                painter.line_segment([screen_point(*start_m), screen_point(*end_m)], stroke);
            }
            SketchGeometry::Circle { center_m, radius_m } => {
                let mut previous = screen_point([center_m[0] + radius_m, center_m[1]]);
                for step in 1..=64 {
                    let angle = std::f64::consts::TAU * step as f64 / 64.0;
                    let next = screen_point([
                        center_m[0] + *radius_m * angle.cos(),
                        center_m[1] + *radius_m * angle.sin(),
                    ]);
                    painter.line_segment([previous, next], stroke);
                    previous = next;
                }
            }
            SketchGeometry::Arc {
                center_m,
                radius_m,
                start_angle_rad,
                sweep_angle_rad,
            } => {
                let steps = ((sweep_angle_rad.abs() / std::f64::consts::TAU) * 64.0)
                    .ceil()
                    .max(8.0) as usize;
                let point_at = |step: usize| {
                    let angle = *start_angle_rad + *sweep_angle_rad * step as f64 / steps as f64;
                    screen_point([
                        center_m[0] + *radius_m * angle.cos(),
                        center_m[1] + *radius_m * angle.sin(),
                    ])
                };
                let mut previous = point_at(0);
                for step in 1..=steps {
                    let next = point_at(step);
                    painter.line_segment([previous, next], stroke);
                    previous = next;
                }
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
struct SketchConstraintAnnotation {
    anchor_m: [f64; 2],
    label: String,
}

fn sketch_entity_annotation_center(sketch: &Sketch, entity_id: uuid::Uuid) -> Option<[f64; 2]> {
    let entity = sketch
        .entities
        .iter()
        .find(|entity| entity.id == entity_id)?;
    match &entity.geometry {
        SketchGeometry::Point { position_m } => Some(*position_m),
        SketchGeometry::LineSegment { start_m, end_m } => {
            Some([(start_m[0] + end_m[0]) * 0.5, (start_m[1] + end_m[1]) * 0.5])
        }
        SketchGeometry::Circle { center_m, .. } | SketchGeometry::Arc { center_m, .. } => {
            Some(*center_m)
        }
    }
}

fn sketch_constraint_annotation(
    sketch: &Sketch,
    constraint: &SketchConstraint,
) -> Option<SketchConstraintAnnotation> {
    let annotation = match &constraint.definition {
        SketchConstraintKind::Coincident { first, second } => {
            let first = resolve_sketch_point_reference(sketch, *first).ok()?;
            let second = resolve_sketch_point_reference(sketch, *second).ok()?;
            (
                [first[0] + second[0], first[1] + second[1]],
                "CO".to_owned(),
            )
        }
        SketchConstraintKind::Horizontal { entity_id } => (
            doubled_sketch_entity_center(sketch, *entity_id)?,
            "H".to_owned(),
        ),
        SketchConstraintKind::Vertical { entity_id } => (
            doubled_sketch_entity_center(sketch, *entity_id)?,
            "V".to_owned(),
        ),
        SketchConstraintKind::Parallel {
            first_entity_id,
            second_entity_id,
        } => {
            let first = sketch_entity_annotation_center(sketch, *first_entity_id)?;
            let second = sketch_entity_annotation_center(sketch, *second_entity_id)?;
            (
                [first[0] + second[0], first[1] + second[1]],
                "PAR".to_owned(),
            )
        }
        SketchConstraintKind::Perpendicular {
            first_entity_id,
            second_entity_id,
        } => {
            let first = sketch_entity_annotation_center(sketch, *first_entity_id)?;
            let second = sketch_entity_annotation_center(sketch, *second_entity_id)?;
            (
                [first[0] + second[0], first[1] + second[1]],
                "PERP".to_owned(),
            )
        }
        SketchConstraintKind::Equal {
            first_entity_id,
            second_entity_id,
        } => {
            let first = sketch_entity_annotation_center(sketch, *first_entity_id)?;
            let second = sketch_entity_annotation_center(sketch, *second_entity_id)?;
            (
                [first[0] + second[0], first[1] + second[1]],
                "EQ".to_owned(),
            )
        }
        SketchConstraintKind::Angle {
            first_entity_id,
            second_entity_id,
            angle_rad,
        } => {
            let first = sketch_entity_annotation_center(sketch, *first_entity_id)?;
            let second = sketch_entity_annotation_center(sketch, *second_entity_id)?;
            (
                [first[0] + second[0], first[1] + second[1]],
                format!("{:.1}°", angle_rad.to_degrees()),
            )
        }
        SketchConstraintKind::Distance {
            first,
            second,
            distance_m,
        } => point_pair_annotation(
            sketch,
            *first,
            *second,
            format!("D {:.1} mm", *distance_m * 1_000.0),
        )?,
        SketchConstraintKind::HorizontalDistance {
            first,
            second,
            distance_m,
        } => point_pair_annotation(
            sketch,
            *first,
            *second,
            format!("ΔU {:.1} mm", *distance_m * 1_000.0),
        )?,
        SketchConstraintKind::VerticalDistance {
            first,
            second,
            distance_m,
        } => point_pair_annotation(
            sketch,
            *first,
            *second,
            format!("ΔV {:.1} mm", *distance_m * 1_000.0),
        )?,
        SketchConstraintKind::Radius {
            entity_id,
            radius_m,
        } => {
            let center = sketch_entity_annotation_center(sketch, *entity_id)?;
            let entity = sketch
                .entities
                .iter()
                .find(|entity| entity.id == *entity_id)?;
            let center = match &entity.geometry {
                SketchGeometry::Circle { center_m, .. } | SketchGeometry::Arc { center_m, .. } => {
                    [2.0 * (center_m[0] + *radius_m), 2.0 * center_m[1]]
                }
                _ => [2.0 * center[0], 2.0 * center[1]],
            };
            (center, format!("R {:.1} mm", *radius_m * 1_000.0))
        }
        SketchConstraintKind::Fixed { entity_id, .. } => (
            doubled_sketch_entity_center(sketch, *entity_id)?,
            "FIX".to_owned(),
        ),
    };

    Some(SketchConstraintAnnotation {
        anchor_m: [annotation.0[0] * 0.5, annotation.0[1] * 0.5],
        label: annotation.1,
    })
}

fn doubled_sketch_entity_center(sketch: &Sketch, entity_id: uuid::Uuid) -> Option<[f64; 2]> {
    sketch_entity_annotation_center(sketch, entity_id)
        .map(|center| [2.0 * center[0], 2.0 * center[1]])
}

fn point_pair_annotation(
    sketch: &Sketch,
    first: SketchPointReference,
    second: SketchPointReference,
    label: String,
) -> Option<([f64; 2], String)> {
    let first = resolve_sketch_point_reference(sketch, first).ok()?;
    let second = resolve_sketch_point_reference(sketch, second).ok()?;
    Some(([first[0] + second[0], first[1] + second[1]], label))
}

fn draw_sketch_constraint_annotations(
    painter: &egui::Painter,
    sketch: &Sketch,
    projection: SketchViewportProjection,
) {
    if !projection.scale.is_finite() || projection.scale <= 0.0 {
        return;
    }
    let tolerance = SketchQueryTolerance::default();
    for (index, constraint) in sketch.constraints.iter().enumerate() {
        let Some(annotation) = sketch_constraint_annotation(sketch, constraint) else {
            continue;
        };
        if annotation
            .anchor_m
            .iter()
            .any(|coordinate| !coordinate.is_finite())
        {
            continue;
        }
        let (color, note) = match evaluate_sketch_constraint(sketch, constraint, tolerance) {
            Ok(residual) if residual.satisfied => {
                let note = match residual.unit {
                    SketchResidualUnit::Meters => {
                        format!("{:.3} mm", residual.value.abs() * 1_000.0)
                    }
                    SketchResidualUnit::Radians => {
                        format!("{:.2}°", residual.value.abs().to_degrees())
                    }
                    SketchResidualUnit::Dimensionless => format!("{:.3}", residual.value.abs()),
                };
                (Color32::from_rgb(105, 225, 155), note)
            }
            Ok(residual) => {
                let note = match residual.unit {
                    SketchResidualUnit::Meters => {
                        format!("Δ {:.3} mm", residual.value.abs() * 1_000.0)
                    }
                    SketchResidualUnit::Radians => {
                        format!("Δ {:.2}°", residual.value.abs().to_degrees())
                    }
                    SketchResidualUnit::Dimensionless => {
                        format!("Δ {:.3}", residual.value.abs())
                    }
                };
                (Color32::from_rgb(255, 145, 95), note)
            }
            Err(_) => (Color32::from_rgb(245, 190, 95), "INVALID".to_owned()),
        };
        let world = projection
            .workplane
            .point(annotation.anchor_m[0], annotation.anchor_m[1]);
        let camera = project_camera_point(world, projection.basis);
        let anchor = egui::pos2(
            projection.screen_center.x
                + (camera[0] - projection.center[0]) as f32 * projection.scale,
            projection.screen_center.y
                - (camera[1] - projection.center[1]) as f32 * projection.scale,
        );
        let angle = index as f32 * 2.399_963_1;
        let offset = Vec2::new(angle.cos(), angle.sin()) * 18.0;
        let center = anchor + offset;
        let text = format!("{} · {}", annotation.label, note);
        let width = (text.chars().count() as f32 * 6.2 + 12.0).max(48.0);
        let rect = egui::Rect::from_center_size(center, Vec2::new(width, 20.0));
        painter.line_segment([anchor, center], Stroke::new(0.8, color));
        painter.rect_filled(
            rect,
            egui::CornerRadius::same(4),
            Color32::from_rgba_unmultiplied(18, 25, 32, 225),
        );
        painter.rect_stroke(
            rect,
            egui::CornerRadius::same(4),
            Stroke::new(0.8, color),
            egui::StrokeKind::Inside,
        );
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            text,
            FontId::monospace(10.0),
            color,
        );
    }
}

fn draw_sketch_placement_preview(
    painter: &egui::Painter,
    preview: SketchPlacementPreview,
    cursor_m: [f64; 2],
    projection: SketchViewportProjection,
) {
    let SketchViewportProjection {
        workplane,
        basis,
        center,
        scale,
        screen_center,
    } = projection;
    if !scale.is_finite() || scale <= 0.0 || cursor_m.iter().any(|value| !value.is_finite()) {
        return;
    }
    let color = if preview.construction {
        Color32::from_rgb(245, 177, 75)
    } else {
        Color32::from_rgb(80, 220, 255)
    };
    let screen_point = |coordinates: [f64; 2]| {
        let camera = project_camera_point(workplane.point(coordinates[0], coordinates[1]), basis);
        egui::pos2(
            screen_center.x + (camera[0] - center[0]) as f32 * scale,
            screen_center.y - (camera[1] - center[1]) as f32 * scale,
        )
    };
    let cursor = screen_point(cursor_m);
    let stroke = Stroke::new(1.8, color);
    match preview.kind {
        SketchPreviewKind::Point => {
            painter.circle_stroke(cursor, 5.0, stroke);
            painter.line_segment(
                [cursor + Vec2::new(-9.0, 0.0), cursor + Vec2::new(9.0, 0.0)],
                stroke,
            );
            painter.line_segment(
                [cursor + Vec2::new(0.0, -9.0), cursor + Vec2::new(0.0, 9.0)],
                stroke,
            );
        }
        SketchPreviewKind::Line => {
            if let Some(anchor) = preview.anchor_m {
                let start = screen_point(anchor);
                painter.line_segment([start, cursor], stroke);
                painter.circle_filled(start, 3.0, color);
                painter.circle_filled(cursor, 3.0, color);
                let length_mm = (cursor_m[0] - anchor[0]).hypot(cursor_m[1] - anchor[1]) * 1_000.0;
                painter.text(
                    start.lerp(cursor, 0.5) + Vec2::new(8.0, -8.0),
                    Align2::LEFT_BOTTOM,
                    format!("{length_mm:.3} mm"),
                    FontId::monospace(11.0),
                    color,
                );
            } else {
                painter.circle_stroke(cursor, 4.0, stroke);
            }
        }
        SketchPreviewKind::Circle => {
            if let Some(center_m) = preview.anchor_m {
                let radius_m = (cursor_m[0] - center_m[0]).hypot(cursor_m[1] - center_m[1]);
                let center_screen = screen_point(center_m);
                if radius_m > 1.0e-12 {
                    let mut previous = screen_point([center_m[0] + radius_m, center_m[1]]);
                    for step in 1..=48 {
                        let angle = std::f64::consts::TAU * step as f64 / 48.0;
                        let next = screen_point([
                            center_m[0] + radius_m * angle.cos(),
                            center_m[1] + radius_m * angle.sin(),
                        ]);
                        painter.line_segment([previous, next], stroke);
                        previous = next;
                    }
                }
                painter.circle_filled(center_screen, 3.0, color);
                painter.text(
                    cursor + Vec2::new(8.0, -8.0),
                    Align2::LEFT_BOTTOM,
                    format!("R {:.3} mm", radius_m * 1_000.0),
                    FontId::monospace(11.0),
                    color,
                );
            } else {
                painter.circle_stroke(cursor, 4.0, stroke);
            }
        }
        SketchPreviewKind::Arc => {
            if let Some(center_m) = preview.anchor_m {
                if let Some(start_m) = preview.arc_start_m {
                    let start_angle = (start_m[1] - center_m[1]).atan2(start_m[0] - center_m[0]);
                    let end_angle = (cursor_m[1] - center_m[1]).atan2(cursor_m[0] - center_m[0]);
                    let sweep = (end_angle - start_angle).rem_euclid(std::f64::consts::TAU);
                    let radius_m = (start_m[0] - center_m[0]).hypot(start_m[1] - center_m[1]);
                    if radius_m > 1.0e-12 && sweep > 1.0e-12 {
                        let steps =
                            ((sweep / std::f64::consts::TAU) * 48.0).ceil().max(2.0) as usize;
                        let mut previous = screen_point(start_m);
                        for step in 1..=steps {
                            let angle = start_angle + sweep * step as f64 / steps as f64;
                            let next = screen_point([
                                center_m[0] + radius_m * angle.cos(),
                                center_m[1] + radius_m * angle.sin(),
                            ]);
                            painter.line_segment([previous, next], stroke);
                            previous = next;
                        }
                    }
                    painter.circle_filled(screen_point(center_m), 3.0, color);
                    painter.circle_filled(screen_point(start_m), 3.0, color);
                    painter.circle_filled(cursor, 3.0, color);
                } else {
                    painter.circle_stroke(cursor, 4.0, stroke);
                }
            } else {
                painter.circle_stroke(cursor, 4.0, stroke);
            }
        }
    }
}

/// Convert a 3D geometry candidate into a planar placement snap.
///
/// Sketch placement accepts only candidates within one screen pixel of the
/// active workplane. This prevents silently flattening arbitrary 3D geometry
/// onto a 2D sketch while still tolerating normal floating-point noise.
fn workplane_snap_click(
    workplane: WorkplaneFrame,
    candidate: SnapCandidate,
    pixels_per_world_unit: f64,
) -> Option<WorkplaneSnapClick> {
    if !pixels_per_world_unit.is_finite()
        || pixels_per_world_unit <= 0.0
        || !candidate.distance_pixels.is_finite()
        || candidate.distance_pixels < 0.0
        || candidate.point.iter().any(|value| !value.is_finite())
    {
        return None;
    }

    let offset = sub(candidate.point, workplane.origin);
    let distance_to_plane = dot(offset, workplane.n).abs();
    if !distance_to_plane.is_finite() || distance_to_plane * pixels_per_world_unit > 1.0 {
        return None;
    }

    Some(WorkplaneSnapClick {
        coordinates_m: workplane.coordinates_of(candidate.point)?,
        feature_label: candidate.kind.label(),
        distance_pixels: candidate.distance_pixels,
    })
}

#[derive(Clone, Copy)]
struct CameraBasis {
    right: [f64; 3],
    up: [f64; 3],
    view: [f64; 3],
}

#[derive(Clone, Copy, Debug)]
struct ComponentWorldMatrices {
    model: [[f32; 4]; 4],
    normal: [[f32; 4]; 4],
}

#[derive(Clone, Copy, Debug)]
struct ComponentWorldTransform {
    origin: [f64; 3],
    linear: [[f64; 3]; 3],
}

#[derive(Clone, Copy, Debug)]
struct ReferenceFrameAxis {
    start: [f64; 3],
    end: [f64; 3],
    color: Color32,
}

fn normalized_workplane_frame(
    origin: [f64; 3],
    raw_u: [f64; 3],
    raw_v: [f64; 3],
) -> Option<WorkplaneFrame> {
    WorkplaneFrame::from_axes(origin, raw_u, raw_v)
}

fn reference_frame_workplane(
    project: &ProjectDocument,
    world_transforms: &ComponentWorldTransformCache,
    frame_id: Uuid,
) -> Option<WorkplaneFrame> {
    let frame = project
        .reference_frames
        .iter()
        .find(|frame| frame.id == frame_id)?;
    let body = project
        .bodies
        .iter()
        .find(|body| body.id == frame.body_id)?;
    let body_world = world_transforms.get(&body.component_id).copied()?;
    let frame_local = local_component_world_transform(&frame.transform)?;
    let frame_world = compose_component_world_transform(body_world, frame_local)?;
    let column = |index: usize| {
        [
            frame_world.linear[0][index],
            frame_world.linear[1][index],
            frame_world.linear[2][index],
        ]
    };
    normalized_workplane_frame(frame_world.origin, column(0), column(1))
}

impl ComponentWorldTransform {
    fn inverse_matrix(self) -> Option<[[f64; 3]; 3]> {
        inverse_3x3(self.linear)
    }

    fn transform_point(self, point: [f64; 3]) -> Option<[f64; 3]> {
        let transformed = add(self.origin, self.linear.map(|row| dot(row, point)));
        transformed
            .iter()
            .all(|value| value.is_finite())
            .then_some(transformed)
    }

    fn transform_triangle(self, points: [[f32; 3]; 3]) -> Option<[[f64; 3]; 3]> {
        let mut world = [[0.0; 3]; 3];
        for (index, point) in points.iter().enumerate() {
            world[index] = self.transform_point(point.map(f64::from))?;
        }
        Some(world)
    }

    fn transform_ray_to_local(
        self,
        ray_origin: [f64; 3],
        ray_direction: [f64; 3],
    ) -> Option<([f64; 3], [f64; 3])> {
        let inverse = self.inverse_matrix()?;
        let local_origin = multiply_matrix_vector(inverse, sub(ray_origin, self.origin));
        let local_direction = multiply_matrix_vector(inverse, ray_direction);
        if local_origin
            .iter()
            .chain(local_direction.iter())
            .any(|value| !value.is_finite())
        {
            return None;
        }
        Some((local_origin, local_direction))
    }

    fn to_gpu_matrices(self) -> Option<ComponentWorldMatrices> {
        let inverse = self.inverse_matrix()?;
        let linear = self.linear;
        let model = [
            [linear[0][0], linear[1][0], linear[2][0], 0.0],
            [linear[0][1], linear[1][1], linear[2][1], 0.0],
            [linear[0][2], linear[1][2], linear[2][2], 0.0],
            [self.origin[0], self.origin[1], self.origin[2], 1.0],
        ];
        let normal = [
            [inverse[0][0], inverse[0][1], inverse[0][2], 0.0],
            [inverse[1][0], inverse[1][1], inverse[1][2], 0.0],
            [inverse[2][0], inverse[2][1], inverse[2][2], 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let to_f32 = |matrix: [[f64; 4]; 4]| -> Option<[[f32; 4]; 4]> {
            let mut result = [[0.0_f32; 4]; 4];
            for column in 0..4 {
                for row in 0..4 {
                    let value = matrix[column][row] as f32;
                    if !value.is_finite() {
                        return None;
                    }
                    result[column][row] = value;
                }
            }
            Some(result)
        };
        Some(ComponentWorldMatrices {
            model: to_f32(model)?,
            normal: to_f32(normal)?,
        })
    }
}

#[derive(Clone, Copy)]
struct CpuPickTarget {
    component_id: Uuid,
    asset_id: Uuid,
    world_transform: ComponentWorldTransform,
    camera_bounds: CameraSpaceBounds,
    triangle_stride: usize,
}

#[derive(Clone, Copy, Debug)]
struct CameraSpaceBounds {
    min: [f64; 2],
    max: [f64; 2],
    depth_min: f64,
    depth_max: f64,
}

#[derive(Clone, Copy)]
struct CpuRenderTarget {
    component_index: usize,
    asset_id: Uuid,
    world_transform: ComponentWorldTransform,
    camera_bounds: CameraSpaceBounds,
}

pub fn draw_with_scratch(
    ui: &mut egui::Ui,
    project: &ProjectDocument,
    mesh_cache: &HashMap<Uuid, ViewportMesh>,
    camera: &mut ViewportCamera,
    selected_component: &mut Option<Uuid>,
    scratch: &mut ViewportScratch,
) {
    draw_internal(
        ui,
        project,
        mesh_cache,
        camera,
        selected_component,
        None,
        scratch,
    );
}

pub fn draw_gpu_with_scratch(
    ui: &mut egui::Ui,
    project: &ProjectDocument,
    mesh_cache: &HashMap<Uuid, ViewportMesh>,
    camera: &mut ViewportCamera,
    selected_component: &mut Option<Uuid>,
    gpu: &GpuViewportRenderer,
    scratch: &mut ViewportScratch,
) {
    draw_internal(
        ui,
        project,
        mesh_cache,
        camera,
        selected_component,
        Some(gpu),
        scratch,
    );
}

fn draw_internal(
    ui: &mut egui::Ui,
    project: &ProjectDocument,
    mesh_cache: &HashMap<Uuid, ViewportMesh>,
    camera: &mut ViewportCamera,
    selected_component: &mut Option<Uuid>,
    gpu: Option<&GpuViewportRenderer>,
    scratch: &mut ViewportScratch,
) {
    // Preserve capacity across frames, but never retain stale frame data.
    scratch.clear_for_frame();
    if !scratch.sketch_radial_menu_enabled {
        scratch.sketch_radial_menu = None;
        scratch.sketch_drag_preview = None;
    }

    #[cfg(feature = "truck-kernel")]
    let native_pick_active = scratch.native_topology_pick_scene.is_some()
        && !camera.sketch_editing && !scratch.sketch_radial_menu_enabled;
    #[cfg(not(feature = "truck-kernel"))]
    let native_pick_active = false;
    #[cfg(feature = "truck-kernel")]
    let mut native_pick_target_visible = false;
    // Entering X-ray pick mode supersedes all ordinary component pick intents.
    if native_pick_active && let Some(renderer) = gpu { renderer.begin_pick_request(); }

    let frame_started = camera.show_performance_overlay.then(Instant::now);

    if !native_pick_active && let Some(renderer) = gpu
        && let Some(picked_component) = renderer.take_pick_result()
    {
        // A click result can arrive one frame later. Never restore a selection
        // for a component that has since been removed from the document.
        *selected_component = picked_component.filter(|component_id| {
            project
                .components
                .iter()
                .any(|component| component.id == *component_id)
        });
    }

    let mut focus_workplane_requested = false;
    ui.horizontal(|ui| {
        ui.label("View:");
        if ui.small_button("Isometric").clicked() {
            camera.set_preset(CameraPreset::Isometric);
        }
        if ui.small_button("Top").clicked() {
            camera.set_preset(CameraPreset::Top);
        }
        if ui.small_button("Front").clicked() {
            camera.set_preset(CameraPreset::Front);
        }
        if ui.small_button("Right").clicked() {
            camera.set_preset(CameraPreset::Right);
        }
        if gpu.is_none() {
            let quality_label = match camera.cpu_preview_quality {
                CpuPreviewQuality::Fast => "CPU: Fast",
                CpuPreviewQuality::Balanced => "CPU: Balanced",
                CpuPreviewQuality::Detailed => "CPU: Detailed",
            };
            ui.menu_button(quality_label, |ui| {
                ui.selectable_value(
                    &mut camera.cpu_preview_quality,
                    CpuPreviewQuality::Fast,
                    "Fast · 10k triangles",
                );
                ui.selectable_value(
                    &mut camera.cpu_preview_quality,
                    CpuPreviewQuality::Balanced,
                    "Balanced · 25k triangles",
                );
                ui.selectable_value(
                    &mut camera.cpu_preview_quality,
                    CpuPreviewQuality::Detailed,
                    "Detailed · 50k triangles",
                );
            });
        }
        ui.checkbox(&mut camera.show_mesh_edges, "Outline");
        ui.checkbox(&mut camera.show_reference_frames, "Frames");
        ui.checkbox(&mut camera.show_workplane_grid, "Grid");
        let active_workplane_label = camera
            .active_workplane
            .and_then(|id| project.reference_frames.iter().find(|frame| frame.id == id))
            .map(|frame| frame.name.as_str())
            .unwrap_or("Ground XY");
        egui::ComboBox::from_id_salt("viewport-active-workplane")
            .selected_text(format!("Plane: {active_workplane_label}"))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut camera.active_workplane, None, "Ground XY");
                for frame in project
                    .reference_frames
                    .iter()
                    .take(MAX_REFERENCE_FRAME_MARKERS)
                {
                    ui.selectable_value(
                        &mut camera.active_workplane,
                        Some(frame.id),
                        frame.name.as_str(),
                    );
                }
            });
        if ui.small_button("Focus plane").clicked() {
            focus_workplane_requested = true;
        }
        ui.checkbox(&mut camera.snap_enabled, "Snap");
        ui.menu_button("Snap features", |ui| {
            ui.checkbox(&mut camera.snap_features.vertices, "Mesh vertices");
            ui.checkbox(&mut camera.snap_features.edges, "Closest points on edges");
            ui.checkbox(
                &mut camera.snap_features.intersections,
                "Edge intersections",
            );
            ui.checkbox(&mut camera.snap_features.edge_midpoints, "Edge midpoints");
            ui.checkbox(&mut camera.snap_features.face_centers, "Triangle centers");
            ui.separator();
            if ui.button("Enable all").clicked() {
                camera.snap_features = SnapFeatureMask::default();
            }
            if ui.button("Disable all").clicked() {
                camera.snap_features = SnapFeatureMask {
                    vertices: false,
                    edges: false,
                    intersections: false,
                    edge_midpoints: false,
                    face_centers: false,
                };
            }
        });
        ui.add(
            egui::DragValue::new(&mut camera.snap_tolerance_pixels)
                .speed(0.5)
                .range(1.0..=50.0)
                .suffix(" px"),
        );
        ui.add(
            egui::DragValue::new(&mut camera.snap_interval_mm)
                .speed(0.1)
                .range(0.001..=1_000_000.0)
                .suffix(" mm"),
        );
        ui.checkbox(&mut camera.show_performance_overlay, "Perf");
    });
    let available = ui.available_size().max(Vec2::splat(120.0));
    let target_aspect =
        crate::viewport_gpu::TARGET_WIDTH as f32 / crate::viewport_gpu::TARGET_HEIGHT as f32;
    let viewport_size = if available.x / available.y.max(1.0) > target_aspect {
        Vec2::new(available.y * target_aspect, available.y)
    } else {
        Vec2::new(available.x, available.x / target_aspect)
    };
    let (rect, response) = ui.allocate_exact_size(viewport_size, egui::Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::ZERO, Color32::from_gray(22));

    if scratch.sketch_radial_menu_enabled && response.hovered() {
        if ui.input(|input| input.key_pressed(egui::Key::Q)) {
            scratch.active_workplane_drag_start = None;
            scratch.pointer_workplane_drag_update = None;
            scratch.sketch_drag_preview = None;
            scratch.sketch_radial_menu = response.hover_pos().map(|pointer| {
                let anchor_x = if rect.width() > 290.0 {
                    pointer.x.clamp(rect.left() + 145.0, rect.right() - 145.0)
                } else {
                    rect.center().x
                };
                let anchor_y = if rect.height() > 290.0 {
                    pointer.y.clamp(rect.top() + 145.0, rect.bottom() - 145.0)
                } else {
                    rect.center().y
                };
                SketchRadialMenu {
                    anchor: egui::pos2(anchor_x, anchor_y),
                }
            });
        }
        if ui.input(|input| input.key_pressed(egui::Key::Escape)) {
            scratch.sketch_radial_menu = None;
        }
    }

    if response.dragged_by(PointerButton::Primary) && !camera.sketch_editing {
        let delta = ui.input(|input| input.pointer.delta());
        camera.yaw -= f64::from(delta.x) * 0.008;
        camera.pitch = (camera.pitch + f64::from(delta.y) * 0.008).clamp(0.08, 1.48);
    }
    if response.dragged_by(PointerButton::Secondary) {
        let delta = ui.input(|input| input.pointer.delta());
        camera.pan[0] += delta.x;
        camera.pan[1] += delta.y;
    }
    if response.hovered() {
        let scroll = ui.input(|input| input.smooth_scroll_delta.y);
        if scroll.abs() > 0.0 {
            camera.zoom = (camera.zoom * f64::from(scroll * 0.001).exp()).clamp(0.05, 60.0);
        }
    }
    if !native_pick_active && response.double_clicked() {
        camera.set_preset(CameraPreset::Isometric);
    }

    let basis = camera_basis(camera);
    scratch.component_indices.extend(
        project
            .components
            .iter()
            .enumerate()
            .map(|(index, component)| (component.id, index)),
    );
    scratch.index_assets(project);
    // Resolve shared ancestors once for every geometry component and every
    // rigid body. Reference-frame overlays need transforms even for bodies
    // whose components do not carry display geometry.
    scratch
        .transform_root_ids
        .extend(project.bodies.iter().map(|body| body.component_id));
    scratch.transform_root_ids.extend(
        project
            .components
            .iter()
            .filter(|component| component.geometry_asset_id.is_some())
            .map(|component| component.id),
    );
    build_component_world_transform_cache_from_indices_into(
        scratch.transform_root_ids.iter().copied(),
        &project.components,
        &scratch.component_indices,
        &mut scratch.world_transform_cache,
        &mut scratch.transform_path,
    );

    let triangles = &mut scratch.projected_triangles;
    let retain_cpu_triangles = gpu.is_none();
    let cpu_pick_pointer = if retain_cpu_triangles && (!native_pick_active && response.clicked_by(PointerButton::Primary)) {
        response.interact_pointer_pos()
    } else {
        None
    };
    let mut missing_meshes = 0usize;
    let mut source_triangle_count = 0usize;
    let mut last_cpu_pick_ms = None;
    let mut last_bvh_stats = BvhTraversalStats::default();
    let mut bounds_min = [f64::INFINITY; 2];
    let mut bounds_max = [f64::NEG_INFINITY; 2];
    let mut bounds_depth_min = f64::INFINITY;
    let mut bounds_depth_max = f64::NEG_INFINITY;
    let mut gpu_mesh_sources: HashMap<GpuMeshKey, &ViewportMesh> = HashMap::new();
    let mut gpu_instances = Vec::new();
    let mut gpu_instance_bounds = Vec::new();
    let mut gpu_instance_triangle_counts = Vec::new();
    let mut gpu_triangle_count = 0usize;
    for (component_index, component) in project.components.iter().enumerate() {
        let Some(asset_id) = component.geometry_asset_id else {
            continue;
        };
        let Some(asset_index) = scratch.asset_indices.get(&asset_id).copied() else {
            continue;
        };
        let Some(digest) = mesh_digest_at(project, asset_index) else {
            continue;
        };
        let Some(mesh) = mesh_cache.get(&asset_id) else {
            missing_meshes += 1;
            continue;
        };
        if mesh.source_sha256 != digest {
            missing_meshes += 1;
            continue;
        }

        source_triangle_count = source_triangle_count.saturating_add(mesh.source_triangle_count());
        let Some(world_transform) = scratch.world_transform_cache.get(&component.id).copied()
        else {
            continue;
        };
        let Some(camera_bounds) = component_camera_bounds(mesh, world_transform, basis) else {
            continue;
        };
        if camera.snap_enabled && !camera.snap_features.is_empty() {
            scratch.snap_targets.push(CpuRenderTarget {
                component_index,
                asset_id,
                world_transform,
                camera_bounds,
            });
        }

        if gpu.is_some() {
            if mesh.triangle_count() == 0
                || gpu_instances.len() >= crate::viewport_gpu::MAX_GPU_VIEWPORT_INSTANCES
            {
                continue;
            }
            let Some(world_matrices) = world_transform.to_gpu_matrices() else {
                continue;
            };

            let mesh_key = GpuMeshKey {
                mesh_sha256: digest.to_owned(),
                face_appearance_sha256: mesh.face_appearance_sha256.clone(),
                display_lod_stride: mesh.display_lod_stride,
            };
            gpu_mesh_sources.entry(mesh_key.clone()).or_insert(mesh);

            let appearance_override_srgba = component
                .appearance
                .map(|appearance| appearance.base_color_srgba)
                .unwrap_or([0.0; 4]);
            gpu_instances.push(GpuMeshInstance {
                key: mesh_key,
                component_id: component.id,
                model_matrix: world_matrices.model,
                normal_matrix: world_matrices.normal,
                appearance_override_srgba,
                has_appearance_override: component.appearance.is_some(),
                selected: *selected_component == Some(component.id),
            });
            gpu_instance_bounds.push(camera_bounds);
            gpu_instance_triangle_counts.push(mesh.triangle_count());

            for axis in 0..2 {
                bounds_min[axis] = bounds_min[axis].min(camera_bounds.min[axis]);
                bounds_max[axis] = bounds_max[axis].max(camera_bounds.max[axis]);
            }
            bounds_depth_min = bounds_depth_min.min(camera_bounds.depth_min);
            bounds_depth_max = bounds_depth_max.max(camera_bounds.depth_max);

            if !retain_cpu_triangles {
                continue;
            }
        }

        if mesh.triangle_count() == 0 {
            continue;
        }

        scratch.cpu_render_targets.push(CpuRenderTarget {
            component_index,
            asset_id,
            world_transform,
            camera_bounds,
        });
        for axis in 0..2 {
            bounds_min[axis] = bounds_min[axis].min(camera_bounds.min[axis]);
            bounds_max[axis] = bounds_max[axis].max(camera_bounds.max[axis]);
        }
        bounds_depth_min = bounds_depth_min.min(camera_bounds.depth_min);
        bounds_depth_max = bounds_depth_max.max(camera_bounds.depth_max);
    }

    let has_geometry = if retain_cpu_triangles {
        !scratch.cpu_render_targets.is_empty()
    } else {
        !gpu_instances.is_empty()
    };
    if !native_pick_active && response.clicked_by(PointerButton::Primary)
        && (!has_geometry || !bounds_min[0].is_finite() || !bounds_max[0].is_finite())
    {
        *selected_component = None;
    }
    let interactive_sketch_view = camera.sketch_editing || scratch.sketch_radial_menu_enabled;
    if !has_geometry && interactive_sketch_view {
        bounds_min = [-0.5, -0.5];
        bounds_max = [0.5, 0.5];
        bounds_depth_min = 0.0;
        bounds_depth_max = 0.0;
    }
    if (!has_geometry && !interactive_sketch_view)
        || !bounds_min[0].is_finite()
        || !bounds_max[0].is_finite()
    {
        scratch.trim_empty_cpu_paint_meshes();
        if !native_pick_active && response.clicked_by(PointerButton::Primary)
            && let Some(renderer) = gpu
            && renderer.supports_gpu_picking()
        {
            renderer.begin_pick_request();
        }
        update_viewport_performance(
            camera,
            ViewportFrameMetrics {
                frame_started,
                source_triangles: source_triangle_count,
                display_triangles: 0,
                cached_bvh_build_ms: if camera.show_performance_overlay {
                    mesh_cache.values().map(|mesh| mesh.bvh.build_time_ms).sum()
                } else {
                    0.0
                },
                cached_mesh_payload_bytes: if camera.show_performance_overlay {
                    mesh_cache
                        .values()
                        .map(ViewportMesh::estimated_heap_payload_bytes)
                        .fold(0usize, usize::saturating_add)
                } else {
                    0
                },
                cpu_scratch_payload_bytes: if camera.show_performance_overlay {
                    scratch.estimated_heap_payload_bytes()
                } else {
                    0
                },
                last_cpu_pick_ms,
                bvh_stats: last_bvh_stats,
            },
            gpu,
        );
        draw_empty_viewport(&painter, rect, project.components.len(), missing_meshes);
        draw_sketch_radial_menu(ui, scratch);
        draw_viewport_performance_overlay(&painter, rect, camera, gpu);
        return;
    }

    let center = [
        (bounds_min[0] + bounds_max[0]) * 0.5,
        (bounds_min[1] + bounds_max[1]) * 0.5,
    ];
    let width = (bounds_max[0] - bounds_min[0]).max(0.01);
    let height = (bounds_max[1] - bounds_min[1]).max(0.01);
    let world_extent = width.max(height);
    let scale = (rect.width().min(rect.height()) * 0.84 / world_extent as f32) * camera.zoom as f32;
    let mut screen_center = rect.center() + Vec2::new(camera.pan[0], camera.pan[1]);
    let reference_frame_axes = if camera.show_reference_frames {
        build_reference_frame_axes(project, &scratch.world_transform_cache, scale)
    } else {
        Vec::new()
    };
    let workplane = camera
        .active_workplane
        .and_then(|id| reference_frame_workplane(project, &scratch.world_transform_cache, id))
        .unwrap_or_else(WorkplaneFrame::ground_xy);
    if focus_workplane_requested {
        camera.pan = camera_pan_to_center_world_point(workplane.origin, center, scale, basis);
        screen_center = rect.center() + Vec2::new(camera.pan[0], camera.pan[1]);
    }

    scratch.workplane_pick_tolerance_m = if scale.is_finite() && scale > 0.0 {
        8.0 / f64::from(scale)
    } else {
        0.0
    };

    if camera.sketch_editing
        && scratch.sketch_radial_menu.is_none()
        && response.drag_started_by(PointerButton::Primary)
    {
        scratch.active_workplane_drag_start = response.interact_pointer_pos().and_then(|pointer| {
            camera_ray_workplane_coordinates(
                pointer,
                center,
                scale,
                screen_center,
                basis,
                workplane,
            )
        });
    }
    if camera.sketch_editing
        && scratch.sketch_radial_menu.is_none()
        && response.dragged_by(PointerButton::Primary)
    {
        let end = response.interact_pointer_pos().and_then(|pointer| {
            camera_ray_workplane_coordinates(
                pointer,
                center,
                scale,
                screen_center,
                basis,
                workplane,
            )
        });
        if let (Some(start), Some(end)) = (scratch.active_workplane_drag_start, end) {
            scratch.pointer_workplane_drag_update = Some((start, end));
            ui.ctx().request_repaint();
        }
    }
    if scratch.sketch_radial_menu.is_some()
        && ui.input(|input| input.key_pressed(egui::Key::Escape))
    {
        scratch.sketch_radial_menu = None;
    }
    if camera.sketch_editing
        && scratch.sketch_radial_menu.is_none()
        && response.drag_stopped_by(PointerButton::Primary)
    {
        let end = response.interact_pointer_pos().and_then(|pointer| {
            camera_ray_workplane_coordinates(
                pointer,
                center,
                scale,
                screen_center,
                basis,
                workplane,
            )
        });
        if let (Some(start), Some(end)) = (scratch.active_workplane_drag_start, end) {
            scratch.pointer_workplane_drag = Some((start, end));
        }
        scratch.pointer_workplane_drag_update = None;
        scratch.active_workplane_drag_start = None;
    }

    if !native_pick_active && response.clicked_by(PointerButton::Primary)
        && let Some(pointer) = response.interact_pointer_pos()
        && scratch.sketch_radial_menu.is_none()
    {
        scratch.pointer_workplane_click = camera_ray_workplane_coordinates(
            pointer,
            center,
            scale,
            screen_center,
            basis,
            workplane,
        );
    }
    if scratch.sketch_radial_menu.is_some()
        && (!native_pick_active && response.clicked_by(PointerButton::Primary))
        && let Some(pointer) = response.interact_pointer_pos()
        && let Some(menu) = scratch.sketch_radial_menu
        && pointer.distance_sq(menu.anchor) > 145.0_f32.powi(2)
    {
        scratch.sketch_radial_menu = None;
        scratch.pointer_workplane_click = None;
    }

    // Authored sketch entities and state labels remain visible even when the
    // pointer leaves the viewport. Only snapping/cursor previews need hover.
    if (camera.sketch_editing || scratch.sketch_radial_menu_enabled)
        && let Some(sketch_id) = scratch.selected_sketch
        && let Some(sketch) = project
            .sketches
            .iter()
            .find(|sketch| sketch.id == sketch_id)
    {
        let sketch_projection = SketchViewportProjection {
            workplane,
            basis,
            center,
            scale,
            screen_center,
        };
        let drag_preview = scratch.sketch_drag_preview.as_ref();
        let moved_entity_ids = drag_preview.map(|preview| {
            preview
                .moved_entity_ids
                .iter()
                .copied()
                .collect::<HashSet<_>>()
        });
        draw_sketch_entities(
            &painter,
            sketch,
            sketch_projection,
            SketchEntityDrawOptions {
                selected_entity: scratch.selected_sketch_entity,
                included_entities: None,
                excluded_entities: moved_entity_ids.as_ref(),
                override_color: None,
            },
        );
        if let Some(preview) = drag_preview {
            let ghost_color = if preview.valid {
                Color32::from_rgb(75, 225, 155)
            } else {
                Color32::from_rgb(245, 105, 95)
            };
            draw_sketch_entities(
                &painter,
                &preview.candidate_sketch,
                sketch_projection,
                SketchEntityDrawOptions {
                    selected_entity: None,
                    included_entities: moved_entity_ids.as_ref(),
                    excluded_entities: None,
                    override_color: Some(ghost_color),
                },
            );
            if let Some((_, cursor_m)) = scratch.pointer_workplane_drag_update {
                let camera_point =
                    project_camera_point(workplane.point(cursor_m[0], cursor_m[1]), basis);
                let cursor_screen = egui::pos2(
                    screen_center.x + (camera_point[0] - center[0]) as f32 * scale,
                    screen_center.y - (camera_point[1] - center[1]) as f32 * scale,
                );
                let state = if preview.valid { "VALID" } else { "BLOCKED" };
                painter.text(
                    cursor_screen + Vec2::new(14.0, -14.0),
                    Align2::LEFT_BOTTOM,
                    format!(
                        "{} entities · constraints {}/{} · {} · {}",
                        preview.moved_entity_ids.len(),
                        preview.satisfied_constraint_count,
                        preview.constraint_count,
                        state,
                        if preview.grid_snap_enabled {
                            "GRID"
                        } else {
                            "FREE"
                        }
                    ),
                    FontId::monospace(11.0),
                    ghost_color,
                );
            }
        }
        if drag_preview.is_none() {
            for entity in &sketch.entities{
                if let Some(mark)=scratch.sketch_constraint_marks.get(&entity.id) && let Some(pt)=sketch_entity_annotation_center(sketch,entity.id){
                    let camera=project_camera_point(workplane.point(pt[0],pt[1]),basis);
                    let pos=egui::pos2(screen_center.x+(camera[0]-center[0]) as f32*scale,screen_center.y-(camera[1]-center[1]) as f32*scale+16.);
                    if pos.x.is_finite()&&pos.y.is_finite(){painter.text(pos,egui::Align2::CENTER_TOP,&mark.label,egui::FontId::monospace(10.),mark.color);}
                }
            }
        }
        if scratch.sketch_constraints_visible {
            draw_sketch_constraint_annotations(
                &painter,
                drag_preview.map_or(sketch, |preview| &preview.candidate_sketch),
                sketch_projection,
            );
        }
    }
    if let Some(pointer) = response.hover_pos() {
        let coordinates = camera_ray_workplane_coordinates(
            pointer,
            center,
            scale,
            screen_center,
            basis,
            workplane,
        );
        let mut preview_coordinates = coordinates.map(|point| {
            if camera.snap_enabled {
                snap_workplane_coordinates(point, camera.snap_interval_mm / 1_000.0)
                    .unwrap_or(point)
            } else {
                point
            }
        });
        let mut coordinate_text = match coordinates {
            Some([u, v]) if camera.snap_enabled => {
                let interval_m = camera.snap_interval_mm / 1_000.0;
                snap_workplane_coordinates([u, v], interval_m)
                    .map(|[snap_u, snap_v]| {
                        let snapped_world = workplane.point(snap_u, snap_v);
                        let snapped_camera = project_camera_point(snapped_world, basis);
                        let snapped_screen = egui::pos2(
                            screen_center.x + (snapped_camera[0] - center[0]) as f32 * scale,
                            screen_center.y - (snapped_camera[1] - center[1]) as f32 * scale,
                        );
                        let snap_color = Color32::from_rgb(255, 190, 64);
                        painter.circle_stroke(snapped_screen, 7.0, Stroke::new(1.5, snap_color));
                        painter.line_segment(
                            [
                                snapped_screen + Vec2::new(-10.0, 0.0),
                                snapped_screen + Vec2::new(10.0, 0.0),
                            ],
                            Stroke::new(1.0, snap_color),
                        );
                        painter.line_segment(
                            [
                                snapped_screen + Vec2::new(0.0, -10.0),
                                snapped_screen + Vec2::new(0.0, 10.0),
                            ],
                            Stroke::new(1.0, snap_color),
                        );
                        format!(
                            "U {:.3} mm   V {:.3} mm   Snap U {:.3} mm   V {:.3} mm",
                            u * 1_000.0,
                            v * 1_000.0,
                            snap_u * 1_000.0,
                            snap_v * 1_000.0
                        )
                    })
                    .unwrap_or_else(|| "Snap interval invalid".to_owned())
            }
            Some([u, v]) => format!("U {:.3} mm   V {:.3} mm", u * 1_000.0, v * 1_000.0),
            None => "Workplane: parallel view".to_owned(),
        };
        if camera.snap_enabled
            && !camera.snap_features.is_empty()
            && let Some((ray_origin, ray_direction)) =
                camera_pick_ray(pointer, center, scale, screen_center, basis)
        {
            let pointer_camera = [
                center[0] + f64::from(pointer.x - screen_center.x) / f64::from(scale),
                center[1] - f64::from(pointer.y - screen_center.y) / f64::from(scale),
            ];
            let settings = SnapQuerySettings {
                tolerance_pixels: camera.snap_tolerance_pixels,
                pixels_per_world_unit: f64::from(scale),
                features: camera.snap_features,
                max_edges: 512,
            };
            let query_ready = match scratch.snap_query.as_mut() {
                Some(query) => query.reset(ray_origin, ray_direction, settings),
                None => {
                    scratch.snap_query =
                        SnapQueryAccumulator::new(ray_origin, ray_direction, settings);
                    scratch.snap_query.is_some()
                }
            };
            let best_candidate = if query_ready {
                let query = scratch
                    .snap_query
                    .as_mut()
                    .expect("a validated geometry snap query is present");
                for target in &scratch.snap_targets {
                    let broadphase_radius = camera.snap_tolerance_pixels / f64::from(scale);
                    if pointer_camera[0] < target.camera_bounds.min[0] - broadphase_radius
                        || pointer_camera[0] > target.camera_bounds.max[0] + broadphase_radius
                        || pointer_camera[1] < target.camera_bounds.min[1] - broadphase_radius
                        || pointer_camera[1] > target.camera_bounds.max[1] + broadphase_radius
                    {
                        continue;
                    }
                    let Some(component) = project.components.get(target.component_index) else {
                        continue;
                    };
                    let Some(mesh) = mesh_cache.get(&target.asset_id) else {
                        continue;
                    };
                    query_mesh_geometry_snap(
                        GeometrySnapQuery {
                            mesh,
                            world_transform: target.world_transform,
                            component_id: component.id,
                            ray_origin_world: ray_origin,
                            ray_direction_world: ray_direction,
                            pixels_per_unit: scale,
                            max_distance_pixels: camera.snap_tolerance_pixels,
                        },
                        query,
                    );
                }
                query.finish()
            } else {
                None
            };
            if let Some(candidate) = best_candidate {
                scratch.pointer_geometry_snap_click =
                    workplane_snap_click(workplane, candidate, f64::from(scale));
                if let Some(snap) = scratch.pointer_geometry_snap_click {
                    preview_coordinates = Some(snap.coordinates_m);
                }
                let camera_point = project_camera_point(candidate.point, basis);
                let candidate_screen = egui::pos2(
                    screen_center.x + (camera_point[0] - center[0]) as f32 * scale,
                    screen_center.y - (camera_point[1] - center[1]) as f32 * scale,
                );
                let snap_color = Color32::from_rgb(80, 220, 255);
                painter.circle_stroke(candidate_screen, 8.0, Stroke::new(2.0, snap_color));
                painter.line_segment(
                    [
                        candidate_screen + Vec2::new(-12.0, 0.0),
                        candidate_screen + Vec2::new(12.0, 0.0),
                    ],
                    Stroke::new(1.5, snap_color),
                );
                painter.line_segment(
                    [
                        candidate_screen + Vec2::new(0.0, -12.0),
                        candidate_screen + Vec2::new(0.0, 12.0),
                    ],
                    Stroke::new(1.5, snap_color),
                );
                coordinate_text.push_str(&format!(
                    "   {} · {:.1} px",
                    candidate.kind.label(),
                    candidate.distance_pixels
                ));
            }
        }
        if let (Some(preview), Some(cursor_m)) = (scratch.sketch_preview, preview_coordinates) {
            draw_sketch_placement_preview(
                &painter,
                preview,
                cursor_m,
                SketchViewportProjection {
                    workplane,
                    basis,
                    center,
                    scale,
                    screen_center,
                },
            );
        }
        painter.text(
            rect.left_bottom() + Vec2::new(12.0, -12.0),
            Align2::LEFT_BOTTOM,
            coordinate_text,
            FontId::monospace(12.0),
            Color32::from_gray(190),
        );
    }

    let project_screen = |point: egui::Pos2| {
        egui::pos2(
            screen_center.x + (point.x - center[0] as f32) * scale,
            screen_center.y - (point.y - center[1] as f32) * scale,
        )
    };

    if gpu.is_none() {
        if camera.show_workplane_grid {
            draw_grid(
                &painter,
                rect,
                basis,
                center,
                workplane,
                scale,
                screen_center,
            );
        }
        draw_axes(&painter, basis, center, scale, screen_center);
    }

    let cpu_pick_targets = &mut scratch.cpu_pick_targets;
    if retain_cpu_triangles {
        // Allocate the CPU triangle budget only after screen-space culling so
        // off-screen components cannot consume work needed by visible geometry.
        let mut remaining_cpu_budget = viewport_triangle_budget(false, camera.cpu_preview_quality);
        let mut visible_target_count = 0usize;
        for target in &scratch.cpu_render_targets {
            if camera_bounds_intersects_viewport(
                target.camera_bounds,
                center,
                scale,
                screen_center,
                rect,
            ) {
                visible_target_count += 1;
                scratch.visible_asset_ids.push(target.asset_id);
            }
        }
        let mut remaining_visible_targets = visible_target_count;
        for target in &scratch.cpu_render_targets {
            if !camera_bounds_intersects_viewport(
                target.camera_bounds,
                center,
                scale,
                screen_center,
                rect,
            ) {
                continue;
            }
            if remaining_cpu_budget == 0 {
                break;
            }
            let target_count_for_share = remaining_visible_targets;
            remaining_visible_targets = remaining_visible_targets.saturating_sub(1);
            let Some(component) = project.components.get(target.component_index) else {
                continue;
            };
            let Some(mesh) = mesh_cache.get(&target.asset_id) else {
                continue;
            };
            let Some(target_budget) =
                cpu_triangle_budget_share(remaining_cpu_budget, target_count_for_share)
            else {
                break;
            };
            let Some((stride, _)) =
                cpu_triangle_lod_for_budget(mesh.triangle_count(), target_budget)
            else {
                continue;
            };

            if cpu_pick_pointer.is_some() {
                cpu_pick_targets.push(CpuPickTarget {
                    component_id: component.id,
                    asset_id: target.asset_id,
                    world_transform: target.world_transform,
                    camera_bounds: target.camera_bounds,
                    triangle_stride: stride,
                });
            }

            let mut rendered_triangle_count = 0usize;
            for &triangle_index in mesh.bvh.triangle_order.iter().step_by(stride) {
                let Some(triangle) = mesh.triangles.get(triangle_index as usize) else {
                    continue;
                };
                let Some(points) = target.world_transform.transform_triangle(triangle.points)
                else {
                    continue;
                };
                let a = points[0];
                let b = points[1];
                let c = points[2];
                let normal = normalize(cross(sub(b, a), sub(c, a)));
                let diffuse = dot(normal, [0.35, -0.45, 0.82]).abs().clamp(0.0, 1.0);
                let shade = 0.34 + diffuse * 0.66;
                let base_color = component
                    .appearance
                    .map(|appearance| srgba_color(appearance.base_color_srgba))
                    .unwrap_or(triangle.base_color);
                let color =
                    shade_color(base_color, shade, *selected_component == Some(component.id));
                let triangle_center = [
                    a[0] / 3.0 + b[0] / 3.0 + c[0] / 3.0,
                    a[1] / 3.0 + b[1] / 3.0 + c[1] / 3.0,
                    a[2] / 3.0 + b[2] / 3.0 + c[2] / 3.0,
                ];
                let projected = points.map(|point| {
                    let view_point = project_camera_point(point, basis);
                    egui::pos2(view_point[0] as f32, view_point[1] as f32)
                });
                triangles.push(ProjectedTriangle {
                    points: projected,
                    depth: dot(triangle_center, basis.view),
                    draw_order: triangles.len() as u32,
                    color,
                });
                rendered_triangle_count += 1;
            }
            #[cfg(feature = "truck-kernel")]
            if rendered_triangle_count > 0 && scratch.native_topology_pick_scene.as_ref().is_some_and(|s| s.component_id == component.id && s.asset_id == target.asset_id) {
                native_pick_target_visible = true;
            }
            remaining_cpu_budget = remaining_cpu_budget.saturating_sub(rendered_triangle_count);
        }
    }

    if retain_cpu_triangles && triangles.is_empty() {
        scratch.trim_empty_cpu_paint_meshes();
        if let Some(_pointer) = cpu_pick_pointer {
            let pick_started = camera.show_performance_overlay.then(Instant::now);
            apply_component_pick(selected_component, None);
            last_bvh_stats = BvhTraversalStats::default();
            last_cpu_pick_ms =
                pick_started.map(|started_at| started_at.elapsed().as_secs_f64() * 1_000.0);
        } else if !native_pick_active && response.clicked_by(PointerButton::Primary) {
            *selected_component = None;
        }
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "No geometry intersects the current view",
            FontId::proportional(14.0),
            Color32::from_gray(165),
        );
        update_viewport_performance(
            camera,
            ViewportFrameMetrics {
                frame_started,
                source_triangles: source_triangle_count,
                display_triangles: 0,
                cached_bvh_build_ms: if camera.show_performance_overlay {
                    mesh_cache.values().map(|mesh| mesh.bvh.build_time_ms).sum()
                } else {
                    0.0
                },
                cached_mesh_payload_bytes: if camera.show_performance_overlay {
                    mesh_cache
                        .values()
                        .map(ViewportMesh::estimated_heap_payload_bytes)
                        .fold(0usize, usize::saturating_add)
                } else {
                    0
                },
                cpu_scratch_payload_bytes: if camera.show_performance_overlay {
                    scratch.estimated_heap_payload_bytes()
                } else {
                    0
                },
                last_cpu_pick_ms,
                bvh_stats: last_bvh_stats,
            },
            gpu,
        );
        draw_sketch_radial_menu(ui, scratch);
        draw_viewport_performance_overlay(&painter, rect, camera, gpu);
        return;
    }

    if retain_cpu_triangles {
        sort_projected_triangles(triangles.as_mut_slice());

        if let Some(pointer) = cpu_pick_pointer {
            let pick_started = camera.show_performance_overlay.then(Instant::now);
            let mut best_hit = None;
            if let Some((ray_origin, ray_direction)) =
                camera_pick_ray(pointer, center, scale, screen_center, basis)
            {
                for target in cpu_pick_targets.iter() {
                    if !camera_bounds_contains_pointer(
                        target.camera_bounds,
                        center,
                        scale,
                        screen_center,
                        pointer,
                    ) {
                        continue;
                    }
                    let Some(mesh) = mesh_cache.get(&target.asset_id) else {
                        continue;
                    };
                    let Some((local_origin, local_direction)) = target
                        .world_transform
                        .transform_ray_to_local(ray_origin, ray_direction)
                    else {
                        continue;
                    };
                    let (depth, stats) = if camera.show_performance_overlay {
                        mesh.bvh.intersect_ray_with_stats(
                            &mesh.triangles,
                            local_origin,
                            local_direction,
                            target.triangle_stride,
                        )
                    } else {
                        (
                            mesh.bvh.intersect_ray(
                                &mesh.triangles,
                                local_origin,
                                local_direction,
                                target.triangle_stride,
                            ),
                            BvhTraversalStats::default(),
                        )
                    };
                    if camera.show_performance_overlay {
                        last_bvh_stats.nodes_visited += stats.nodes_visited;
                        last_bvh_stats.triangles_tested += stats.triangles_tested;
                    }
                    if let Some(depth) = depth {
                        update_nearest_component_depth(&mut best_hit, target.component_id, depth);
                    }
                }
            }
            apply_component_pick(selected_component, best_hit);
            last_cpu_pick_ms =
                pick_started.map(|started_at| started_at.elapsed().as_secs_f64() * 1_000.0);
        }
    }

    if let Some(gpu) = gpu {
        let mut visible_instances = Vec::new();
        for ((instance, camera_bounds), triangle_count) in gpu_instances
            .into_iter()
            .zip(gpu_instance_bounds)
            .zip(gpu_instance_triangle_counts)
        {
            if !camera_bounds_intersects_viewport(camera_bounds, center, scale, screen_center, rect)
                || gpu_triangle_count.saturating_add(triangle_count)
                    > MAX_VIEWPORT_TRIANGLES_PER_FRAME
            {
                continue;
            }
            gpu_triangle_count += triangle_count;
            visible_instances.push(instance);
        }

        let mut gpu_mesh_uploads = Vec::new();
        let mut uploaded_meshes = HashSet::new();
        let mut available_meshes = HashSet::new();
        for instance in &visible_instances {
            if gpu.is_mesh_resident(&instance.key) {
                available_meshes.insert(instance.key.clone());
            } else if uploaded_meshes.insert(instance.key.clone())
                && let Some(mesh) = gpu_mesh_sources.get(&instance.key)
                && let Some(upload) = mesh.to_gpu_upload(instance.key.clone())
            {
                gpu_mesh_uploads.push(upload);
                available_meshes.insert(instance.key.clone());
            }
        }
        visible_instances.retain(|instance| available_meshes.contains(&instance.key));
        for instance in &visible_instances {
            if let Some(component_index) = scratch.component_indices.get(&instance.component_id)
                && let Some(asset_id) = project
                    .components
                    .get(*component_index)
                    .and_then(|component| component.geometry_asset_id)
            {
                scratch.visible_asset_ids.push(asset_id);
                #[cfg(feature = "truck-kernel")]
                if scratch.native_topology_pick_scene.as_ref().is_some_and(|s| s.component_id == instance.component_id && s.asset_id == asset_id) {
                    native_pick_target_visible = true;
                }
            }
        }

        // GPU-capable adapters resolve the actual visible pixel asynchronously.
        // Only adapters without an integer render target use the CPU triangle picker.
        let pick_request =
            if gpu.supports_gpu_picking() && (!native_pick_active && response.clicked_by(PointerButton::Primary)) {
                let generation = gpu.begin_pick_request();
                response
                    .interact_pointer_pos()
                    .and_then(|pointer| gpu_pick_request_from_pointer(pointer, rect, generation))
            } else {
                None
            };

        if !gpu.supports_gpu_picking()
            && (!native_pick_active && response.clicked_by(PointerButton::Primary))
            && let Some(pointer) = response.interact_pointer_pos()
        {
            let pick_started = camera.show_performance_overlay.then(Instant::now);
            let mut best_hit = None;
            if let Some((ray_origin, ray_direction)) =
                camera_pick_ray(pointer, center, scale, screen_center, basis)
            {
                for instance in &visible_instances {
                    let Some(component_index) = scratch
                        .component_indices
                        .get(&instance.component_id)
                        .copied()
                    else {
                        continue;
                    };
                    let Some(component) = project.components.get(component_index) else {
                        continue;
                    };
                    let Some(asset_id) = component.geometry_asset_id else {
                        continue;
                    };
                    let Some(mesh) = mesh_cache.get(&asset_id) else {
                        continue;
                    };
                    let Some(world_transform) = scratch
                        .world_transform_cache
                        .get(&instance.component_id)
                        .copied()
                    else {
                        continue;
                    };
                    let Some((local_origin, local_direction)) =
                        world_transform.transform_ray_to_local(ray_origin, ray_direction)
                    else {
                        continue;
                    };
                    let (depth, stats) = if camera.show_performance_overlay {
                        mesh.bvh.intersect_ray_with_stats(
                            &mesh.triangles,
                            local_origin,
                            local_direction,
                            1,
                        )
                    } else {
                        (
                            mesh.bvh.intersect_ray(
                                &mesh.triangles,
                                local_origin,
                                local_direction,
                                1,
                            ),
                            BvhTraversalStats::default(),
                        )
                    };
                    if camera.show_performance_overlay {
                        last_bvh_stats.nodes_visited += stats.nodes_visited;
                        last_bvh_stats.triangles_tested += stats.triangles_tested;
                    }
                    if let Some(depth) = depth {
                        update_nearest_component_depth(&mut best_hit, instance.component_id, depth);
                    }
                }
            }
            apply_component_pick(selected_component, best_hit);
            last_cpu_pick_ms =
                pick_started.map(|started_at| started_at.elapsed().as_secs_f64() * 1_000.0);
        }
        for instance in &mut visible_instances {
            instance.selected = *selected_component == Some(instance.component_id);
        }

        if visible_instances.is_empty() {
            if !native_pick_active && response.clicked_by(PointerButton::Primary) {
                *selected_component = None;
                // Invalidate any earlier asynchronous hit; this click has no
                // visible geometry to select in the current camera view.
                if gpu.supports_gpu_picking() {
                    gpu.begin_pick_request();
                }
            }
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                "No geometry intersects the current view",
                FontId::proportional(14.0),
                Color32::from_gray(165),
            );
        } else {
            let (mut grid_vertex_bytes, mut grid_vertex_count) = if camera.show_workplane_grid {
                gpu_grid_vertex_data(workplane, rect, scale)
            } else {
                (Vec::new(), 0)
            };
            if camera.show_reference_frames {
                append_gpu_reference_frame_axes(
                    &mut grid_vertex_bytes,
                    &mut grid_vertex_count,
                    &reference_frame_axes,
                );
            }
            let (grid_depth_min, grid_depth_max) = if camera.show_workplane_grid {
                workplane_grid_depth_range(workplane, rect, scale, basis).unwrap_or_else(|| {
                    let depth = dot(workplane.origin, basis.view);
                    (depth, depth)
                })
            } else {
                (bounds_depth_min, bounds_depth_max)
            };
            let view_projection = camera_view_projection(
                basis,
                center,
                bounds_depth_min.min(grid_depth_min),
                bounds_depth_max.max(grid_depth_max),
                rect,
                screen_center,
                scale,
            );
            gpu.add_callback(
                &painter,
                rect,
                ViewportDrawData {
                    mesh_uploads: gpu_mesh_uploads,
                    instances: visible_instances,
                    view_projection,
                    grid_vertex_bytes,
                    grid_vertex_count,
                    pick_request,
                    show_mesh_edges: camera.show_mesh_edges,
                },
            );
        }
        // Keep the XYZ triad as a lightweight egui overlay; grid and
        // scene visibility are handled by the depth-tested GPU pass.
        draw_axes(&painter, basis, center, scale, screen_center);
    } else {
        // CPU outline quads are batched and submitted before face fills. Opaque
        // faces cover hidden/back edges and shared triangulation seams, leaving
        // the external silhouette and open mesh boundaries visible.
        let render_mesh = Arc::make_mut(&mut scratch.cpu_render_mesh);
        prepare_retained_cpu_mesh(
            render_mesh,
            triangles.len().saturating_mul(3),
            triangles.len().saturating_mul(3),
        );

        let needs_outline = camera.show_mesh_edges || !reference_frame_axes.is_empty();
        if needs_outline {
            let outline_line_count =
                reference_frame_axes
                    .len()
                    .saturating_add(if camera.show_mesh_edges {
                        triangles.len().saturating_mul(3)
                    } else {
                        0
                    });
            let outline_mesh = Arc::make_mut(&mut scratch.cpu_outline_mesh);
            prepare_retained_cpu_mesh(
                outline_mesh,
                outline_line_count.saturating_mul(4),
                outline_line_count.saturating_mul(6),
            );

            for axis in &reference_frame_axes {
                let start_view = project_camera_point(axis.start, basis);
                let end_view = project_camera_point(axis.end, basis);
                append_projected_line_quad(
                    outline_mesh,
                    project_screen(egui::pos2(start_view[0] as f32, start_view[1] as f32)),
                    project_screen(egui::pos2(end_view[0] as f32, end_view[1] as f32)),
                    axis.color,
                    1.6,
                );
            }

            if camera.show_mesh_edges {
                for triangle in triangles.iter() {
                    let screen_points = triangle.points.map(project_screen);
                    for (start, end) in [(0, 1), (1, 2), (2, 0)] {
                        append_projected_line_quad(
                            outline_mesh,
                            screen_points[start],
                            screen_points[end],
                            Color32::from_rgba_unmultiplied(12, 17, 24, 220),
                            1.15,
                        );
                    }
                }
            }
        } else {
            prepare_retained_cpu_mesh(Arc::make_mut(&mut scratch.cpu_outline_mesh), 0, 0);
        }

        for triangle in triangles.iter() {
            let screen_points = triangle.points.map(project_screen);
            let first_index = render_mesh.vertices.len() as u32;
            for point in screen_points {
                render_mesh.vertices.push(egui::epaint::Vertex {
                    pos: point,
                    uv: egui::epaint::WHITE_UV,
                    color: triangle.color,
                });
            }
            render_mesh
                .indices
                .extend_from_slice(&[first_index, first_index + 1, first_index + 2]);
        }

        if needs_outline && !scratch.cpu_outline_mesh.indices.is_empty() {
            painter.add(egui::Shape::mesh(Arc::clone(&scratch.cpu_outline_mesh)));
        }
        painter.add(egui::Shape::mesh(Arc::clone(&scratch.cpu_render_mesh)));
    }

    // Transient feature geometry is deliberately a viewport-only overlay.
    // It is not inserted into ProjectDocument, undo history, asset caches, or picks.
    if let Some(preview) = &scratch.transient_preview {
        let preview_painter = painter.with_clip_rect(rect);
        let fill = if preview.valid {
            Color32::from_rgba_unmultiplied(55, 220, 165, 92)
        } else {
            Color32::from_rgba_unmultiplied(245, 95, 85, 92)
        };
        let outline = if preview.valid {
            Color32::from_rgba_unmultiplied(95, 255, 195, 210)
        } else {
            Color32::from_rgba_unmultiplied(255, 135, 120, 210)
        };
        for triangle in &preview.triangles {
            let points = triangle.map(|point| {
                let view = project_camera_point(point, basis);
                project_screen(egui::pos2(view[0] as f32, view[1] as f32))
            });
            if points
                .iter()
                .all(|point| point.x.is_finite() && point.y.is_finite())
            {
                preview_painter.add(egui::Shape::convex_polygon(
                    points.to_vec(),
                    fill,
                    Stroke::new(1.0, outline),
                ));
            }
        }
        preview_painter.text(
            rect.right_top() + Vec2::new(-12.0, 10.0),
            Align2::RIGHT_TOP,
            format!("{} · {} triangles", preview.label, preview.triangles.len()),
            FontId::monospace(11.0),
            outline,
        );
    }

    for (preview, is_pattern) in [
        (scratch.placement_preview.as_ref(), false),
        (scratch.pattern_preview.as_ref(), true),
    ] {
        let Some(preview) = preview else {
            continue;
        };
        let preview_painter = painter.with_clip_rect(rect);
        let color = if is_pattern {
            Color32::from_rgb(255, 174, 82)
        } else {
            Color32::from_rgb(76, 225, 240)
        };
        let project_preview_point = |point: [f64; 3]| {
            let view = project_camera_point(point, basis);
            project_screen(egui::pos2(view[0] as f32, view[1] as f32))
        };
        let finite = |p: egui::Pos2| p.x.is_finite() && p.y.is_finite();
        let mut boxes = 0usize;
        for occurrence in &preview.occurrences {
            let color = if is_pattern && scratch.pattern_warning_ids.contains(&occurrence.component_id) {
                Color32::from_rgb(255, 83, 93)
            } else {
                color
            };
            if let Some(id) = occurrence.asset_id
                && let Some(asset_index) = scratch.asset_indices.get(&id).copied()
                && let Some(digest) = mesh_digest_at(project, asset_index)
                && let Some(mesh) = mesh_cache.get(&id).filter(|m| m.source_sha256 == digest)
            {
                let corners =
                    placement_box_corners(occurrence, mesh.local_bounds_min, mesh.local_bounds_max)
                        .map(project_preview_point);
                if corners.iter().copied().all(finite) {
                    for i in 0..8 {
                        for bit in [1, 2, 4] {
                            if i & bit == 0 {
                                preview_painter.line_segment(
                                    [corners[i], corners[i | bit]],
                                    Stroke::new(1.4, color),
                                );
                            }
                        }
                    }
                    boxes += 1;
                }
            }
            let old = project_preview_point(occurrence.original_origin_m);
            let new = project_preview_point(occurrence.origin_m);
            if finite(old) && finite(new) {
                if !is_pattern {
                    preview_painter.line_segment([old, new], Stroke::new(1.0, color));
                    preview_painter.circle_stroke(old, 3.0, Stroke::new(1.0, Color32::GRAY));
                }
                preview_painter.circle_filled(new, 3.0, color);
            }
        }
        preview_painter.text(
            rect.right_top() + Vec2::new(-12.0, if is_pattern { 50.0 } else { 30.0 }),
            Align2::RIGHT_TOP,
            format!(
                "{} preview · {boxes} bounds · {}/{} origins",
                if is_pattern { "Pattern" } else { "Placement" },
                preview.occurrences.len(),
                preview.total_occurrences
            ),
            FontId::monospace(11.0),
            color,
        );
    }

    #[cfg(feature = "truck-kernel")]
    if let Some(overlay) = &scratch.native_topology_overlay
        && scratch.visible_asset_ids.contains(&overlay.asset_id)
        && scratch.component_indices.get(&overlay.component_id)
            .and_then(|&i| project.components.get(i))
            .is_some_and(|c| c.geometry_asset_id == Some(overlay.asset_id))
        && let Some(world) = scratch.world_transform_cache.get(&overlay.component_id).copied()
    {
        let overlay_painter = painter.with_clip_rect(rect);
        let color = crate::native_topology_workbench::HIGHLIGHT_COLOR;
        let screen = |point: [f64;3]| -> Option<egui::Pos2> {
            let view = project_camera_point(world.transform_point(point)?, basis);
            let p = project_screen(egui::pos2(view[0] as f32, view[1] as f32));
            (p.x.is_finite() && p.y.is_finite()).then_some(p)
        };
        for &[a,b] in &overlay.lines {
            if let (Some(a),Some(b)) = (screen(a),screen(b)) {
                overlay_painter.line_segment([a,b],Stroke::new(3.,color));
            }
        }
        for &point in &overlay.points {
            if let Some(point) = screen(point) { overlay_painter.circle_filled(point,5.,color); }
        }
        overlay_painter.text(rect.left_bottom()+Vec2::new(12.,-12.),Align2::LEFT_BOTTOM,
            &overlay.label,FontId::monospace(12.),color);
    }

    #[cfg(feature = "truck-kernel")]
    if native_pick_active && let Some(scene) = &scratch.native_topology_pick_scene {
        use crate::native_topology_workbench::{PickOutcome, PickResult, PICK_HOVER_COLOR};
        let pick_painter = painter.with_clip_rect(rect);
        let click = response.clicked_by(PointerButton::Primary);
        let pointer = if click { response.interact_pointer_pos() } else { response.hover_pos() };
        let mut result = PickResult { outcome: PickOutcome::Miss, nearest: None };
        if native_pick_target_visible
            && let Some(pointer) = pointer.filter(|p| rect.contains(*p))
            && let Some(world)=scratch.world_transform_cache.get(&scene.component_id).copied()
        {
            result = scene.pick(pointer, |point| {
                let view = project_camera_point(world.transform_point(point)?, basis);
                let pos = project_screen(egui::pos2(view[0] as f32, view[1] as f32));
                (pos.x.is_finite() && pos.y.is_finite() && view[2].is_finite()).then_some((pos,view[2]))
            });
        }
        let info = match result.outcome {
            PickOutcome::Hit(a) => format!("Click native {:?} {}:{}",a.kind,a.shell,a.index),
            PickOutcome::Ambiguous => "Overlapping candidates · rotate or zoom".into(),
            PickOutcome::Miss if !native_pick_target_visible => "Native pick: occurrence not visible".into(),
            PickOutcome::Miss if scene.kind == mecha_application::geometry::topology::TopologyKind::Face => "Face pick · selected occurrence only".into(),
            PickOutcome::Miss => format!("X-ray {:?} pick · move near an element",scene.kind),
        };
        if let Some(point)=result.nearest {
            pick_painter.circle_stroke(point,6.,Stroke::new(2.,PICK_HOVER_COLOR));
        }
        pick_painter.text(rect.right_bottom()+Vec2::new(-12.,-12.),Align2::RIGHT_BOTTOM,
            if scene.omitted() > 0 {format!("{info} · {} curves unavailable",scene.omitted())} else {info},
            FontId::monospace(11.),PICK_HOVER_COLOR);
        if click {
            scratch.native_topology_pick_event = Some(scene.event(result));
        }
    }

    if let Some(pair)=scratch.fit_warning_pair {
        let warning_painter=painter.with_clip_rect(rect);
        let mut drawn=0;
        for (index,id) in pair.into_iter().enumerate() {
            let Some(component)=scratch.component_indices.get(&id).and_then(|i|project.components.get(*i)) else {continue;};
            let Some(asset)=component.geometry_asset_id else {continue;};
            let Some(digest)=scratch.asset_indices.get(&asset).and_then(|i|mesh_digest_at(project,*i)) else {continue;};
            let Some(mesh)=mesh_cache.get(&asset).filter(|m|m.source_sha256==digest) else {continue;};
            let Some(world)=scratch.world_transform_cache.get(&id).copied() else {continue;};
            let Some(corners)=fit_warning_corners(world,mesh.local_bounds_min,mesh.local_bounds_max) else {continue;};
            let points=corners.map(|point|{
                let view=project_camera_point(point,basis);
                project_screen(egui::pos2(view[0] as f32,view[1] as f32))
            });
            if !points.iter().all(|p|p.x.is_finite()&&p.y.is_finite()){continue;}
            let color=if index==0{Color32::from_rgb(255, 90, 96)}else{Color32::from_rgb(255,184,74)};
            for i in 0..8 {
                for bit in [1,2,4] {
                    if i&bit==0 {warning_painter.line_segment([points[i],points[i|bit]],Stroke::new(2.0,color));}
                }
            }
            drawn+=1;
        }
        warning_painter.text(rect.right_top()+Vec2::new(-12.,70.),Align2::RIGHT_TOP,
            format!("Audit pair · {drawn}/2 mesh bounds · red A / amber B"),FontId::monospace(11.),Color32::YELLOW);
    }

    painter.text(
        rect.left_top() + Vec2::new(12.0, 10.0),
        Align2::LEFT_TOP,
        format!(
            "{} components · {} / {} source triangles shown · {} mesh asset(s) unavailable",
            project.components.len(),
            if gpu.is_some() {
                gpu_triangle_count
            } else {
                triangles.len()
            },
            source_triangle_count,
            missing_meshes
        ),
        FontId::proportional(12.0),
        Color32::from_gray(190),
    );
    let renderer_hint = if gpu.is_some() {
        if gpu.is_some_and(GpuViewportRenderer::supports_gpu_picking) {
            "WGPU depth test · GPU pixel pick · optional outline/reference frames · no B-rep topology pick · Drag: orbit · Right-drag: pan · Wheel: zoom · Double-click: reset"
        } else {
            "WGPU depth test · CPU fallback pick · optional outline/reference frames · no B-rep topology pick · Drag: orbit · Right-drag: pan · Wheel: zoom · Double-click: reset"
        }
    } else {
        "CPU preview · adjustable 10k–50k triangle budget · BVH pick · optional outline/reference frames · Drag: orbit · Right-drag: pan · Wheel: zoom"
    };
    update_viewport_performance(
        camera,
        ViewportFrameMetrics {
            frame_started,
            source_triangles: source_triangle_count,
            display_triangles: if gpu.is_some() {
                gpu_triangle_count
            } else {
                triangles.len()
            },
            cached_bvh_build_ms: if camera.show_performance_overlay {
                mesh_cache.values().map(|mesh| mesh.bvh.build_time_ms).sum()
            } else {
                0.0
            },
            cached_mesh_payload_bytes: if camera.show_performance_overlay {
                mesh_cache
                    .values()
                    .map(ViewportMesh::estimated_heap_payload_bytes)
                    .fold(0usize, usize::saturating_add)
            } else {
                0
            },
            cpu_scratch_payload_bytes: if camera.show_performance_overlay {
                scratch.estimated_heap_payload_bytes()
            } else {
                0
            },
            last_cpu_pick_ms,
            bvh_stats: last_bvh_stats,
        },
        gpu,
    );
    draw_viewport_performance_overlay(&painter, rect, camera, gpu);

    painter.text(
        rect.left_bottom() + Vec2::new(12.0, -10.0),
        Align2::LEFT_BOTTOM,
        renderer_hint,
        FontId::proportional(11.0),
        Color32::from_gray(145),
    );
    draw_sketch_radial_menu(ui, scratch);
}

fn draw_sketch_radial_menu(ui: &mut egui::Ui, scratch: &mut ViewportScratch) {
    let Some(menu) = scratch.sketch_radial_menu else {
        return;
    };

    const MENU_ACTIONS: [(SketchRadialAction, &str); 8] = [
        (SketchRadialAction::Select, "Select"),
        (SketchRadialAction::Point, "Point"),
        (SketchRadialAction::Line, "Line"),
        (SketchRadialAction::Circle, "Circle"),
        (SketchRadialAction::Arc, "Arc"),
        (SketchRadialAction::ToggleConstruction, "Construction"),
        (SketchRadialAction::ToggleGridSnap, "Grid snap"),
        (
            SketchRadialAction::ToggleConstraintAnnotations,
            "Annotations",
        ),
    ];
    let painter = ui.painter();
    painter.circle_filled(
        menu.anchor,
        137.0,
        Color32::from_rgba_unmultiplied(17, 22, 29, 232),
    );
    painter.circle_stroke(
        menu.anchor,
        137.0,
        Stroke::new(1.2, Color32::from_gray(100)),
    );

    for (index, (action, label)) in MENU_ACTIONS.into_iter().enumerate() {
        let angle = index as f32 * std::f32::consts::TAU / 8.0 - std::f32::consts::FRAC_PI_2;
        let position = menu.anchor + Vec2::new(angle.cos(), angle.sin()) * 94.0;
        let item_rect = egui::Rect::from_center_size(position, Vec2::splat(62.0));
        let response = ui.interact(
            item_rect,
            ui.scope_id().with(("sketch-radial-action", index)),
            egui::Sense::click(),
        );
        let active = scratch.sketch_active_tool == Some(action)
            || (action == SketchRadialAction::ToggleConstruction
                && scratch.sketch_construction_enabled)
            || (action == SketchRadialAction::ToggleGridSnap && scratch.sketch_grid_snap_enabled)
            || (action == SketchRadialAction::ToggleConstraintAnnotations
                && scratch.sketch_constraints_visible);
        let fill = if response.hovered() {
            Color32::from_rgb(65, 105, 135)
        } else if active {
            Color32::from_rgb(48, 91, 72)
        } else {
            Color32::from_rgb(39, 49, 62)
        };
        painter.rect_filled(item_rect, egui::CornerRadius::same(13), fill);
        painter.rect_stroke(
            item_rect,
            egui::CornerRadius::same(13),
            Stroke::new(1.0, Color32::from_gray(115)),
            egui::StrokeKind::Inside,
        );
        let caption = match action {
            SketchRadialAction::ToggleConstruction if scratch.sketch_construction_enabled => {
                "Construction\nON"
            }
            SketchRadialAction::ToggleConstruction => "Construction\nOFF",
            SketchRadialAction::ToggleGridSnap if scratch.sketch_grid_snap_enabled => {
                "Grid snap\nON"
            }
            SketchRadialAction::ToggleGridSnap => "Grid snap\nOFF",
            SketchRadialAction::ToggleConstraintAnnotations
                if scratch.sketch_constraints_visible =>
            {
                "Annotations\nON"
            }
            SketchRadialAction::ToggleConstraintAnnotations => "Annotations\nOFF",
            _ => label,
        };
        painter.text(
            position,
            Align2::CENTER_CENTER,
            caption,
            FontId::proportional(11.5),
            Color32::from_gray(238),
        );
        if response.clicked() {
            scratch.pointer_sketch_radial_action = Some(action);
            scratch.sketch_radial_menu = None;
        }
    }

    let close_rect = egui::Rect::from_center_size(menu.anchor, Vec2::splat(42.0));
    let close_response = ui.interact(
        close_rect,
        ui.scope_id().with("sketch-radial-close"),
        egui::Sense::click(),
    );
    painter.circle_filled(menu.anchor, 19.0, Color32::from_rgb(76, 83, 94));
    painter.text(
        menu.anchor,
        Align2::CENTER_CENTER,
        "×",
        FontId::proportional(20.0),
        Color32::WHITE,
    );
    if close_response.clicked() {
        scratch.sketch_radial_menu = None;
    }
}

fn update_viewport_performance(
    camera: &mut ViewportCamera,
    metrics: ViewportFrameMetrics,
    gpu: Option<&GpuViewportRenderer>,
) {
    if !camera.show_performance_overlay {
        return;
    }
    if let Some(frame_started) = metrics.frame_started {
        let frame_time_ms = frame_started.elapsed().as_secs_f64() * 1_000.0;
        camera.performance.frame_time_ms = frame_time_ms;
        camera.performance.frame_timings.push(frame_time_ms);
    }
    camera.performance.source_triangles = metrics.source_triangles;
    camera.performance.display_triangles = metrics.display_triangles;
    camera.performance.cached_bvh_build_ms = metrics.cached_bvh_build_ms;
    camera.performance.cached_mesh_payload_bytes = metrics.cached_mesh_payload_bytes;
    camera.performance.cpu_scratch_payload_bytes = metrics.cpu_scratch_payload_bytes;
    if let Some(pick_ms) = metrics.last_cpu_pick_ms {
        camera.performance.last_cpu_pick_ms = Some(pick_ms);
        camera.performance.cpu_pick_timings.push(pick_ms);
        camera.performance.last_bvh_nodes_visited = metrics.bvh_stats.nodes_visited;
        camera.performance.last_bvh_triangles_tested = metrics.bvh_stats.triangles_tested;
    }
    if let Some(pick_ms) = gpu.and_then(GpuViewportRenderer::last_pick_latency_ms) {
        camera.performance.last_gpu_pick_ms = Some(pick_ms);
    }
}

fn draw_viewport_performance_overlay(
    painter: &egui::Painter,
    rect: egui::Rect,
    camera: &ViewportCamera,
    gpu: Option<&GpuViewportRenderer>,
) {
    if !camera.show_performance_overlay {
        return;
    }

    let renderer_label = match gpu {
        Some(renderer) => format!(
            "WGPU {:?} · {}",
            renderer.adapter_device_type(),
            renderer.adapter_name()
        ),
        None => "CPU preview (software/no WGPU)".to_owned(),
    };
    let pick_label = if let Some(renderer) = gpu {
        if renderer.supports_gpu_picking() {
            match camera.performance.last_gpu_pick_ms {
                Some(ms) => format!("GPU ID pick: {ms:.2} ms"),
                None => "GPU ID pick: waiting for click".to_owned(),
            }
        } else {
            match camera.performance.last_cpu_pick_ms {
                Some(ms) => format!(
                    "CPU BVH: {ms:.2}/{:.2} ms · {}n/{}t",
                    camera.performance.cpu_pick_timings.p95_ms().unwrap_or(ms),
                    camera.performance.last_bvh_nodes_visited,
                    camera.performance.last_bvh_triangles_tested
                ),
                None => "CPU BVH pick: waiting for click".to_owned(),
            }
        }
    } else {
        match camera.performance.last_cpu_pick_ms {
            Some(ms) => format!(
                "CPU BVH: {ms:.2}/{:.2} ms · {}n/{}t",
                camera.performance.cpu_pick_timings.p95_ms().unwrap_or(ms),
                camera.performance.last_bvh_nodes_visited,
                camera.performance.last_bvh_triangles_tested
            ),
            None => "CPU BVH pick: waiting for click".to_owned(),
        }
    };

    let label = format!(
        "{renderer_label}\nViewport CPU: {:.2}/{:.2} ms · p95\nTriangles: {} source / {} display\nMesh/BVH payload: {:.1} MiB\nCPU scratch payload: {:.1} MiB\nBVH build cached: {:.2} ms\n{pick_label}",
        camera.performance.frame_time_ms,
        camera
            .performance
            .frame_timings
            .p95_ms()
            .unwrap_or(camera.performance.frame_time_ms),
        camera.performance.source_triangles,
        camera.performance.display_triangles,
        camera.performance.cached_mesh_payload_bytes as f64 / (1024.0 * 1024.0),
        camera.performance.cpu_scratch_payload_bytes as f64 / (1024.0 * 1024.0),
        camera.performance.cached_bvh_build_ms,
    );
    let panel = egui::Rect::from_min_size(
        rect.left_top() + Vec2::new(10.0, 10.0),
        Vec2::new(420.0, 120.0),
    );
    painter.rect_filled(
        panel,
        egui::CornerRadius::same(4),
        Color32::from_black_alpha(205),
    );
    painter.text(
        panel.left_top() + Vec2::new(8.0, 6.0),
        Align2::LEFT_TOP,
        label,
        FontId::monospace(11.0),
        Color32::from_gray(225),
    );
}

fn gpu_pick_request_from_pointer(
    pointer: egui::Pos2,
    rect: egui::Rect,
    generation: u64,
) -> Option<GpuPickRequest> {
    if !rect.contains(pointer) || rect.width() <= 0.0 || rect.height() <= 0.0 {
        return None;
    }
    let x = ((pointer.x - rect.left()) / rect.width() * crate::viewport_gpu::TARGET_WIDTH as f32)
        .floor() as u32;
    let y = ((pointer.y - rect.top()) / rect.height() * crate::viewport_gpu::TARGET_HEIGHT as f32)
        .floor() as u32;
    Some(GpuPickRequest {
        x: x.min(crate::viewport_gpu::TARGET_WIDTH - 1),
        y: y.min(crate::viewport_gpu::TARGET_HEIGHT - 1),
        generation,
    })
}

fn camera_view_projection(
    basis: CameraBasis,
    center: [f64; 2],
    min_depth: f64,
    max_depth: f64,
    rect: egui::Rect,
    screen_center: egui::Pos2,
    pixels_per_unit: f32,
) -> [[f32; 4]; 4] {
    let width = f64::from(rect.width().max(1.0));
    let height = f64::from(rect.height().max(1.0));
    let scale_x = 2.0 * f64::from(pixels_per_unit) / width;
    let scale_y = 2.0 * f64::from(pixels_per_unit) / height;
    let translate_x =
        2.0 * f64::from(screen_center.x - rect.center().x) / width - scale_x * center[0];
    let translate_y =
        -2.0 * f64::from(screen_center.y - rect.center().y) / height - scale_y * center[1];
    let depth_range = (max_depth - min_depth).max(0.01);

    let rows = [
        [
            scale_x * basis.right[0],
            scale_x * basis.right[1],
            scale_x * basis.right[2],
            translate_x,
        ],
        [
            scale_y * basis.up[0],
            scale_y * basis.up[1],
            scale_y * basis.up[2],
            translate_y,
        ],
        [
            -basis.view[0] / depth_range,
            -basis.view[1] / depth_range,
            -basis.view[2] / depth_range,
            1.0 + min_depth / depth_range,
        ],
        [0.0, 0.0, 0.0, 1.0],
    ];

    [
        [rows[0][0] as f32, rows[1][0] as f32, rows[2][0] as f32, 0.0],
        [rows[0][1] as f32, rows[1][1] as f32, rows[2][1] as f32, 0.0],
        [rows[0][2] as f32, rows[1][2] as f32, rows[2][2] as f32, 0.0],
        [rows[0][3] as f32, rows[1][3] as f32, rows[2][3] as f32, 1.0],
    ]
}

fn apply_component_pick(selected_component: &mut Option<Uuid>, best_hit: Option<(f64, Uuid)>) {
    // A click in empty viewport space clears the previous selection, matching
    // the behavior expected from a CAD viewport rather than leaving stale focus.
    *selected_component = best_hit.map(|(_, component_id)| component_id);
}

fn prepare_retained_cpu_mesh(
    mesh: &mut egui::epaint::Mesh,
    expected_vertices: usize,
    expected_indices: usize,
) {
    // egui::Mesh::clear() replaces its vertex Vec with a fresh allocation,
    // so clear the two buffers directly to preserve their high-water capacity.
    mesh.vertices.clear();
    mesh.indices.clear();
    // Drop excessive high-water allocations after switching from Detailed to
    // Fast quality or disabling a large outline pass. Quads use four vertices
    // and six indices, so those capacities are estimated independently.
    let vertex_capacity_limit = expected_vertices.saturating_mul(2).saturating_add(4096);
    let index_capacity_limit = expected_indices.saturating_mul(2).saturating_add(4096);
    if mesh.vertices.capacity() > vertex_capacity_limit {
        mesh.vertices.shrink_to(expected_vertices);
    }
    if mesh.indices.capacity() > index_capacity_limit {
        mesh.indices.shrink_to(expected_indices);
    }
    mesh.reserve_vertices(expected_vertices);
    mesh.indices.reserve(expected_indices);
}

fn append_projected_line_quad(
    mesh: &mut egui::epaint::Mesh,
    start: egui::Pos2,
    end: egui::Pos2,
    color: Color32,
    width: f32,
) -> bool {
    let direction = end - start;
    let length = direction.length();
    if !length.is_finite() || length <= 1.0e-4 || !width.is_finite() || width <= 0.0 {
        return false;
    }
    let Some(first_index) = u32::try_from(mesh.vertices.len()).ok() else {
        return false;
    };
    if first_index > u32::MAX - 4 {
        return false;
    }
    let perpendicular = egui::vec2(-direction.y, direction.x) * (width * 0.5 / length);
    for position in [
        start + perpendicular,
        start - perpendicular,
        end + perpendicular,
        end - perpendicular,
    ] {
        mesh.vertices.push(egui::epaint::Vertex {
            pos: position,
            uv: egui::epaint::WHITE_UV,
            color,
        });
    }
    mesh.indices.extend_from_slice(&[
        first_index,
        first_index + 1,
        first_index + 2,
        first_index + 2,
        first_index + 1,
        first_index + 3,
    ]);
    true
}

fn sort_projected_triangles(triangles: &mut [ProjectedTriangle]) {
    // Preserve stable painter order explicitly while using the in-place
    // unstable sort to avoid a temporary merge buffer on CPU-only machines.
    triangles.sort_unstable_by(|left, right| {
        left.depth
            .total_cmp(&right.depth)
            .then_with(|| left.draw_order.cmp(&right.draw_order))
    });
}

fn update_nearest_component_depth(
    best_hit: &mut Option<(f64, Uuid)>,
    component_id: Uuid,
    candidate_depth: f64,
) {
    if !candidate_depth.is_finite() {
        return;
    }
    // Greater camera-space depth is closer to the eye in this projection.
    // Equal-depth surfaces follow WGPU's LessEqual later-draw-wins rule.
    let replace = best_hit.is_none_or(|(depth, _)| candidate_depth >= depth - 1.0e-9);
    if replace {
        *best_hit = Some((candidate_depth, component_id));
    }
}

fn draw_empty_viewport(
    painter: &egui::Painter,
    rect: egui::Rect,
    component_count: usize,
    missing_meshes: usize,
) {
    let grid_spacing = 32.0;
    let grid_stroke = Stroke::new(1.0, Color32::from_gray(38));
    let mut x = rect.left();
    while x <= rect.right() {
        painter.line_segment(
            [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
            grid_stroke,
        );
        x += grid_spacing;
    }
    let mut y = rect.top();
    while y <= rect.bottom() {
        painter.line_segment(
            [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
            grid_stroke,
        );
        y += grid_spacing;
    }
    let text = if component_count == 0 {
        "No components in this project".to_owned()
    } else if missing_meshes > 0 {
        format!("Loading {missing_meshes} geometry asset(s)…")
    } else {
        "No displayable geometry".to_owned()
    };
    painter.text(
        rect.center(),
        Align2::CENTER_CENTER,
        text,
        FontId::proportional(16.0),
        Color32::from_gray(165),
    );
}

fn camera_basis(camera: &ViewportCamera) -> CameraBasis {
    let cp = camera.pitch.cos();
    let view = [
        cp * camera.yaw.sin(),
        cp * camera.yaw.cos(),
        camera.pitch.sin(),
    ];
    // Derive the horizontal axis from yaw, not a projection of the view.
    // At an exact top view cos(pitch) is nearly zero: normalizing the old
    // projected vector produced a bogus Z axis and collapsed the whole view.
    let right = [-camera.yaw.cos(), camera.yaw.sin(), 0.0];
    let up = normalize(cross(view, right));
    CameraBasis { right, up, view }
}

fn placement_box_corners(
    occurrence: &mecha_application::component_placement::PlacementOccurrencePreview,
    min: [f64; 3],
    max: [f64; 3],
) -> [[f64; 3]; 8] {
    std::array::from_fn(|i| {
        occurrence.transform_point(std::array::from_fn(|axis| {
            if i & (1 << axis) == 0 {
                min[axis]
            } else {
                max[axis]
            }
        }))
    })
}

fn project_camera_point(point: [f64; 3], basis: CameraBasis) -> [f64; 3] {
    [
        dot(point, basis.right),
        dot(point, basis.up),
        dot(point, basis.view),
    ]
}

fn camera_pick_ray(
    pointer: egui::Pos2,
    center: [f64; 2],
    pixels_per_unit: f32,
    screen_center: egui::Pos2,
    basis: CameraBasis,
) -> Option<([f64; 3], [f64; 3])> {
    if !pixels_per_unit.is_finite() || pixels_per_unit <= 0.0 {
        return None;
    }
    let inverse_scale = 1.0 / f64::from(pixels_per_unit);
    let camera_x = center[0] + f64::from(pointer.x - screen_center.x) * inverse_scale;
    let camera_y = center[1] - f64::from(pointer.y - screen_center.y) * inverse_scale;
    let ray_origin = add(scale(basis.right, camera_x), scale(basis.up, camera_y));
    let ray_direction = basis.view;
    if ray_origin
        .iter()
        .chain(ray_direction.iter())
        .any(|value| !value.is_finite())
    {
        return None;
    }
    Some((ray_origin, ray_direction))
}

fn ray_aabb_intersects_expanded(
    ray_origin: [f64; 3],
    ray_direction: [f64; 3],
    bounds_min: [f32; 3],
    bounds_max: [f32; 3],
    radius: f64,
) -> bool {
    if !radius.is_finite() || radius < 0.0 {
        return false;
    }
    let mut near_depth = f64::NEG_INFINITY;
    let mut far_depth = f64::INFINITY;
    for axis in 0..3 {
        let min = f64::from(bounds_min[axis]) - radius;
        let max = f64::from(bounds_max[axis]) + radius;
        if ray_direction[axis].abs() <= f64::EPSILON {
            if ray_origin[axis] < min || ray_origin[axis] > max {
                return false;
            }
            continue;
        }
        let a = (min - ray_origin[axis]) / ray_direction[axis];
        let b = (max - ray_origin[axis]) / ray_direction[axis];
        near_depth = near_depth.max(a.min(b));
        far_depth = far_depth.min(a.max(b));
        if near_depth > far_depth {
            return false;
        }
    }
    far_depth >= 0.0
}

struct GeometrySnapQuery<'a> {
    mesh: &'a ViewportMesh,
    world_transform: ComponentWorldTransform,
    component_id: Uuid,
    ray_origin_world: [f64; 3],
    ray_direction_world: [f64; 3],
    pixels_per_unit: f32,
    max_distance_pixels: f64,
}

fn query_mesh_geometry_snap(query: GeometrySnapQuery<'_>, snap_query: &mut SnapQueryAccumulator) {
    let GeometrySnapQuery {
        mesh,
        world_transform,
        component_id,
        ray_origin_world,
        ray_direction_world,
        pixels_per_unit,
        max_distance_pixels,
    } = query;
    if mesh.bvh.nodes.is_empty()
        || !pixels_per_unit.is_finite()
        || pixels_per_unit <= 0.0
        || !max_distance_pixels.is_finite()
        || max_distance_pixels <= 0.0
    {
        return;
    }
    let Some((ray_origin_local, ray_direction_local)) =
        world_transform.transform_ray_to_local(ray_origin_world, ray_direction_world)
    else {
        return;
    };
    let Some(inverse) = world_transform.inverse_matrix() else {
        return;
    };
    // The Frobenius norm bounds the inverse transform's largest singular
    // value, keeping this broadphase conservative under non-uniform scale.
    let inverse_norm = inverse
        .iter()
        .flatten()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt();
    let world_radius = max_distance_pixels / f64::from(pixels_per_unit);
    let local_radius = world_radius * inverse_norm;
    if !local_radius.is_finite() {
        return;
    }

    let mut stack = [0_u32; BVH_STACK_CAPACITY];
    let mut stack_len = 1usize;
    while stack_len > 0 {
        stack_len -= 1;
        let Some(node) = mesh.bvh.nodes.get(stack[stack_len] as usize) else {
            continue;
        };
        if !ray_aabb_intersects_expanded(
            ray_origin_local,
            ray_direction_local,
            node.bounds_min,
            node.bounds_max,
            local_radius,
        ) {
            continue;
        }
        if node.triangle_count == 0 {
            for child in [node.left_child, node.right_child] {
                if stack_len < BVH_STACK_CAPACITY {
                    stack[stack_len] = child;
                    stack_len += 1;
                }
            }
            continue;
        }
        let end = node.first_triangle.saturating_add(node.triangle_count);
        for order_index in node.first_triangle..end {
            let Some(&triangle_index) = mesh.bvh.triangle_order.get(order_index as usize) else {
                continue;
            };
            let Some(triangle) = mesh.triangles.get(triangle_index as usize) else {
                continue;
            };
            let Some(world_points) = world_transform.transform_triangle(triangle.points) else {
                continue;
            };
            snap_query.consider_triangle(SnapTriangle {
                component_id,
                points: world_points,
            });
        }
    }
}

fn camera_pan_to_center_world_point(
    point: [f64; 3],
    center: [f64; 2],
    pixels_per_unit: f32,
    basis: CameraBasis,
) -> [f32; 2] {
    if !pixels_per_unit.is_finite() || pixels_per_unit <= 0.0 {
        return [0.0, 0.0];
    }
    let projected = project_camera_point(point, basis);
    let scale = f64::from(pixels_per_unit);
    [
        ((center[0] - projected[0]) * scale) as f32,
        ((projected[1] - center[1]) * scale) as f32,
    ]
}

fn camera_ray_workplane_coordinates(
    pointer: egui::Pos2,
    center: [f64; 2],
    pixels_per_unit: f32,
    screen_center: egui::Pos2,
    basis: CameraBasis,
    frame: WorkplaneFrame,
) -> Option<[f64; 2]> {
    let (ray_origin, ray_direction) =
        camera_pick_ray(pointer, center, pixels_per_unit, screen_center, basis)?;
    frame
        .intersect_line(ray_origin, ray_direction)
        .map(|intersection| intersection.coordinates)
}

fn append_gpu_line_vertex(
    output: &mut Vec<u8>,
    point: [f64; 3],
    normal: [f64; 3],
    color: Color32,
) -> bool {
    let gpu_point = point.map(|coordinate| coordinate as f32);
    let gpu_normal = normal.map(|coordinate| coordinate as f32);
    if point.iter().any(|coordinate| !coordinate.is_finite())
        || gpu_point.iter().any(|coordinate| !coordinate.is_finite())
        || normal.iter().any(|coordinate| !coordinate.is_finite())
        || gpu_normal.iter().any(|coordinate| !coordinate.is_finite())
    {
        return false;
    }
    for value in gpu_point {
        output.extend_from_slice(&value.to_le_bytes());
    }
    for coordinate in gpu_normal {
        output.extend_from_slice(&coordinate.to_le_bytes());
    }
    for channel in color.to_srgba_unmultiplied() {
        output.extend_from_slice(&(f32::from(channel) / 255.0).to_le_bytes());
    }
    true
}

fn append_gpu_reference_frame_axes(
    output: &mut Vec<u8>,
    vertex_count: &mut u32,
    axes: &[ReferenceFrameAxis],
) {
    let available =
        crate::viewport_gpu::MAX_GPU_GRID_VERTICES.saturating_sub(*vertex_count as usize);
    let axis_count = axes.len().min(available / 2);
    for axis in axes.iter().take(axis_count) {
        if !append_gpu_line_vertex(output, axis.start, [0.0, 0.0, 1.0], axis.color)
            || !append_gpu_line_vertex(output, axis.end, [0.0, 0.0, 1.0], axis.color)
        {
            break;
        }
        *vertex_count += 2;
    }
}

const MAX_WORKPLANE_GRID_SEGMENTS: usize = 512;
const WORKPLANE_GRID_TARGET_PIXELS: f64 = 16.0;

fn workplane_grid_parameters(rect: egui::Rect, pixels_per_unit: f32) -> Option<(f64, i32)> {
    if !pixels_per_unit.is_finite()
        || pixels_per_unit <= 0.0
        || !rect.width().is_finite()
        || !rect.height().is_finite()
    {
        return None;
    }
    let desired_step = WORKPLANE_GRID_TARGET_PIXELS / f64::from(pixels_per_unit);
    if !desired_step.is_finite() || desired_step <= 0.0 {
        return None;
    }
    let decade = 10.0_f64.powf(desired_step.log10().floor());
    let normalized = desired_step / decade;
    let step = if normalized <= 1.0 {
        decade
    } else if normalized <= 2.0 {
        2.0 * decade
    } else if normalized <= 5.0 {
        5.0 * decade
    } else {
        10.0 * decade
    };
    if !step.is_finite() || step <= 0.0 {
        return None;
    }
    let half_extent = f64::from(rect.width().max(rect.height())) * 0.5 / f64::from(pixels_per_unit);
    let max_line_count = (MAX_WORKPLANE_GRID_SEGMENTS.saturating_sub(2) / 4) as f64;
    let line_count = (half_extent / step).ceil().clamp(2.0, max_line_count) as i32;
    Some((step, line_count))
}

fn workplane_grid_line_colors(index: i32) -> (Color32, Color32) {
    let major_color = if index % 5 == 0 {
        Color32::from_gray(52)
    } else {
        Color32::from_gray(35)
    };
    let v_axis_color = if index == 0 {
        Color32::from_rgb(76, 145, 92)
    } else {
        major_color
    };
    let u_axis_color = if index == 0 {
        Color32::from_rgb(166, 76, 76)
    } else {
        major_color
    };
    (v_axis_color, u_axis_color)
}

fn workplane_grid_depth_range(
    frame: WorkplaneFrame,
    rect: egui::Rect,
    pixels_per_unit: f32,
    basis: CameraBasis,
) -> Option<(f64, f64)> {
    if frame.n.iter().any(|coordinate| !coordinate.is_finite())
        || (dot(frame.n, frame.n) - 1.0).abs() > 1.0e-6
    {
        return None;
    }
    let (step, count) = workplane_grid_parameters(rect, pixels_per_unit)?;
    let half = step * f64::from(count);
    let corners = [
        frame.point(-half, -half),
        frame.point(-half, half),
        frame.point(half, -half),
        frame.point(half, half),
    ];
    if corners.iter().flatten().any(|x| !x.is_finite()) {
        return None;
    }
    let depths = corners.map(|point| dot(point, basis.view));
    let min = depths.into_iter().fold(f64::INFINITY, f64::min);
    let max = depths.into_iter().fold(f64::NEG_INFINITY, f64::max);
    (min.is_finite() && max.is_finite()).then_some((min, max))
}

fn gpu_grid_vertex_data(
    frame: WorkplaneFrame,
    rect: egui::Rect,
    pixels_per_unit: f32,
) -> (Vec<u8>, u32) {
    let Some((step, line_count)) = workplane_grid_parameters(rect, pixels_per_unit) else {
        return (Vec::new(), 0);
    };
    let vertex_count = ((line_count * 2 + 1) * 4) as u32;
    let mut bytes = Vec::with_capacity(vertex_count as usize * 40);
    let half = step * f64::from(line_count);
    let corners = [
        frame.point(-half, -half),
        frame.point(-half, half),
        frame.point(half, -half),
        frame.point(half, half),
    ];
    if corners
        .iter()
        .flatten()
        .any(|coordinate| !(*coordinate as f32).is_finite())
    {
        return (Vec::new(), 0);
    }
    for index in -line_count..=line_count {
        let coordinate = f64::from(index) * step;
        // The constant-u line through the origin is the positive-v axis;
        // the constant-v line through the origin is the positive-u axis.
        let (v_axis_color, u_axis_color) = workplane_grid_line_colors(index);
        let _ = append_gpu_line_vertex(
            &mut bytes,
            frame.point(coordinate, -half),
            frame.n,
            v_axis_color,
        );
        let _ = append_gpu_line_vertex(
            &mut bytes,
            frame.point(coordinate, half),
            frame.n,
            v_axis_color,
        );
        let _ = append_gpu_line_vertex(
            &mut bytes,
            frame.point(-half, coordinate),
            frame.n,
            u_axis_color,
        );
        let _ = append_gpu_line_vertex(
            &mut bytes,
            frame.point(half, coordinate),
            frame.n,
            u_axis_color,
        );
    }
    let vertex_count = (bytes.len() / 40) as u32;
    (bytes, vertex_count)
}

fn draw_grid(
    painter: &egui::Painter,
    rect: egui::Rect,
    basis: CameraBasis,
    center: [f64; 2],
    frame: WorkplaneFrame,
    pixels_per_unit: f32,
    screen_center: egui::Pos2,
) {
    let Some((step, line_count)) = workplane_grid_parameters(rect, pixels_per_unit) else {
        return;
    };
    let grid_point = |u: f64, v: f64| {
        let projected = project_camera_point(frame.point(u, v), basis);
        egui::pos2(
            screen_center.x + ((projected[0] - center[0]) as f32) * pixels_per_unit,
            screen_center.y - ((projected[1] - center[1]) as f32) * pixels_per_unit,
        )
    };
    let half = step * f64::from(line_count);
    for index in -line_count..=line_count {
        let coordinate = f64::from(index) * step;
        let (v_axis_color, u_axis_color) = workplane_grid_line_colors(index);
        painter.line_segment(
            [grid_point(coordinate, -half), grid_point(coordinate, half)],
            Stroke::new(1.25, v_axis_color),
        );
        painter.line_segment(
            [grid_point(-half, coordinate), grid_point(half, coordinate)],
            Stroke::new(1.25, u_axis_color),
        );
    }
}

fn draw_axes(
    painter: &egui::Painter,
    basis: CameraBasis,
    center: [f64; 2],
    scale: f32,
    screen_center: egui::Pos2,
) {
    let axis_length = (1.0 / scale.max(0.001) as f64).max(0.5);
    let project = |point: [f64; 3]| {
        let projected = project_camera_point(point, basis);
        egui::pos2(
            screen_center.x + (projected[0] - center[0]) as f32 * scale,
            screen_center.y - (projected[1] - center[1]) as f32 * scale,
        )
    };
    let origin = project([0.0, 0.0, 0.0]);
    for (axis, color) in [
        ([axis_length, 0.0, 0.0], Color32::from_rgb(190, 82, 75)),
        ([0.0, axis_length, 0.0], Color32::from_rgb(83, 165, 105)),
        ([0.0, 0.0, axis_length], Color32::from_rgb(82, 135, 205)),
    ] {
        painter.line_segment([origin, project(axis)], Stroke::new(1.6, color));
    }
}

fn shade_color(color: Color32, shade: f64, selected: bool) -> Color32 {
    let mut channels = [
        color.r() as f64 / 255.0,
        color.g() as f64 / 255.0,
        color.b() as f64 / 255.0,
    ];
    for channel in &mut channels {
        *channel = (*channel * shade).clamp(0.0, 1.0);
        if selected {
            *channel = (*channel * 0.72 + 0.28).clamp(0.0, 1.0);
        }
    }
    Color32::from_rgba_unmultiplied(
        (channels[0] * 255.0).round() as u8,
        (channels[1] * 255.0).round() as u8,
        (channels[2] * 255.0).round() as u8,
        color.a(),
    )
}

fn srgba_color(color: [f32; 4]) -> Color32 {
    Color32::from_rgba_unmultiplied(
        (color[0].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[1].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[2].clamp(0.0, 1.0) * 255.0).round() as u8,
        (color[3].clamp(0.0, 1.0) * 255.0).round() as u8,
    )
}

#[cfg(test)]
fn component_world_point(
    component: &Component,
    components: &HashMap<Uuid, &Component>,
    point: [f64; 3],
) -> Option<[f64; 3]> {
    let mut point = point;
    let mut current = Some(component);
    let mut visited = 0usize;
    while let Some(item) = current {
        point = transform_point(&item.transform, point);
        if point.iter().any(|value| !value.is_finite()) {
            return None;
        }
        visited += 1;
        if visited > components.len() {
            return None;
        }
        current = item
            .parent_component_id
            .and_then(|parent_id| components.get(&parent_id).copied());
        if item.parent_component_id.is_some() && current.is_none() {
            return None;
        }
    }
    Some(point)
}

fn fit_warning_corners(world:ComponentWorldTransform,min:[f64;3],max:[f64;3])->Option<[[f64;3];8]> {
    let mut low=[f64::INFINITY;3];
    let mut high=[f64::NEG_INFINITY;3];
    for i in 0..8 {
        let local=std::array::from_fn(|axis|if i&(1<<axis)==0{min[axis]}else{max[axis]});
        let point=world.transform_point(local)?;
        for axis in 0..3 {low[axis]=low[axis].min(point[axis]);high[axis]=high[axis].max(point[axis]);}
    }
    Some(std::array::from_fn(|i|std::array::from_fn(|axis|if i&(1<<axis)==0{low[axis]}else{high[axis]})))
}

fn local_component_world_transform(transform: &Transform) -> Option<ComponentWorldTransform> {
    // This is algebraically identical to transforming the origin and three
    // unit basis points, but avoids four quaternion point transforms per node.
    let [x, y, z, w] = transform.rotation_xyzw;
    let [scale_x, scale_y, scale_z] = transform.scale;
    let rotation = [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ];
    let linear = [
        [
            rotation[0][0] * scale_x,
            rotation[0][1] * scale_y,
            rotation[0][2] * scale_z,
        ],
        [
            rotation[1][0] * scale_x,
            rotation[1][1] * scale_y,
            rotation[1][2] * scale_z,
        ],
        [
            rotation[2][0] * scale_x,
            rotation[2][1] * scale_y,
            rotation[2][2] * scale_z,
        ],
    ];
    let origin = transform.position_m;
    if origin
        .iter()
        .chain(linear.iter().flatten())
        .any(|value| !value.is_finite())
    {
        return None;
    }
    Some(ComponentWorldTransform { origin, linear })
}

#[cfg(test)]
fn reference_local_component_world_transform(
    transform: &Transform,
) -> Option<ComponentWorldTransform> {
    let origin = transform_point(transform, [0.0, 0.0, 0.0]);
    let x = transform_point(transform, [1.0, 0.0, 0.0]);
    let y = transform_point(transform, [0.0, 1.0, 0.0]);
    let z = transform_point(transform, [0.0, 0.0, 1.0]);
    let basis = [sub(x, origin), sub(y, origin), sub(z, origin)];
    let linear = [
        [basis[0][0], basis[1][0], basis[2][0]],
        [basis[0][1], basis[1][1], basis[2][1]],
        [basis[0][2], basis[1][2], basis[2][2]],
    ];
    if origin
        .iter()
        .chain(linear.iter().flatten())
        .any(|value| !value.is_finite())
    {
        return None;
    }
    Some(ComponentWorldTransform { origin, linear })
}

fn compose_component_world_transform(
    parent: ComponentWorldTransform,
    local: ComponentWorldTransform,
) -> Option<ComponentWorldTransform> {
    let origin = parent.transform_point(local.origin)?;
    let mut linear = [[0.0; 3]; 3];
    for (row, output_row) in linear.iter_mut().enumerate() {
        for (column, output) in output_row.iter_mut().enumerate() {
            *output = (0..3)
                .map(|inner| parent.linear[row][inner] * local.linear[inner][column])
                .sum();
        }
    }
    if origin
        .iter()
        .chain(linear.iter().flatten())
        .any(|value| !value.is_finite())
    {
        return None;
    }
    Some(ComponentWorldTransform { origin, linear })
}

fn build_reference_frame_axes(
    project: &ProjectDocument,
    world_transforms: &ComponentWorldTransformCache,
    pixels_per_unit: f32,
) -> Vec<ReferenceFrameAxis> {
    if !pixels_per_unit.is_finite() || pixels_per_unit <= 0.0 {
        return Vec::new();
    }

    let body_component_ids: HashMap<Uuid, Uuid> = project
        .bodies
        .iter()
        .map(|body: &AssemblyBody| (body.id, body.component_id))
        .collect();
    let axis_length = (36.0 / f64::from(pixels_per_unit)).clamp(0.02, 1_000.0);
    let axis_colors = [
        Color32::from_rgb(220, 80, 75),
        Color32::from_rgb(85, 185, 110),
        Color32::from_rgb(90, 145, 220),
    ];
    let mut axes = Vec::with_capacity(
        project
            .reference_frames
            .len()
            .min(MAX_REFERENCE_FRAME_MARKERS)
            .saturating_mul(3),
    );
    let mut marker_count = 0usize;

    for frame in &project.reference_frames {
        if marker_count >= MAX_REFERENCE_FRAME_MARKERS {
            break;
        }
        let previous_axis_count = axes.len();
        let Some(component_id) = body_component_ids.get(&frame.body_id).copied() else {
            continue;
        };
        let Some(body_world) = world_transforms.get(&component_id).copied() else {
            continue;
        };
        let Some(frame_local) = local_component_world_transform(&frame.transform) else {
            continue;
        };
        let Some(frame_world) = compose_component_world_transform(body_world, frame_local) else {
            continue;
        };

        for (axis_index, color) in axis_colors.into_iter().enumerate() {
            let direction = [
                frame_world.linear[0][axis_index],
                frame_world.linear[1][axis_index],
                frame_world.linear[2][axis_index],
            ];
            let magnitude = dot(direction, direction).sqrt();
            if !magnitude.is_finite() || magnitude <= f64::MIN_POSITIVE {
                continue;
            }
            let end = add(
                frame_world.origin,
                scale(direction, axis_length / magnitude),
            );
            if end.iter().any(|value| !value.is_finite()) {
                continue;
            }
            axes.push(ReferenceFrameAxis {
                start: frame_world.origin,
                end,
                color,
            });
        }
        if axes.len() > previous_axis_count {
            marker_count += 1;
        }
    }

    axes
}

#[derive(Clone, Copy, Debug)]
enum WorldTransformCacheEntry {
    Visiting,
    Resolved(ComponentWorldTransform),
    Invalid,
}

#[derive(Default)]
struct ComponentWorldTransformCache {
    entries: HashMap<Uuid, WorldTransformCacheEntry>,
}

impl ComponentWorldTransformCache {
    fn clear(&mut self) {
        self.entries.clear();
    }

    fn get(&self, component_id: &Uuid) -> Option<&ComponentWorldTransform> {
        match self.entries.get(component_id)? {
            WorldTransformCacheEntry::Resolved(transform) => Some(transform),
            WorldTransformCacheEntry::Visiting | WorldTransformCacheEntry::Invalid => None,
        }
    }

    fn entry(&self, component_id: &Uuid) -> Option<WorldTransformCacheEntry> {
        self.entries.get(component_id).copied()
    }

    fn contains_key(&self, component_id: &Uuid) -> bool {
        self.entries.contains_key(component_id)
    }

    fn mark_visiting(&mut self, component_id: Uuid) {
        self.entries
            .insert(component_id, WorldTransformCacheEntry::Visiting);
    }

    fn mark_invalid(&mut self, component_id: Uuid) {
        self.entries
            .insert(component_id, WorldTransformCacheEntry::Invalid);
    }

    fn insert(&mut self, component_id: Uuid, transform: ComponentWorldTransform) {
        self.entries
            .insert(component_id, WorldTransformCacheEntry::Resolved(transform));
    }

    #[cfg(test)]
    fn len(&self) -> usize {
        self.entries
            .values()
            .filter(|entry| matches!(entry, WorldTransformCacheEntry::Resolved(_)))
            .count()
    }

    #[cfg(test)]
    fn capacity(&self) -> usize {
        self.entries.capacity()
    }

    #[cfg(test)]
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
fn build_component_world_transform_cache_into(
    root_component_ids: impl IntoIterator<Item = Uuid>,
    components: &HashMap<Uuid, &Component>,
    cache: &mut ComponentWorldTransformCache,
    path: &mut Vec<Uuid>,
) {
    // Clearing retains allocations, so the desktop viewport can reuse the
    // hierarchy cache and traversal stack each frame.
    cache.clear();
    path.clear();

    for root_id in root_component_ids {
        if cache.contains_key(&root_id) {
            continue;
        }
        if !components.contains_key(&root_id) {
            cache.mark_invalid(root_id);
            continue;
        }

        path.clear();
        let mut current_id = Some(root_id);
        let mut chain_valid = true;

        while let Some(component_id) = current_id {
            match cache.entry(&component_id) {
                Some(WorldTransformCacheEntry::Resolved(_)) => break,
                Some(WorldTransformCacheEntry::Visiting | WorldTransformCacheEntry::Invalid) => {
                    // A visiting node is a cycle in this chain; an invalid
                    // node means a previously resolved ancestor chain failed.
                    chain_valid = false;
                    break;
                }
                None => {}
            }

            let Some(component) = components.get(&component_id).copied() else {
                chain_valid = false;
                break;
            };

            cache.mark_visiting(component_id);
            path.push(component_id);
            current_id = component.parent_component_id;

            if let Some(parent_id) = current_id
                && !components.contains_key(&parent_id)
            {
                cache.mark_invalid(parent_id);
                chain_valid = false;
                break;
            }
        }

        for component_id in path.drain(..).rev() {
            if !chain_valid {
                cache.mark_invalid(component_id);
                continue;
            }

            let Some(component) = components.get(&component_id).copied() else {
                cache.mark_invalid(component_id);
                chain_valid = false;
                continue;
            };

            let local = local_component_world_transform(&component.transform);
            let world = match (component.parent_component_id, local) {
                (None, Some(local)) => Some(local),
                (Some(parent_id), Some(local)) => cache
                    .get(&parent_id)
                    .copied()
                    .and_then(|parent| compose_component_world_transform(parent, local)),
                _ => None,
            };

            if let Some(world) = world {
                cache.insert(component_id, world);
            } else {
                cache.mark_invalid(component_id);
                chain_valid = false;
            }
        }
    }
}

fn build_component_world_transform_cache_from_indices_into(
    root_component_ids: impl IntoIterator<Item = Uuid>,
    components: &[Component],
    component_indices: &HashMap<Uuid, usize>,
    cache: &mut ComponentWorldTransformCache,
    path: &mut Vec<Uuid>,
) {
    cache.clear();
    path.clear();

    for root_id in root_component_ids {
        if cache.contains_key(&root_id) {
            continue;
        }
        if !component_indices.contains_key(&root_id) {
            cache.mark_invalid(root_id);
            continue;
        }

        path.clear();
        let mut current_id = Some(root_id);
        let mut chain_valid = true;

        while let Some(component_id) = current_id {
            match cache.entry(&component_id) {
                Some(WorldTransformCacheEntry::Resolved(_)) => break,
                Some(WorldTransformCacheEntry::Visiting | WorldTransformCacheEntry::Invalid) => {
                    chain_valid = false;
                    break;
                }
                None => {}
            }

            let Some(component_index) = component_indices.get(&component_id).copied() else {
                chain_valid = false;
                break;
            };
            let Some(component) = components.get(component_index) else {
                chain_valid = false;
                break;
            };

            cache.mark_visiting(component_id);
            path.push(component_id);
            current_id = component.parent_component_id;

            if let Some(parent_id) = current_id
                && !component_indices.contains_key(&parent_id)
            {
                cache.mark_invalid(parent_id);
                chain_valid = false;
                break;
            }
        }

        for component_id in path.drain(..).rev() {
            if !chain_valid {
                cache.mark_invalid(component_id);
                continue;
            }

            let Some(component_index) = component_indices.get(&component_id).copied() else {
                cache.mark_invalid(component_id);
                chain_valid = false;
                continue;
            };
            let Some(component) = components.get(component_index) else {
                cache.mark_invalid(component_id);
                chain_valid = false;
                continue;
            };

            let local = local_component_world_transform(&component.transform);
            let world = match (component.parent_component_id, local) {
                (None, Some(local)) => Some(local),
                (Some(parent_id), Some(local)) => cache
                    .get(&parent_id)
                    .copied()
                    .and_then(|parent| compose_component_world_transform(parent, local)),
                _ => None,
            };

            if let Some(world) = world {
                cache.insert(component_id, world);
            } else {
                cache.mark_invalid(component_id);
                chain_valid = false;
            }
        }
    }
}

#[cfg(test)]
fn build_component_world_transform_cache(
    root_component_ids: impl IntoIterator<Item = Uuid>,
    components: &HashMap<Uuid, &Component>,
) -> ComponentWorldTransformCache {
    let mut cache = ComponentWorldTransformCache::default();
    let mut path = Vec::new();
    build_component_world_transform_cache_into(
        root_component_ids,
        components,
        &mut cache,
        &mut path,
    );
    cache
}

#[cfg(test)]
fn component_world_transform(
    component: &Component,
    components: &HashMap<Uuid, &Component>,
) -> Option<ComponentWorldTransform> {
    // Independent reference implementation used to verify the shared cache.
    let mut points = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let mut current = Some(component);
    let mut visited = 0usize;
    while let Some(item) = current {
        for point in &mut points {
            *point = transform_point(&item.transform, *point);
            if point.iter().any(|value| !value.is_finite()) {
                return None;
            }
        }
        visited += 1;
        if visited > components.len() {
            return None;
        }
        current = item
            .parent_component_id
            .and_then(|parent_id| components.get(&parent_id).copied());
        if item.parent_component_id.is_some() && current.is_none() {
            return None;
        }
    }
    let origin = points[0];
    let basis = [
        sub(points[1], origin),
        sub(points[2], origin),
        sub(points[3], origin),
    ];
    let linear = [
        [basis[0][0], basis[1][0], basis[2][0]],
        [basis[0][1], basis[1][1], basis[2][1]],
        [basis[0][2], basis[1][2], basis[2][2]],
    ];
    if origin
        .iter()
        .chain(linear.iter().flatten())
        .any(|value| !value.is_finite())
    {
        return None;
    }
    Some(ComponentWorldTransform { origin, linear })
}

fn inverse_3x3(matrix: [[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let determinant = matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
    let column_lengths = std::array::from_fn::<_, 3, _>(|column| {
        (0..3)
            .map(|row| matrix[row][column] * matrix[row][column])
            .sum::<f64>()
            .sqrt()
    });
    let determinant_scale = column_lengths[0] * column_lengths[1] * column_lengths[2];
    if !determinant.is_finite()
        || !determinant_scale.is_finite()
        || determinant_scale <= f64::MIN_POSITIVE
        || determinant.abs() <= determinant_scale * 1.0e-12
    {
        return None;
    }
    let inverse = [
        [
            (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) / determinant,
            (matrix[0][2] * matrix[2][1] - matrix[0][1] * matrix[2][2]) / determinant,
            (matrix[0][1] * matrix[1][2] - matrix[0][2] * matrix[1][1]) / determinant,
        ],
        [
            (matrix[1][2] * matrix[2][0] - matrix[1][0] * matrix[2][2]) / determinant,
            (matrix[0][0] * matrix[2][2] - matrix[0][2] * matrix[2][0]) / determinant,
            (matrix[0][2] * matrix[1][0] - matrix[0][0] * matrix[1][2]) / determinant,
        ],
        [
            (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]) / determinant,
            (matrix[0][1] * matrix[2][0] - matrix[0][0] * matrix[2][1]) / determinant,
            (matrix[0][0] * matrix[1][1] - matrix[0][1] * matrix[1][0]) / determinant,
        ],
    ];
    inverse
        .iter()
        .flatten()
        .all(|value| value.is_finite())
        .then_some(inverse)
}

fn multiply_matrix_vector(matrix: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    matrix.map(|row| dot(row, vector))
}

#[cfg(test)]
fn component_world_ray_to_local(
    component: &Component,
    components: &HashMap<Uuid, &Component>,
    ray_origin: [f64; 3],
    ray_direction: [f64; 3],
) -> Option<([f64; 3], [f64; 3])> {
    component_world_transform(component, components)?
        .transform_ray_to_local(ray_origin, ray_direction)
}

#[cfg(test)]
fn component_world_matrices(
    component: &Component,
    components: &HashMap<Uuid, &Component>,
) -> Option<ComponentWorldMatrices> {
    component_world_transform(component, components)?.to_gpu_matrices()
}

fn camera_bounds_intersects_viewport(
    bounds: CameraSpaceBounds,
    center: [f64; 2],
    pixels_per_unit: f32,
    screen_center: egui::Pos2,
    rect: egui::Rect,
) -> bool {
    let min_x = screen_center.x + (bounds.min[0] - center[0]) as f32 * pixels_per_unit;
    let max_x = screen_center.x + (bounds.max[0] - center[0]) as f32 * pixels_per_unit;
    let min_y = screen_center.y - (bounds.max[1] - center[1]) as f32 * pixels_per_unit;
    let max_y = screen_center.y - (bounds.min[1] - center[1]) as f32 * pixels_per_unit;

    max_x >= rect.left() && min_x <= rect.right() && max_y >= rect.top() && min_y <= rect.bottom()
}

fn camera_bounds_contains_pointer(
    bounds: CameraSpaceBounds,
    center: [f64; 2],
    pixels_per_unit: f32,
    screen_center: egui::Pos2,
    pointer: egui::Pos2,
) -> bool {
    if !pixels_per_unit.is_finite() || pixels_per_unit <= 0.0 {
        return false;
    }
    let min_x = screen_center.x + (bounds.min[0] - center[0]) as f32 * pixels_per_unit;
    let max_x = screen_center.x + (bounds.max[0] - center[0]) as f32 * pixels_per_unit;
    let min_y = screen_center.y - (bounds.max[1] - center[1]) as f32 * pixels_per_unit;
    let max_y = screen_center.y - (bounds.min[1] - center[1]) as f32 * pixels_per_unit;

    pointer.x >= min_x && pointer.x <= max_x && pointer.y >= min_y && pointer.y <= max_y
}

fn component_camera_bounds(
    mesh: &ViewportMesh,
    world_transform: ComponentWorldTransform,
    basis: CameraBasis,
) -> Option<CameraSpaceBounds> {
    if mesh
        .local_bounds_min
        .iter()
        .chain(mesh.local_bounds_max.iter())
        .any(|value| !value.is_finite())
    {
        return None;
    }

    let mut bounds_min = [f64::INFINITY; 2];
    let mut bounds_max = [f64::NEG_INFINITY; 2];
    let mut depth_min = f64::INFINITY;
    let mut depth_max = f64::NEG_INFINITY;

    for x in [mesh.local_bounds_min[0], mesh.local_bounds_max[0]] {
        for y in [mesh.local_bounds_min[1], mesh.local_bounds_max[1]] {
            for z in [mesh.local_bounds_min[2], mesh.local_bounds_max[2]] {
                let world = world_transform.transform_point([x, y, z])?;
                let view = project_camera_point(world, basis);
                bounds_min[0] = bounds_min[0].min(view[0]);
                bounds_min[1] = bounds_min[1].min(view[1]);
                bounds_max[0] = bounds_max[0].max(view[0]);
                bounds_max[1] = bounds_max[1].max(view[1]);
                depth_min = depth_min.min(view[2]);
                depth_max = depth_max.max(view[2]);
            }
        }
    }

    Some(CameraSpaceBounds {
        min: bounds_min,
        max: bounds_max,
        depth_min,
        depth_max,
    })
}

#[cfg(test)]
fn component_world_triangle(
    component: &Component,
    components: &HashMap<Uuid, &Component>,
    points: [[f32; 3]; 3],
) -> Option<[[f64; 3]; 3]> {
    component_world_transform(component, components)?.transform_triangle(points)
}

#[cfg(test)]
fn transform_point(transform: &Transform, point: [f64; 3]) -> [f64; 3] {
    let scaled = [
        point[0] * transform.scale[0],
        point[1] * transform.scale[1],
        point[2] * transform.scale[2],
    ];
    let [x, y, z, w] = transform.rotation_xyzw;
    let qv = [x, y, z];
    let t = scale(cross(qv, scaled), 2.0);
    let rotated = add(scaled, add(scale(t, w), cross(qv, t)));
    add(rotated, transform.position_m)
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(value: [f64; 3], factor: f64) -> [f64; 3] {
    [value[0] * factor, value[1] * factor, value[2] * factor]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(vector: [f64; 3]) -> [f64; 3] {
    let length = dot(vector, vector).sqrt();
    if length <= f64::EPSILON {
        [0.0, 0.0, 1.0]
    } else {
        scale(vector, 1.0 / length)
    }
}

#[cfg(test)]
mod tests {
    use mecha_domain::ReferenceFrame;

    use super::*;
    use crate::geometry_snap::SnapFeatureKind;

    #[test]
    fn exact_top_camera_basis_is_orthonormal_and_preserves_xy() {
        let mut camera=ViewportCamera::default();
        camera.set_preset(CameraPreset::Top);
        let basis=camera_basis(&camera);
        for vector in [basis.right,basis.up,basis.view] { assert!((dot(vector,vector)-1.).abs()<1e-12); }
        assert!(dot(basis.right,basis.up).abs()<1e-12);
        assert!(dot(basis.right,basis.view).abs()<1e-12);
        assert!(dot(basis.up,basis.view).abs()<1e-12);
        let x=project_camera_point([1.,0.,0.],basis);
        let y=project_camera_point([0.,1.,0.],basis);
        assert!((x[0].abs()-1.).abs()<1e-12);
        assert!((y[1].abs()-1.).abs()<1e-12);
        assert!(x[2].abs()<1e-12 && y[2].abs()<1e-12);
    }

    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn saved_mesh_placement_bounds_draw_without_changing_document() {
        use mecha_application::{
            DocumentSession,
            component_placement::{RotationAxis, begin_translation, preview_placement},
        };
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let mut doc = mecha_project::load_project(&path).unwrap();
        // In-memory unjointed copy for placement testing. Source stays unchanged.
        doc.joints.clear();
        doc.reference_frames.clear();
        doc.bodies.clear();
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut cache = HashMap::new();
        for asset in &doc.geometry_assets {
            let (metadata, object) =
                mecha_project::load_project_geometry_mesh(&path, asset.id).unwrap();
            cache.insert(
                asset.id,
                ViewportMesh::decode(&metadata, &object.bytes).unwrap(),
            );
        }
        let component = doc
            .components
            .iter()
            .find(|c| c.geometry_asset_id.is_some())
            .unwrap();
        let draft = begin_translation(&session, component.id).unwrap();
        let mut target = draft.original_mm;
        target[0] += 10.0;
        let preview = preview_placement(&session, &draft, target, RotationAxis::Z, 45.0).unwrap();
        let mesh = &cache[&component.geometry_asset_id.unwrap()];
        let corners = placement_box_corners(
            &preview.occurrences[0],
            mesh.local_bounds_min,
            mesh.local_bounds_max,
        );
        assert!(corners.iter().flatten().all(|v| v.is_finite()));
        let mut scratch = ViewportScratch::default();
        scratch.placement_preview = Some(preview);
        let pattern_draft =
            mecha_application::component_duplicate::begin_duplicate(&session, component.id).unwrap();
        let pattern = mecha_application::component_duplicate::preview_pattern(
            &session,
            &pattern_draft,
            "Pattern",
            mecha_application::component_duplicate::PatternRequest::Linear {
                step_mm: [15., 0., 0.],
                count: 3,
            },
        )
        .unwrap();
        assert_eq!(pattern.total_occurrences, 3);
        scratch.pattern_warning_ids.insert(pattern.occurrences[0].component_id);
        scratch.pattern_preview = Some(pattern);
        let mut camera = ViewportCamera::default();
        let mut selected = Some(component.id);
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960.0, 640.0),
                )),
                ..Default::default()
            },
            |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    draw_with_scratch(
                        ui,
                        session.document(),
                        &cache,
                        &mut camera,
                        &mut selected,
                        &mut scratch,
                    );
                });
            },
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        output.textures_delta.clear();
        let orange_vertices: usize = primitives
            .iter()
            .filter_map(|p| match &p.primitive {
                egui::epaint::Primitive::Mesh(mesh) => Some(
                    mesh.vertices
                        .iter()
                        .filter(|v| v.color == Color32::from_rgb(255, 174, 82))
                        .count(),
                ),
                _ => None,
            })
            .sum();
        assert!(orange_vertices > 30);
        let red_vertices: usize = primitives.iter().filter_map(|p| match &p.primitive {
            egui::epaint::Primitive::Mesh(mesh) => Some(mesh.vertices.iter().filter(|v|v.color==Color32::from_rgb(255,83,93)).count()),
            _ => None,
        }).sum();
        assert!(red_vertices > 30);
        let cyan_vertices = primitives
            .iter()
            .filter_map(|p| match &p.primitive {
                egui::epaint::Primitive::Mesh(mesh) => Some(
                    mesh.vertices
                        .iter()
                        .filter(|v| v.color == Color32::from_rgb(76, 225, 240))
                        .count(),
                ),
                _ => None,
            })
            .sum::<usize>();
        assert!(
            cyan_vertices > 0,
            "preview overlay must submit cyan geometry"
        );
        assert_eq!(session.document(), &doc);
        assert!(!session.is_dirty());
        assert_eq!(selected, Some(component.id));
    }

    fn reference_machine_metadata() -> [String; 5] {
        #[cfg(target_os = "linux")]
        {
            let cpu_model = std::fs::read_to_string("/proc/cpuinfo")
                .ok()
                .and_then(|contents| {
                    contents.lines().find_map(|line| {
                        let (key, value) = line.split_once(':')?;
                        matches!(key.trim(), "model name" | "Hardware")
                            .then(|| value.trim().to_owned())
                    })
                })
                .unwrap_or_else(|| "unavailable".to_owned());
            let memory_mib = std::fs::read_to_string("/proc/meminfo")
                .ok()
                .and_then(|contents| {
                    contents.lines().find_map(|line| {
                        let value = line.strip_prefix("MemTotal:")?.split_whitespace().next()?;
                        value.parse::<u64>().ok().map(|kib| kib / 1024)
                    })
                })
                .map(|mib| format!("{mib} MiB"))
                .unwrap_or_else(|| "unavailable".to_owned());
            let kernel = std::fs::read_to_string("/proc/sys/kernel/osrelease")
                .map(|value| value.trim().to_owned())
                .unwrap_or_else(|_| "unavailable".to_owned());
            let distribution = std::fs::read_to_string("/etc/os-release")
                .ok()
                .and_then(|contents| {
                    contents.lines().find_map(|line| {
                        let value = line.strip_prefix("PRETTY_NAME=")?;
                        Some(value.trim_matches('"').to_owned())
                    })
                })
                .unwrap_or_else(|| "unavailable".to_owned());
            let session =
                std::env::var("XDG_SESSION_TYPE").unwrap_or_else(|_| "unknown".to_owned());
            [cpu_model, memory_mib, kernel, distribution, session]
        }
        #[cfg(not(target_os = "linux"))]
        {
            [
                "unavailable".to_owned(),
                "unavailable".to_owned(),
                "unavailable".to_owned(),
                "unavailable".to_owned(),
                std::env::var("XDG_SESSION_TYPE").unwrap_or_else(|_| "unknown".to_owned()),
            ]
        }
    }

    #[test]
    #[ignore = "manual CPU reference-machine benchmark; run in release mode with --nocapture"]
    fn cpu_preview_reference_benchmark() {
        use std::hint::black_box;

        const GRID_WIDTH: usize = 250;
        const GRID_TILES: usize = 25_000;
        const TRIANGLE_COUNT: usize = GRID_TILES * 2;
        const BUILD_WARMUP_RUNS: usize = 2;
        const BUILD_SAMPLES: usize = 21;
        const FRAME_WARMUP_SAMPLES: usize = 2;
        const FRAME_SAMPLES: usize = 21;
        const PICK_WARMUP_BATCHES: usize = 2;
        const PICK_BATCHES: usize = 21;
        const RAYS_PER_BATCH: usize = 250;

        fn summarize(samples: &mut [f64]) -> (f64, f64) {
            samples.sort_by(f64::total_cmp);
            let median = samples[samples.len() / 2];
            let p95_index = samples
                .len()
                .saturating_mul(95)
                .div_ceil(100)
                .saturating_sub(1)
                .min(samples.len() - 1);
            (median, samples[p95_index])
        }

        let mut triangles = Vec::with_capacity(TRIANGLE_COUNT);
        for tile_index in 0..GRID_TILES {
            let x = (tile_index % GRID_WIDTH) as f32;
            let y = (tile_index / GRID_WIDTH) as f32;
            let color = if tile_index.is_multiple_of(2) {
                Color32::from_rgb(180, 195, 215)
            } else {
                Color32::from_rgb(205, 185, 165)
            };
            triangles.push(ViewportTriangle {
                points: [[x, y, 0.0], [x + 1.0, y, 0.0], [x + 1.0, y + 1.0, 0.0]],
                base_color: color,
            });
            triangles.push(ViewportTriangle {
                points: [[x, y, 0.0], [x + 1.0, y + 1.0, 0.0], [x, y + 1.0, 0.0]],
                base_color: color,
            });
        }
        assert_eq!(triangles.len(), TRIANGLE_COUNT);

        let mut build_samples = Vec::with_capacity(BUILD_SAMPLES);
        for run in 0..(BUILD_WARMUP_RUNS + BUILD_SAMPLES) {
            let started = Instant::now();
            let candidate = TriangleBvh::build(&triangles);
            let elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;
            black_box(candidate);
            if run >= BUILD_WARMUP_RUNS {
                build_samples.push(elapsed_ms);
            }
        }
        let (build_median_ms, build_p95_ms) = summarize(&mut build_samples);
        let bvh = TriangleBvh::build(&triangles);
        let mesh = ViewportMesh {
            source_sha256: String::new(),
            face_appearance_sha256: String::new(),
            triangles,
            bvh,
            source_triangle_count: TRIANGLE_COUNT,
            display_lod_stride: 1,
            local_bounds_min: [0.0, 0.0, 0.0],
            local_bounds_max: [GRID_WIDTH as f64, (GRID_TILES / GRID_WIDTH) as f64, 0.0],
        };
        let payload_mib = mesh.estimated_heap_payload_bytes() as f64 / (1024.0 * 1024.0);

        let [cpu_model, memory, kernel, distribution, session] = reference_machine_metadata();
        println!(
            "CPU viewport benchmark | OS={} arch={} logical_threads={} debug_build={}",
            std::env::consts::OS,
            std::env::consts::ARCH,
            std::thread::available_parallelism().map_or(1, usize::from),
            cfg!(debug_assertions),
        );
        println!(
            "Host | CPU={cpu_model} | RAM={memory} | distro={distribution} | kernel={kernel} | session={session}",
        );
        println!(
            "Sampling | warmups: build={} frame={} pick={} | measured: build={} frame={} pick-batches={} rays/batch={}",
            BUILD_WARMUP_RUNS,
            FRAME_WARMUP_SAMPLES,
            PICK_WARMUP_BATCHES,
            BUILD_SAMPLES,
            FRAME_SAMPLES,
            PICK_BATCHES,
            RAYS_PER_BATCH,
        );
        println!(
            "Synthetic source: {} triangles | retained mesh + BVH payload: {:.2} MiB",
            mesh.triangle_count(),
            payload_mib,
        );
        println!(
            "BVH build ({} runs): median={:.3} ms p95={:.3} ms",
            BUILD_SAMPLES, build_median_ms, build_p95_ms,
        );

        const HIERARCHY_DEPTH: usize = 8;
        const HIERARCHY_LEAVES: usize = 256;
        const HIERARCHY_WARMUP_SAMPLES: usize = 2;
        const HIERARCHY_SAMPLES: usize = 21;
        let mut hierarchy = Vec::with_capacity(HIERARCHY_DEPTH + HIERARCHY_LEAVES);
        let mut parent_component_id = None;
        let hierarchy_axis = normalize([0.2, 0.8, 0.3]);
        for index in 0..HIERARCHY_DEPTH {
            let angle = index as f64 * 0.09 + 0.03;
            let half_sine = (angle * 0.5).sin();
            let component = Component {
                parent_component_id,
                transform: Transform {
                    position_m: [
                        index as f64 * 0.035,
                        -(index as f64) * 0.018,
                        index as f64 * 0.012,
                    ],
                    rotation_xyzw: [
                        hierarchy_axis[0] * half_sine,
                        hierarchy_axis[1] * half_sine,
                        hierarchy_axis[2] * half_sine,
                        (angle * 0.5).cos(),
                    ],
                    scale: [
                        1.0 + index as f64 * 0.01,
                        0.95 + index as f64 * 0.007,
                        1.05 - index as f64 * 0.004,
                    ],
                },
                ..Component::placeholder("Benchmark shared ancestor")
            };
            parent_component_id = Some(component.id);
            hierarchy.push(component);
        }
        let shared_parent_id = parent_component_id.expect("benchmark hierarchy has ancestors");
        for index in 0..HIERARCHY_LEAVES {
            let angle = index as f64 * 0.002;
            let component = Component {
                parent_component_id: Some(shared_parent_id),
                transform: Transform {
                    position_m: [(index % 32) as f64 * 0.04, (index / 32) as f64 * 0.04, 0.0],
                    rotation_xyzw: [0.0, 0.0, (angle * 0.5).sin(), (angle * 0.5).cos()],
                    scale: [1.0, 1.0, 1.0],
                },
                ..Component::placeholder("Benchmark geometry occurrence")
            };
            hierarchy.push(component);
        }

        let hierarchy_map: HashMap<_, _> = hierarchy
            .iter()
            .map(|component| (component.id, component))
            .collect();
        let hierarchy_indices: HashMap<_, _> = hierarchy
            .iter()
            .enumerate()
            .map(|(index, component)| (component.id, index))
            .collect();
        let hierarchy_roots: Vec<_> = hierarchy[HIERARCHY_DEPTH..]
            .iter()
            .map(|component| component.id)
            .collect();
        let mut transform_cache = ComponentWorldTransformCache::default();
        let mut transform_path = Vec::with_capacity(HIERARCHY_DEPTH + 1);
        let mut cache_samples = Vec::with_capacity(HIERARCHY_SAMPLES);
        for sample in 0..(HIERARCHY_WARMUP_SAMPLES + HIERARCHY_SAMPLES) {
            let started = Instant::now();
            build_component_world_transform_cache_from_indices_into(
                hierarchy_roots.iter().copied(),
                &hierarchy,
                &hierarchy_indices,
                &mut transform_cache,
                &mut transform_path,
            );
            let elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;
            black_box(transform_cache.len());
            if sample >= HIERARCHY_WARMUP_SAMPLES {
                cache_samples.push(elapsed_ms);
            }
        }
        let (cache_median_ms, cache_p95_ms) = summarize(&mut cache_samples);

        let mut reference_samples = Vec::with_capacity(HIERARCHY_SAMPLES);
        for sample in 0..(HIERARCHY_WARMUP_SAMPLES + HIERARCHY_SAMPLES) {
            let started = Instant::now();
            for component in &hierarchy[HIERARCHY_DEPTH..] {
                black_box(
                    component_world_transform(component, &hierarchy_map)
                        .expect("benchmark reference transform should be valid"),
                );
            }
            let elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;
            if sample >= HIERARCHY_WARMUP_SAMPLES {
                reference_samples.push(elapsed_ms);
            }
        }
        let (reference_median_ms, reference_p95_ms) = summarize(&mut reference_samples);
        println!(
            "Shared-transform hierarchy: depth={} leaves={} | cached median={:.3} ms p95={:.3} ms | independent reference median={:.3} ms p95={:.3} ms",
            HIERARCHY_DEPTH,
            HIERARCHY_LEAVES,
            cache_median_ms,
            cache_p95_ms,
            reference_median_ms,
            reference_p95_ms,
        );

        const LOCAL_TRANSFORM_WARMUP_SAMPLES: usize = 2;
        const LOCAL_TRANSFORM_SAMPLES: usize = 21;
        let mut analytic_local_samples = Vec::with_capacity(LOCAL_TRANSFORM_SAMPLES);
        let mut reference_local_samples = Vec::with_capacity(LOCAL_TRANSFORM_SAMPLES);
        for sample in 0..(LOCAL_TRANSFORM_WARMUP_SAMPLES + LOCAL_TRANSFORM_SAMPLES) {
            let started = Instant::now();
            for component in &hierarchy {
                black_box(
                    local_component_world_transform(&component.transform)
                        .expect("analytic local transform should be valid"),
                );
            }
            let analytic_elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;

            let started = Instant::now();
            for component in &hierarchy {
                black_box(
                    reference_local_component_world_transform(&component.transform)
                        .expect("reference local transform should be valid"),
                );
            }
            let reference_elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;

            if sample >= LOCAL_TRANSFORM_WARMUP_SAMPLES {
                analytic_local_samples.push(analytic_elapsed_ms);
                reference_local_samples.push(reference_elapsed_ms);
            }
        }
        let (analytic_local_median, analytic_local_p95) = summarize(&mut analytic_local_samples);
        let (reference_local_median, reference_local_p95) = summarize(&mut reference_local_samples);
        let local_speedup = if analytic_local_median > 0.0 {
            reference_local_median / analytic_local_median
        } else {
            0.0
        };
        println!(
            "Local affine construction: analytic median={:.3} ms p95={:.3} ms | four-point reference median={:.3} ms p95={:.3} ms | median speedup={:.2}x ({} components)",
            analytic_local_median,
            analytic_local_p95,
            reference_local_median,
            reference_local_p95,
            local_speedup,
            hierarchy.len(),
        );

        let camera = ViewportCamera::default();
        let basis = camera_basis(&camera);
        let identity = ComponentWorldTransform {
            origin: [0.0; 3],
            linear: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        };

        for quality in [
            CpuPreviewQuality::Fast,
            CpuPreviewQuality::Balanced,
            CpuPreviewQuality::Detailed,
        ] {
            let budget = quality.triangle_budget();
            let (stride, expected_display_count) =
                cpu_triangle_lod_for_budget(mesh.triangle_count(), budget)
                    .expect("non-zero CPU preview budget");
            let mut projected = Vec::with_capacity(expected_display_count);
            let mut render_mesh = egui::epaint::Mesh::default();
            prepare_retained_cpu_mesh(
                &mut render_mesh,
                expected_display_count.saturating_mul(3),
                expected_display_count.saturating_mul(3),
            );
            let mut frame_samples = Vec::with_capacity(FRAME_SAMPLES);

            for sample in 0..(FRAME_WARMUP_SAMPLES + FRAME_SAMPLES) {
                projected.clear();
                let started = Instant::now();
                for &triangle_index in mesh.bvh.triangle_order.iter().step_by(stride) {
                    let triangle = mesh
                        .triangles
                        .get(triangle_index as usize)
                        .expect("BVH order references a decoded display triangle");
                    let Some(points) = identity.transform_triangle(triangle.points) else {
                        panic!("identity transform should preserve finite benchmark geometry");
                    };
                    let a = points[0];
                    let b = points[1];
                    let c = points[2];
                    let normal = normalize(cross(sub(b, a), sub(c, a)));
                    let diffuse = dot(normal, [0.35, -0.45, 0.82]).abs().clamp(0.0, 1.0);
                    let color = shade_color(triangle.base_color, 0.34 + diffuse * 0.66, false);
                    let center = [
                        a[0] / 3.0 + b[0] / 3.0 + c[0] / 3.0,
                        a[1] / 3.0 + b[1] / 3.0 + c[1] / 3.0,
                        a[2] / 3.0 + b[2] / 3.0 + c[2] / 3.0,
                    ];
                    projected.push(ProjectedTriangle {
                        points: points.map(|point| {
                            let view = project_camera_point(point, basis);
                            egui::pos2(view[0] as f32, view[1] as f32)
                        }),
                        depth: dot(center, basis.view),
                        draw_order: projected.len() as u32,
                        color,
                    });
                }
                sort_projected_triangles(projected.as_mut_slice());
                prepare_retained_cpu_mesh(
                    &mut render_mesh,
                    projected.len().saturating_mul(3),
                    projected.len().saturating_mul(3),
                );
                for triangle in &projected {
                    let first_index = render_mesh.vertices.len() as u32;
                    for point in triangle.points {
                        render_mesh.vertices.push(egui::epaint::Vertex {
                            pos: point,
                            uv: egui::epaint::WHITE_UV,
                            color: triangle.color,
                        });
                    }
                    render_mesh.indices.extend_from_slice(&[
                        first_index,
                        first_index + 1,
                        first_index + 2,
                    ]);
                }
                let elapsed_ms = started.elapsed().as_secs_f64() * 1_000.0;
                black_box((projected.len(), render_mesh.indices.len()));
                if sample >= FRAME_WARMUP_SAMPLES {
                    frame_samples.push(elapsed_ms);
                }
            }
            let (frame_median_ms, frame_p95_ms) = summarize(&mut frame_samples);

            let selectable_triangles = mesh.triangle_count().div_ceil(stride);
            let mut pick_samples = Vec::with_capacity(PICK_BATCHES);
            for batch in 0..(PICK_WARMUP_BATCHES + PICK_BATCHES) {
                let started = Instant::now();
                for ray_index in 0..RAYS_PER_BATCH {
                    let order_index = (ray_index % selectable_triangles) * stride;
                    let triangle_index = *mesh
                        .bvh
                        .triangle_order
                        .get(order_index)
                        .expect("sample order should reference a display triangle")
                        as usize;
                    let tile_index = triangle_index / 2;
                    let local_point = if triangle_index.is_multiple_of(2) {
                        [0.75, 0.25]
                    } else {
                        [0.25, 0.75]
                    };
                    let ray_origin = [
                        (tile_index % GRID_WIDTH) as f64 + local_point[0],
                        (tile_index / GRID_WIDTH) as f64 + local_point[1],
                        -1.0,
                    ];
                    let depth = mesh
                        .bvh
                        .intersect_ray(&mesh.triangles, ray_origin, [0.0, 0.0, 1.0], stride)
                        .expect("benchmark ray should hit its selected display triangle");
                    black_box(depth);
                }
                let average_ms = started.elapsed().as_secs_f64() * 1_000.0 / RAYS_PER_BATCH as f64;
                if batch >= PICK_WARMUP_BATCHES {
                    pick_samples.push(average_ms);
                }
            }
            let (pick_median_ms, pick_p95_ms) = summarize(&mut pick_samples);
            println!(
                "{quality:?}: {}/{} display triangles (stride {}), CPU frame build median={:.3} ms p95={:.3} ms, BVH click median={:.4} ms p95={:.4} ms (batch-average over {} rays)",
                expected_display_count,
                mesh.triangle_count(),
                stride,
                frame_median_ms,
                frame_p95_ms,
                pick_median_ms,
                pick_p95_ms,
                RAYS_PER_BATCH,
            );
        }
    }

    #[test]
    fn gpu_grid_vertices_are_bounded_and_lie_on_the_xy_ground_plane() {
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(1600.0, 900.0));
        let (bytes, vertex_count) = gpu_grid_vertex_data(WorkplaneFrame::ground_xy(), rect, 50.0);

        assert!(vertex_count > 0);
        assert!(vertex_count as usize <= crate::viewport_gpu::MAX_GPU_GRID_VERTICES);
        assert_eq!(bytes.len(), vertex_count as usize * 40);

        let read_f32 =
            |offset: usize| f32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
        assert_eq!(read_f32(8), 0.0);
        assert_eq!(read_f32(12), 0.0);
        assert_eq!(read_f32(16), 0.0);
        assert_eq!(read_f32(20), 1.0);
        assert!((read_f32(24) - 35.0 / 255.0).abs() < 1.0e-7);
        assert_eq!(read_f32(36), 1.0);
    }
    #[test]
    fn cursor_ray_projects_to_ground_and_tilted_workplanes() {
        let basis = CameraBasis {
            right: [1.0, 0.0, 0.0],
            up: [0.0, 1.0, 0.0],
            view: [0.0, 0.0, 1.0],
        };
        let screen_center = egui::pos2(100.0, 100.0);
        let pointer = egui::pos2(150.0, 75.0);
        let ground = camera_ray_workplane_coordinates(
            pointer,
            [0.0, 0.0],
            10.0,
            screen_center,
            basis,
            WorkplaneFrame::ground_xy(),
        )
        .expect("ray intersects ground plane");
        assert!((ground[0] - 5.0).abs() < 1.0e-12);
        assert!((ground[1] - 2.5).abs() < 1.0e-12);

        let tilted = normalized_workplane_frame([1.0, 2.0, 3.0], [1.0, 0.0, 0.0], [0.0, 1.0, 1.0])
            .expect("valid tilted plane");
        let world = tilted.point(4.0, -2.0);
        let ray_pointer = egui::pos2(
            screen_center.x + world[0] as f32 * 10.0,
            screen_center.y - world[1] as f32 * 10.0,
        );
        let coordinates = camera_ray_workplane_coordinates(
            ray_pointer,
            [0.0, 0.0],
            10.0,
            screen_center,
            basis,
            tilted,
        )
        .expect("ray intersects tilted plane");
        assert!((coordinates[0] - 4.0).abs() < 1.0e-5);
        assert!((coordinates[1] + 2.0).abs() < 1.0e-5);
    }

    #[test]
    fn workplane_frame_orthonormalizes_skewed_reference_axes() {
        let frame = normalized_workplane_frame([1.0, 2.0, 3.0], [2.0, 0.0, 0.0], [1.0, 3.0, 0.0])
            .expect("valid frame");
        assert!((dot(frame.u, frame.u) - 1.0).abs() < 1.0e-12);
        assert!((dot(frame.v, frame.v) - 1.0).abs() < 1.0e-12);
        assert!(dot(frame.u, frame.v).abs() < 1.0e-12);
        assert!((dot(cross(frame.u, frame.v), frame.n) - 1.0).abs() < 1.0e-12);
        assert_eq!(frame.point(0.0, 0.0), [1.0, 2.0, 3.0]);
    }

    #[test]
    fn workplane_frame_rejects_degenerate_and_non_finite_axes() {
        assert!(normalized_workplane_frame([0.0; 3], [0.0; 3], [0.0, 1.0, 0.0]).is_none());
        assert!(normalized_workplane_frame([0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]).is_none());
        assert!(
            normalized_workplane_frame([f64::NAN, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
                .is_none()
        );
    }

    #[test]
    fn workplane_grid_generation_is_bounded_and_uses_world_coordinates() {
        let frame =
            normalized_workplane_frame([3.0, 4.0, 5.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]).unwrap();
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(1600.0, 900.0));
        let (bytes, vertices) = gpu_grid_vertex_data(frame, rect, 50.0);
        assert!(vertices > 0);
        assert!(vertices as usize <= MAX_WORKPLANE_GRID_SEGMENTS * 2);
        assert_eq!(bytes.len(), vertices as usize * 40);
        let read =
            |offset: usize| f32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
        assert!((read(8) - 5.0).abs() < 1.0e-6);
        assert!(read(0).is_finite() && read(4).is_finite());
        assert!((read(0) - 3.0).abs() > 1.0e-3 || (read(4) - 4.0).abs() > 1.0e-3);
    }

    #[test]
    fn workplane_grid_colors_distinguish_origin_axes_and_major_intervals() {
        let (v_axis, u_axis) = workplane_grid_line_colors(0);
        assert_eq!(v_axis, Color32::from_rgb(76, 145, 92));
        assert_eq!(u_axis, Color32::from_rgb(166, 76, 76));

        let (minor_v, minor_u) = workplane_grid_line_colors(1);
        assert_eq!(minor_v, Color32::from_gray(35));
        assert_eq!(minor_u, Color32::from_gray(35));

        let (major_v, major_u) = workplane_grid_line_colors(5);
        assert_eq!(major_v, Color32::from_gray(52));
        assert_eq!(major_u, Color32::from_gray(52));
    }

    #[test]
    fn workplane_grid_spacing_uses_the_one_two_five_ladder() {
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(800.0, 600.0));
        assert_eq!(workplane_grid_parameters(rect, 50.0).unwrap().0, 0.5);
        assert_eq!(workplane_grid_parameters(rect, 100.0).unwrap().0, 0.2);
        assert_eq!(workplane_grid_parameters(rect, 10.0).unwrap().0, 2.0);
    }

    #[test]
    fn workplane_grid_parameters_reject_invalid_viewport_scale() {
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(800.0, 600.0));
        assert!(workplane_grid_parameters(rect, 0.0).is_none());
        assert!(workplane_grid_parameters(rect, f32::NAN).is_none());
        let (step, count) = workplane_grid_parameters(rect, 0.001).unwrap();
        assert!(step.is_finite() && step > 0.0);
        assert!((2..=127).contains(&count));
    }

    #[test]
    fn rolling_timings_reports_p95_and_ignores_invalid_samples() {
        let mut timings = RollingTimings::default();
        for sample in [1.0, 2.0, 3.0, 4.0, 100.0, f64::NAN, f64::INFINITY, -1.0] {
            timings.push(sample);
        }

        assert_eq!(timings.len, 5);
        assert_eq!(timings.percentile_ms(50), Some(3.0));
        assert_eq!(timings.p95_ms(), Some(100.0));
        assert_eq!(timings.percentile_ms(0), Some(1.0));
        assert_eq!(timings.percentile_ms(150), Some(100.0));
    }

    #[test]
    fn rolling_timings_discards_samples_older_than_its_fixed_capacity() {
        let mut timings = RollingTimings::default();
        for sample in 0..=PERFORMANCE_SAMPLE_CAPACITY {
            timings.push(sample as f64);
        }

        assert_eq!(timings.len, PERFORMANCE_SAMPLE_CAPACITY);
        assert_eq!(timings.percentile_ms(1), Some(2.0));
        assert_eq!(
            timings.percentile_ms(100),
            Some(PERFORMANCE_SAMPLE_CAPACITY as f64)
        );
    }

    #[test]
    fn viewport_mesh_heap_payload_counts_allocated_mesh_and_bvh_buffers() {
        let mesh = ViewportMesh {
            source_sha256: String::with_capacity(80),
            face_appearance_sha256: String::with_capacity(48),
            triangles: Vec::with_capacity(7),
            bvh: TriangleBvh {
                nodes: Vec::with_capacity(3),
                triangle_order: Vec::with_capacity(7),
                build_time_ms: 0.0,
            },
            source_triangle_count: 7,
            display_lod_stride: 1,
            local_bounds_min: [0.0; 3],
            local_bounds_max: [1.0; 3],
        };
        let expected = mesh
            .triangles
            .capacity()
            .saturating_mul(std::mem::size_of::<ViewportTriangle>())
            .saturating_add(
                mesh.bvh
                    .nodes
                    .capacity()
                    .saturating_mul(std::mem::size_of::<TriangleBvhNode>()),
            )
            .saturating_add(
                mesh.bvh
                    .triangle_order
                    .capacity()
                    .saturating_mul(std::mem::size_of::<u32>()),
            )
            .saturating_add(mesh.source_sha256.capacity())
            .saturating_add(mesh.face_appearance_sha256.capacity());

        assert_eq!(mesh.estimated_heap_payload_bytes(), expected);
    }

    #[test]
    fn viewport_scratch_heap_payload_counts_retained_buffers_and_entry_payloads() {
        let mut scratch = ViewportScratch::default();
        scratch.projected_triangles.reserve(5);
        scratch.cpu_render_targets.reserve(3);
        scratch.cpu_pick_targets.reserve(2);
        scratch.visible_asset_ids.reserve(7);
        scratch.transform_path.reserve(4);
        scratch.transform_root_ids.reserve(3);
        scratch.component_indices.reserve(6);
        scratch.asset_indices.reserve(5);
        scratch.world_transform_cache.entries.reserve(4);
        prepare_retained_cpu_mesh(Arc::make_mut(&mut scratch.cpu_outline_mesh), 12, 18);
        prepare_retained_cpu_mesh(Arc::make_mut(&mut scratch.cpu_render_mesh), 15, 15);

        let expected = [
            scratch.projected_triangles.capacity() * std::mem::size_of::<ProjectedTriangle>(),
            scratch.cpu_render_targets.capacity() * std::mem::size_of::<CpuRenderTarget>(),
            scratch.cpu_pick_targets.capacity() * std::mem::size_of::<CpuPickTarget>(),
            scratch.visible_asset_ids.capacity() * std::mem::size_of::<Uuid>(),
            scratch.transform_path.capacity() * std::mem::size_of::<Uuid>(),
            scratch.transform_root_ids.capacity() * std::mem::size_of::<Uuid>(),
            scratch.component_indices.capacity() * std::mem::size_of::<(Uuid, usize)>(),
            scratch.asset_indices.capacity() * std::mem::size_of::<(Uuid, usize)>(),
            scratch.world_transform_cache.entries.capacity()
                * std::mem::size_of::<(Uuid, WorldTransformCacheEntry)>(),
            scratch.cpu_outline_mesh.vertices.capacity()
                * std::mem::size_of::<egui::epaint::Vertex>(),
            scratch.cpu_outline_mesh.indices.capacity() * std::mem::size_of::<u32>(),
            scratch.cpu_render_mesh.vertices.capacity()
                * std::mem::size_of::<egui::epaint::Vertex>(),
            scratch.cpu_render_mesh.indices.capacity() * std::mem::size_of::<u32>(),
        ]
        .into_iter()
        .fold(0usize, usize::saturating_add);

        assert_eq!(scratch.estimated_heap_payload_bytes(), expected);
        assert!(expected > 0);
    }

    #[test]
    fn retained_cpu_mesh_reserves_vertex_and_index_capacities_independently() {
        let mut mesh = egui::epaint::Mesh::default();
        prepare_retained_cpu_mesh(&mut mesh, 40, 60);

        assert!(mesh.vertices.capacity() >= 40);
        assert!(mesh.indices.capacity() >= 60);
    }

    #[test]
    fn retained_cpu_mesh_trims_excessive_high_water_allocations() {
        let mut mesh = egui::epaint::Mesh {
            vertices: Vec::with_capacity(16_384),
            indices: Vec::with_capacity(24_576),
            ..Default::default()
        };
        let original_vertex_capacity = mesh.vertices.capacity();
        let original_index_capacity = mesh.indices.capacity();

        prepare_retained_cpu_mesh(&mut mesh, 32, 48);

        assert!(mesh.vertices.capacity() < original_vertex_capacity);
        assert!(mesh.indices.capacity() < original_index_capacity);
        assert!(mesh.vertices.capacity() >= 32);
        assert!(mesh.indices.capacity() >= 48);
        assert!(mesh.vertices.is_empty());
        assert!(mesh.indices.is_empty());
    }

    #[test]
    fn empty_viewport_explicitly_trims_large_retained_cpu_paint_meshes() {
        let mut scratch = ViewportScratch::default();
        let outline_mesh = Arc::make_mut(&mut scratch.cpu_outline_mesh);
        outline_mesh.vertices = Vec::with_capacity(12_000);
        outline_mesh.indices = Vec::with_capacity(18_000);
        let render_mesh = Arc::make_mut(&mut scratch.cpu_render_mesh);
        render_mesh.vertices = Vec::with_capacity(16_000);
        render_mesh.indices = Vec::with_capacity(16_000);

        scratch.trim_empty_cpu_paint_meshes();

        assert!(scratch.cpu_outline_mesh.vertices.capacity() < 12_000);
        assert!(scratch.cpu_outline_mesh.indices.capacity() < 18_000);
        assert!(scratch.cpu_render_mesh.vertices.capacity() < 16_000);
        assert!(scratch.cpu_render_mesh.indices.capacity() < 16_000);
        assert!(scratch.cpu_outline_mesh.vertices.is_empty());
        assert!(scratch.cpu_outline_mesh.indices.is_empty());
        assert!(scratch.cpu_render_mesh.vertices.is_empty());
        assert!(scratch.cpu_render_mesh.indices.is_empty());
    }

    #[test]
    fn viewport_scratch_clears_frame_data_without_releasing_cpu_buffers() {
        let mut scratch = ViewportScratch::default();
        scratch.projected_triangles.reserve(64);
        scratch.projected_triangles.push(ProjectedTriangle {
            points: [egui::Pos2::ZERO; 3],
            depth: 1.0,
            draw_order: 0,
            color: Color32::WHITE,
        });

        let outline_mesh = Arc::make_mut(&mut scratch.cpu_outline_mesh);
        outline_mesh.vertices = Vec::with_capacity(12_000);
        outline_mesh.indices = Vec::with_capacity(18_000);
        outline_mesh.vertices.push(egui::epaint::Vertex {
            pos: egui::Pos2::ZERO,
            uv: egui::epaint::WHITE_UV,
            color: Color32::WHITE,
        });
        outline_mesh.indices.extend_from_slice(&[0, 0, 0]);
        let render_mesh = Arc::make_mut(&mut scratch.cpu_render_mesh);
        render_mesh.vertices = Vec::with_capacity(16_000);
        render_mesh.indices = Vec::with_capacity(16_000);
        render_mesh.vertices.push(egui::epaint::Vertex {
            pos: egui::Pos2::ZERO,
            uv: egui::epaint::WHITE_UV,
            color: Color32::WHITE,
        });
        render_mesh.indices.extend_from_slice(&[0, 0, 0]);

        let component_id = Uuid::new_v4();
        let transform = local_component_world_transform(&Transform::identity())
            .expect("identity transform is valid");
        scratch
            .world_transform_cache
            .insert(component_id, transform);
        scratch.transform_path.push(component_id);
        scratch.transform_root_ids.push(component_id);
        scratch.component_indices.insert(component_id, 0);
        scratch.asset_indices.insert(component_id, 0);
        scratch.cpu_render_targets.push(CpuRenderTarget {
            component_index: 0,
            asset_id: component_id,
            world_transform: transform,
            camera_bounds: CameraSpaceBounds {
                min: [-1.0, -1.0],
                max: [1.0, 1.0],
                depth_min: -1.0,
                depth_max: 1.0,
            },
        });
        scratch.cpu_pick_targets.push(CpuPickTarget {
            component_id,
            asset_id: component_id,
            world_transform: transform,
            camera_bounds: CameraSpaceBounds {
                min: [-1.0, -1.0],
                max: [1.0, 1.0],
                depth_min: -1.0,
                depth_max: 1.0,
            },
            triangle_stride: 1,
        });
        scratch.visible_asset_ids.push(component_id);

        let capacities = (
            scratch.projected_triangles.capacity(),
            scratch.world_transform_cache.capacity(),
            scratch.transform_path.capacity(),
            scratch.transform_root_ids.capacity(),
            scratch.component_indices.capacity(),
            scratch.asset_indices.capacity(),
            scratch.cpu_outline_mesh.vertices.capacity(),
            scratch.cpu_outline_mesh.indices.capacity(),
            scratch.cpu_render_mesh.vertices.capacity(),
            scratch.cpu_render_mesh.indices.capacity(),
            scratch.cpu_render_targets.capacity(),
            scratch.cpu_pick_targets.capacity(),
            scratch.visible_asset_ids.capacity(),
        );

        scratch.clear_for_frame();

        assert!(scratch.projected_triangles.is_empty());
        assert!(scratch.world_transform_cache.is_empty());
        assert!(scratch.transform_path.is_empty());
        assert!(scratch.transform_root_ids.is_empty());
        assert!(scratch.component_indices.is_empty());
        assert!(scratch.asset_indices.is_empty());
        assert!(scratch.cpu_render_targets.is_empty());
        assert!(scratch.cpu_pick_targets.is_empty());
        assert!(scratch.visible_asset_ids.is_empty());
        assert!(scratch.cpu_outline_mesh.vertices.is_empty());
        assert!(scratch.cpu_outline_mesh.indices.is_empty());
        assert!(scratch.cpu_render_mesh.vertices.is_empty());
        assert!(scratch.cpu_render_mesh.indices.is_empty());
        assert!(scratch.projected_triangles.capacity() >= capacities.0);
        assert!(scratch.world_transform_cache.capacity() >= capacities.1);
        assert!(scratch.transform_path.capacity() >= capacities.2);
        assert!(scratch.transform_root_ids.capacity() >= capacities.3);
        assert!(scratch.component_indices.capacity() >= capacities.4);
        assert!(scratch.asset_indices.capacity() >= capacities.5);
        assert!(scratch.cpu_outline_mesh.vertices.capacity() >= capacities.6);
        assert!(scratch.cpu_outline_mesh.indices.capacity() >= capacities.7);
        assert!(scratch.cpu_render_mesh.vertices.capacity() >= capacities.8);
        assert!(scratch.cpu_render_mesh.indices.capacity() >= capacities.9);
        assert!(scratch.cpu_render_targets.capacity() >= capacities.10);
        assert!(scratch.cpu_pick_targets.capacity() >= capacities.11);
        assert!(scratch.visible_asset_ids.capacity() >= capacities.12);
    }

    #[test]
    fn transient_preview_rejects_stale_tokens_and_invalid_geometry() {
        let mut scratch = ViewportScratch::default();
        let stale = scratch.begin_transient_preview();
        let current = scratch.begin_transient_preview();
        let triangle = vec![[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]];
        assert!(!scratch.publish_transient_preview(stale, triangle.clone(), true, "stale"));
        assert!(scratch.transient_preview.is_none());
        assert!(!scratch.publish_transient_preview(
            current,
            vec![[[f64::NAN, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]],
            true,
            "invalid",
        ));
        assert!(scratch.publish_transient_preview(current, triangle, true, "Extrude preview"));
        assert_eq!(
            scratch.transient_preview.as_ref().unwrap().triangles.len(),
            1
        );
        scratch.cancel_transient_preview();
        assert!(scratch.transient_preview.is_none());
        assert!(!scratch.publish_transient_preview(current, vec![[[0.0; 3]; 3]], true, "late"));
    }

    #[test]
    fn viewport_defaults_to_balanced_cpu_quality_with_perf_overlay_disabled() {
        let camera = ViewportCamera::default();
        assert_eq!(camera.cpu_preview_quality, CpuPreviewQuality::Balanced);
        assert!(!camera.show_mesh_edges);
        assert!(!camera.show_reference_frames);
        assert!(!camera.show_performance_overlay);
    }

    #[test]
    fn cpu_outline_line_quad_batches_six_indices_and_rejects_degenerate_segments() {
        let mut mesh = egui::epaint::Mesh::default();
        assert!(append_projected_line_quad(
            &mut mesh,
            egui::pos2(1.0, 2.0),
            egui::pos2(11.0, 2.0),
            Color32::BLACK,
            1.0,
        ));
        assert_eq!(mesh.vertices.len(), 4);
        assert_eq!(mesh.indices, vec![0, 1, 2, 2, 1, 3]);
        assert!(!append_projected_line_quad(
            &mut mesh,
            egui::pos2(4.0, 4.0),
            egui::pos2(4.0, 4.0),
            Color32::BLACK,
            1.0,
        ));
        assert_eq!(mesh.vertices.len(), 4);
        assert_eq!(mesh.indices.len(), 6);
    }

    #[test]
    fn cpu_painter_sort_preserves_submission_order_for_equal_depth() {
        let mut triangles = [
            ProjectedTriangle {
                points: [egui::Pos2::ZERO; 3],
                depth: 2.0,
                draw_order: 0,
                color: Color32::RED,
            },
            ProjectedTriangle {
                points: [egui::Pos2::ZERO; 3],
                depth: 1.0,
                draw_order: 1,
                color: Color32::GREEN,
            },
            ProjectedTriangle {
                points: [egui::Pos2::ZERO; 3],
                depth: 2.0,
                draw_order: 2,
                color: Color32::BLUE,
            },
            ProjectedTriangle {
                points: [egui::Pos2::ZERO; 3],
                depth: 2.0,
                draw_order: 1,
                color: Color32::WHITE,
            },
        ];

        sort_projected_triangles(&mut triangles);

        assert_eq!(
            triangles
                .iter()
                .map(|triangle| (triangle.depth, triangle.draw_order))
                .collect::<Vec<_>>(),
            vec![(1.0, 1), (2.0, 0), (2.0, 1), (2.0, 2)],
        );
    }

    #[test]
    fn viewport_mesh_decode_budget_accounts_for_in_flight_reservations() {
        assert_eq!(
            viewport_mesh_decode_budget(0, 0),
            MAX_VIEWPORT_TRIANGLES_PER_ASSET
        );
        assert_eq!(viewport_mesh_decode_budget(400_000, 200_000), 100_000);
        assert_eq!(viewport_mesh_decode_budget(400_000, 550_000), 50_000);
        assert_eq!(viewport_mesh_decode_budget(800_000, 200_000), 0);
        assert_eq!(viewport_mesh_decode_budget(usize::MAX, 0), 0);
    }

    #[test]
    fn cpu_triangle_budget_is_shared_across_visible_targets_and_redistributes_unused_quota() {
        let mut remaining_budget = 25_000;
        let mut remaining_targets = 3;
        let mut rendered = Vec::new();

        for triangle_count in [100_000, 100_000, 100_000] {
            let share = cpu_triangle_budget_share(remaining_budget, remaining_targets)
                .expect("each visible target receives a quota");
            remaining_targets -= 1;
            let (_, display_count) = cpu_triangle_lod_for_budget(triangle_count, share)
                .expect("large target uses its share");
            rendered.push(display_count);
            remaining_budget = remaining_budget.saturating_sub(display_count);
        }

        assert!(rendered.iter().all(|count| *count > 0));
        assert!(rendered.iter().sum::<usize>() <= 25_000);
        let largest = *rendered.iter().max().expect("three targets");
        let smallest = *rendered.iter().min().expect("three targets");
        assert!(largest - smallest < 1_000);

        let mut remaining_budget = 30;
        let mut remaining_targets = 3;
        let mut redistributable_counts = Vec::new();
        for triangle_count in [2, 100_000, 100_000] {
            let share = cpu_triangle_budget_share(remaining_budget, remaining_targets)
                .expect("remaining target quota");
            remaining_targets -= 1;
            let (_, display_count) = cpu_triangle_lod_for_budget(triangle_count, share)
                .expect("target receives a display LOD");
            redistributable_counts.push(display_count);
            remaining_budget = remaining_budget.saturating_sub(display_count);
        }

        assert_eq!(redistributable_counts, vec![2, 14, 14]);
        assert_eq!(remaining_budget, 0);
        assert_eq!(cpu_triangle_budget_share(0, 1), None);
        assert_eq!(cpu_triangle_budget_share(1, 0), None);
    }

    #[test]
    fn viewport_mesh_target_budget_uses_source_triangle_count_and_per_asset_cap() {
        assert_eq!(viewport_mesh_target_triangle_budget(3), 1);
        assert_eq!(viewport_mesh_target_triangle_budget(300_000), 100_000);
        assert_eq!(viewport_mesh_target_triangle_budget(3_000_000), 100_000);
    }

    #[test]
    fn mesh_lru_evicts_least_recently_visible_asset_and_protects_selection() {
        let cold = Uuid::from_u128(1);
        let old = Uuid::from_u128(2);
        let recent = Uuid::from_u128(3);
        let selected = Uuid::from_u128(4);
        let last_used = HashMap::from([(old, 10_u64), (recent, 80), (selected, 20)]);

        assert_eq!(
            least_recently_visible_asset([old, recent, cold, selected], &last_used, Some(selected)),
            Some(cold),
        );
        assert_eq!(
            least_recently_visible_asset([old, recent, selected], &last_used, Some(selected)),
            Some(old),
        );
        assert_eq!(
            least_recently_visible_asset([selected], &last_used, Some(selected)),
            None,
        );
    }

    #[test]
    fn mesh_lru_breaks_equal_visibility_ties_by_asset_id() {
        let higher_id = Uuid::from_u128(20);
        let lower_id = Uuid::from_u128(10);
        let last_used = HashMap::from([(higher_id, 12_u64), (lower_id, 12_u64)]);

        assert_eq!(
            least_recently_visible_asset([higher_id, lower_id], &last_used, None),
            Some(lower_id),
        );
    }

    #[test]
    fn viewport_budget_selects_cpu_quality_and_keeps_gpu_budget_independent() {
        assert_eq!(
            viewport_triangle_budget(false, CpuPreviewQuality::Fast),
            10_000
        );
        assert_eq!(
            viewport_triangle_budget(false, CpuPreviewQuality::Balanced),
            25_000,
        );
        assert_eq!(
            viewport_triangle_budget(false, CpuPreviewQuality::Detailed),
            MAX_CPU_VIEWPORT_TRIANGLES_PER_FRAME,
        );
        assert_eq!(
            viewport_triangle_budget(true, CpuPreviewQuality::Fast),
            crate::viewport_gpu::MAX_GPU_VIEWPORT_TRIANGLES,
        );
    }

    #[test]
    fn cpu_lod_budget_never_exceeds_remaining_visible_triangle_budget() {
        assert_eq!(
            cpu_triangle_lod_for_budget(100_000, 10_000),
            Some((10, 10_000))
        );
        assert_eq!(
            cpu_triangle_lod_for_budget(23_999, 10_000),
            Some((3, 8_000))
        );
        assert_eq!(cpu_triangle_lod_for_budget(5, 10_000), Some((1, 5)));
        assert_eq!(cpu_triangle_lod_for_budget(1, 1), Some((1, 1)));
        assert_eq!(cpu_triangle_lod_for_budget(0, 10), None);
        assert_eq!(cpu_triangle_lod_for_budget(10, 0), None);

        for triangle_count in [1, 2, 7, 8, 9, 99, 100, 101, 999, 10_001, 99_999] {
            for budget in [1, 2, 3, 8, 17, 100, 1_000] {
                let (stride, shown) =
                    cpu_triangle_lod_for_budget(triangle_count, budget).expect("positive inputs");
                assert!(stride > 0);
                assert!(shown > 0);
                assert!(shown <= budget);
                assert_eq!(shown, triangle_count.div_ceil(stride));
            }
        }
    }

    #[test]
    fn triangle_bvh_returns_the_frontmost_intersection_along_an_orthographic_ray() {
        let triangle_at_depth = |depth: f32| ViewportTriangle {
            points: [[0.0, 0.0, depth], [1.0, 0.0, depth], [0.0, 1.0, depth]],
            base_color: Color32::WHITE,
        };
        let triangles = [triangle_at_depth(2.0), triangle_at_depth(7.0)];
        let bvh = TriangleBvh::build(&triangles);

        let depth = bvh
            .intersect_ray(&triangles, [0.2, 0.2, 0.0], [0.0, 0.0, 1.0], 1)
            .expect("ray should hit both overlapping triangles");
        assert!((depth - 7.0).abs() < 1.0e-9);
    }

    #[test]
    fn triangle_bvh_handles_micro_scale_geometry() {
        let triangles = [ViewportTriangle {
            points: [[0.0, 0.0, 0.0], [1.0e-9, 0.0, 0.0], [0.0, 1.0e-9, 0.0]],
            base_color: Color32::WHITE,
        }];
        let bvh = TriangleBvh::build(&triangles);
        let depth = bvh
            .intersect_ray(&triangles, [0.2e-9, 0.2e-9, -1.0e-9], [0.0, 0.0, 1.0], 1)
            .expect("micro-scale ray should intersect");

        assert!((depth - 1.0e-9).abs() < 1.0e-15);
    }

    #[test]
    fn triangle_bvh_rejects_aabb_misses_and_degenerate_triangle_hits() {
        let triangles = [ViewportTriangle {
            points: [[0.0, 0.0, 2.0], [1.0, 0.0, 2.0], [2.0, 0.0, 2.0]],
            base_color: Color32::WHITE,
        }];
        let bvh = TriangleBvh::build(&triangles);

        assert_eq!(
            bvh.intersect_ray(&triangles, [4.0, 4.0, 0.0], [0.0, 0.0, 1.0], 1),
            None,
        );
        assert_eq!(
            bvh.intersect_ray(&triangles, [0.2, 0.0, 0.0], [0.0, 0.0, 1.0], 1),
            None,
        );
    }

    #[test]
    fn triangle_bvh_respects_spatial_display_stride_for_render_and_pick() {
        let triangle_at_depth = |depth: f32| ViewportTriangle {
            points: [[0.0, 0.0, depth], [1.0, 0.0, depth], [0.0, 1.0, depth]],
            base_color: Color32::WHITE,
        };
        let triangles: Vec<_> = (0..32)
            .map(|index| triangle_at_depth(((index * 13) % 32 + 1) as f32))
            .collect();
        let bvh = TriangleBvh::build(&triangles);

        assert_ne!(
            bvh.triangle_order,
            (0..triangles.len() as u32).collect::<Vec<_>>(),
            "fixture must force the BVH to reorder source triangles spatially",
        );

        // The CPU painter and picker sample the same BVH-order positions.
        for stride in [1, 2, 3, 4, 8, 16, 32, 64] {
            let sampled_indices: Vec<_> = bvh
                .triangle_order
                .iter()
                .step_by(stride)
                .map(|index| *index as usize)
                .collect();
            let expected_depth = sampled_indices
                .iter()
                .map(|index| f64::from(triangles[*index].points[0][2]))
                .max_by(f64::total_cmp)
                .expect("every positive stride samples at least one triangle");

            let depth = bvh
                .intersect_ray(&triangles, [0.2, 0.2, 0.0], [0.0, 0.0, 1.0], stride)
                .expect("ray should hit a displayed triangle");
            assert!(
                (depth - expected_depth).abs() < 1.0e-9,
                "picker must match the rendered BVH-order sample at stride {stride}",
            );
        }
    }

    #[test]
    fn cpu_lod_spatial_bvh_sampling_preserves_distributed_quadrants() {
        let mut triangles = Vec::with_capacity(256);
        for (quadrant_x, quadrant_y) in [(0.0_f32, 0.0_f32), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
            for local_y in 0..8 {
                for local_x in 0..8 {
                    let x = quadrant_x * 100.0 + local_x as f32;
                    let y = quadrant_y * 100.0 + local_y as f32;
                    triangles.push(ViewportTriangle {
                        points: [[x, y, 0.0], [x + 0.5, y, 0.0], [x, y + 0.5, 0.0]],
                        base_color: Color32::WHITE,
                    });
                }
            }
        }

        let bvh = TriangleBvh::build(&triangles);
        let stride = 16;
        let mut quadrant_counts = [0usize; 4];
        for &triangle_index in bvh.triangle_order.iter().step_by(stride) {
            let triangle = &triangles[triangle_index as usize];
            let x = triangle.points[0][0];
            let y = triangle.points[0][1];
            let quadrant = usize::from(x >= 100.0) + usize::from(y >= 100.0) * 2;
            quadrant_counts[quadrant] += 1;
        }

        assert_eq!(quadrant_counts.iter().sum::<usize>(), 16);
        assert!(quadrant_counts.iter().all(|count| *count > 0));
        assert!(quadrant_counts.iter().all(|count| *count == 4));
    }

    #[test]
    fn triangle_bvh_skips_subtrees_without_coarse_lod_samples() {
        let triangles: Vec<_> = (0..4096)
            .map(|index| {
                let x = (index % 64) as f32;
                let y = (index / 64) as f32;
                ViewportTriangle {
                    points: [[x, y, 0.0], [x + 0.8, y, 0.0], [x, y + 0.8, 0.0]],
                    base_color: Color32::WHITE,
                }
            })
            .collect();
        let bvh = TriangleBvh::build(&triangles);
        let stride = 256;
        let unsampled_order_index = 130;
        let unsampled_triangle_index = bvh.triangle_order[unsampled_order_index] as usize;
        let unsampled_triangle = &triangles[unsampled_triangle_index];
        let ray_origin = [
            f64::from(unsampled_triangle.points[0][0] + 0.2),
            f64::from(unsampled_triangle.points[0][1] + 0.2),
            -1.0,
        ];

        let (depth, stats) =
            bvh.intersect_ray_with_stats(&triangles, ray_origin, [0.0, 0.0, 1.0], stride);

        assert_eq!(depth, None);
        assert_eq!(stats.triangles_tested, 0);
        assert!(stats.nodes_visited < bvh.nodes.len() / 32);
    }

    #[test]
    fn triangle_bvh_builds_a_bounded_balanced_tree_for_large_meshes() {
        let triangles: Vec<_> = (0..4096)
            .map(|index| {
                let x = (index % 64) as f32;
                let y = (index / 64) as f32;
                ViewportTriangle {
                    points: [[x, y, 0.0], [x + 0.8, y, 0.0], [x, y + 0.8, 0.0]],
                    base_color: Color32::WHITE,
                }
            })
            .collect();
        let bvh = TriangleBvh::build(&triangles);

        assert_eq!(bvh.triangle_order.len(), triangles.len());
        assert!(bvh.nodes.len() < triangles.len());
        assert!(bvh.nodes.iter().all(|node| {
            node.subtree_triangle_count > 0
                && (node.triangle_count == 0 || node.triangle_count as usize <= BVH_LEAF_TRIANGLES)
        }));
        assert!(bvh.nodes.len() <= triangles.len().div_ceil(BVH_LEAF_TRIANGLES) * 2);
    }

    #[test]
    fn triangle_bvh_prunes_triangle_tests_for_spatially_separated_geometry() {
        let triangles: Vec<_> = (0..4096)
            .map(|index| {
                let x = (index % 64) as f32;
                let y = (index / 64) as f32;
                ViewportTriangle {
                    points: [[x, y, 0.0], [x + 0.8, y, 0.0], [x, y + 0.8, 0.0]],
                    base_color: Color32::WHITE,
                }
            })
            .collect();
        let bvh = TriangleBvh::build(&triangles);
        let (depth, stats) =
            bvh.intersect_ray_with_stats(&triangles, [32.1, 32.1, -1.0], [0.0, 0.0, 1.0], 1);

        assert!((depth.expect("ray should hit the grid") - 1.0).abs() < 1.0e-9);
        assert!(stats.nodes_visited < bvh.nodes.len() / 4);
        assert!(stats.triangles_tested <= BVH_LEAF_TRIANGLES);
        assert!(stats.triangles_tested < triangles.len() / 100);
    }

    #[test]
    fn component_local_ray_inverse_handles_nested_rotation_and_non_uniform_scale() {
        let parent_angle = 0.37_f64;
        let child_angle = -0.21_f64;
        let parent = Component::assembly(
            "Ray parent",
            Transform {
                position_m: [1.0, -2.0, 0.5],
                rotation_xyzw: [0.0, 0.0, parent_angle.sin(), parent_angle.cos()],
                scale: [2.0, 3.0, 0.75],
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [0.5, -0.2, 0.3],
                rotation_xyzw: [child_angle.sin(), 0.0, 0.0, child_angle.cos()],
                scale: [0.8, 1.2, 1.5],
            },
            ..Component::placeholder("Ray child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let expected_origin = [0.2, 0.25, -2.0];
        let expected_direction = [0.0, 0.0, 1.0];
        let world_origin = component_world_point(&child, &components, expected_origin)
            .expect("valid world-space ray origin");
        let world_direction_point = component_world_point(
            &child,
            &components,
            add(expected_origin, expected_direction),
        )
        .expect("valid world-space ray direction");
        let world_direction = sub(world_direction_point, world_origin);
        let (local_origin, local_direction) =
            component_world_ray_to_local(&child, &components, world_origin, world_direction)
                .expect("invertible nested transforms");

        for axis in 0..3 {
            assert!((local_origin[axis] - expected_origin[axis]).abs() < 1.0e-9);
            assert!((local_direction[axis] - expected_direction[axis]).abs() < 1.0e-9);
        }

        let triangles = [ViewportTriangle {
            points: [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            base_color: Color32::WHITE,
        }];
        let bvh = TriangleBvh::build(&triangles);
        let depth = bvh
            .intersect_ray(&triangles, local_origin, local_direction, 1)
            .expect("transformed ray should intersect the local triangle");
        assert!((depth - 2.0).abs() < 1.0e-9);
    }

    #[test]
    fn geometry_snap_broadphase_expands_bvh_bounds_by_cursor_tolerance() {
        assert!(ray_aabb_intersects_expanded(
            [0.0, 0.0, -2.0],
            [0.0, 0.0, 1.0],
            [-1.0; 3],
            [1.0; 3],
            0.01,
        ));
        assert!(!ray_aabb_intersects_expanded(
            [2.0, 0.0, -2.0],
            [0.0, 0.0, 1.0],
            [-1.0; 3],
            [1.0; 3],
            0.5,
        ));
        assert!(ray_aabb_intersects_expanded(
            [1.4, 0.0, -2.0],
            [0.0, 0.0, 1.0],
            [-1.0; 3],
            [1.0; 3],
            0.5,
        ));
    }

    #[test]
    fn physical_workplane_snapping_is_zoom_independent_and_handles_negative_values() {
        let interval_m = 0.01;
        let snapped = snap_workplane_coordinates([0.014, -0.016], interval_m)
            .expect("valid physical snap interval");
        assert!((snapped[0] - 0.01).abs() < 1.0e-12);
        assert!((snapped[1] + 0.02).abs() < 1.0e-12);
        assert!(snap_workplane_coordinates([1.0, 2.0], 0.0).is_none());
        assert!(snap_workplane_coordinates([f64::NAN, 2.0], interval_m).is_none());
    }

    #[test]
    fn focusing_workplane_origin_centers_its_projected_position() {
        let basis = camera_basis(&ViewportCamera::default());
        let center = [2.0, -3.0];
        let origin = [7.0, 4.0, 1.5];
        let pan = camera_pan_to_center_world_point(origin, center, 20.0, basis);
        let projected = project_camera_point(origin, basis);
        let screen_offset = [
            f64::from(pan[0]) / 20.0 + projected[0] - center[0],
            f64::from(pan[1]) / 20.0 - projected[1] + center[1],
        ];
        assert!(screen_offset[0].abs() < 1.0e-5);
        assert!(screen_offset[1].abs() < 1.0e-5);
    }

    #[test]
    fn camera_pick_ray_inverts_the_cpu_viewport_orthographic_projection() {
        let camera = ViewportCamera::default();
        let basis = camera_basis(&camera);
        let center = [1.25, -0.75];
        let pixels_per_unit = 82.0;
        let screen_center = egui::pos2(240.0, 135.0);
        let pointer = egui::pos2(307.5, 91.0);
        let (ray_origin, ray_direction) =
            camera_pick_ray(pointer, center, pixels_per_unit, screen_center, basis)
                .expect("valid orthographic click ray");
        let world_point = add(ray_origin, scale(ray_direction, 12.5));
        let projected = project_camera_point(world_point, basis);
        let screen_x = screen_center.x + (projected[0] - center[0]) as f32 * pixels_per_unit;
        let screen_y = screen_center.y - (projected[1] - center[1]) as f32 * pixels_per_unit;

        assert!((screen_x - pointer.x).abs() < 1.0e-4);
        assert!((screen_y - pointer.y).abs() < 1.0e-4);
        assert!((projected[2] - 12.5).abs() < 1.0e-9);
    }

    #[test]
    fn gpu_pick_coordinates_map_viewport_pointer_to_fixed_target_pixels() {
        let rect = egui::Rect::from_min_size(egui::pos2(20.0, 30.0), Vec2::new(320.0, 180.0));

        assert_eq!(
            gpu_pick_request_from_pointer(egui::pos2(180.0, 120.0), rect, 7),
            Some(GpuPickRequest {
                x: 800,
                y: 450,
                generation: 7
            }),
        );
        assert_eq!(
            gpu_pick_request_from_pointer(egui::pos2(20.1, 30.1), rect, 8),
            Some(GpuPickRequest {
                x: 0,
                y: 0,
                generation: 8
            }),
        );
        assert_eq!(
            gpu_pick_request_from_pointer(egui::pos2(19.0, 30.0), rect, 9),
            None,
        );
    }

    #[test]
    fn camera_preset_reset_preserves_cpu_quality_and_performance_overlay() {
        let snap_features = SnapFeatureMask {
            vertices: false,
            edges: true,
            intersections: false,
            edge_midpoints: true,
            face_centers: false,
        };
        let snap_tolerance_pixels = 22.5;
        let mut camera = ViewportCamera {
            cpu_preview_quality: CpuPreviewQuality::Fast,
            show_mesh_edges: true,
            show_reference_frames: true,
            snap_features,
            snap_tolerance_pixels,
            show_performance_overlay: true,
            ..ViewportCamera::default()
        };
        camera.yaw = 2.0;
        camera.zoom = 4.0;
        camera.pan = [120.0, -40.0];

        camera.set_preset(CameraPreset::Isometric);

        assert_eq!(camera.cpu_preview_quality, CpuPreviewQuality::Fast);
        assert!(camera.show_mesh_edges);
        assert!(camera.show_reference_frames);
        assert_eq!(camera.snap_features, snap_features);
        assert_eq!(camera.snap_tolerance_pixels, snap_tolerance_pixels);
        assert!(camera.show_performance_overlay);
        assert_eq!(camera.zoom, 1.0);
        assert_eq!(camera.pan, [0.0, 0.0]);
        assert_eq!(camera.yaw, 0.78);
        assert_eq!(camera.pitch, 0.48);
    }

    #[test]
    fn camera_preset_resets_pose_without_overwriting_cpu_preferences() {
        let mut camera = ViewportCamera {
            yaw: 2.0,
            pitch: 0.8,
            zoom: 4.0,
            pan: [120.0, -40.0],
            cpu_preview_quality: CpuPreviewQuality::Detailed,
            show_performance_overlay: true,
            ..ViewportCamera::default()
        };

        camera.set_preset(CameraPreset::Isometric);

        assert_eq!(camera.yaw, 0.78);
        assert_eq!(camera.pitch, 0.48);
        assert_eq!(camera.zoom, 1.0);
        assert_eq!(camera.pan, [0.0, 0.0]);
        assert_eq!(camera.cpu_preview_quality, CpuPreviewQuality::Detailed);
        assert!(camera.show_performance_overlay);
    }

    #[test]
    fn camera_presets_reset_pan_and_zoom_and_point_top_camera_down_z() {
        let mut camera = ViewportCamera {
            yaw: 2.0,
            pitch: 0.8,
            zoom: 4.0,
            pan: [120.0, -40.0],
            ..ViewportCamera::default()
        };
        camera.set_preset(CameraPreset::Top);
        assert_eq!(camera.yaw, 0.0);
        assert_eq!(camera.zoom, 1.0);
        assert_eq!(camera.pan, [0.0, 0.0]);
        let basis = camera_basis(&camera);
        assert!(basis.view[2] > 0.999);

        camera.set_preset(CameraPreset::Front);
        let front = camera_basis(&camera).view;
        assert!(front[0].abs() < 1.0e-12);
        assert!((front[1] - 1.0).abs() < 1.0e-12);
        assert!(front[2].abs() < 1.0e-12);

        camera.set_preset(CameraPreset::Right);
        let right = camera_basis(&camera).view;
        assert!((right[0] - 1.0).abs() < 1.0e-12);
        assert!(right[1].abs() < 1.0e-12);
        assert!(right[2].abs() < 1.0e-12);
    }

    #[test]
    fn camera_view_projection_maps_center_and_reverses_depth_for_depth_test() {
        let camera = ViewportCamera::default();
        let basis = camera_basis(&camera);
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(1600.0, 900.0));
        let matrix =
            camera_view_projection(basis, [2.0, -3.0], -5.0, 5.0, rect, rect.center(), 100.0);
        let transform = |point: [f32; 3]| {
            let vector = [point[0], point[1], point[2], 1.0];
            let mut output = [0.0; 4];
            for row in 0..4 {
                for column in 0..4 {
                    output[row] += matrix[column][row] * vector[column];
                }
            }
            output
        };
        let center = transform([
            (basis.right[0] * 2.0 + basis.up[0] * -3.0) as f32,
            (basis.right[1] * 2.0 + basis.up[1] * -3.0) as f32,
            (basis.right[2] * 2.0 + basis.up[2] * -3.0) as f32,
        ]);
        assert!(center[0].abs() < 1.0e-5);
        assert!(center[1].abs() < 1.0e-5);
        assert!((center[2] - 0.5).abs() < 1.0e-5);

        let farther = transform([0.0, 0.0, 0.0])[2];
        let nearer = transform([
            basis.view[0] as f32,
            basis.view[1] as f32,
            basis.view[2] as f32,
        ])[2];
        assert!(nearer < farther);
    }

    #[test]
    fn empty_viewport_click_clears_previous_component_selection() {
        let mut selected = Some(Uuid::from_u128(42));
        apply_component_pick(&mut selected, None);
        assert_eq!(selected, None);
    }

    #[test]
    fn viewport_pick_replaces_selection_with_nearest_component() {
        let mut selected = Some(Uuid::from_u128(42));
        let hit = Some((3.5, Uuid::from_u128(7)));
        apply_component_pick(&mut selected, hit);
        assert_eq!(selected, Some(Uuid::from_u128(7)));
    }

    #[test]
    fn triangle_bvh_uses_interpolated_surface_depth_at_the_clicked_ray() {
        let triangles = [
            ViewportTriangle {
                points: [[0.0, 0.0, 10.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
                base_color: Color32::WHITE,
            },
            ViewportTriangle {
                points: [[0.0, 0.0, 5.0], [10.0, 0.0, 5.0], [0.0, 10.0, 5.0]],
                base_color: Color32::WHITE,
            },
        ];
        let bvh = TriangleBvh::build(&triangles);
        let depth = bvh
            .intersect_ray(&triangles, [0.1, 0.1, 0.0], [0.0, 0.0, 1.0], 1)
            .expect("ray should hit both overlapping surfaces");

        // The sloped surface has a farther centroid but is nearer at this ray.
        assert!(depth > 9.0);
    }

    #[test]
    fn cpu_bvh_component_depth_ties_follow_later_draw_order() {
        let first = Uuid::from_u128(1);
        let second = Uuid::from_u128(2);
        let mut best_hit = None;
        update_nearest_component_depth(&mut best_hit, second, 4.0);
        update_nearest_component_depth(&mut best_hit, first, 4.0);
        assert_eq!(best_hit.map(|(_, id)| id), Some(first));
    }

    #[test]
    fn mesh_decoder_rejects_inconsistent_counts_and_out_of_range_indices() {
        let mut asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Test mesh".to_owned(),
            source_file_name: "mesh.obj".to_owned(),
            source_format: mecha_domain::GeometryFormat::Obj,
            source_sha256: "a".repeat(64),
            source_byte_length: 1,
            mesh_sha256: "b".repeat(64),
            mesh_byte_length: 24 + 3 * 12 + 3 * 4,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: mecha_domain::LengthUnit::Meter,
            source_up_axis: mecha_domain::UpAxis::Z,
            importer: "viewport-test".to_owned(),
            importer_version: "0.1.0".to_owned(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let mut bytes = Vec::new();
        bytes.extend_from_slice(MESH_MAGIC);
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for vertex in [[0.0_f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            for value in vertex {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        asset.mesh_byte_length = bytes.len() as u64;
        let mesh = ViewportMesh::decode(&asset, &bytes).expect("valid mesh");
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(mesh.triangles[0].points[1], [1.0, 0.0, 0.0]);

        let mut invalid = bytes.clone();
        let last = invalid.len() - 4;
        invalid[last..].copy_from_slice(&99_u32.to_le_bytes());
        assert!(ViewportMesh::decode(&asset, &invalid).is_err());
    }

    #[test]
    fn mesh_decoder_keeps_face_colors_and_respects_display_lod_budget() {
        let mut asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Colored two-face mesh".to_owned(),
            source_file_name: "colored.obj".to_owned(),
            source_format: mecha_domain::GeometryFormat::Obj,
            source_sha256: "a".repeat(64),
            source_byte_length: 1,
            mesh_sha256: "b".repeat(64),
            mesh_byte_length: 0,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 4,
            index_count: 6,
            source_unit: mecha_domain::LengthUnit::Meter,
            source_up_axis: mecha_domain::UpAxis::Z,
            importer: "viewport-test".to_owned(),
            importer_version: "0.1.0".to_owned(),
            warnings: Vec::new(),
            face_appearances: vec![
                mecha_domain::GeometryFaceAppearance {
                    source_id: "face:red".to_owned(),
                    first_index: 0,
                    index_count: 3,
                    base_color_srgba: [1.0, 0.0, 0.0, 1.0],
                },
                mecha_domain::GeometryFaceAppearance {
                    source_id: "face:blue".to_owned(),
                    first_index: 3,
                    index_count: 3,
                    base_color_srgba: [0.0, 0.0, 1.0, 1.0],
                },
            ],
            cylindrical_features: Vec::new(),
        };
        let mut bytes = Vec::new();
        bytes.extend_from_slice(MESH_MAGIC);
        bytes.extend_from_slice(&4_u64.to_le_bytes());
        bytes.extend_from_slice(&6_u64.to_le_bytes());
        for vertex in [
            [0.0_f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ] {
            for value in vertex {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2, 0, 2, 3] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        asset.mesh_byte_length = bytes.len() as u64;

        let full = ViewportMesh::decode_with_budget(&asset, &bytes, 8)
            .expect("small mesh should retain every source triangle");
        assert_eq!(full.source_triangle_count(), 2);
        assert_eq!(full.triangle_count(), 2);
        assert_eq!(full.triangles[0].base_color, Color32::from_rgb(255, 0, 0));
        assert_eq!(full.triangles[1].base_color, Color32::from_rgb(0, 0, 255));

        let lod = ViewportMesh::decode_with_budget(&asset, &bytes, 1)
            .expect("LOD sampling should remain valid");
        assert_eq!(lod.source_triangle_count(), 2);
        assert_eq!(lod.triangle_count(), 1);
        // The second triangle is omitted from the sampled LOD, but its
        // top-left vertex still contributes to the complete source AABB.
        assert_eq!(lod.local_bounds_min, [0.0, 0.0, 0.0]);
        assert_eq!(lod.local_bounds_max, [1.0, 1.0, 0.0]);
    }

    #[test]
    fn generated_geometry_asset_uses_the_same_bounded_cpu_mesh_decoder() {
        let mut bytes = Vec::new();
        bytes.extend_from_slice(MESH_MAGIC);
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for vertex in [[0.0_f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            for value in vertex {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        let asset = mecha_domain::GeneratedGeometryAsset {
            id: Uuid::new_v4(),
            name: "Generated triangle".to_owned(),
            mesh_sha256: "c".repeat(64),
            mesh_byte_length: bytes.len() as u64,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let mut project = ProjectDocument::new("Generated viewport");
        project.generated_geometry_assets.push(asset.clone());
        let mut scratch = ViewportScratch::default();
        scratch.index_assets(&project);
        let index = scratch.asset_indices[&asset.id];
        let digest = mesh_digest_at(&project, index).expect("generated draw source");
        assert_eq!(digest, asset.mesh_sha256);
        let mesh = ViewportMesh::decode_generated_with_budget(&asset, &bytes, 1)
            .expect("generated mesh should use the shared CPU decoder");
        assert_eq!(mesh.source_triangle_count(), 1);
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(mesh.triangles[0].points[1], [1.0, 0.0, 0.0]);
    }

    #[test]
    fn face_appearance_digest_is_order_independent_and_distinguishes_colors() {
        let red = GeometryFaceAppearance {
            source_id: "face/red".to_owned(),
            first_index: 0,
            index_count: 6,
            base_color_srgba: [1.0, 0.0, 0.0, 1.0],
        };
        let blue = GeometryFaceAppearance {
            source_id: "face/blue".to_owned(),
            first_index: 6,
            index_count: 6,
            base_color_srgba: [0.0, 0.0, 1.0, 1.0],
        };
        let ordered = face_appearance_digest(&[red.clone(), blue.clone()]);
        let reversed = face_appearance_digest(&[blue.clone(), red.clone()]);
        assert_eq!(ordered, reversed);

        let different_style = GeometryFaceAppearance {
            base_color_srgba: [0.0, 1.0, 0.0, 1.0],
            ..blue
        };
        assert_ne!(ordered, face_appearance_digest(&[red, different_style]));
        assert_eq!(face_appearance_digest(&[]).len(), 64);
    }

    #[test]
    fn mesh_gpu_upload_keeps_definition_local_positions_normals_and_face_color() {
        let mesh = ViewportMesh {
            source_sha256: "a".repeat(64),
            face_appearance_sha256: "c".repeat(64),
            triangles: vec![ViewportTriangle {
                points: [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                base_color: Color32::from_rgba_unmultiplied(200, 100, 50, 128),
            }],
            bvh: TriangleBvh::default(),
            source_triangle_count: 1,
            display_lod_stride: 1,
            local_bounds_min: [0.0, 0.0, 0.0],
            local_bounds_max: [1.0, 1.0, 0.0],
        };

        let key = GpuMeshKey {
            mesh_sha256: "b".repeat(64),
            face_appearance_sha256: mesh.face_appearance_sha256.clone(),
            display_lod_stride: mesh.display_lod_stride,
        };
        let upload = mesh.to_gpu_upload(key.clone()).expect("valid GPU upload");
        assert_eq!(upload.key, key);
        assert_eq!(upload.vertex_count, 3);
        assert_eq!(upload.vertex_bytes.len(), 3 * 40);

        let read_f32 = |offset: usize| {
            f32::from_le_bytes(upload.vertex_bytes[offset..offset + 4].try_into().unwrap())
        };
        assert_eq!([read_f32(0), read_f32(4), read_f32(8)], [0.0, 0.0, 0.0]);
        assert_eq!([read_f32(12), read_f32(16), read_f32(20)], [0.0, 0.0, 1.0]);
        let expected = mesh.triangles[0].base_color.to_srgba_unmultiplied();
        for (index, channel) in expected.into_iter().enumerate() {
            assert!((read_f32(24 + index * 4) - f32::from(channel) / 255.0).abs() < 1.0e-7);
        }
        assert_eq!([read_f32(40), read_f32(44), read_f32(48)], [1.0, 0.0, 0.0]);
        assert_eq!([read_f32(80), read_f32(84), read_f32(88)], [0.0, 1.0, 0.0]);
    }

    #[test]
    fn component_world_matrices_compose_nested_non_uniform_scale_and_normal_inverse_transpose() {
        let parent = Component::assembly(
            "Scaled parent",
            Transform {
                scale: [2.0, 3.0, 4.0],
                ..Transform::identity()
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [1.0, 2.0, 3.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Nested child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let matrices =
            component_world_matrices(&child, &components).expect("valid nested transforms");
        let model = matrices.model;
        let normal = matrices.normal;

        assert_eq!(model[0], [2.0, 0.0, 0.0, 0.0]);
        assert_eq!(model[1], [0.0, 3.0, 0.0, 0.0]);
        assert_eq!(model[2], [0.0, 0.0, 4.0, 0.0]);
        assert_eq!(model[3], [2.0, 6.0, 12.0, 1.0]);
        assert!((normal[0][0] - 0.5).abs() < 1.0e-6);
        assert!((normal[1][1] - (1.0 / 3.0)).abs() < 1.0e-6);
        assert!((normal[2][2] - 0.25).abs() < 1.0e-6);
        assert_eq!(normal[3], [0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn composed_world_transform_matches_nested_point_mapping() {
        let parent_angle = 0.43_f64;
        let child_angle = -0.28_f64;
        let parent = Component::assembly(
            "Composed parent",
            Transform {
                position_m: [1.2, -0.7, 2.1],
                rotation_xyzw: [0.0, 0.0, parent_angle.sin(), parent_angle.cos()],
                scale: [2.0, 0.75, 1.4],
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [-0.3, 1.1, 0.6],
                rotation_xyzw: [child_angle.sin(), 0.0, 0.0, child_angle.cos()],
                scale: [0.8, 1.3, 1.1],
            },
            ..Component::placeholder("Composed child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let transform =
            component_world_transform(&child, &components).expect("valid composed transform");

        for point in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.25, -0.75, 2.5],
            [-3.0, 1.25, 0.1],
        ] {
            let expected = component_world_point(&child, &components, point)
                .expect("valid nested point mapping");
            let actual = transform
                .transform_point(point)
                .expect("valid composed point mapping");
            for axis in 0..3 {
                assert!((actual[axis] - expected[axis]).abs() < 1.0e-10);
            }
        }
    }

    #[test]
    fn frame_transform_cache_resolves_shared_ancestor_once_for_sibling_components() {
        let parent = Component::assembly(
            "Shared parent",
            Transform {
                position_m: [2.0, -1.0, 0.5],
                rotation_xyzw: [0.0, 0.0, 0.2_f64.sin(), 0.2_f64.cos()],
                scale: [2.0, 0.75, 1.5],
            },
        );
        let left = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [-1.0, 0.5, 0.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Left occurrence")
        };
        let right = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [1.5, -0.25, 0.75],
                ..Transform::identity()
            },
            ..Component::placeholder("Right occurrence")
        };
        let components =
            HashMap::from([(parent.id, &parent), (left.id, &left), (right.id, &right)]);
        let cache = build_component_world_transform_cache([left.id, right.id], &components);

        assert_eq!(cache.len(), 3);
        for component in [&parent, &left, &right] {
            let expected = component_world_transform(component, &components)
                .expect("reference hierarchy transform");
            let actual = cache
                .get(&component.id)
                .copied()
                .expect("cached hierarchy transform");
            for axis in 0..3 {
                assert!((actual.origin[axis] - expected.origin[axis]).abs() < 1.0e-10);
                for column in 0..3 {
                    assert!(
                        (actual.linear[axis][column] - expected.linear[axis][column]).abs()
                            < 1.0e-10
                    );
                }
            }
        }
    }

    #[test]
    fn indexed_frame_transform_cache_matches_reference_for_shared_ancestors() {
        let parent = Component::assembly(
            "Indexed shared parent",
            Transform {
                position_m: [1.25, -0.5, 2.0],
                rotation_xyzw: [0.0, 0.0, 0.3_f64.sin(), 0.3_f64.cos()],
                scale: [1.5, 0.75, 2.0],
            },
        );
        let left = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [-1.0, 0.25, 0.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Indexed left")
        };
        let right = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [0.75, 1.0, -0.5],
                ..Transform::identity()
            },
            ..Component::placeholder("Indexed right")
        };
        let components = vec![parent, left, right];
        let component_indices: HashMap<_, _> = components
            .iter()
            .enumerate()
            .map(|(index, component)| (component.id, index))
            .collect();
        let mut cache = ComponentWorldTransformCache::default();
        let mut path = Vec::new();
        build_component_world_transform_cache_from_indices_into(
            [components[1].id, components[2].id],
            &components,
            &component_indices,
            &mut cache,
            &mut path,
        );

        assert_eq!(cache.len(), 3);
        for component in &components {
            let expected = component_world_transform(
                component,
                &components.iter().map(|entry| (entry.id, entry)).collect(),
            )
            .expect("reference component transform");
            let actual = cache
                .get(&component.id)
                .copied()
                .expect("indexed component transform");
            for row in 0..3 {
                assert!((actual.origin[row] - expected.origin[row]).abs() < 1.0e-10);
                for column in 0..3 {
                    assert!(
                        (actual.linear[row][column] - expected.linear[row][column]).abs() < 1.0e-10
                    );
                }
            }
        }
    }

    #[test]
    fn frame_transform_cache_matches_reference_for_deep_mixed_axis_assembly() {
        let mut components = Vec::with_capacity(16);
        let mut parent_component_id = None;
        let axis = [1.0_f64, 0.37, 0.21];
        let axis_length = dot(axis, axis).sqrt();
        let axis = scale(axis, 1.0 / axis_length);

        for index in 0..16 {
            let angle = 0.11 + index as f64 * 0.13;
            let half_sine = (angle * 0.5).sin();
            let component = Component {
                parent_component_id,
                transform: Transform {
                    position_m: [
                        index as f64 * 0.025,
                        -(index as f64) * 0.017,
                        index as f64 * 0.011,
                    ],
                    rotation_xyzw: [
                        axis[0] * half_sine,
                        axis[1] * half_sine,
                        axis[2] * half_sine,
                        (angle * 0.5).cos(),
                    ],
                    scale: [
                        0.8 + index as f64 * 0.02,
                        1.05 - index as f64 * 0.005,
                        0.9 + index as f64 * 0.01,
                    ],
                },
                ..Component::placeholder("Deep assembly node")
            };
            parent_component_id = Some(component.id);
            components.push(component);
        }

        let component_map: HashMap<_, _> = components
            .iter()
            .map(|component| (component.id, component))
            .collect();
        let leaf_id = components.last().expect("deep assembly has a leaf").id;
        let cache = build_component_world_transform_cache([leaf_id], &component_map);

        assert_eq!(cache.len(), components.len());
        for component in &components {
            let expected = component_world_transform(component, &component_map)
                .expect("reference transform should be valid");
            let actual = cache
                .get(&component.id)
                .copied()
                .expect("deep-chain transform should be cached");

            for axis in 0..3 {
                assert!((actual.origin[axis] - expected.origin[axis]).abs() < 1.0e-9);
                for column in 0..3 {
                    assert!(
                        (actual.linear[axis][column] - expected.linear[axis][column]).abs()
                            < 1.0e-9
                    );
                }
            }

            for point in [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.25, -0.75, 2.5],
                [-3.0, 1.25, 0.1],
            ] {
                let expected_point = component_world_point(component, &component_map, point)
                    .expect("reference point should map");
                let actual_point = actual
                    .transform_point(point)
                    .expect("cached point should map");
                for axis in 0..3 {
                    assert!((actual_point[axis] - expected_point[axis]).abs() < 1.0e-9);
                }
            }

            let inverse = actual
                .inverse_matrix()
                .expect("non-singular transform inverse");
            let inverse_columns: [[f64; 3]; 3] =
                std::array::from_fn(|column| std::array::from_fn(|row| inverse[row][column]));
            for (row_index, linear_row) in actual.linear.iter().enumerate() {
                for (column_index, inverse_column) in inverse_columns.iter().enumerate() {
                    let product = linear_row
                        .iter()
                        .zip(inverse_column)
                        .map(|(left, right)| left * right)
                        .sum::<f64>();
                    let expected = if row_index == column_index { 1.0 } else { 0.0 };
                    assert!((product - expected).abs() < 1.0e-9);
                }
            }
        }
    }

    #[test]
    fn frame_transform_cache_rejects_cycles_and_missing_parents() {
        let mut cycle_a = Component::placeholder("Cycle A");
        let mut cycle_b = Component::placeholder("Cycle B");
        cycle_a.parent_component_id = Some(cycle_b.id);
        cycle_b.parent_component_id = Some(cycle_a.id);
        let cycle_map = HashMap::from([(cycle_a.id, &cycle_a), (cycle_b.id, &cycle_b)]);
        let cycle_cache = build_component_world_transform_cache([cycle_a.id], &cycle_map);
        assert!(cycle_cache.is_empty());

        let mut orphan = Component::placeholder("Orphan");
        orphan.parent_component_id = Some(Uuid::from_u128(0xDEAD_BEEF));
        let orphan_map = HashMap::from([(orphan.id, &orphan)]);
        let orphan_cache = build_component_world_transform_cache([orphan.id], &orphan_map);
        assert!(orphan_cache.is_empty());
    }

    #[test]
    fn nested_non_uniform_world_transform_round_trips_points_rays_and_normals() {
        let quaternion = |axis: [f64; 3], angle: f64| {
            let magnitude = dot(axis, axis).sqrt();
            let half_angle = angle * 0.5;
            let sine = half_angle.sin() / magnitude;
            [
                axis[0] * sine,
                axis[1] * sine,
                axis[2] * sine,
                half_angle.cos(),
            ]
        };
        let root = Component::assembly(
            "Numerical root",
            Transform {
                position_m: [12.5, -3.25, 8.0],
                rotation_xyzw: quaternion([1.0, 2.0, -0.5], 0.73),
                scale: [2.4, 0.65, 1.7],
            },
        );
        let middle = Component {
            parent_component_id: Some(root.id),
            transform: Transform {
                position_m: [-1.5, 0.75, 2.25],
                rotation_xyzw: quaternion([-0.3, 1.0, 0.7], -0.51),
                scale: [0.8, 1.9, 1.25],
            },
            ..Component::placeholder("Numerical middle")
        };
        let leaf = Component {
            parent_component_id: Some(middle.id),
            transform: Transform {
                position_m: [0.4, -1.2, 0.6],
                rotation_xyzw: quaternion([0.5, -0.2, 1.0], 1.13),
                scale: [1.1, 0.9, 1.6],
            },
            ..Component::placeholder("Numerical leaf")
        };
        let components = HashMap::from([(root.id, &root), (middle.id, &middle), (leaf.id, &leaf)]);
        let cache = build_component_world_transform_cache([leaf.id], &components);
        let world = cache
            .get(&leaf.id)
            .copied()
            .expect("nested world transform should be invertible");
        let inverse = world.inverse_matrix().expect("non-singular world inverse");

        for sample in 0..128 {
            let value = sample as f64;
            let local_point = [
                (value * 0.37).sin() * 3.0,
                (value * 0.19).cos() * 2.0,
                (value * 0.11).sin() * 4.0,
            ];
            let local_direction = [
                (value * 0.23 + 0.4).cos(),
                (value * 0.17 - 0.2).sin(),
                (value * 0.31 + 0.7).cos(),
            ];
            let world_point = world
                .transform_point(local_point)
                .expect("finite world point");
            let restored_point = multiply_matrix_vector(inverse, sub(world_point, world.origin));
            let world_direction = world.linear.map(|row| dot(row, local_direction));
            let (restored_origin, restored_direction) = world
                .transform_ray_to_local(world_point, world_direction)
                .expect("world ray should map back to local space");

            for axis in 0..3 {
                assert!(
                    (restored_point[axis] - local_point[axis]).abs() < 1.0e-9,
                    "point mismatch at sample {sample}, axis {axis}",
                );
                assert!(
                    (restored_origin[axis] - local_point[axis]).abs() < 1.0e-9,
                    "ray origin mismatch at sample {sample}, axis {axis}",
                );
                assert!(
                    (restored_direction[axis] - local_direction[axis]).abs() < 1.0e-9,
                    "ray direction mismatch at sample {sample}, axis {axis}",
                );
            }
        }

        let tangent_a = [1.25, -0.4, 0.75];
        let tangent_b = [-0.3, 1.1, 0.55];
        let local_normal = cross(tangent_a, tangent_b);
        let world_tangent_a = world.linear.map(|row| dot(row, tangent_a));
        let world_tangent_b = world.linear.map(|row| dot(row, tangent_b));
        let world_normal = [
            inverse[0][0] * local_normal[0]
                + inverse[1][0] * local_normal[1]
                + inverse[2][0] * local_normal[2],
            inverse[0][1] * local_normal[0]
                + inverse[1][1] * local_normal[1]
                + inverse[2][1] * local_normal[2],
            inverse[0][2] * local_normal[0]
                + inverse[1][2] * local_normal[1]
                + inverse[2][2] * local_normal[2],
        ];

        assert!(dot(world_tangent_a, world_normal).abs() < 1.0e-9);
        assert!(dot(world_tangent_b, world_normal).abs() < 1.0e-9);
    }

    #[test]
    fn singular_component_transform_still_maps_cpu_geometry_but_cannot_be_inverted() {
        let component = Component {
            transform: Transform {
                position_m: [1.0, 2.0, 3.0],
                scale: [1.0, 0.0, 2.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Singular CPU preview component")
        };
        let components = HashMap::from([(component.id, &component)]);
        let transform =
            component_world_transform(&component, &components).expect("finite singular mapping");
        let triangle = transform
            .transform_triangle([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
            .expect("CPU preview can display singular geometry");

        assert_eq!(triangle[0], [1.0, 2.0, 3.0]);
        assert_eq!(triangle[1], [2.0, 2.0, 3.0]);
        assert_eq!(triangle[2], [1.0, 2.0, 3.0]);
        assert!(transform.inverse_matrix().is_none());
        assert!(transform.to_gpu_matrices().is_none());
        assert!(
            transform
                .transform_ray_to_local([1.0, 2.0, 3.0], [0.0, 0.0, 1.0])
                .is_none()
        );
    }

    #[test]
    fn analytic_local_transform_matches_quaternion_point_mapping_for_deterministic_samples() {
        let mut state = 0xD1B5_4A32_D192_ED03_u64;
        let mut next_value = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / ((1_u64 << 53) as f64)
        };

        for sample in 0..512 {
            let mut axis = [
                next_value() * 2.0 - 1.0,
                next_value() * 2.0 - 1.0,
                next_value() * 2.0 - 1.0,
            ];
            let axis_length = dot(axis, axis).sqrt();
            if axis_length < 1.0e-6 {
                axis = [1.0, 0.0, 0.0];
            } else {
                axis = scale(axis, 1.0 / axis_length);
            }
            let angle = (next_value() * 2.0 - 1.0) * std::f64::consts::PI;
            let half_angle = angle * 0.5;
            let sine = half_angle.sin();
            let transform = Transform {
                position_m: [
                    next_value() * 200.0 - 100.0,
                    next_value() * 200.0 - 100.0,
                    next_value() * 200.0 - 100.0,
                ],
                rotation_xyzw: [
                    axis[0] * sine,
                    axis[1] * sine,
                    axis[2] * sine,
                    half_angle.cos(),
                ],
                scale: [
                    0.05 + next_value() * 8.0,
                    0.05 + next_value() * 8.0,
                    0.05 + next_value() * 8.0,
                ],
            };
            let analytic =
                local_component_world_transform(&transform).expect("finite analytic transform");
            for point in [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [
                    next_value() * 20.0 - 10.0,
                    next_value() * 20.0 - 10.0,
                    next_value() * 20.0 - 10.0,
                ],
            ] {
                let expected = transform_point(&transform, point);
                let actual = analytic
                    .transform_point(point)
                    .expect("finite analytic point");
                for axis in 0..3 {
                    assert!(
                        (actual[axis] - expected[axis]).abs() < 2.0e-12,
                        "sample {sample}, axis {axis}: {} != {}",
                        actual[axis],
                        expected[axis],
                    );
                }
            }
        }
    }

    #[test]
    fn component_world_matrices_accept_small_non_singular_uniform_scale() {
        let component = Component {
            transform: Transform {
                scale: [1.0e-5, 2.0e-5, 3.0e-5],
                ..Transform::identity()
            },
            ..Component::placeholder("Small precision component")
        };
        let components = HashMap::from([(component.id, &component)]);
        let matrices = component_world_matrices(&component, &components)
            .expect("small but non-singular transform should be invertible");

        assert!((f64::from(matrices.model[0][0]) - 1.0e-5).abs() < 1.0e-11);
        assert!((f64::from(matrices.normal[0][0]) - 1.0e5).abs() < 1.0e-1);
    }

    #[test]
    fn component_world_matrices_reject_singular_scale() {
        let component = Component {
            transform: Transform {
                scale: [1.0, 0.0, 1.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Singular transform")
        };
        let components = HashMap::from([(component.id, &component)]);
        assert!(component_world_matrices(&component, &components).is_none());
    }

    #[test]
    fn reference_frame_axes_compose_component_and_body_local_frame_transforms() {
        let angle = std::f64::consts::FRAC_PI_4;
        let component = Component::assembly(
            "Frame owner",
            Transform {
                position_m: [1.0, 2.0, 3.0],
                rotation_xyzw: [0.0, 0.0, angle.sin(), angle.cos()],
                ..Transform::identity()
            },
        );
        let body = AssemblyBody::new("Rotor", component.id, true);
        let frame = ReferenceFrame::new(
            "Tool center",
            body.id,
            Transform {
                position_m: [1.0, 0.0, 0.0],
                ..Transform::identity()
            },
        );
        let mut project = ProjectDocument::new("Frame overlay test");
        project.components.push(component.clone());
        project.bodies.push(body);
        project.reference_frames.push(frame);

        let components = HashMap::from([(component.id, &component)]);
        let cache = build_component_world_transform_cache([component.id], &components);
        let axes = build_reference_frame_axes(&project, &cache, 120.0);
        let workplane = reference_frame_workplane(&project, &cache, project.reference_frames[0].id)
            .expect("body-local reference frame should resolve as a workplane");
        for (actual, expected) in workplane.origin.into_iter().zip([1.0, 3.0, 3.0]) {
            assert!((actual - expected).abs() < 1.0e-9);
        }
        assert!((workplane.u[1] - 1.0).abs() < 1.0e-9);
        assert!((workplane.v[0] + 1.0).abs() < 1.0e-9);
        assert!((workplane.n[2] - 1.0).abs() < 1.0e-9);

        assert_eq!(axes.len(), 3);
        let origin = [1.0, 3.0, 3.0];
        let expected_ends = [[1.0, 3.3, 3.0], [0.7, 3.0, 3.0], [1.0, 3.0, 3.3]];
        let expected_colors = [
            Color32::from_rgb(220, 80, 75),
            Color32::from_rgb(85, 185, 110),
            Color32::from_rgb(90, 145, 220),
        ];
        for (index, axis) in axes.iter().enumerate() {
            for coordinate in 0..3 {
                assert!((axis.start[coordinate] - origin[coordinate]).abs() < 1.0e-9);
                assert!((axis.end[coordinate] - expected_ends[index][coordinate]).abs() < 1.0e-9);
            }
            assert_eq!(axis.color, expected_colors[index]);
        }
    }

    #[test]
    fn reference_frame_axes_skip_missing_bodies_and_invalid_screen_scales() {
        let frame = ReferenceFrame::new(
            "Orphan frame",
            Uuid::from_u128(0xDEAD_BEEF),
            Transform::identity(),
        );
        let mut project = ProjectDocument::new("Orphan frame test");
        project.reference_frames.push(frame);
        let cache = ComponentWorldTransformCache::default();

        assert!(build_reference_frame_axes(&project, &cache, 100.0).is_empty());
        assert!(build_reference_frame_axes(&project, &cache, 0.0).is_empty());
        assert!(build_reference_frame_axes(&project, &cache, f32::NAN).is_empty());
    }

    #[test]
    fn gpu_reference_frame_axis_vertices_are_colored_bounded_line_pairs() {
        let axes = [
            ReferenceFrameAxis {
                start: [1.0, 2.0, 3.0],
                end: [2.0, 2.0, 3.0],
                color: Color32::RED,
            },
            ReferenceFrameAxis {
                start: [1.0, 2.0, 3.0],
                end: [1.0, 3.0, 3.0],
                color: Color32::GREEN,
            },
        ];
        let mut bytes = Vec::new();
        let mut vertex_count = 0;
        append_gpu_reference_frame_axes(&mut bytes, &mut vertex_count, &axes);

        assert_eq!(vertex_count, 4);
        assert_eq!(bytes.len(), 4 * 40);
        let read_f32 = |offset: usize| {
            f32::from_le_bytes(
                bytes[offset..offset + 4]
                    .try_into()
                    .expect("four-byte float"),
            )
        };
        assert_eq!([read_f32(0), read_f32(4), read_f32(8)], [1.0, 2.0, 3.0]);
        assert_eq!([read_f32(40), read_f32(44), read_f32(48)], [2.0, 2.0, 3.0]);
        // The red axis endpoint is vertex 1; the green axis starts at vertex 2.
        assert_eq!(
            [read_f32(64), read_f32(68), read_f32(72), read_f32(76)],
            [1.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(
            [read_f32(104), read_f32(108), read_f32(112), read_f32(116)],
            [0.0, 1.0, 0.0, 1.0],
        );
    }

    #[test]
    fn camera_bounds_point_broadphase_accepts_inside_and_edge_clicks_only() {
        let bounds = CameraSpaceBounds {
            min: [-1.0, -1.0],
            max: [1.0, 1.0],
            depth_min: -1.0,
            depth_max: 1.0,
        };
        let center = [0.0, 0.0];
        let screen_center = egui::pos2(50.0, 50.0);

        assert!(camera_bounds_contains_pointer(
            bounds,
            center,
            10.0,
            screen_center,
            egui::pos2(50.0, 50.0),
        ));
        assert!(camera_bounds_contains_pointer(
            bounds,
            center,
            10.0,
            screen_center,
            egui::pos2(60.0, 40.0),
        ));
        assert!(!camera_bounds_contains_pointer(
            bounds,
            center,
            10.0,
            screen_center,
            egui::pos2(60.01, 50.0),
        ));
        assert!(!camera_bounds_contains_pointer(
            bounds,
            center,
            10.0,
            screen_center,
            egui::pos2(50.0, 60.01),
        ));
        assert!(!camera_bounds_contains_pointer(
            bounds,
            center,
            0.0,
            screen_center,
            egui::pos2(50.0, 50.0),
        ));
    }

    #[test]
    fn camera_bounds_culling_keeps_intersecting_boxes_and_rejects_offscreen_boxes() {
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(100.0, 100.0));
        let center = [0.0, 0.0];
        let screen_center = rect.center();
        let intersects = CameraSpaceBounds {
            min: [-0.5, -0.5],
            max: [0.5, 0.5],
            depth_min: -1.0,
            depth_max: 1.0,
        };
        let partial = CameraSpaceBounds {
            min: [4.5, -0.5],
            max: [5.5, 0.5],
            depth_min: -1.0,
            depth_max: 1.0,
        };
        let outside = CameraSpaceBounds {
            min: [8.0, 8.0],
            max: [9.0, 9.0],
            depth_min: -1.0,
            depth_max: 1.0,
        };

        assert!(camera_bounds_intersects_viewport(
            intersects,
            center,
            10.0,
            screen_center,
            rect,
        ));
        assert!(camera_bounds_intersects_viewport(
            partial,
            center,
            10.0,
            screen_center,
            rect,
        ));
        assert!(!camera_bounds_intersects_viewport(
            outside,
            center,
            10.0,
            screen_center,
            rect,
        ));
    }

    #[test]
    fn screen_pick_broadphase_contains_nested_transformed_mesh_bounds() {
        let parent_angle = 0.37_f64;
        let child_angle = -0.51_f64;
        let parent = Component::assembly(
            "Bounds parent",
            Transform {
                position_m: [1.0, -2.0, 0.5],
                rotation_xyzw: [0.0, 0.0, parent_angle.sin(), parent_angle.cos()],
                scale: [2.0, 0.75, 1.4],
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [-0.4, 0.8, 1.2],
                rotation_xyzw: [child_angle.sin(), 0.0, 0.0, child_angle.cos()],
                scale: [0.6, 1.3, 0.9],
            },
            ..Component::placeholder("Bounds child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let world_transform =
            component_world_transform(&child, &components).expect("valid nested transform");
        let mesh = ViewportMesh {
            source_sha256: "a".repeat(64),
            face_appearance_sha256: "b".repeat(64),
            triangles: Vec::new(),
            bvh: TriangleBvh::default(),
            source_triangle_count: 0,
            display_lod_stride: 1,
            local_bounds_min: [-1.0, -0.5, -0.25],
            local_bounds_max: [1.0, 0.5, 0.75],
        };
        let basis = camera_basis(&ViewportCamera::default());
        let bounds = component_camera_bounds(&mesh, world_transform, basis)
            .expect("finite transformed mesh bounds");
        let center = [0.25, -0.5];
        let pixels_per_unit = 73.0;
        let screen_center = egui::pos2(260.0, 180.0);

        for x in [mesh.local_bounds_min[0], 0.0, mesh.local_bounds_max[0]] {
            for y in [mesh.local_bounds_min[1], 0.0, mesh.local_bounds_max[1]] {
                for z in [mesh.local_bounds_min[2], 0.0, mesh.local_bounds_max[2]] {
                    let world = world_transform
                        .transform_point([x, y, z])
                        .expect("finite transformed sample");
                    let view = project_camera_point(world, basis);
                    let pointer = egui::pos2(
                        screen_center.x + (view[0] - center[0]) as f32 * pixels_per_unit,
                        screen_center.y - (view[1] - center[1]) as f32 * pixels_per_unit,
                    );
                    assert!(
                        camera_bounds_contains_pointer(
                            bounds,
                            center,
                            pixels_per_unit,
                            screen_center,
                            pointer,
                        ),
                        "projected local point [{x}, {y}, {z}] should remain inside its world AABB",
                    );
                }
            }
        }
    }

    #[test]
    fn component_camera_bounds_transforms_cached_local_aabb_corners() {
        let parent = Component::assembly(
            "Scaled parent",
            Transform {
                position_m: [2.0, -1.0, 3.0],
                scale: [2.0, 3.0, 4.0],
                ..Transform::identity()
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [1.0, 2.0, 3.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Nested child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let mesh = ViewportMesh {
            source_sha256: "a".repeat(64),
            face_appearance_sha256: "b".repeat(64),
            triangles: Vec::new(),
            bvh: TriangleBvh::default(),
            source_triangle_count: 0,
            display_lod_stride: 1,
            local_bounds_min: [0.0, 0.0, 0.0],
            local_bounds_max: [1.0, 1.0, 1.0],
        };
        let basis = camera_basis(&ViewportCamera::default());
        let world_transform =
            component_world_transform(&child, &components).expect("valid world transform");
        let bounds = component_camera_bounds(&mesh, world_transform, basis)
            .expect("valid transformed local bounds");

        assert!(bounds.min[0].is_finite() && bounds.min[1].is_finite());
        assert!(bounds.max[0].is_finite() && bounds.max[1].is_finite());
        assert!(bounds.depth_min.is_finite() && bounds.depth_max.is_finite());
        assert!(bounds.min[0] < bounds.max[0]);
        assert!(bounds.min[1] < bounds.max[1]);
        assert!(bounds.depth_min < bounds.depth_max);

        for x in [0.0, 1.0] {
            for y in [0.0, 1.0] {
                for z in [0.0, 1.0] {
                    let world = component_world_point(&child, &components, [x, y, z])
                        .expect("finite world-space corner");
                    let view = project_camera_point(world, basis);
                    assert!(view[0] >= bounds.min[0] - 1.0e-9);
                    assert!(view[0] <= bounds.max[0] + 1.0e-9);
                    assert!(view[1] >= bounds.min[1] - 1.0e-9);
                    assert!(view[1] <= bounds.max[1] + 1.0e-9);
                    assert!(view[2] >= bounds.depth_min - 1.0e-9);
                    assert!(view[2] <= bounds.depth_max + 1.0e-9);
                }
            }
        }
    }

    #[test]
    fn transform_point_applies_xyzw_active_rotation_after_local_scale() {
        let half_angle = std::f64::consts::FRAC_PI_4;
        let transform = Transform {
            position_m: [2.0, -1.0, 0.5],
            rotation_xyzw: [0.0, 0.0, half_angle.sin(), half_angle.cos()],
            scale: [2.0, 3.0, 4.0],
        };

        let point = transform_point(&transform, [1.0, 0.0, 0.0]);
        assert!((point[0] - 2.0).abs() < 1.0e-12);
        assert!((point[1] - 1.0).abs() < 1.0e-12);
        assert!((point[2] - 0.5).abs() < 1.0e-12);
    }

    #[test]
    fn nested_component_rotation_transforms_child_translation_and_local_point() {
        let half_angle = std::f64::consts::FRAC_PI_4;
        let parent = Component::assembly(
            "Rotated parent",
            Transform {
                rotation_xyzw: [0.0, 0.0, half_angle.sin(), half_angle.cos()],
                ..Transform::identity()
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [1.0, 0.0, 0.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Translated child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);

        let world = component_world_point(&child, &components, [1.0, 0.0, 0.0])
            .expect("nested transform should be valid");
        assert!((world[0]).abs() < 1.0e-12);
        assert!((world[1] - 2.0).abs() < 1.0e-12);
        assert!(world[2].abs() < 1.0e-12);
    }

    #[test]
    fn nested_non_uniform_scale_normal_matrix_preserves_tangent_orthogonality() {
        let parent_half_angle: f64 = 0.31;
        let child_half_angle: f64 = -0.22;
        let parent = Component::assembly(
            "Scaled and rotated parent",
            Transform {
                rotation_xyzw: [0.0, 0.0, parent_half_angle.sin(), parent_half_angle.cos()],
                scale: [2.0, 3.0, 0.75],
                ..Transform::identity()
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                rotation_xyzw: [0.0, child_half_angle.sin(), 0.0, child_half_angle.cos()],
                scale: [1.5, 0.8, 2.2],
                ..Transform::identity()
            },
            ..Component::placeholder("Nested geometry")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let matrices =
            component_world_matrices(&child, &components).expect("invertible world transform");

        let origin = component_world_point(&child, &components, [0.0, 0.0, 0.0]).unwrap();
        let tangent_x = sub(
            component_world_point(&child, &components, [1.0, 0.0, 0.0]).unwrap(),
            origin,
        );
        let tangent_y = sub(
            component_world_point(&child, &components, [0.0, 1.0, 0.0]).unwrap(),
            origin,
        );
        let normal = [
            matrices.normal[2][0] as f64,
            matrices.normal[2][1] as f64,
            matrices.normal[2][2] as f64,
        ];

        assert!(dot(normal, tangent_x).abs() < 1.0e-5);
        assert!(dot(normal, tangent_y).abs() < 1.0e-5);
    }

    #[test]
    fn component_world_triangle_applies_nested_local_transforms() {
        let parent = Component::assembly(
            "Parent",
            Transform {
                position_m: [1.0, 0.0, 0.0],
                ..Transform::identity()
            },
        );
        let child = Component {
            parent_component_id: Some(parent.id),
            transform: Transform {
                position_m: [0.0, 2.0, 0.0],
                ..Transform::identity()
            },
            ..Component::placeholder("Child")
        };
        let components = HashMap::from([(parent.id, &parent), (child.id, &child)]);
        let points = component_world_triangle(
            &child,
            &components,
            [[0.0, 0.0, 3.0], [1.0, 0.0, 3.0], [0.0, 1.0, 3.0]],
        )
        .expect("valid parent chain");
        assert_eq!(points[0], [1.0, 2.0, 3.0]);
        assert_eq!(points[1], [2.0, 2.0, 3.0]);
        assert_eq!(points[2], [1.0, 3.0, 3.0]);
    }

    #[test]
    fn sketch_constraint_annotations_resolve_single_and_pair_anchor_positions() {
        let mut sketch = Sketch::new("Constraint annotations", None);
        let line = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.01],
        });
        let line_id = line.id;
        sketch.entities.push(line);

        let horizontal =
            SketchConstraint::new(SketchConstraintKind::Horizontal { entity_id: line_id });
        let horizontal_annotation =
            sketch_constraint_annotation(&sketch, &horizontal).expect("horizontal annotation");
        assert_eq!(horizontal_annotation.label, "H");
        assert!((horizontal_annotation.anchor_m[0] - 0.025).abs() < 1.0e-12);
        assert!((horizontal_annotation.anchor_m[1] - 0.005).abs() < 1.0e-12);

        let first = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.0, 0.0],
        });
        let second = SketchEntity::new(SketchGeometry::Point {
            position_m: [0.02, 0.01],
        });
        let first_id = first.id;
        let second_id = second.id;
        sketch.entities.extend([first, second]);
        let distance = SketchConstraint::new(SketchConstraintKind::Distance {
            first: SketchPointReference {
                entity_id: first_id,
                anchor: mecha_domain::SketchPointAnchor::Point,
            },
            second: SketchPointReference {
                entity_id: second_id,
                anchor: mecha_domain::SketchPointAnchor::Point,
            },
            distance_m: 0.022_360_679_775,
        });
        let distance_annotation =
            sketch_constraint_annotation(&sketch, &distance).expect("distance annotation");
        assert!(distance_annotation.label.starts_with("D "));
        assert!((distance_annotation.anchor_m[0] - 0.01).abs() < 1.0e-12);
        assert!((distance_annotation.anchor_m[1] - 0.005).abs() < 1.0e-12);
    }

    #[test]
    fn geometry_snap_click_projects_coplanar_features_to_workplane_coordinates() {
        let workplane =
            WorkplaneFrame::from_axes([0.2, -0.1, 0.4], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0])
                .expect("valid tilted workplane");
        let candidate = SnapCandidate {
            component_id: Uuid::from_u128(17),
            point: workplane.point(0.025, -0.04),
            distance_pixels: 2.5,
            kind: SnapFeatureKind::Vertex,
        };

        let click = workplane_snap_click(workplane, candidate, 100.0)
            .expect("coplanar geometry should be selectable");

        assert!((click.coordinates_m[0] - 0.025).abs() < 1.0e-12);
        assert!((click.coordinates_m[1] + 0.04).abs() < 1.0e-12);
        assert_eq!(click.feature_label, "Mesh vertex");
        assert_eq!(click.distance_pixels, 2.5);
    }

    #[test]
    fn geometry_snap_click_rejects_features_outside_workplane_tolerance() {
        let workplane = WorkplaneFrame::ground_xy();
        let candidate = SnapCandidate {
            component_id: Uuid::from_u128(18),
            point: [0.1, 0.2, 0.02],
            distance_pixels: 1.0,
            kind: SnapFeatureKind::Edge,
        };

        assert!(workplane_snap_click(workplane, candidate, 100.0).is_none());
    }

    #[test]
    fn geometry_snap_click_rejects_invalid_pixel_scale() {
        let candidate = SnapCandidate {
            component_id: Uuid::from_u128(19),
            point: [0.1, 0.2, 0.0],
            distance_pixels: 1.0,
            kind: SnapFeatureKind::Intersection,
        };

        assert!(workplane_snap_click(WorkplaneFrame::ground_xy(), candidate, 0.0).is_none());
        assert!(
            workplane_snap_click(WorkplaneFrame::ground_xy(), candidate, f64::INFINITY).is_none()
        );
    }
}
