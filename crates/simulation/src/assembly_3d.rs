//! Bounded native assembly dynamics. This module has no CAD, device, or network I/O.
use rapier3d_f64::{
    na::{Quaternion, Translation3, UnitQuaternion},
    prelude::*,
};

use crate::native_3d::{EPISODE_STEPS, MAX_VOLTS, Pose, STEP_S, Setup, circuit_step};

pub const MAX_BODIES: usize = 24;
pub const GRAVITY_M_S2: [f64; 3] = [0.0, 0.0, -9.81];
pub const MAX_JOINTS: usize = 48;
pub const MAX_HULL_POINTS: usize = 4096;
pub const MAX_FIXED_TRIANGLES: usize = 8192;
pub const MAX_COMPOUND_ISLANDS: usize = 16;
pub const MAX_POSITION_DRIVES: usize = 8;
const FRAME_ERROR_M: f64 = 1.0e-4;
const FRAME_ERROR_RAD: f64 = 1.0e-3;
const LOOP_DRIFT_M: f64 = 1.0e-3;
const LOOP_AXIS_DRIFT: f64 = 0.01;
const LOOP_MIN_PIVOT_SPACING_M: f64 = 0.02;
const LOOP_TOGGLE_SINE: f64 = 0.025;
type JointRelation = ([usize; 2], [Isometry<f64>; 2], JointKind);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopResidual {
    pub anchor_gap_m: f64,
    pub off_plane_m: f64,
}

struct FourBarGuard {
    ring: [usize; 4],
    origin: Vector<f64>,
    normal: Vector<f64>,
    branch: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct BoxProxy {
    pub center_m: [f64; 3],
    pub half_m: [f64; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct Body {
    pub pose: Pose,
    /// An immovable body when absent, otherwise explicit kilograms.
    pub mass_kg: Option<f64>,
    pub collider: Option<BoxProxy>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointKind {
    Fixed,
    Revolute { radians: Option<[f64; 2]> },
    Prismatic { metres: Option<[f64; 2]> },
}

#[derive(Clone, Copy, Debug)]
pub struct Joint {
    pub endpoints: [usize; 2],
    /// Local +Z is the authored joint axis, in each endpoint's local frame.
    pub frames: [Pose; 2],
    pub kind: JointKind,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub drive: Option<DriveSample>,
    /// Per authored joint; absent when the position motor is disconnected.
    pub position_drives: Vec<Option<PositionDriveSample>>,
    pub ticks: u32,
    pub bodies: Vec<Pose>,
    /// World-frame COM linear and angular velocity for each body in the same
    /// order as its pose (the pose describes the body's local origin).
    pub body_velocity: Vec<BodyVelocity>,
    pub joint_coordinate: Vec<f64>,
    pub active_contacts: usize,
    pub closed_loop: Option<LoopResidual>,
}

/// Per-moving-body geometry, motion and raw solver-normal impulse.
/// An active pair may be predictive; impulse is not a calibrated force.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloorContactObservation {
    pub body_index: usize,
    pub gap_m: f64,
    pub vertical_com_velocity_m_s: f64,
    pub horizontal_com_velocity_m_s: [f64; 2],
    pub active_pair: bool,
    pub solver_normal_impulse_n_s: f64,
    /// Sum of pointwise tangential magnitudes, not the net vector or force.
    pub solver_tangent_impulse_sum_n_s: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyVelocity {
    pub linear_com_m_s: [f64; 3],
    pub angular_rad_s: [f64; 3],
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveSample {
    pub current_a: f64,
    pub back_emf_v: f64,
    pub torque_nm: f64,
}

/// Ideal force-based position motor, not an electrical servo model.
/// Revolute units are rad, N·m/rad, N·m·s/rad, N·m.
/// Prismatic units are m, N/m, N·s/m, N.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionDrive {
    pub target: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub max_effort: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionDriveSample {
    pub command: PositionDrive,
    /// Magnitude of Rapier's most recent motor solver impulse, in N·s
    /// or N·m·s. This is not a measured force, current or motor rating.
    pub last_solver_impulse_abs: f64,
    /// Configured cap for the solver's final small step. Native assemblies
    /// use one CCD interval and no extra per-body solver iterations.
    pub solver_substep_impulse_cap: f64,
}

impl PositionDrive {
    pub fn target_range(kind: JointKind) -> Option<[f64; 2]> {
        let range = match kind {
            JointKind::Fixed => return None,
            JointKind::Revolute {
                radians: Some([lo, hi]),
            } => {
                // Rapier's angular target follows the shortest rotation;
                // do not promise a path through a wider limited arc.
                let pi = std::f64::consts::PI;
                if !bounded(lo, -pi, pi) || !bounded(hi, -pi, pi) || hi - lo > pi {
                    return None;
                }
                [lo, hi]
            }
            JointKind::Revolute { radians: None } => [-std::f64::consts::PI, std::f64::consts::PI],
            JointKind::Prismatic { metres } => metres.unwrap_or([-2.0, 2.0]),
        };
        (range[0].is_finite() && range[1].is_finite() && range[0] < range[1]).then_some(range)
    }

    pub fn defaults(kind: JointKind, current: f64) -> Option<Self> {
        let [lo, hi] = Self::target_range(kind)?;
        if !current.is_finite() {
            return None;
        }
        let (stiffness, damping, max_effort) = match kind {
            JointKind::Fixed => return None,
            JointKind::Revolute { .. } => (100.0, 5.0, 10.0),
            JointKind::Prismatic { .. } => (200.0, 20.0, 50.0),
        };
        Some(Self {
            target: current.clamp(lo, hi),
            stiffness,
            damping,
            max_effort,
        })
    }

    pub fn parameter_maxima(kind: JointKind) -> Option<[f64; 3]> {
        match kind {
            JointKind::Fixed => None,
            JointKind::Revolute { .. } => Some([1000.0, 200.0, 100.0]),
            JointKind::Prismatic { .. } => Some([10_000.0, 1000.0, 1000.0]),
        }
    }

    pub fn is_valid_for(self, kind: JointKind) -> bool {
        let Some([lo, hi]) = Self::target_range(kind) else {
            return false;
        };
        let Some([k, d, effort]) = Self::parameter_maxima(kind) else {
            return false;
        };
        bounded(self.target, lo, hi)
            && bounded(self.stiffness, 0.001, k)
            && bounded(self.damping, 0.001, d)
            && bounded(self.max_effort, 0.001, effort)
    }
}

fn position_axis(kind: JointKind) -> Option<JointAxis> {
    match kind {
        JointKind::Fixed => None,
        JointKind::Revolute { .. } => Some(JointAxis::AngX),
        JointKind::Prismatic { .. } => Some(JointAxis::LinX),
    }
}

struct Drive {
    joint: usize,
    volts: f64,
    sample: DriveSample,
}

#[derive(Clone)]
struct PreparedCollider {
    shape: SharedShape,
    local_pose: Isometry<f64>,
    zero_density: bool,
}

pub struct AssemblyWorld {
    // Immutable collision geometry plus authored rest configuration. No
    // previous positions, velocities, contacts, or motor state are cached.
    original_parts: Vec<Body>,
    original_links: Vec<Joint>,
    prepared: Vec<Option<PreparedCollider>>,
    pipeline: PhysicsPipeline,
    settings: IntegrationParameters,
    islands: IslandManager,
    broad: DefaultBroadPhase,
    narrow: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    joints: ImpulseJointSet,
    multibody: MultibodyJointSet,
    passive_articulated: bool,
    articulated_motor_profile: bool,
    articulated_floor_profile: bool,
    floor_collider: Option<ColliderHandle>,
    articulated_handles: Vec<(MultibodyJointHandle, bool)>,
    articulated_commands: Vec<Option<PositionDrive>>,
    ccd: CCDSolver,
    handles: Vec<RigidBodyHandle>,
    relations: Vec<JointRelation>,
    joint_handles: Vec<ImpulseJointHandle>,
    position_drives: Vec<Option<PositionDrive>>,
    four_bar: Option<FourBarGuard>,
    ticks: u32,
    faulted: bool,
    drive: Option<Drive>,
}

fn bounded(value: f64, lo: f64, hi: f64) -> bool {
    (lo..=hi).contains(&value)
}

fn isometry(pose: Pose) -> Result<Isometry<f64>, &'static str> {
    let [x, y, z, w] = pose.rotation_xyzw;
    let q = Quaternion::new(w, x, y, z);
    if pose.position_m.iter().any(|v| !bounded(*v, -20.0, 20.0))
        || !bounded(q.norm_squared(), 1.0 - 1.0e-6, 1.0 + 1.0e-6)
    {
        return Err("invalid pose or non-unit quaternion");
    }
    Ok(Isometry::from_parts(
        Translation3::from(Vector::from(pose.position_m)),
        UnitQuaternion::new_normalize(q),
    ))
}

fn coordinate(kind: JointKind, relative: Isometry<f64>) -> f64 {
    match kind {
        JointKind::Fixed => 0.0,
        JointKind::Prismatic { .. } => relative.translation.x,
        JointKind::Revolute { .. } => {
            let q = relative.rotation.quaternion();
            let pi = std::f64::consts::PI;
            (2.0 * q.i.atan2(q.w) + pi).rem_euclid(2.0 * pi) - pi
        }
    }
}

fn verify_joint(kind: JointKind, a: Isometry<f64>, b: Isometry<f64>) -> Result<(), &'static str> {
    let relative = a.inverse() * b;
    let position = relative.translation.vector;
    let orientation = relative.rotation;
    let (distance, angle, limit, bound) = match kind {
        JointKind::Fixed => (position.norm(), orientation.angle(), None, 0.0),
        JointKind::Revolute { radians } => (
            position.norm(),
            (orientation * vector![1.0, 0.0, 0.0]).angle(&vector![1.0, 0.0, 0.0]),
            radians,
            std::f64::consts::PI,
        ),
        JointKind::Prismatic { metres } => (
            position.y.hypot(position.z),
            orientation.angle(),
            metres,
            10.0,
        ),
    };
    if distance > FRAME_ERROR_M || angle > FRAME_ERROR_RAD {
        return Err("joint frames do not agree at the authored pose");
    }
    if let Some([lo, hi]) = limit {
        let start = coordinate(kind, relative);
        if !bounded(lo, -bound, bound)
            || !bounded(hi, -bound, bound)
            || lo >= hi
            || !bounded(start, lo - 1.0e-6, hi + 1.0e-6)
        {
            return Err("invalid joint limits or authored pose outside the limits");
        }
    }
    Ok(())
}

/// Follow a cycle from the single ground. Reject everything except a single
/// isolated 4R ring, including self joints, double edges and additional bodies.
fn four_bar_ring(parts: &[Body], links: &[Joint]) -> Option<[usize; 4]> {
    if parts.len() != 4
        || links.len() != 4
        || !links
            .iter()
            .all(|j| matches!(j.kind, JointKind::Revolute { radians: None }))
    {
        return None;
    }
    let mut grounds = parts
        .iter()
        .enumerate()
        .filter(|(_, b)| b.mass_kg.is_none());
    let (ground, _) = grounds.next()?;
    if grounds.next().is_some() {
        return None;
    }
    let mut ring = [0; 4];
    let mut seen_joints = [false; 4];
    let mut seen_bodies = [false; 4];
    seen_bodies[ground] = true;
    let mut body = ground;
    for (slot, joint) in ring.iter_mut().enumerate() {
        let (i, next) = links.iter().enumerate().find_map(|(i, link)| {
            let [a, b] = link.endpoints;
            if seen_joints[i] || a == b || a >= 4 || b >= 4 {
                None
            } else if a == body {
                Some((i, b))
            } else if b == body {
                Some((i, a))
            } else {
                None
            }
        })?;
        if (slot == 3 && next != ground) || (slot < 3 && seen_bodies[next]) {
            return None;
        }
        *joint = i;
        seen_joints[i] = true;
        seen_bodies[next] = true;
        body = next;
    }
    Some(ring)
}

impl FourBarGuard {
    fn new(ring: [usize; 4], frames: &[[Isometry<f64>; 2]]) -> Result<Self, String> {
        let first = frames[ring[0]][0];
        let mut guard = Self {
            ring,
            origin: first.translation.vector,
            normal: first.rotation * Vector::x(),
            branch: [0.0; 2],
        };
        let (residual, axis_drift, pivots) = guard.measure(|i| frames[i]);
        if residual.anchor_gap_m > FRAME_ERROR_M
            || residual.off_plane_m > FRAME_ERROR_M
            || axis_drift > FRAME_ERROR_RAD
        {
            return Err(
                "planar four-bar requires coplanar pivot origins and parallel hinge axes".into(),
            );
        }
        for (i, p) in pivots.iter().enumerate() {
            if pivots[i + 1..]
                .iter()
                .any(|q| (p - q).norm() < LOOP_MIN_PIVOT_SPACING_M)
            {
                return Err("planar four-bar needs distinct pivots at least 20 mm apart".into());
            }
        }
        let branches = guard.branch_sines(pivots);
        if branches
            .iter()
            .any(|x| !x.is_finite() || x.abs() < LOOP_TOGGLE_SINE)
        {
            return Err("planar four-bar starts too close to a toggle".into());
        }
        guard.branch = branches.map(f64::signum);
        Ok(guard)
    }

    fn branch_sines(&self, p: [Vector<f64>; 4]) -> [f64; 2] {
        let a = (p[1] - p[0]).normalize();
        let b = (p[2] - p[1]).normalize();
        let c = (p[3] - p[2]).normalize();
        [a.cross(&b).dot(&self.normal), b.cross(&c).dot(&self.normal)]
    }

    fn measure(
        &self,
        frames: impl Fn(usize) -> [Isometry<f64>; 2],
    ) -> (LoopResidual, f64, [Vector<f64>; 4]) {
        let (mut gap, mut plane, mut axes) = (0.0_f64, 0.0_f64, 0.0_f64);
        let pivots = self.ring.map(|i| {
            let [a, b] = frames(i);
            gap = gap.max((a.translation.vector - b.translation.vector).norm());
            for frame in [a, b] {
                plane = plane.max(
                    (frame.translation.vector - self.origin)
                        .dot(&self.normal)
                        .abs(),
                );
                axes = axes.max((frame.rotation * Vector::x()).cross(&self.normal).norm());
            }
            (a.translation.vector + b.translation.vector) * 0.5
        });
        (
            LoopResidual {
                anchor_gap_m: gap,
                off_plane_m: plane,
            },
            axes,
            pivots,
        )
    }
}

/// Partition a verified, indexed mesh into closed vertex-connected islands.
/// Each island becomes a convex hull, not arbitrary concave decomposition.
/// Reject overlapping bounds to avoid double-counted mass between islands.
fn moving_island_compound(
    points: &[Point<f64>],
    faces: &[[u32; 3]],
) -> Result<ColliderBuilder, String> {
    use std::collections::BTreeMap;
    let mut parents: Vec<_> = (0..points.len()).collect();
    let root = |p: &[usize], mut i: usize| {
        while p[i] != i {
            i = p[i];
        }
        i
    };
    let mut edges = BTreeMap::new();
    let mut used = vec![false; points.len()];
    for [a, b, c] in faces.iter().map(|f| f.map(|i| i as usize)) {
        for i in [a, b, c] {
            used[i] = true;
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let edge = (u.min(v), u.max(v));
            *edges.entry(edge).or_insert(0u32) += 1;
            let (ru, rv) = (root(&parents, u), root(&parents, v));
            if ru != rv {
                parents[rv] = ru;
            }
        }
    }
    if used.iter().any(|v| !v) || edges.values().any(|count| *count != 2) {
        return Err("moving islands require closed indexed surfaces with every edge used twice and no unused vertices".into());
    }
    let mut groups = BTreeMap::<usize, Vec<Point<f64>>>::new();
    for (i, point) in points.iter().enumerate() {
        groups.entry(root(&parents, i)).or_default().push(*point);
    }
    if groups.len() > MAX_COMPOUND_ISLANDS {
        return Err(format!(
            "at most {MAX_COMPOUND_ISLANDS} moving mesh islands are supported"
        ));
    }
    let mut shapes = Vec::new();
    let mut bounds: Vec<Aabb> = Vec::new();
    for group in groups.values() {
        let shape = SharedShape::convex_hull(group).ok_or("moving island has no 3D hull")?;
        if !bounded(shape.mass_properties(1.0).mass(), 1e-12, 8000.0) {
            return Err("moving island has invalid volume".into());
        }
        let aabb = shape.compute_local_aabb();
        if bounds.iter().any(|other| {
            (0..3).all(|i| aabb.maxs[i].min(other.maxs[i]) - aabb.mins[i].max(other.mins[i]) > 1e-8)
        }) {
            return Err("moving island bounds overlap; compound mass would not be reliable".into());
        }
        bounds.push(aabb);
        shapes.push((Isometry::identity(), shape));
    }
    if shapes.len() == 1 {
        Ok(ColliderBuilder::new(shapes.pop().unwrap().1))
    } else {
        Ok(ColliderBuilder::compound(shapes))
    }
}

/// Experimental bounded approximate decomposition of a closed oriented mesh.
/// Reject invalid or grossly different mass volume rather than silently
/// accepting an incomplete decomposition.
fn decomposed_mesh(points: &[Point<f64>], faces: &[[u32; 3]]) -> Result<ColliderBuilder, String> {
    use rapier3d_f64::parry::transformation::vhacd::{VHACD, VHACDParameters};
    use std::collections::BTreeMap;
    if points.len() > 1024 || faces.len() > 2048 {
        return Err("experimental decomposition is limited to 1024 vertices and 2048 triangles per moving body".into());
    }
    let mut edges = BTreeMap::<(usize, usize), (u32, i32)>::new();
    let mut used = vec![false; points.len()];
    let mut signed_volume = 0.0;
    let origin = points[0];
    for [a, b, c] in faces.iter().map(|f| f.map(|i| i as usize)) {
        for i in [a, b, c] {
            used[i] = true;
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let entry = edges.entry((u.min(v), u.max(v))).or_default();
            entry.0 += 1;
            entry.1 += if u < v { 1 } else { -1 };
        }
        signed_volume +=
            (points[a] - origin).dot(&(points[b] - origin).cross(&(points[c] - origin))) / 6.0;
    }
    let volume = signed_volume.abs();
    if used.iter().any(|v| !v)
        || edges.values().any(|v| *v != (2, 0))
        || !bounded(volume, 1e-12, 8000.0)
    {
        return Err(
            "decomposition requires a closed consistently wound mesh with nonzero enclosed volume"
                .into(),
        );
    }
    // A mesh already convex by enclosed volume needs no voxel processing.
    if let Some(hull) = SharedShape::convex_hull(points) {
        let ratio = hull.mass_properties(1.0).mass() / volume;
        if bounded(ratio, 0.9999, 1.0001) {
            return Ok(ColliderBuilder::new(hull));
        }
    }
    let mut indices = faces.to_vec();
    if signed_volume < 0.0 {
        for f in &mut indices {
            f.swap(1, 2);
        }
    }
    let mut min = points[0];
    let mut max = points[0];
    for point in points {
        for axis in 0..3 {
            min[axis] = min[axis].min(point[axis]);
            max[axis] = max[axis].max(point[axis]);
        }
    }
    let span = max - min;
    if span.min() < span.max() / 32.0 {
        return Err("mesh is too thin for the bounded decomposition resolution".into());
    }
    let params = VHACDParameters {
        resolution: 32,
        max_convex_hulls: 16,
        concavity: 0.01,
        ..Default::default()
    };
    let parts = std::panic::catch_unwind(|| {
        let result = VHACD::decompose(&params, points, &indices, true);
        result.compute_exact_convex_hulls(points, &indices)
    })
    .map_err(|_| "convex decomposition could not process this geometry")?;
    if parts.is_empty() || parts.len() > 16 {
        return Err("decomposition exceeded the available convex piece budget".into());
    }
    let mut shapes = Vec::new();
    let mut recovered = 0.0;
    for (vertices, triangles) in parts {
        if vertices.is_empty()
            || vertices.len() > 4096
            || triangles.len() > 8192
            || triangles.is_empty()
            || triangles
                .iter()
                .any(|face| face.iter().any(|i| *i as usize >= vertices.len()))
            || vertices.iter().any(|p| {
                (0..3)
                    .any(|i| !bounded(p[i], min[i] - span.max() / 32.0, max[i] + span.max() / 32.0))
            })
        {
            return Err("decomposed geometry exceeded its finite bounds or piece budget".into());
        }
        let shape = SharedShape::convex_mesh(vertices, &triangles)
            .ok_or("decomposition returned a degenerate convex piece")?;
        let part_volume = shape.mass_properties(1.0).mass();
        if !bounded(part_volume, 1e-12, 8000.0) {
            return Err("decomposition returned invalid piece volume".into());
        }
        recovered += part_volume;
        shapes.push((Isometry::identity(), shape));
    }
    if !bounded(recovered / volume, 0.75, 1.25) {
        return Err(format!(
            "decomposed volume differs excessively from source ({:.1}%)",
            100.0 * recovered / volume
        ));
    }
    Ok(if shapes.len() == 1 {
        ColliderBuilder::new(shapes.pop().unwrap().1)
    } else {
        ColliderBuilder::compound(shapes)
    })
}

/// Clip a projected triangle to an elementary rectangle. Coordinates are
/// relative to the rectangle to avoid cancellation for offset CAD geometry.
fn clipped_area(triangle: [[f64; 2]; 3], lo: [f64; 2], hi: [f64; 2]) -> f64 {
    let mut polygon: Vec<_> = triangle
        .iter()
        .map(|p| [p[0] - lo[0], p[1] - lo[1]])
        .collect();
    let size = [hi[0] - lo[0], hi[1] - lo[1]];
    for (axis, bound, upper) in [
        (0, 0.0, false),
        (0, size[0], true),
        (1, 0.0, false),
        (1, size[1], true),
    ] {
        if polygon.is_empty() {
            return 0.0;
        }
        let mut next = Vec::new();
        let inside = |p: [f64; 2]| {
            if upper {
                p[axis] <= bound
            } else {
                p[axis] >= bound
            }
        };
        let mut a = *polygon.last().unwrap();
        for &b in &polygon {
            if inside(a) != inside(b) {
                let t = (bound - a[axis]) / (b[axis] - a[axis]);
                let mut point = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                point[axis] = bound;
                next.push(point);
            }
            if inside(b) {
                next.push(b);
            }
            a = b;
        }
        polygon = next;
    }
    if polygon.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        area += a[0] * b[1] - a[1] * b[0];
    }
    area.abs() * 0.5
}

// Separating-axis test for positive-area overlap of coplanar triangles.
// Shared edges and vertices are permitted; overlapping face interiors are not.
fn triangles_overlap(a: [[f64; 2]; 3], b: [[f64; 2]; 3]) -> bool {
    for triangle in [a, b] {
        for i in 0..3 {
            let p = triangle[i];
            let q = triangle[(i + 1) % 3];
            let normal = [q[1] - p[1], p[0] - q[0]];
            let project = |t: [[f64; 2]; 3]| {
                t.iter()
                    .map(|v| (v[0] - p[0]) * normal[0] + (v[1] - p[1]) * normal[1])
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                        (lo.min(v), hi.max(v))
                    })
            };
            let (al, ah) = project(a);
            let (bl, bh) = project(b);
            let tolerance = ((ah - al).max(bh - bl)) * 1e-10;
            if ah.min(bh) - al.max(bl) <= tolerance {
                return false;
            }
        }
    }
    true
}

/// Exact coordinate-cell subdivision for a restricted orthogonal mesh.
/// Verify full rectangular boundary coverage in all axes before making
/// non-overlapping boxes. No voxel approximation, snapping, or hull fallback.
fn orthogonal_cells(points: &[Point<f64>], faces: &[[u32; 3]]) -> Result<ColliderBuilder, String> {
    use std::collections::BTreeMap;
    if faces.len() > 2048 {
        return Err("orthogonal mode supports at most 2048 moving triangles per body".into());
    }
    let mut edges = BTreeMap::<(usize, usize), (u32, i32)>::new();
    let mut used = vec![false; points.len()];
    let mut volume = 0.0;
    let origin = points[0];
    for [a, b, c] in faces.iter().map(|f| f.map(|i| i as usize)) {
        for i in [a, b, c] {
            used[i] = true;
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let e = edges.entry((u.min(v), u.max(v))).or_default();
            e.0 += 1;
            e.1 += if u < v { 1 } else { -1 };
        }
        volume +=
            (points[a] - origin).dot(&(points[b] - origin).cross(&(points[c] - origin))) / 6.0;
    }
    if used.iter().any(|v| !v)
        || edges.values().any(|v| *v != (2, 0))
        || !bounded(volume.abs(), 1e-12, 8000.0)
    {
        return Err("orthogonal cells require a closed, consistently wound solid".into());
    }
    let normalize = |x: f64| if x == 0.0 { 0.0 } else { x };
    let axes: [Vec<f64>; 3] = std::array::from_fn(|axis| {
        let mut values: Vec<_> = points.iter().map(|p| normalize(p[axis])).collect();
        values.sort_by(f64::total_cmp);
        values.dedup();
        values
    });
    if axes.iter().any(|a| a.len() < 2 || a.len() > 17) {
        return Err("orthogonal grid needs 2–17 coordinate planes per axis".into());
    }
    let n = axes.each_ref().map(|a| a.len() - 1);
    if n.iter().product::<usize>() > 512 {
        return Err("orthogonal grid exceeds 512 cells".into());
    }
    // Map (axis, plane, interval-u, interval-v) -> (unsigned,signed area).
    let mut coverage = BTreeMap::<(usize, usize, usize, usize), (f64, f64)>::new();
    let mut plane_triangles = BTreeMap::<(usize, usize), Vec<[[f64; 2]; 3]>>::new();
    for [a, b, c] in faces.iter().map(|f| f.map(|i| i as usize)) {
        let ps = [points[a], points[b], points[c]];
        let axis = (0..3)
            .find(|&axis| ps[0][axis] == ps[1][axis] && ps[0][axis] == ps[2][axis])
            .ok_or("non-axis-aligned triangle: use another collision mode")?;
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let plane = axes[axis]
            .binary_search_by(|x| x.total_cmp(&normalize(ps[0][axis])))
            .map_err(|_| "missing coordinate plane")?;
        let normal = (ps[1] - ps[0]).cross(&(ps[2] - ps[0]));
        let sign = normal[axis].signum() * volume.signum();
        let triangle = ps.map(|p| [p[u], p[v]]);
        let previous = plane_triangles.entry((axis, plane)).or_default();
        if previous
            .iter()
            .any(|other| triangles_overlap(*other, triangle))
        {
            return Err("overlapping coplanar triangle interiors in orthogonal mesh".into());
        }
        previous.push(triangle);
        for i in 0..n[u] {
            for j in 0..n[v] {
                let lo = [axes[u][i], axes[v][j]];
                let hi = [axes[u][i + 1], axes[v][j + 1]];
                let area = clipped_area(triangle, lo, hi);
                if area > 0.0 {
                    let e = coverage.entry((axis, plane, i, j)).or_default();
                    e.0 += area;
                    e.1 += area * sign;
                }
            }
        }
    }
    let mut boundaries = BTreeMap::new();
    for ((axis, plane, i, j), (unsigned, signed)) in coverage {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let area = (axes[u][i + 1] - axes[u][i]) * (axes[v][j + 1] - axes[v][j]);
        if unsigned <= area * 1e-9 {
            continue;
        }
        if (unsigned - area).abs() > area * 1e-7 || (signed.abs() - area).abs() > area * 1e-7 {
            return Err("orthogonal boundary has partial or overlapping cell coverage".into());
        }
        boundaries.insert((axis, plane, i, j), if signed > 0.0 { 1i8 } else { -1i8 });
    }
    let index = |i: usize, j: usize, k: usize| (i * n[1] + j) * n[2] + k;
    let mut occupied = vec![false; n.iter().product()];
    for j in 0..n[1] {
        for k in 0..n[2] {
            let mut inside = false;
            for i in 0..=n[0] {
                match *boundaries.get(&(0, i, j, k)).unwrap_or(&0) {
                    -1 if !inside => inside = true,
                    1 if inside => inside = false,
                    0 => {}
                    _ => return Err("inconsistent orthogonal solid winding".into()),
                }
                if i < n[0] {
                    occupied[index(i, j, k)] = inside;
                }
            }
            if inside {
                return Err("unclosed orthogonal cell column".into());
            }
        }
    }
    // Every face in the original surface must exactly match the reconstructed
    // occupancy boundary, including the two other axes.
    for axis in 0..3 {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        for plane in 0..=n[axis] {
            for i in 0..n[u] {
                for j in 0..n[v] {
                    let cell = |a: usize| {
                        let mut p = [0; 3];
                        p[axis] = a;
                        p[u] = i;
                        p[v] = j;
                        occupied[index(p[0], p[1], p[2])]
                    };
                    let left = plane > 0 && cell(plane - 1);
                    let right = plane < n[axis] && cell(plane);
                    let expected = if left && !right {
                        1
                    } else if !left && right {
                        -1
                    } else {
                        0
                    };
                    if *boundaries.get(&(axis, plane, i, j)).unwrap_or(&0) != expected {
                        return Err("orthogonal cell topology does not match all CAD faces".into());
                    }
                }
            }
        }
    }
    let mut shapes = Vec::new();
    let mut cell_volume = 0.0;
    for j in 0..n[1] {
        for k in 0..n[2] {
            let mut i = 0;
            while i < n[0] {
                if !occupied[index(i, j, k)] {
                    i += 1;
                    continue;
                }
                let start = i;
                while i < n[0] && occupied[index(i, j, k)] {
                    i += 1;
                }
                let lo = [axes[0][start], axes[1][j], axes[2][k]];
                let hi = [axes[0][i], axes[1][j + 1], axes[2][k + 1]];
                let half: [f64; 3] = std::array::from_fn(|a| (hi[a] - lo[a]) / 2.0);
                let center: [f64; 3] = std::array::from_fn(|a| (lo[a] + hi[a]) / 2.0);
                if half.iter().any(|x| *x < 1e-6) {
                    return Err("orthogonal cell has sub-micrometre half thickness".into());
                }
                cell_volume += 8.0 * half.iter().product::<f64>();
                shapes.push((
                    Isometry::translation(center[0], center[1], center[2]),
                    SharedShape::cuboid(half[0], half[1], half[2]),
                ));
            }
        }
    }
    if shapes.is_empty() || shapes.len() > 128 || (cell_volume / volume.abs() - 1.0).abs() > 1e-7 {
        return Err("orthogonal cells exceed 128 pieces or disagree with source volume".into());
    }
    Ok(ColliderBuilder::compound(shapes))
}

impl AssemblyWorld {
    pub fn new(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
    ) -> Result<Self, String> {
        Self::new_with_hulls(parts, links, floor, friction, &[])
    }

    /// Explicit alternative to box collision: one full convex hull per meshed
    /// body. Empty table preserves the original boxes; a nonempty table must
    /// match all bodies. No sampled mesh or silent per-body fallback.
    pub fn new_with_hulls(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
        hulls: &[Option<&[[f32; 3]]>],
    ) -> Result<Self, String> {
        Self::new_with_fixed_meshes(parts, links, floor, friction, hulls, &[])
    }

    /// Grounded meshes use their complete triangle surfaces. Moving bodies
    /// still use full convex hulls. Neither mode substitutes boxes on failure.
    pub fn new_with_fixed_meshes(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
        hulls: &[Option<&[[f32; 3]]>],
        fixed_faces: &[Option<&[[u32; 3]]>],
    ) -> Result<Self, String> {
        Self::new_with_mesh_geometry(
            parts,
            links,
            floor,
            friction,
            hulls,
            fixed_faces,
            false,
            false,
            false,
            None,
        )
    }

    pub fn new_with_moving_compounds(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
        hulls: &[Option<&[[f32; 3]]>],
        faces: &[Option<&[[u32; 3]]>],
    ) -> Result<Self, String> {
        Self::new_with_mesh_geometry(
            parts, links, floor, friction, hulls, faces, true, false, false, None,
        )
    }

    pub fn new_with_decomposition(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
        hulls: &[Option<&[[f32; 3]]>],
        faces: &[Option<&[[u32; 3]]>],
    ) -> Result<Self, String> {
        Self::new_with_mesh_geometry(
            parts, links, floor, friction, hulls, faces, true, true, false, None,
        )
    }

    pub fn new_with_orthogonal_cells(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
        hulls: &[Option<&[[f32; 3]]>],
        faces: &[Option<&[[u32; 3]]>],
    ) -> Result<Self, String> {
        Self::new_with_mesh_geometry(
            parts, links, floor, friction, hulls, faces, true, false, true, None,
        )
    }

    /// Start a fresh episode with validated geometry from this world.
    /// Callers may change masses/friction/floor only; authored joint frames,
    /// placements, grounding and shape mode cannot change.
    pub fn restart(
        &self,
        masses: &[Option<f64>],
        floor: bool,
        friction: f64,
    ) -> Result<Self, String> {
        if self.passive_articulated {
            return Err("restart passive articulated mode from the original saved snapshot".into());
        }
        if masses.len() != self.original_parts.len() {
            return Err("restart mass table does not match the assembly".into());
        }
        let mut parts = self.original_parts.clone();
        for (i, (body, mass)) in parts.iter_mut().zip(masses).enumerate() {
            if body.mass_kg.is_some() != mass.is_some() {
                return Err(format!("body {} grounding cannot change on restart", i + 1));
            }
            body.mass_kg = *mass;
        }
        Self::new_with_mesh_geometry(
            &parts,
            &self.original_links,
            floor,
            friction,
            &[],
            &[],
            false,
            false,
            false,
            Some(&self.prepared),
        )
    }

    fn new_with_mesh_geometry(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
        hulls: &[Option<&[[f32; 3]]>],
        fixed_faces: &[Option<&[[u32; 3]]>],
        moving_compounds: bool,
        approximate_decomposition: bool,
        orthogonal: bool,
        reuse: Option<&[Option<PreparedCollider>]>,
    ) -> Result<Self, String> {
        if orthogonal && parts.iter().filter(|b| b.mass_kg.is_some()).count() > 8 {
            return Err("orthogonal cells support at most eight moving bodies".into());
        }
        if approximate_decomposition && parts.iter().filter(|b| b.mass_kg.is_some()).count() > 4 {
            return Err("experimental decomposition supports at most four moving bodies".into());
        }
        let mesh_mode = !fixed_faces.is_empty();
        if moving_compounds && !mesh_mode {
            return Err("Compound mode requires complete mesh tables.".into());
        }
        if mesh_mode
            && (fixed_faces.len() != parts.len()
                || hulls.len() != parts.len()
                || (!moving_compounds
                    && !parts
                        .iter()
                        .any(|b| b.mass_kg.is_none() && b.collider.is_some())))
        {
            return Err(
                "Fixed mesh mode requires a complete body table and a meshed grounded body.".into(),
            );
        }
        if !hulls.is_empty() && hulls.len() != parts.len() {
            return Err("Hull table does not match assembly body ordering.".into());
        }
        if parts.is_empty()
            || parts.len() > MAX_BODIES
            || links.len() > MAX_JOINTS
            || !bounded(friction, 0.0, 2.0)
            || !parts.iter().any(|b| b.mass_kg.is_some())
        {
            return Err("expected a bounded assembly with at least one moving body".into());
        }
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let mut handles = Vec::with_capacity(parts.len());
        let mut prepared = Vec::with_capacity(parts.len());
        let floor_collider = if floor {
            Some(
                colliders.insert(
                    ColliderBuilder::cuboid(50.0, 50.0, 0.1)
                        .translation(vector![0.0, 0.0, -0.1])
                        .friction(friction)
                        .build(),
                ),
            )
        } else {
            None
        };
        for (i, body) in parts.iter().enumerate() {
            let faces = fixed_faces.get(i).copied().flatten();
            if mesh_mode
                && (faces.is_some()
                    != ((moving_compounds || body.mass_kg.is_none()) && body.collider.is_some()))
            {
                return Err(format!(
                    "body {} fixed triangle table does not match grounded mesh identity",
                    i + 1
                ));
            }
            let pose = isometry(body.pose).map_err(|e| format!("body {}: {e}", i + 1))?;
            let builder = if let Some(mass) = body.mass_kg {
                if body.collider.is_none() || !bounded(mass, 0.025, 250.0) {
                    return Err(format!(
                        "body {} requires a collider and mass in 0.025–250 kg",
                        i + 1
                    ));
                }
                RigidBodyBuilder::dynamic()
                    .ccd_enabled(true)
                    .can_sleep(false)
            } else {
                RigidBodyBuilder::fixed()
            };
            let handle = bodies.insert(builder.position(pose).build());
            if let Some(box_) = body.collider {
                if !box_.center_m.iter().all(|v| bounded(*v, -10.0, 10.0))
                    || !box_.half_m.iter().all(|v| bounded(*v, 0.0005, 10.0))
                {
                    return Err(format!("body {} has invalid collision dimensions", i + 1));
                }
                let builder = if let Some(cached) = reuse {
                    let spec = cached[i]
                        .as_ref()
                        .ok_or("missing prepared collision shape")?;
                    ColliderBuilder::new(spec.shape.clone()).position(spec.local_pose)
                } else if hulls.is_empty() {
                    let [x, y, z] = box_.half_m;
                    ColliderBuilder::cuboid(x, y, z).translation(Vector::from(box_.center_m))
                } else {
                    let points = hulls[i]
                        .ok_or_else(|| format!("body {} is missing full hull points", i + 1))?;
                    if !(4..=MAX_HULL_POINTS).contains(&points.len())
                        || points.iter().any(|p| {
                            p.iter().enumerate().any(|(axis, x)| {
                                !bounded(
                                    f64::from(*x),
                                    box_.center_m[axis] - box_.half_m[axis] - 1e-8,
                                    box_.center_m[axis] + box_.half_m[axis] + 1e-8,
                                )
                            })
                        })
                    {
                        return Err(format!(
                            "body {} has invalid or excessive hull points",
                            i + 1
                        ));
                    }
                    let points: Vec<_> = points
                        .iter()
                        .map(|p| Point::from(p.map(f64::from)))
                        .collect();
                    if let Some(faces) = faces {
                        if faces.is_empty()
                            || faces.len() > MAX_FIXED_TRIANGLES
                            || faces.iter().any(|face| {
                                let [a, b, c] = face.map(|j| j as usize);
                                a >= points.len()
                                    || b >= points.len()
                                    || c >= points.len()
                                    || (points[b] - points[a])
                                        .cross(&(points[c] - points[a]))
                                        .norm_squared()
                                        < 1e-24
                            })
                        {
                            return Err(format!(
                                "body {} has invalid, degenerate or excessive fixed triangles",
                                i + 1
                            ));
                        }
                        if moving_compounds && body.mass_kg.is_some() {
                            if orthogonal {
                                orthogonal_cells(&points, faces)
                            } else if approximate_decomposition {
                                decomposed_mesh(&points, faces)
                            } else {
                                moving_island_compound(&points, faces)
                            }
                            .map_err(|e| format!("body {}: {e}", i + 1))?
                        } else {
                            // Grounded surface triangles are not filled.
                            ColliderBuilder::trimesh(points, faces.to_vec())
                                .map_err(|e| format!("body {} fixed mesh: {e}", i + 1))?
                        }
                    } else {
                        let hull = ColliderBuilder::convex_hull(&points).ok_or_else(|| {
                            format!("body {} lacks a nondegenerate 3D convex hull", i + 1)
                        })?;
                        let volume = hull.shape.mass_properties(1.0).mass();
                        if !bounded(volume, 1.0e-12, 8000.0) {
                            return Err(format!(
                                "body {} has a zero, tiny or invalid convex hull volume",
                                i + 1
                            ));
                        }
                        hull
                    }
                };
                let zero_density = reuse
                    .map_or(faces.is_some() && body.mass_kg.is_none(), |cached| {
                        cached[i].as_ref().unwrap().zero_density
                    });
                prepared.push(Some(PreparedCollider {
                    shape: builder.shape.clone(),
                    local_pose: builder.position,
                    zero_density,
                }));
                let builder = builder.friction(friction);
                let c = if zero_density {
                    builder.density(0.0).build()
                } else {
                    builder.mass(body.mass_kg.unwrap_or(1.0)).build()
                };
                let aabb = c.shape().compute_aabb(&(pose * c.position()));
                if floor && body.mass_kg.is_some() && aabb.mins.z < -FRAME_ERROR_M {
                    return Err(format!(
                        "moving body {} starts below the simulation floor",
                        i + 1
                    ));
                }
                colliders.insert_with_parent(c, handle, &mut bodies);
            } else if hulls.get(i).is_some_and(Option::is_some) {
                return Err(format!(
                    "body {} has hull points without collision bounds",
                    i + 1
                ));
            }
            if body.collider.is_none() {
                prepared.push(None);
            }
            handles.push(handle);
        }
        let mut joints = ImpulseJointSet::new();
        let mut relations = Vec::with_capacity(links.len());
        let mut joint_handles = Vec::with_capacity(links.len());
        let candidate = four_bar_ring(parts, links);
        let mut authored_frames = Vec::with_capacity(links.len());
        let mut components: Vec<_> = (0..parts.len()).collect();
        let root = |ids: &[usize], mut i: usize| -> usize {
            while ids[i] != i {
                i = ids[i];
            }
            i
        };
        let basis = Isometry::from_parts(
            Translation3::identity(),
            UnitQuaternion::from_axis_angle(&Vector::y_axis(), -std::f64::consts::FRAC_PI_2),
        );
        for (i, spec) in links.iter().enumerate() {
            let fail = |e| format!("joint {}: {e}", i + 1);
            let [a, b] = spec.endpoints;
            if a >= parts.len() || b >= parts.len() {
                return Err(fail("invalid endpoint"));
            }
            if parts[a].mass_kg.is_none() && parts[b].mass_kg.is_none() {
                return Err(fail("two grounded endpoints would make the joint inactive"));
            }
            let (ra, rb) = (root(&components, a), root(&components, b));
            if ra == rb && candidate.is_none() {
                return Err(fail(
                    "closed loops are limited to one planar four-bar; repeated constraints are not supported",
                ));
            }
            components[rb] = ra;
            let rf = [
                isometry(spec.frames[0]).map_err(fail)? * basis,
                isometry(spec.frames[1]).map_err(fail)? * basis,
            ];
            let world_frames = [
                *bodies[handles[a]].position() * rf[0],
                *bodies[handles[b]].position() * rf[1],
            ];
            verify_joint(spec.kind, world_frames[0], world_frames[1]).map_err(fail)?;
            authored_frames.push(world_frames);
            let mask = match spec.kind {
                JointKind::Fixed => JointAxesMask::LOCKED_FIXED_AXES,
                JointKind::Revolute { .. } => JointAxesMask::LOCKED_REVOLUTE_AXES,
                JointKind::Prismatic { .. } => JointAxesMask::LOCKED_PRISMATIC_AXES,
            };
            let mut builder = GenericJointBuilder::new(mask)
                .local_frame1(rf[0])
                .local_frame2(rf[1])
                .contacts_enabled(false);
            match spec.kind {
                JointKind::Revolute {
                    radians: Some(limits),
                } => {
                    builder = builder.limits(JointAxis::AngX, limits);
                }
                JointKind::Prismatic {
                    metres: Some(limits),
                } => {
                    builder = builder.limits(JointAxis::LinX, limits);
                }
                _ => {}
            }
            joint_handles.push(joints.insert(handles[a], handles[b], builder, true));
            relations.push((spec.endpoints, rf, spec.kind));
        }
        let four_bar = candidate
            .map(|ring| FourBarGuard::new(ring, &authored_frames))
            .transpose()?;
        let mut settings = IntegrationParameters {
            dt: STEP_S,
            ..Default::default()
        };
        if four_bar.is_some() {
            settings.num_solver_iterations = std::num::NonZeroUsize::new(16).expect("nonzero");
        }
        Ok(Self {
            original_parts: parts.to_vec(),
            original_links: links.to_vec(),
            prepared,
            pipeline: PhysicsPipeline::new(),
            settings,
            islands: IslandManager::new(),
            broad: DefaultBroadPhase::new(),
            narrow: NarrowPhase::new(),
            bodies,
            colliders,
            joints,
            multibody: MultibodyJointSet::new(),
            passive_articulated: false,
            articulated_motor_profile: false,
            articulated_floor_profile: false,
            floor_collider,
            articulated_handles: Vec::new(),
            articulated_commands: vec![None; links.len()],
            ccd: CCDSolver::new(),
            handles,
            relations,
            joint_handles,
            position_drives: vec![None; links.len()],
            four_bar,
            ticks: 0,
            faulted: false,
            drive: None,
        })
    }

    /// Switch a fresh, exactly aligned, singly grounded open tree to reduced
    /// coordinates. Initial poses are preserved, authored endpoint ordering
    /// is retained for telemetry. This first profile is passive only; contacts,
    /// motors and floating/closed-loop assemblies are not qualified.
    pub fn enable_passive_articulated_tree(&mut self) -> Result<(), String> {
        self.enable_articulated_tree(false)
    }

    /// Separate passive floor-only contact profile. The authored joint
    /// contact filters stay intact; any active non-floor pair stops the run.
    pub fn enable_articulated_floor_tree(&mut self) -> Result<(), String> {
        self.enable_articulated_tree(true)?;
        self.articulated_floor_profile = true;
        Ok(())
    }

    fn enable_articulated_tree(&mut self, floor: bool) -> Result<(), String> {
        let n = self.handles.len();
        if self.passive_articulated
            || self.ticks != 0
            || self.faulted
            || self.drive.is_some()
            || self.position_drives.iter().any(Option::is_some)
            || self.four_bar.is_some()
            || n < 2
            || self.relations.len() != n - 1
            || self.floor_collider.is_some() != floor
            || self.colliders.iter().any(|(h, c)| {
                (c.parent().is_none() && Some(h) != self.floor_collider)
                    || c.shape().as_cuboid().is_none()
            })
            || self.handles.iter().any(|&h| {
                let body = &self.bodies[h];
                body.linvel().norm_squared() != 0.0 || body.angvel().norm_squared() != 0.0
            })
        {
            return Err("articulated mode requires a fresh box-proxy open tree with the requested floor setting and no commands".into());
        }
        let roots: Vec<_> = self
            .original_parts
            .iter()
            .enumerate()
            .filter_map(|(i, b)| b.mass_kg.is_none().then_some(i))
            .collect();
        if roots.len() != 1 {
            return Err("passive articulated mode needs exactly one grounded root".into());
        }
        for i in 0..self.relations.len() {
            let [a, b] = self.world_frames(i);
            let relative = a.inverse() * b;
            if relative.translation.vector.norm() > 1e-9 || relative.rotation.angle() > 1e-9 {
                return Err(
                    "passive articulated mode needs exactly coincident authored frames".into(),
                );
            }
        }
        let mut tree = MultibodyJointSet::new();
        let mut handles = vec![None; self.relations.len()];
        let mut seen = vec![false; n];
        let mut used = vec![false; self.relations.len()];
        let mut queue = std::collections::VecDeque::from([roots[0]]);
        seen[roots[0]] = true;
        while let Some(parent) = queue.pop_front() {
            for (i, ([a, b], _, _)) in self.relations.iter().enumerate() {
                if used[i] {
                    continue;
                }
                let (child, reverse) = if *a == parent {
                    (*b, false)
                } else if *b == parent {
                    (*a, true)
                } else {
                    continue;
                };
                if seen[child] {
                    return Err("passive articulated mode does not support closed loops".into());
                }
                let mut joint = self
                    .joints
                    .get(self.joint_handles[i])
                    .ok_or("missing authored joint")?
                    .data;
                if reverse {
                    joint.flip();
                }
                let handle = tree
                    .insert(self.handles[parent], self.handles[child], joint, true)
                    .ok_or("reduced-coordinate joint insertion failed")?;
                handles[i] = Some((handle, reverse));
                used[i] = true;
                seen[child] = true;
                queue.push_back(child);
            }
        }
        if seen.iter().any(|s| !s) || used.iter().any(|u| !u) {
            return Err("passive articulated mode requires a connected tree".into());
        }
        self.articulated_handles = handles
            .into_iter()
            .collect::<Option<Vec<_>>>()
            .ok_or("incomplete articulated joint map")?;
        self.joints = ImpulseJointSet::new();
        self.multibody = tree;
        self.passive_articulated = true;
        Ok(())
    }

    /// Separate opt-in motion profile. Uses the same validated reduced
    /// coordinate tree; motors are ideal simulation-only position drives.
    /// Contact, impulses, DC motors and hardware remain unsupported.
    pub fn enable_articulated_motor_tree(&mut self) -> Result<(), String> {
        self.enable_passive_articulated_tree()?;
        self.activate_articulated_motors();
        Ok(())
    }

    /// Opt-in ideal joint position control with qualified floor contact only.
    /// Keep other collisions and hardware/electrical controls unsupported.
    pub fn enable_articulated_floor_motor_tree(&mut self) -> Result<(), String> {
        self.enable_articulated_floor_tree()?;
        self.activate_articulated_motors();
        Ok(())
    }

    fn activate_articulated_motors(&mut self) {
        // This separate ideal-drive profile has no implicit joint friction.
        // Rapier otherwise initializes angular DOFs with damping; use only
        // the explicitly supplied motor damping, so disabling a motor
        // really means coasting. The passive profile remains unchanged.
        let (first, _) = self.articulated_handles[0];
        let (tree, _) = self
            .multibody
            .get_mut(first)
            .expect("validated articulated tree");
        tree.damping_mut().fill(0.0);
        self.articulated_motor_profile = true;
    }

    /// Apply targets in the authored A-to-B joint coordinates, atomically.
    /// Rapier does not write back internal multibody motor impulses in the
    /// pinned version, so this API deliberately reports commands only.
    pub fn configure_articulated_position_drives(
        &mut self,
        commands: &[Option<PositionDrive>],
    ) -> Result<(), &'static str> {
        if !self.articulated_motor_profile || self.faulted || self.ticks >= EPISODE_STEPS {
            return Err("start a fresh articulated motor profile");
        }
        if commands.len() != self.relations.len()
            || commands.iter().filter(|d| d.is_some()).count() > MAX_POSITION_DRIVES
        {
            return Err("articulated targets do not match the assembly or exceed motor count");
        }
        for (i, command) in commands.iter().enumerate() {
            if command.is_some_and(|d| !d.is_valid_for(self.relations[i].2)) {
                return Err("invalid articulated target, limit or motor parameter");
            }
            let (handle, _) = self.articulated_handles[i];
            if self
                .multibody
                .get(handle)
                .and_then(|(mb, id)| mb.link(id))
                .is_none()
            {
                return Err("articulated joint is missing");
            }
        }
        for (i, command) in commands.iter().copied().enumerate() {
            if self.articulated_commands[i] == command {
                continue;
            }
            let Some(axis) = position_axis(self.relations[i].2) else {
                continue;
            };
            let (handle, reverse) = self.articulated_handles[i];
            let (mb, id) = self
                .multibody
                .get_mut(handle)
                .expect("validated articulated handle");
            let data = &mut mb
                .link_mut(id)
                .expect("validated articulated link")
                .joint
                .data;
            // Internal root traversal may reverse a joint. Every new target
            // must therefore be converted, not the measured authored pose.
            data.motors[axis as usize] = JointMotor::default();
            if let Some(drive) = command {
                let target = if reverse { -drive.target } else { drive.target };
                data.set_motor_model(axis, MotorModel::ForceBased)
                    .set_motor_position(axis, target, drive.stiffness, drive.damping)
                    .set_motor_max_force(axis, drive.max_effort);
            } else {
                data.motor_axes.remove(axis.into());
            }
        }
        self.articulated_commands.copy_from_slice(commands);
        Ok(())
    }

    pub fn articulated_position_commands(&self) -> Option<&[Option<PositionDrive>]> {
        self.articulated_motor_profile
            .then_some(&self.articulated_commands)
    }

    /// Inspect actual moving-box lower height above the authored floor (Z=0)
    /// and COM vertical velocity. An active solver pair may be predictive;
    /// it does not mean penetration, impact, or measured normal force.
    pub fn articulated_floor_observations(&self) -> Option<Vec<FloorContactObservation>> {
        if !self.articulated_floor_profile || self.faulted {
            return None;
        }
        let floor = self.floor_collider?;
        let mut result = Vec::new();
        for (index, &handle) in self.handles.iter().enumerate() {
            let body = self.bodies.get(handle)?;
            if !body.is_dynamic() {
                continue;
            }
            let (collider_handle, collider) = self
                .colliders
                .iter()
                .find(|(_, c)| c.parent() == Some(handle))?;
            let pose = body.position() * collider.position_wrt_parent()?;
            let gap_m = collider.shape().compute_aabb(&pose).mins.z;
            let pair = self
                .narrow
                .contact_pair(floor, collider_handle)
                .filter(|p| p.has_any_active_contact);
            let impulse = pair.map_or(0., |p| p.total_impulse_magnitude());
            let tangent = pair.map_or(0., |p| {
                p.manifolds
                    .iter()
                    .flat_map(|m| m.points.iter())
                    .map(|p| p.data.tangent_impulse.norm())
                    .sum()
            });
            if !impulse.is_finite() || impulse < 0. || !tangent.is_finite() || tangent < 0. {
                return None;
            }
            result.push(FloorContactObservation {
                body_index: index,
                gap_m,
                vertical_com_velocity_m_s: body.linvel().z,
                horizontal_com_velocity_m_s: [body.linvel().x, body.linvel().y],
                active_pair: pair.is_some(),
                solver_normal_impulse_n_s: impulse,
                solver_tangent_impulse_sum_n_s: tangent,
            });
        }
        Some(result)
    }

    /// A bounded educational test impulse applied to a selected simulated body.
    pub fn impulse(&mut self, index: usize, ns: [f64; 3]) -> Result<(), &'static str> {
        if self.passive_articulated || self.faulted || self.ticks >= EPISODE_STEPS || ns.iter().any(|v| !bounded(*v, -4.0, 4.0))
        {
            return Err("invalid impulse or the scene is stopped");
        }
        let handle = *self.handles.get(index).ok_or("select a scene body")?;
        if !self.bodies[handle].is_dynamic() {
            return Err("an impulse needs a moving body");
        }
        self.bodies[handle].apply_impulse(Vector::from(ns), true);
        Ok(())
    }

    /// Attach one simulated test motor to a revolute joint, or disconnect it.
    /// Changes to the voltage keep the winding current unless the joint changes.
    pub fn configure_drive(
        &mut self,
        joint: Option<usize>,
        volts: f64,
    ) -> Result<(), &'static str> {
        if self.passive_articulated && joint.is_some() {
            return Err("passive articulated mode does not support motors");
        }
        if !(-MAX_VOLTS..=MAX_VOLTS).contains(&volts) {
            return Err("test motor voltage is outside the simulation rails");
        }
        let Some(joint) = joint else {
            self.drive = None;
            return Ok(());
        };
        if self.position_drives.iter().any(Option::is_some) {
            return Err("disconnect the position motors before attaching the test circuit");
        }
        if !self
            .relations
            .get(joint)
            .is_some_and(|(_, _, kind)| matches!(kind, JointKind::Revolute { .. }))
        {
            return Err("the simulated test circuit needs a revolute joint");
        }
        if let Some(drive) = &mut self.drive
            && drive.joint == joint
        {
            drive.volts = volts;
        } else {
            self.drive = Some(Drive {
                joint,
                volts,
                sample: DriveSample::default(),
            });
        }
        Ok(())
    }

    /// Atomically replace all simulated position targets. No electrical
    /// circuit, external runtime or physical controller is involved.
    pub fn configure_position_drives(
        &mut self,
        commands: &[Option<PositionDrive>],
    ) -> Result<(), &'static str> {
        if commands.len() != self.relations.len() {
            return Err("position targets do not match the assembly joints");
        }
        let active = commands.iter().filter(|d| d.is_some()).count();
        if self.passive_articulated {
            return if active == 0 { Ok(()) } else { Err("passive articulated mode does not support motors") };
        }
        if active > MAX_POSITION_DRIVES {
            return Err("at most eight position motors are supported");
        }
        if active > 0 {
            if self.faulted || self.ticks >= EPISODE_STEPS {
                return Err("reset the scene before applying position motors");
            }
            if self.four_bar.is_some() {
                return Err("position motors currently support open-chain assemblies only");
            }
            if self.drive.is_some() {
                return Err("disconnect the test circuit before applying position motors");
            }
        }
        for (i, command) in commands.iter().enumerate() {
            if command.is_some_and(|d| !d.is_valid_for(self.relations[i].2)) {
                return Err("invalid position target, joint limit or motor parameter");
            }
            if self.joints.get(self.joint_handles[i]).is_none() {
                return Err("position target joint is missing");
            }
        }
        // Every handle and parameter has been validated; only now modify motors.
        for (i, command) in commands.iter().copied().enumerate() {
            if self.position_drives[i] == command {
                continue;
            }
            let Some(axis) = position_axis(self.relations[i].2) else {
                continue;
            };
            let data = &mut self
                .joints
                .get_mut(self.joint_handles[i], true)
                .expect("validated native joint handle")
                .data;
            // A changing trajectory target keeps the same solver motor and
            // warm-start state when its physical assumptions are unchanged.
            let same_parameters = self.position_drives[i]
                .zip(command)
                .is_some_and(|(old, new)| {
                    old.stiffness == new.stiffness
                        && old.damping == new.damping
                        && old.max_effort == new.max_effort
                });
            if !same_parameters {
                data.motors[axis as usize] = JointMotor::default();
            }
            if let Some(drive) = command {
                data.set_motor_model(axis, MotorModel::ForceBased)
                    .set_motor_position(axis, drive.target, drive.stiffness, drive.damping)
                    .set_motor_max_force(axis, drive.max_effort);
            } else {
                data.motor_axes.remove(axis.into());
            }
        }
        self.position_drives.copy_from_slice(commands);
        Ok(())
    }

    pub fn position_drives(&self) -> &[Option<PositionDrive>] {
        &self.position_drives
    }

    pub fn ticks(&self) -> u32 {
        self.ticks
    }

    pub fn step(&mut self) -> Result<(), &'static str> {
        if self.faulted || self.ticks >= EPISODE_STEPS {
            return Err("reset the scene before continuing");
        }
        if let Some(d) = &mut self.drive {
            let ([a, b], frames, _) = &self.relations[d.joint];
            let ah = self.handles[*a];
            let bh = self.handles[*b];
            let axis = (self.bodies[ah].position() * frames[0]).rotation * vector![1.0, 0.0, 0.0];
            let speed = (self.bodies[bh].angvel() - self.bodies[ah].angvel()).dot(&axis);
            let [current, _, emf, _, torque] =
                circuit_step(Setup::default(), d.sample.current_a, speed, d.volts)
                    .inspect_err(|_| self.faulted = true)?;
            d.sample = DriveSample {
                current_a: current,
                back_emf_v: emf,
                torque_nm: torque,
            };
            self.bodies[ah].apply_torque_impulse(-axis * torque * STEP_S, true);
            self.bodies[bh].apply_torque_impulse(axis * torque * STEP_S, true);
        }
        self.pipeline.step(
            &Vector::from(GRAVITY_M_S2),
            &self.settings,
            &mut self.islands,
            &mut self.broad,
            &mut self.narrow,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.joints,
            &mut self.multibody,
            &mut self.ccd,
            None,
            &(),
            &(),
        );
        self.ticks += 1;
        if self.passive_articulated
            && self.narrow.contact_pairs().any(|pair| {
                if !pair.has_any_active_contact {
                    return false;
                }
                if !self.articulated_floor_profile {
                    return true;
                }
                let other = if Some(pair.collider1) == self.floor_collider {
                    pair.collider2
                } else if Some(pair.collider2) == self.floor_collider {
                    pair.collider1
                } else {
                    return true;
                };
                !self
                    .colliders
                    .get(other)
                    .and_then(|c| c.parent())
                    .is_some_and(|h| self.bodies.get(h).is_some_and(|body| body.is_dynamic()))
                    || pair.manifolds.iter().any(|m| {
                        !m.data.solver_contacts.is_empty() && m.data.normal.z.abs() < 0.999
                    })
            })
        {
            self.faulted = true;
            return Err("passive articulated mode stopped at an unqualified contact");
        }
        if self.handles.iter().any(|h| {
            let b = &self.bodies[*h];
            b.translation().iter().any(|x| !bounded(*x, -45.0, 45.0))
                || b.linvel().iter().any(|x| !bounded(*x, -60.0, 60.0))
                || b.angvel().iter().any(|x| !bounded(*x, -600.0, 600.0))
                || b.rotation().coords.iter().any(|x| !x.is_finite())
        }) {
            self.faulted = true;
            return Err("a body left the validated 3D scene envelope");
        }
        for (i, command) in self.position_drives.iter().enumerate() {
            if let Some(command) = command {
                let valid = position_axis(self.relations[i].2)
                    .and_then(|axis| self.joints.get(self.joint_handles[i])?.data.motor(axis))
                    .is_some_and(|motor| {
                        bounded(
                            motor.impulse.abs(),
                            0.0,
                            command.max_effort * STEP_S + 1.0e-8,
                        )
                    });
                if !valid {
                    self.faulted = true;
                    return Err("position motor exceeded its bounded solver impulse");
                }
            }
        }
        if let Some(guard) = &self.four_bar {
            let (r, axes, p) = guard.measure(|i| self.world_frames(i));
            if r.anchor_gap_m > LOOP_DRIFT_M
                || r.off_plane_m > LOOP_DRIFT_M
                || axes > LOOP_AXIS_DRIFT
            {
                self.faulted = true;
                return Err("four-bar stopped: hinge closure or plane error exceeded tolerance");
            }
            if guard
                .branch_sines(p)
                .into_iter()
                .zip(guard.branch)
                .any(|(sine, branch)| !sine.is_finite() || sine * branch < LOOP_TOGGLE_SINE)
            {
                self.faulted = true;
                return Err(
                    "four-bar stopped near a toggle or possible branch change; reset before continuing",
                );
            }
        }
        Ok(())
    }

    fn world_frames(&self, i: usize) -> [Isometry<f64>; 2] {
        let (endpoints, frames, _) = self.relations[i];
        std::array::from_fn(|slot| {
            *self.bodies[self.handles[endpoints[slot]]].position() * frames[slot]
        })
    }

    /// Read the actual collider-derived moving-body mass properties in its
    /// authored local frame. Recompute on a temporary rigid body clone so an
    /// unstepped solver can be inspected without altering the live state.
    /// The tensor is about the center of mass, not the body origin.
    pub fn local_mass_properties(&self, index: usize) -> Option<(f64, [f64; 3], [[f64; 3]; 3])> {
        let mut body = self.bodies.get(*self.handles.get(index)?)?.clone();
        if !body.is_dynamic() {
            return None;
        }
        body.recompute_mass_properties_from_colliders(&self.colliders);
        let props = &body.mass_properties().local_mprops;
        let tensor = props.reconstruct_inertia_matrix();
        Some((props.mass(), props.local_com.coords.into(),
            std::array::from_fn(|i| std::array::from_fn(|j| tensor[(i, j)]))))
    }

    pub fn frame(&self) -> Frame {
        Frame {
            drive: self.drive.as_ref().map(|drive| drive.sample),
            position_drives: self
                .position_drives
                .iter()
                .enumerate()
                .map(|(i, d)| {
                    let command = (*d)?;
                    let axis = position_axis(self.relations[i].2)?;
                    let motor = self.joints.get(self.joint_handles[i])?.data.motor(axis)?;
                    Some(PositionDriveSample {
                        command,
                        last_solver_impulse_abs: motor.impulse.abs(),
                        solver_substep_impulse_cap: command.max_effort * self.settings.dt
                            / self.settings.num_solver_iterations.get() as f64,
                    })
                })
                .collect(),
            ticks: self.ticks,
            bodies: self
                .handles
                .iter()
                .map(|h| {
                    let b = &self.bodies[*h];
                    let q = b.rotation().quaternion();
                    Pose {
                        position_m: (*b.translation()).into(),
                        rotation_xyzw: [q.i, q.j, q.k, q.w],
                    }
                })
                .collect(),
            body_velocity: self
                .handles
                .iter()
                .map(|h| {
                    let body = &self.bodies[*h];
                    BodyVelocity {
                        linear_com_m_s: (*body.linvel()).into(),
                        angular_rad_s: (*body.angvel()).into(),
                    }
                })
                .collect(),
            joint_coordinate: self
                .relations
                .iter()
                .map(|([a, b], r, kind)| {
                    let f0 = *self.bodies[self.handles[*a]].position() * r[0];
                    let f1 = *self.bodies[self.handles[*b]].position() * r[1];
                    coordinate(*kind, f0.inverse() * f1)
                })
                .collect(),
            active_contacts: self
                .narrow
                .contact_pairs()
                .filter(|pair| pair.has_any_active_contact)
                .count(),
            closed_loop: self
                .four_bar
                .as_ref()
                .map(|guard| guard.measure(|i| self.world_frames(i)).0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contact_fixture() -> ([Body; 2], [[f32; 3]; 6], [[f32; 3]; 8]) {
        let pose = |position_m| Pose {
            position_m,
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        };
        let parts = [
            Body {
                pose: pose([0.0; 3]),
                mass_kg: None,
                collider: Some(BoxProxy {
                    center_m: [0.25; 3],
                    half_m: [0.25; 3],
                }),
            },
            Body {
                pose: pose([0.4, 0.4, 0.8]),
                mass_kg: Some(0.4),
                collider: Some(BoxProxy {
                    center_m: [0.0; 3],
                    half_m: [0.025; 3],
                }),
            },
        ];
        let prism = [
            [0.0, 0.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 0.5],
            [0.5, 0.0, 0.5],
            [0.0, 0.5, 0.5],
        ];
        let cube = std::array::from_fn(|i| {
            std::array::from_fn(|axis| if i & (1 << axis) == 0 { -0.025 } else { 0.025 })
        });
        (parts, prism, cube)
    }

    fn passive_fixture() -> ([Body; 2], Joint) {
        let pose = |position_m| Pose {
            position_m,
            rotation_xyzw: [0., 0., 0., 1.],
        };
        let bodies = [
            Body {
                pose: pose([0.; 3]),
                mass_kg: None,
                collider: Some(BoxProxy {
                    center_m: [0.; 3],
                    half_m: [0.04, 0.04, 0.02],
                }),
            },
            Body {
                pose: pose([0., 0., 0.08]),
                mass_kg: Some(0.1),
                collider: Some(BoxProxy {
                    center_m: [0.06, 0., 0.],
                    half_m: [0.06, 0.012, 0.008],
                }),
            },
        ];
        let joint = Joint {
            endpoints: [1, 0],
            frames: [pose([0.; 3]), pose([0., 0., 0.08])],
            kind: JointKind::Prismatic {
                metres: Some([-0.025, 0.05]),
            },
        };
        (bodies, joint)
    }

    #[test]
    fn passive_articulated_preserves_reversed_limits_and_rejects_commands() {
        let (parts, joint) = passive_fixture();
        let mut world = AssemblyWorld::new(&parts, &[joint], false, 0.4).unwrap();
        world.enable_passive_articulated_tree().unwrap();
        assert!(world.impulse(1, [0.1, 0., 0.]).is_err());
        assert!(world.configure_drive(Some(0), 1.).is_err());
        assert!(
            world
                .configure_position_drives(&[PositionDrive::defaults(joint.kind, 0.02)])
                .is_err()
        );
        assert!(world.restart(&[None, Some(0.1)], false, 0.4).is_err());
        assert!(world.enable_passive_articulated_tree().is_err());
        for _ in 0..1200 {
            world.step().unwrap();
            let frame = world.frame();
            let q = frame.joint_coordinate[0];
            assert!((-0.0251..=0.0501).contains(&q));
            assert!((frame.bodies[1].position_m[2] - (0.08 - q)).abs() < 1e-10);
            assert_eq!(frame.active_contacts, 0);
        }
        assert!((world.frame().joint_coordinate[0] - 0.05).abs() < 1e-7);
    }

    #[test]
    fn passive_articulated_rejects_floor_disconnection_and_misalignment() {
        let (parts, joint) = passive_fixture();
        assert!(
            AssemblyWorld::new(&parts, &[joint], true, 0.4)
                .unwrap()
                .enable_passive_articulated_tree()
                .is_err()
        );
        assert!(
            AssemblyWorld::new(&parts, &[], false, 0.4)
                .unwrap()
                .enable_passive_articulated_tree()
                .is_err()
        );
        let mut approximate = joint;
        approximate.frames[0].position_m[0] = 0.00001;
        let mut world = AssemblyWorld::new(&parts, &[approximate], false, 0.4).unwrap();
        let initial = world.frame();
        assert!(world.enable_passive_articulated_tree().is_err());
        assert_eq!(initial, world.frame());
        world.step().unwrap();
        let mut stepped = AssemblyWorld::new(&parts, &[joint], false, 0.4).unwrap();
        stepped.step().unwrap();
        assert!(stepped.enable_passive_articulated_tree().is_err());
    }

    #[test]
    fn passive_articulated_stops_on_unqualified_sibling_contact() {
        let (parts, joint) = passive_fixture();
        let mut other = joint;
        other.endpoints = [2, 0];
        // Both moving siblings occupy the same authored geometry. They are
        // not directly joined to each other, so their contact is not ignored.
        let mut world = AssemblyWorld::new(
            &[parts[0], parts[1], parts[1]], &[joint, other], false, 0.4,
        ).unwrap();
        world.enable_passive_articulated_tree().unwrap();
        assert_eq!(world.step().unwrap_err(), "passive articulated mode stopped at an unqualified contact");
        assert!(world.step().is_err());
    }

    fn motor_fixture(reversed: bool, rotary: bool) -> ([Body; 2], Joint) {
        let (mut parts, mut joint) = passive_fixture();
        parts[1].mass_kg = Some(0.2);
        if rotary {
            joint.kind = JointKind::Revolute {
                radians: Some([-0.6, 0.6]),
            };
        } else {
            joint.kind = JointKind::Prismatic {
                metres: Some([-0.5, 0.5]),
            };
            for frame in &mut joint.frames {
                frame.rotation_xyzw = [
                    0.,
                    std::f64::consts::FRAC_1_SQRT_2,
                    0.,
                    std::f64::consts::FRAC_1_SQRT_2,
                ];
            }
        }
        if !reversed {
            joint.endpoints.swap(0, 1);
            joint.frames.swap(0, 1);
        }
        (parts, joint)
    }

    #[test]
    fn articulated_motor_caps_match_analytic_motion_in_both_authored_directions() {
        for rotary in [false, true] {
            for reversed in [false, true] {
                for sign in [-1., 1.] {
                    let (parts, joint) = motor_fixture(reversed, rotary);
                    let mut world = AssemblyWorld::new(&parts, &[joint], false, 0.4).unwrap();
                    world.enable_articulated_motor_tree().unwrap();
                    let inertia =
                        0.2 * ((0.12_f64.powi(2) + 0.024_f64.powi(2)) / 12. + 0.06_f64.powi(2));
                    let (cap, acceleration) = if rotary {
                        (0.002, 0.002 / inertia)
                    } else {
                        (0.08, 0.08 / 0.2)
                    };
                    let drive = PositionDrive {
                        target: sign * 0.3,
                        stiffness: 10.,
                        damping: 0.01,
                        max_effort: cap,
                    };
                    world
                        .configure_articulated_position_drives(&[Some(drive)])
                        .unwrap();
                    assert_eq!(
                        world.articulated_position_commands().unwrap(),
                        &[Some(drive)]
                    );
                    assert!(
                        world
                            .configure_articulated_position_drives(&[Some(PositionDrive {
                                max_effort: f64::NAN,
                                ..drive
                            })])
                            .is_err()
                    );
                    assert_eq!(
                        world.articulated_position_commands().unwrap(),
                        &[Some(drive)]
                    );
                    let authored_speed = |frame: &Frame| {
                        let speed = if rotary {
                            frame.body_velocity[1].angular_rad_s[2]
                        } else {
                            frame.body_velocity[1].linear_com_m_s[0]
                        };
                        if reversed { -speed } else { speed }
                    };
                    let mut prior = 0.;
                    for _ in 0..60 {
                        world.step().unwrap();
                        let speed = authored_speed(&world.frame());
                        assert!(
                            (speed - prior).abs() <= acceleration * STEP_S + 1e-8,
                            "observed per-tick acceleration exceeded analytic cap"
                        );
                        prior = speed;
                    }
                    let frame = world.frame();
                    let expected = acceleration * 0.25;
                    let physical_velocity = if rotary {
                        frame.body_velocity[1].angular_rad_s[2]
                    } else {
                        frame.body_velocity[1].linear_com_m_s[0]
                    };
                    let authored_velocity = if reversed {
                        -physical_velocity
                    } else {
                        physical_velocity
                    };
                    let measured = frame.joint_coordinate[0];
                    let continuous = acceleration * 0.25_f64.powi(2) / 2.;
                    // The fixture stays away from limits and contacts and
                    // saturates throughout the 250 ms observation.
                    assert!(
                        (authored_velocity - sign * expected).abs() < acceleration * STEP_S + 1e-6,
                        "rotary={rotary} reversed={reversed} sign={sign}: measured v={authored_velocity}, expected {}",
                        sign * expected
                    );
                    assert!(
                        (measured - sign * continuous).abs() < 0.001,
                        "rotary={rotary} reversed={reversed} sign={sign}: measured q={measured}, expected {}",
                        sign * continuous
                    );
                    assert!(frame.position_drives.iter().all(Option::is_none));
                    assert_eq!(frame.active_contacts, 0);
                    println!(
                        "rotary={rotary} reversed={reversed} sign={sign}: q={measured:.9}, v={authored_velocity:.9}"
                    );
                    // Recommand in the opposite direction at the same cap:
                    // after 120 more ticks, motion should reverse.
                    world
                        .configure_articulated_position_drives(&[Some(PositionDrive {
                            target: -sign * 0.3,
                            ..drive
                        })])
                        .unwrap();
                    for _ in 0..120 {
                        world.step().unwrap();
                    }
                    let frame = world.frame();
                    let v = if rotary {
                        frame.body_velocity[1].angular_rad_s[2]
                    } else {
                        frame.body_velocity[1].linear_com_m_s[0]
                    };
                    let v = if reversed { -v } else { v };
                    assert!(v * sign < -0.01, "opposite command did not reverse motion");
                    world
                        .configure_articulated_position_drives(&[None])
                        .unwrap();
                    assert_eq!(world.articulated_position_commands().unwrap(), &[None]);
                    // The reported rigid-body velocity can be one solver
                    // substep behind the final generalized velocity when
                    // changing commands. After the first unpowered tick,
                    // measure the coast independently of that transition.
                    world.step().unwrap();
                    let coast_start = authored_speed(&world.frame());
                    assert!((coast_start - v).abs() <= acceleration * STEP_S + 1e-8);
                    for _ in 0..11 {
                        world.step().unwrap();
                    }
                    let frame = world.frame();
                    let v2 = if rotary {
                        frame.body_velocity[1].angular_rad_s[2]
                    } else {
                        frame.body_velocity[1].linear_com_m_s[0]
                    };
                    let v2 = if reversed { -v2 } else { v2 };
                    assert!(
                        (coast_start - v2).abs() < 1e-8,
                        "disabled motor changed coast velocity: {coast_start} -> {v2}"
                    );
                    world
                        .configure_articulated_position_drives(&[Some(drive)])
                        .unwrap();
                    world.step().unwrap();
                    let v3 = authored_speed(&world.frame());
                    assert!(
                        (v3 - v2) * sign > 0. && (v3 - v2).abs() <= acceleration * STEP_S + 1e-8,
                        "re-enabled motor direction or cap differs"
                    );
                }
            }
        }
    }

    fn articulated_drop_fixture() -> ([Body; 2], Joint) {
        let pose = |position_m| Pose {
            position_m,
            rotation_xyzw: [0., 0., 0., 1.],
        };
        let bodies = [
            Body {
                pose: pose([0.; 3]),
                mass_kg: None,
                collider: None,
            },
            Body {
                pose: pose([0., 0., 0.04]),
                mass_kg: Some(0.20),
                collider: Some(BoxProxy {
                    center_m: [0.; 3],
                    half_m: [0.025, 0.025, 0.02],
                }),
            },
        ];
        let joint = Joint {
            endpoints: [0, 1],
            frames: [pose([0., 0., 0.04]), pose([0.; 3])],
            kind: JointKind::Prismatic { metres: None },
        };
        (bodies, joint)
    }

    #[test]
    fn articulated_floor_drop_qualifies_motion_not_just_active_pair() {
        let (parts, joint) = articulated_drop_fixture();
        let mut supported = AssemblyWorld::new(&parts, &[joint], true, 0.4).unwrap();
        supported.enable_articulated_floor_tree().unwrap();
        let mut free = AssemblyWorld::new(&parts, &[joint], false, 0.4).unwrap();
        free.enable_passive_articulated_tree().unwrap();
        assert!(free.articulated_floor_observations().is_none());
        let initial = supported.articulated_floor_observations().unwrap()[0];
        assert!((initial.gap_m - 0.02).abs() < 1e-12 && !initial.active_pair);
        let expected_impact = (2. * 0.02 / 9.81_f64).sqrt();
        let mut minimum_gap = initial.gap_m;
        let mut minimum_velocity = 0_f64;
        let mut slowdown = None;
        let mut first_active = None;
        let mut raw_normal_impulse = 0.;
        let mut settle_v0 = 0.;
        for tick in 1..=480 {
            supported.step().unwrap();
            let sample = supported.articulated_floor_observations().unwrap()[0];
            let t = f64::from(tick) * STEP_S;
            if tick == 240 {
                settle_v0 = sample.vertical_com_velocity_m_s;
            }
            if tick > 240 {
                raw_normal_impulse += sample.solver_normal_impulse_n_s;
            }
            minimum_gap = minimum_gap.min(sample.gap_m);
            minimum_velocity = minimum_velocity.min(sample.vertical_com_velocity_m_s);
            if sample.active_pair && first_active.is_none() {
                first_active = Some(t);
            }
            if tick <= 60 {
                free.step().unwrap();
                let free_frame = free.frame();
                let free_gap = free_frame.bodies[1].position_m[2] - 0.02;
                let free_v = free_frame.body_velocity[1].linear_com_m_s[2];
                if tick <= 6 {
                    assert!((sample.vertical_com_velocity_m_s - free_v).abs() < 1e-9);
                    assert!((sample.gap_m - free_gap).abs() < 1e-9);
                    assert!((free_gap - (0.02 - 0.5 * 9.81 * t * t)).abs() < 0.0005);
                    assert!((free_v + 9.81 * t).abs() < 9.81 * STEP_S + 1e-9);
                }
                if slowdown.is_none() && sample.vertical_com_velocity_m_s - free_v > 0.10 {
                    slowdown = Some(t);
                }
                if tick == 60 {
                    assert!(
                        free_gap < -0.20,
                        "floor-off reference did not pass the plane"
                    );
                }
            }
        }
        let final_sample = supported.articulated_floor_observations().unwrap()[0];
        println!(
            "impact estimate {expected_impact:.6}s, active {first_active:?}, slowdown {slowdown:?}, min gap {minimum_gap:.9}m, impact speed {minimum_velocity:.9}m/s, settle {final_sample:?}"
        );
        println!(
            "one-second raw contact impulse {raw_normal_impulse:.9} Ns versus momentum balance {:.9} Ns",
            0.2 * (9.81 + final_sample.vertical_com_velocity_m_s - settle_v0)
        );
        let expected_support_impulse =
            0.2 * (9.81 + final_sample.vertical_com_velocity_m_s - settle_v0);
        assert!(
            (raw_normal_impulse - expected_support_impulse).abs() < 0.005,
            "settled floor impulse differs from momentum balance"
        );
        assert!((slowdown.unwrap() - expected_impact).abs() < 0.015);
        assert!(minimum_velocity < -0.45 && minimum_velocity > -0.8);
        assert!(minimum_gap > -0.002 && final_sample.gap_m.abs() < 0.0015);
        assert!(final_sample.active_pair && final_sample.vertical_com_velocity_m_s.abs() < 0.005);
        assert!(
            supported
                .configure_articulated_position_drives(&[PositionDrive::defaults(joint.kind, 0.0)])
                .is_err()
        );
    }

    #[test]
    fn articulated_floor_profile_requires_floor_and_rejects_nonfloor_contact() {
        let (parts, joint) = articulated_drop_fixture();
        assert!(
            AssemblyWorld::new(&parts, &[joint], false, 0.4)
                .unwrap()
                .enable_articulated_floor_tree()
                .is_err()
        );
        let mut other = joint;
        other.endpoints = [0, 2];
        let mut world =
            AssemblyWorld::new(&[parts[0], parts[1], parts[1]], &[joint, other], true, 0.4)
                .unwrap();
        world.enable_articulated_floor_tree().unwrap();
        assert_eq!(
            world.step().unwrap_err(),
            "passive articulated mode stopped at an unqualified contact"
        );
        assert!(world.articulated_floor_observations().is_none());
        assert!(world.step().is_err());
    }

    fn articulated_friction_fixture() -> ([Body; 3], [Joint; 2]) {
        let pose = |position_m| Pose {
            position_m,
            rotation_xyzw: [0., 0., 0., 1.],
        };
        let horizontal = |position_m| Pose {
            position_m,
            rotation_xyzw: [
                0.,
                std::f64::consts::FRAC_1_SQRT_2,
                0.,
                std::f64::consts::FRAC_1_SQRT_2,
            ],
        };
        let parts = [
            Body {
                pose: pose([0.; 3]),
                mass_kg: None,
                collider: None,
            },
            Body {
                pose: pose([0., 0., 0.15]),
                mass_kg: Some(0.05),
                collider: Some(BoxProxy {
                    center_m: [0.; 3],
                    half_m: [0.015; 3],
                }),
            },
            Body {
                pose: pose([0., 0., 0.04]),
                mass_kg: Some(0.20),
                collider: Some(BoxProxy {
                    center_m: [0.; 3],
                    half_m: [0.025, 0.025, 0.02],
                }),
            },
        ];
        let links = [
            Joint {
                endpoints: [0, 1],
                frames: [pose([0., 0., 0.15]), pose([0.; 3])],
                kind: JointKind::Prismatic {
                    metres: Some([-0.4, 0.2]),
                },
            },
            Joint {
                endpoints: [1, 2],
                frames: [horizontal([0., 0., -0.11]), horizontal([0.; 3])],
                kind: JointKind::Prismatic {
                    metres: Some([-0.5, 0.5]),
                },
            },
        ];
        (parts, links)
    }

    #[test]
    fn articulated_driven_floor_friction_matches_measured_normal_load() {
        let (parts, links) = articulated_friction_fixture();
        let mut results = Vec::new();
        for (mu, cap) in [(0., 1.5), (0.4, 1.5), (0.4, 0.5)] {
            let mut world = AssemblyWorld::new(&parts, &links, true, mu).unwrap();
            world.enable_articulated_floor_motor_tree().unwrap();
            for _ in 0..480 {
                world.step().unwrap();
            }
            let settled = world.frame();
            assert!(settled.joint_coordinate[1].abs() < 1e-8);
            let observations = world.articulated_floor_observations().unwrap();
            assert!(!observations[0].active_pair && observations[1].active_pair);
            assert!(observations[1].gap_m.abs() < 0.002);
            let drive = PositionDrive {
                target: 0.4,
                stiffness: 100.,
                damping: 0.01,
                max_effort: cap,
            };
            world
                .configure_articulated_position_drives(&[None, Some(drive)])
                .unwrap();
            let mut impulse = 0.;
            let mut tangent = 0.;
            let mut minimum_gap = 0_f64;
            for _ in 0..60 {
                world.step().unwrap();
                let o = world.articulated_floor_observations().unwrap();
                assert!(!o[0].active_pair && o[1].active_pair);
                impulse += o[1].solver_normal_impulse_n_s;
                tangent += o[1].solver_tangent_impulse_sum_n_s;
                minimum_gap = minimum_gap.min(o[1].gap_m);
            }
            let frame = world.frame();
            let speed = frame.body_velocity[2].linear_com_m_s[0];
            let travel = frame.joint_coordinate[1];
            let v_vertical = frame.body_velocity[2].linear_com_m_s[2];
            println!(
                "mu={mu}, cap={cap}, travel={travel:.9}, speed={speed:.9}, support={impulse:.9}, tangent={tangent:.9}, gap={minimum_gap:.9}, vz={v_vertical:.9}"
            );
            // Stage and carriage both load the floor through the free
            // vertical slider. The carriage has 0.20 kg of horizontal inertia.
            assert!((impulse - 0.25 * 9.81 * 0.25).abs() < 0.01);
            assert!(minimum_gap > -0.002);
            results.push((travel, speed, impulse, tangent));
        }
        let (travel_zero, v_zero, _, t_zero) = results[0];
        let (travel_slide, v_slide, normal, t_slide) = results[1];
        let (travel_static, v_static, _, t_static) = results[2];
        assert!((v_zero - 1.5 / 0.2 * 0.25).abs() < 0.04);
        assert!((travel_zero - 0.5 * 1.5 / 0.2 * 0.25_f64.powi(2)).abs() < 0.005);
        assert!(v_slide > 0.1 && travel_slide > 0.01 && travel_slide < travel_zero);
        let inferred_friction = 0.2 * (v_zero - v_slide);
        assert!((inferred_friction - 0.4 * normal).abs() < 0.02);
        println!(
            "tangential solver writeback: zero={t_zero:.9}, sliding={t_slide:.9}, static={t_static:.9}, inferred={inferred_friction:.9}"
        );
        assert!(travel_static.abs() < 0.001 && v_static.abs() < 0.01);
        assert!(t_zero.abs() < 1e-10);
        assert!((t_slide - 0.4 * normal).abs() < 0.005);
        assert!((t_slide - inferred_friction).abs() < 0.02);
        assert!((t_static - 0.5 * 0.25).abs() < 0.005 && t_static < t_slide);
    }

    #[test]
    fn local_mass_inspection_is_nonmutating_and_uses_com_tensor() {
        let (mut parts, _, _) = contact_fixture();
        parts[1].collider = Some(BoxProxy {
            center_m: [0.03, -0.02, 0.01],
            half_m: [0.02, 0.04, 0.06],
        });
        parts[1].pose.rotation_xyzw = [
            0., 0., std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2,
        ];
        let mut inspected = AssemblyWorld::new(&parts, &[], true, 0.6).unwrap();
        let mut reference = AssemblyWorld::new(&parts, &[], true, 0.6).unwrap();
        assert!(inspected.local_mass_properties(0).is_none());
        assert!(inspected.local_mass_properties(2).is_none());
        let (mass, center, tensor) = inspected.local_mass_properties(1).unwrap();
        assert!((mass - 0.4).abs() < 1e-12);
        for i in 0..3 {
            assert!((center[i] - parts[1].collider.unwrap().center_m[i]).abs() < 1e-12);
            for j in 0..3 {
                let size = [0.04_f64, 0.08, 0.12];
                let expected = if i == j {
                    mass * (size[(i+1)%3].powi(2) + size[(i+2)%3].powi(2)) / 12.
                } else { 0. };
                assert!((tensor[i][j] - expected).abs() < 1e-12);
            }
        }
        for _ in 0..20 {
            inspected.step().unwrap();
            reference.step().unwrap();
            assert_eq!(inspected.frame(), reference.frame());
        }
    }

    #[test]
    fn convex_hull_removes_empty_box_corner_contact() {
        let (parts, prism, cube) = contact_fixture();
        let mut box_world = AssemblyWorld::new(&parts, &[], true, 0.6).unwrap();
        let mut hull_world =
            AssemblyWorld::new_with_hulls(&parts, &[], true, 0.6, &[Some(&prism), Some(&cube)])
                .unwrap();
        for _ in 0..480 {
            box_world.step().unwrap();
            hull_world.step().unwrap();
        }
        let box_z = box_world.frame().bodies[1].position_m[2];
        let hull_z = hull_world.frame().bodies[1].position_m[2];
        assert!((0.51..0.54).contains(&box_z), "{box_z}");
        assert!((0.01..0.04).contains(&hull_z), "{hull_z}");
        assert!(hull_world.frame().active_contacts > 0);
        println!("empty corner: box height={box_z:.6} m; hull height={hull_z:.6} m");
        // Positive control: same probe, only XY changes to the occupied
        // triangular region. Both colliders must stop it above the floor.
        let mut inside = parts;
        inside[1].pose.position_m = [0.1, 0.1, 0.8];
        let mut box_world = AssemblyWorld::new(&inside, &[], true, 0.6).unwrap();
        let mut hull_world =
            AssemblyWorld::new_with_hulls(&inside, &[], true, 0.6, &[Some(&prism), Some(&cube)])
                .unwrap();
        for _ in 0..480 {
            box_world.step().unwrap();
            hull_world.step().unwrap();
        }
        let box_z = box_world.frame().bodies[1].position_m[2];
        let hull_z = hull_world.frame().bodies[1].position_m[2];
        assert!((0.51..0.54).contains(&box_z), "{box_z}");
        assert!((0.51..0.54).contains(&hull_z), "{hull_z}");
        assert_eq!(box_world.frame().active_contacts, 1);
        assert_eq!(hull_world.frame().active_contacts, 1);
        println!("occupied triangle: box height={box_z:.6} m; hull height={hull_z:.6} m");
    }

    fn bracket_fixture() -> ([Body; 2], Vec<[f32; 3]>, Vec<[u32; 3]>, [[f32; 3]; 8]) {
        let (mut parts, _, cube) = contact_fixture();
        parts[0].pose.position_m = [0.5, 0.0, 0.0];
        parts[0].pose.rotation_xyzw = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        parts[0].collider = Some(BoxProxy {
            center_m: [0.0, 0.0, 0.0625],
            half_m: [0.25, 0.25, 0.0625],
        });
        parts[1].pose.position_m = [0.5, 0.0, 0.4];
        let mut points = Vec::new();
        let mut faces = Vec::new();
        // Three intersecting-edge (not overlapping-volume) bars form a U in XY.
        for (min, max) in [
            ([-0.25, -0.25, 0.0], [-0.125, 0.25, 0.125]),
            ([0.125, -0.25, 0.0], [0.25, 0.25, 0.125]),
            ([-0.125, 0.125, 0.0], [0.125, 0.25, 0.125]),
        ] {
            let offset = points.len() as u32;
            points.extend((0..8).map(|i| {
                std::array::from_fn(|axis| {
                    if i & (1 << axis) == 0 {
                        min[axis]
                    } else {
                        max[axis]
                    }
                })
            }));
            for face in [
                [0, 2, 1],
                [1, 2, 3],
                [4, 5, 6],
                [5, 7, 6],
                [0, 1, 4],
                [1, 5, 4],
                [2, 6, 3],
                [3, 6, 7],
                [0, 4, 2],
                [2, 4, 6],
                [1, 3, 5],
                [3, 7, 5],
            ] {
                faces.push(face.map(|j| j + offset));
            }
        }
        (parts, points, faces, cube)
    }

    #[test]
    fn fixed_triangle_mesh_preserves_bracket_opening_and_solid_bar_contact() {
        let (mut parts, points, faces, cube) = bracket_fixture();
        let step = |parts: &[Body], fixed: bool| {
            let mut world = if fixed {
                AssemblyWorld::new_with_fixed_meshes(
                    parts,
                    &[],
                    true,
                    0.6,
                    &[Some(&points), Some(&cube)],
                    &[Some(&faces), None],
                )
            } else {
                AssemblyWorld::new_with_hulls(parts, &[], true, 0.6, &[Some(&points), Some(&cube)])
            }
            .unwrap();
            for _ in 0..360 {
                world.step().unwrap();
            }
            world.frame()
        };
        let hull = step(&parts, false);
        let mesh = step(&parts, true);
        let z_hull = hull.bodies[1].position_m[2];
        let z_mesh = mesh.bodies[1].position_m[2];
        assert!((0.135..0.16).contains(&z_hull), "{z_hull}");
        assert!((0.01..0.04).contains(&z_mesh), "{z_mesh}");
        // Above the right bar, transformed into world space by the fixed body.
        parts[1].pose.position_m = [0.5, 0.1875, 0.4];
        let bar = step(&parts, true);
        let z_bar = bar.bodies[1].position_m[2];
        assert!((0.135..0.16).contains(&z_bar), "{z_bar}");
        assert_eq!(bar.active_contacts, 1);
        println!(
            "U-bracket opening: hull={z_hull:.6} m fixed mesh={z_mesh:.6} m; solid bar={z_bar:.6} m"
        );
    }

    fn connected_u_mesh() -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
        use std::collections::BTreeMap;
        let x = [-0.25, -0.125, 0.125, 0.25];
        let y = [-0.25, 0.125, 0.25];
        let z = [0.0, 0.125];
        let mut vertices = Vec::new();
        let mut indices = BTreeMap::new();
        let mut faces = Vec::new();
        let occupied = |i: i32, j: i32, k: i32| {
            k == 0 && (0..3).contains(&i) && (0..2).contains(&j) && (i != 1 || j == 1)
        };
        for i in 0..3i32 {
            for j in 0..2i32 {
                if !occupied(i, j, 0) {
                    continue;
                }
                let corners: [[i32; 3]; 8] = std::array::from_fn(|v| {
                    [
                        i + (v & 1) as i32,
                        j + ((v >> 1) & 1) as i32,
                        ((v >> 2) & 1) as i32,
                    ]
                });
                for (di, dj, dk, quad) in [
                    (-1, 0, 0, [0, 4, 6, 2]),
                    (1, 0, 0, [1, 3, 7, 5]),
                    (0, -1, 0, [0, 1, 5, 4]),
                    (0, 1, 0, [2, 6, 7, 3]),
                    (0, 0, -1, [0, 2, 3, 1]),
                    (0, 0, 1, [4, 5, 7, 6]),
                ] {
                    if occupied(i + di, j + dj, dk) {
                        continue;
                    }
                    let q = quad.map(|v| {
                        *indices.entry(corners[v]).or_insert_with(|| {
                            let [a, b, c] = corners[v].map(|v| v as usize);
                            let idx = vertices.len() as u32;
                            vertices.push([x[a], y[b], z[c]]);
                            idx
                        })
                    });
                    faces.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
                }
            }
        }
        (vertices, faces)
    }

    fn slotted_plate(width_m: f32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
        use std::collections::BTreeMap;
        let x = [-0.05, -width_m / 2.0, width_m / 2.0, 0.05];
        let y = [-0.05, -0.025, 0.025, 0.05];
        let z = [0.0, 0.01];
        let mut vertices = Vec::new();
        let mut indices = BTreeMap::new();
        let mut faces = Vec::new();
        let occupied = |i: i32, j: i32, k: i32| {
            k == 0 && (0..3).contains(&i) && (0..3).contains(&j) && (i != 1 || j != 1)
        };
        for i in 0..3i32 {
            for j in 0..3i32 {
                if !occupied(i, j, 0) {
                    continue;
                }
                let corners: [[i32; 3]; 8] = std::array::from_fn(|v| {
                    [
                        i + (v & 1) as i32,
                        j + ((v >> 1) & 1) as i32,
                        ((v >> 2) & 1) as i32,
                    ]
                });
                for (di, dj, dk, quad) in [
                    (-1, 0, 0, [0, 4, 6, 2]),
                    (1, 0, 0, [1, 3, 7, 5]),
                    (0, -1, 0, [0, 1, 5, 4]),
                    (0, 1, 0, [2, 6, 7, 3]),
                    (0, 0, -1, [0, 2, 3, 1]),
                    (0, 0, 1, [4, 5, 7, 6]),
                ] {
                    if occupied(i + di, j + dj, dk) {
                        continue;
                    }
                    let q = quad.map(|v| {
                        *indices.entry(corners[v]).or_insert_with(|| {
                            let [a, b, c] = corners[v].map(|v| v as usize);
                            let idx = vertices.len() as u32;
                            vertices.push([x[a], y[b], z[c]]);
                            idx
                        })
                    });
                    faces.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
                }
            }
        }
        (vertices, faces)
    }

    #[test]
    fn orthogonal_slots_preserve_narrow_openings_and_solid_controls() {
        use rapier3d_f64::parry::query::{ShapeCastOptions, cast_shapes};
        for mm in [4, 8, 16] {
            let (points, faces) = slotted_plate(mm as f32 / 1000.0);
            let pts: Vec<_> = points
                .iter()
                .map(|p| Point::from(p.map(f64::from)))
                .collect();
            let fixed = ColliderBuilder::trimesh(pts.clone(), faces.clone()).unwrap();
            let gauge = ColliderBuilder::cuboid(0.001, 0.001, 0.001);
            let cast = |shape: &ColliderBuilder, x: f64| {
                cast_shapes(
                    &Isometry::identity(),
                    &Vector::zeros(),
                    &*shape.shape,
                    &Isometry::translation(x, 0.0, 0.025),
                    &vector![0.0, 0.0, -0.04],
                    &*gauge.shape,
                    ShapeCastOptions {
                        max_time_of_impact: 1.0,
                        ..Default::default()
                    },
                )
                .unwrap()
                .is_some()
            };
            assert!(!cast(&fixed, 0.0));
            assert!(cast(&fixed, 0.03));
            let now = std::time::Instant::now();
            let proxy = orthogonal_cells(&pts, &faces).unwrap();
            let pieces = proxy.shape.as_compound().unwrap().shapes().len();
            println!(
                "orthogonal slot={mm}mm pieces={pieces} build_us={} clear={} solid={}",
                now.elapsed().as_micros(),
                !cast(&proxy, 0.0),
                cast(&proxy, 0.03)
            );
            assert!(!cast(&proxy, 0.0));
            assert!(cast(&proxy, 0.03));
            let expected = (0.1 * 0.1 - mm as f64 / 1000.0 * 0.05) * 0.01;
            assert!((proxy.shape.mass_properties(1.0).mass() - expected).abs() < 1e-10);
            assert!(orthogonal_cells(&pts, &faces[..faces.len() - 1]).is_err());
            let mut diagonal = pts.clone();
            diagonal[0].x += 0.001;
            assert!(orthogonal_cells(&diagonal, &faces).is_err());
        }
    }

    #[test]
    fn approximate_decomposition_builds_connected_u() {
        let (points, faces) = connected_u_mesh();
        let points: Vec<_> = points
            .iter()
            .map(|p| Point::from(p.map(f64::from)))
            .collect();
        let collider = decomposed_mesh(&points, &faces).unwrap();
        let count = collider.shape.as_compound().map_or(1, |s| s.shapes().len());
        println!("connected U decomposition pieces={count}");
        assert!((2..=16).contains(&count));
        assert!(decomposed_mesh(&points, &faces[..faces.len() - 1]).is_err());
    }

    #[test]
    fn moving_compound_keeps_bracket_gap_around_fixed_post() {
        let (old, points, faces, _) = bracket_fixture();
        let mut bracket = old[0];
        bracket.mass_kg = Some(1.0);
        bracket.pose.position_m[2] = 0.45;
        let post = Body {
            pose: Pose {
                position_m: [0.5, 0.0, 0.0],
                rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
            mass_kg: None,
            collider: Some(BoxProxy {
                center_m: [0.0, 0.0, 0.125],
                half_m: [0.03125, 0.03125, 0.125],
            }),
        };
        let post_points: [[f32; 3]; 8] = std::array::from_fn(|i| {
            [
                if i & 1 == 0 { -0.03125 } else { 0.03125 },
                if i & 2 == 0 { -0.03125 } else { 0.03125 },
                if i & 4 == 0 { 0.0 } else { 0.25 },
            ]
        });
        let anchor = Body {
            pose: bracket.pose,
            mass_kg: None,
            collider: None,
        };
        let identity = Pose {
            position_m: [0.0; 3],
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        };
        let joints = [Joint {
            endpoints: [2, 1],
            frames: [identity; 2],
            kind: JointKind::Prismatic { metres: None },
        }];
        let mut parts = [post, bracket, anchor];
        let run = |parts: &[Body], compound| {
            let pts = [Some(post_points.as_slice()), Some(points.as_slice()), None];
            let fs = [Some(&faces[..12]), Some(faces.as_slice()), None];
            let mut world = if compound {
                AssemblyWorld::new_with_moving_compounds(parts, &joints, true, 0.6, &pts, &fs)
            } else {
                AssemblyWorld::new_with_fixed_meshes(
                    parts,
                    &joints,
                    true,
                    0.6,
                    &pts,
                    &[fs[0], None, None],
                )
            }
            .unwrap();
            for _ in 0..480 {
                world.step().unwrap();
            }
            world.frame()
        };
        let box_like = run(&parts, false).bodies[1].position_m[2];
        let compound = run(&parts, true).bodies[1].position_m[2];
        assert!((0.235..0.26).contains(&box_like), "{box_like}");
        assert!((-0.012..0.02).contains(&compound), "{compound}");
        // Same vertical slide, move the post under a solid bar.
        parts[0].pose.position_m[1] = 0.1875;
        let hit = run(&parts, true).bodies[1].position_m[2];
        assert!((0.235..0.26).contains(&hit), "{hit}");
        println!(
            "Moving bracket: single hull={box_like:.6} m compound gap={compound:.6} m solid bar={hit:.6} m"
        );
    }

    #[test]
    fn decomposed_connected_bracket_moves_around_fixed_post() {
        let (old, _, post_faces, _) = bracket_fixture();
        let (points, faces) = connected_u_mesh();
        let mut bracket = old[0];
        bracket.mass_kg = Some(1.0);
        bracket.pose.position_m[2] = 0.45;
        let post = Body {
            pose: Pose {
                position_m: [0.5, 0.0, 0.0],
                rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
            mass_kg: None,
            collider: Some(BoxProxy {
                center_m: [0.0, 0.0, 0.125],
                half_m: [0.03125, 0.03125, 0.125],
            }),
        };
        let post_points: [[f32; 3]; 8] = std::array::from_fn(|i| {
            [
                if i & 1 == 0 { -0.03125 } else { 0.03125 },
                if i & 2 == 0 { -0.03125 } else { 0.03125 },
                if i & 4 == 0 { 0.0 } else { 0.25 },
            ]
        });
        let anchor = Body {
            pose: bracket.pose,
            mass_kg: None,
            collider: None,
        };
        let identity = Pose {
            position_m: [0.0; 3],
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        };
        let joints = [Joint {
            endpoints: [2, 1],
            frames: [identity; 2],
            kind: JointKind::Prismatic { metres: None },
        }];
        let mut parts = [post, bracket, anchor];
        let run = |parts: &[Body], compound| {
            let pts = [Some(post_points.as_slice()), Some(points.as_slice()), None];
            let fs = [Some(&post_faces[..12]), Some(faces.as_slice()), None];
            let mut world = if compound {
                AssemblyWorld::new_with_decomposition(parts, &joints, true, 0.6, &pts, &fs)
            } else {
                AssemblyWorld::new_with_fixed_meshes(
                    parts,
                    &joints,
                    true,
                    0.6,
                    &pts,
                    &[fs[0], None, None],
                )
            }
            .unwrap();
            for _ in 0..480 {
                world.step().unwrap();
            }
            world.frame()
        };
        let box_like = run(&parts, false).bodies[1].position_m[2];
        let pts = [Some(post_points.as_slice()), Some(points.as_slice()), None];
        let fs = [Some(&post_faces[..12]), Some(faces.as_slice()), None];
        let cold_start = std::time::Instant::now();
        let mut cold =
            AssemblyWorld::new_with_decomposition(&parts, &joints, true, 0.6, &pts, &fs).unwrap();
        let cold_ms = cold_start.elapsed().as_secs_f64() * 1000.0;
        let initial = cold.frame();
        for _ in 0..480 {
            cold.step().unwrap();
        }
        let first = cold.frame();
        let compound = first.bodies[1].position_m[2];
        let warm_start = std::time::Instant::now();
        let mut restarted = cold.restart(&[None, Some(1.0), None], true, 0.6).unwrap();
        let warm_ms = warm_start.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(restarted.frame(), initial);
        for i in 0..2 {
            assert!(std::sync::Arc::ptr_eq(
                &cold.prepared[i].as_ref().unwrap().shape.0,
                &restarted.prepared[i].as_ref().unwrap().shape.0
            ));
        }
        assert_eq!(cold.frame(), first);
        for _ in 0..480 {
            restarted.step().unwrap();
        }
        assert_eq!(first, restarted.frame());
        assert_eq!(first, run(&parts, true)); // independent fresh rebuild
        let heavier = cold.restart(&[None, Some(2.0), None], true, 0.3).unwrap();
        assert_eq!(heavier.frame().ticks, 0);
        assert!((heavier.bodies[heavier.handles[1]].mass() - 2.0).abs() < 1e-9);
        assert!(std::sync::Arc::ptr_eq(
            &cold.prepared[1].as_ref().unwrap().shape.0,
            &heavier.prepared[1].as_ref().unwrap().shape.0
        ));
        assert!(
            cold.restart(&[Some(1.0), Some(1.0), None], true, 0.6)
                .is_err()
        );
        assert!(cold.restart(&[None, Some(0.0), None], true, 0.6).is_err());
        assert!(
            cold.restart(&[None, Some(1.0), None], true, f64::NAN)
                .is_err()
        );
        assert_eq!(cold.frame(), first);
        println!(
            "decomposed bracket cold={cold_ms:.3} ms restart={warm_ms:.3} ms replay_ticks=480"
        );
        assert!((0.235..0.26).contains(&box_like), "{box_like}");
        assert!((-0.025..0.05).contains(&compound), "{compound}");
        // Same vertical slide, move the post under a solid bar.
        parts[0].pose.position_m[1] = 0.1875;
        let hit = run(&parts, true).bodies[1].position_m[2];
        assert!((0.21..0.29).contains(&hit), "{hit}");
        println!(
            "Decomposed connected bracket: single hull={box_like:.6} m compound gap={compound:.6} m solid bar={hit:.6} m"
        );
    }

    #[test]
    fn orthogonal_connected_bracket_moves_around_fixed_post() {
        let (old, _, post_faces, _) = bracket_fixture();
        let (points, faces) = connected_u_mesh();
        let mut bracket = old[0];
        bracket.mass_kg = Some(1.0);
        bracket.pose.position_m[2] = 0.45;
        let post = Body {
            pose: Pose {
                position_m: [0.5, 0.0, 0.0],
                rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            },
            mass_kg: None,
            collider: Some(BoxProxy {
                center_m: [0.0, 0.0, 0.125],
                half_m: [0.03125, 0.03125, 0.125],
            }),
        };
        let post_points: [[f32; 3]; 8] = std::array::from_fn(|i| {
            [
                if i & 1 == 0 { -0.03125 } else { 0.03125 },
                if i & 2 == 0 { -0.03125 } else { 0.03125 },
                if i & 4 == 0 { 0.0 } else { 0.25 },
            ]
        });
        let anchor = Body {
            pose: bracket.pose,
            mass_kg: None,
            collider: None,
        };
        let identity = Pose {
            position_m: [0.0; 3],
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
        };
        let joints = [Joint {
            endpoints: [2, 1],
            frames: [identity; 2],
            kind: JointKind::Prismatic { metres: None },
        }];
        let mut parts = [post, bracket, anchor];
        let run = |parts: &[Body], compound| {
            let pts = [Some(post_points.as_slice()), Some(points.as_slice()), None];
            let fs = [Some(&post_faces[..12]), Some(faces.as_slice()), None];
            let mut world = if compound {
                AssemblyWorld::new_with_orthogonal_cells(parts, &joints, true, 0.6, &pts, &fs)
            } else {
                AssemblyWorld::new_with_fixed_meshes(
                    parts,
                    &joints,
                    true,
                    0.6,
                    &pts,
                    &[fs[0], None, None],
                )
            }
            .unwrap();
            for _ in 0..480 {
                world.step().unwrap();
            }
            world.frame()
        };
        let box_like = run(&parts, false).bodies[1].position_m[2];
        let first = run(&parts, true);
        let compound = first.bodies[1].position_m[2];
        assert_eq!(first, run(&parts, true));
        assert!((0.235..0.26).contains(&box_like), "{box_like}");
        assert!((-0.025..0.05).contains(&compound), "{compound}");
        // Same vertical slide, move the post under a solid bar.
        parts[0].pose.position_m[1] = 0.1875;
        let hit = run(&parts, true).bodies[1].position_m[2];
        assert!((0.21..0.29).contains(&hit), "{hit}");
        println!(
            "Orthogonal connected bracket: single hull={box_like:.6} m compound gap={compound:.6} m solid bar={hit:.6} m"
        );
    }

    #[test]
    fn restart_rechecks_floor_and_mass_without_mutating_the_previous_world() {
        let (mut parts, _, _) = contact_fixture();
        parts[1].pose.position_m[2] = 0.01;
        let mut source = AssemblyWorld::new(&parts, &[], false, 0.6).unwrap();
        source.step().unwrap();
        let before = source.frame();
        assert!(source.restart(&[None, Some(0.4)], true, 0.6).is_err());
        assert_eq!(source.frame(), before);
        let mut restarted = source.restart(&[None, Some(0.8)], false, 0.2).unwrap();
        let mut changed = parts;
        changed[1].mass_kg = Some(0.8);
        let mut fresh = AssemblyWorld::new(&changed, &[], false, 0.2).unwrap();
        assert_eq!(fresh.frame(), restarted.frame());
        fresh.impulse(1, [0.05, 0.0, 0.0]).unwrap();
        restarted.impulse(1, [0.05, 0.0, 0.0]).unwrap();
        for _ in 0..24 {
            fresh.step().unwrap();
            restarted.step().unwrap();
        }
        assert_eq!(fresh.frame(), restarted.frame());
        assert_eq!(source.frame(), before);
    }

    #[test]
    fn moving_compounds_reject_open_and_overlapping_islands() {
        let (_, points, faces, _) = bracket_fixture();
        let points: Vec<_> = points
            .into_iter()
            .map(|p| Point::from(p.map(f64::from)))
            .collect();
        assert!(moving_island_compound(&points, &faces).is_ok());
        assert!(moving_island_compound(&points, &faces[..faces.len() - 1]).is_err());
        let mut overlap = points.clone();
        // Shift the right bar into the left bar's bounds.
        for p in &mut overlap[8..16] {
            p.x -= 0.375;
        }
        assert!(moving_island_compound(&overlap, &faces).is_err());
    }

    #[test]
    fn fixed_mesh_mode_rejects_missing_degenerate_out_of_range_and_moving_faces() {
        let (parts, points, faces, cube) = bracket_fixture();
        let build = |f: &[Option<&[[u32; 3]]>]| {
            AssemblyWorld::new_with_fixed_meshes(
                &parts,
                &[],
                true,
                0.6,
                &[Some(&points), Some(&cube)],
                f,
            )
        };
        assert!(build(&[None, None]).is_err());
        assert!(build(&[Some(&faces), Some(&[[0, 1, 2]])]).is_err());
        assert!(build(&[Some(&[[0, 1, 99]]), None]).is_err());
        assert!(build(&[Some(&[[0, 0, 1]]), None]).is_err());
        assert!(build(&[Some(&[]), None]).is_err());
        let excess = vec![[0, 1, 2]; MAX_FIXED_TRIANGLES + 1];
        assert!(build(&[Some(&excess), None]).is_err());
    }

    #[test]
    fn rejects_invalid_hulls_without_box_fallback() {
        let (parts, prism, cube) = contact_fixture();
        assert!(AssemblyWorld::new_with_hulls(&parts, &[], true, 0.6, &[Some(&prism)]).is_err());
        assert!(
            AssemblyWorld::new_with_hulls(&parts, &[], true, 0.6, &[None, Some(&cube)]).is_err()
        );
        let mut bad = prism;
        bad[1][0] = f32::NAN;
        assert!(
            AssemblyWorld::new_with_hulls(&parts, &[], true, 0.6, &[Some(&bad), Some(&cube)])
                .is_err()
        );
        let flat = [
            [0.0, 0.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.0, 0.5, 0.0],
            [0.5, 0.5, 0.0],
        ];
        assert!(
            AssemblyWorld::new_with_hulls(&parts, &[], true, 0.6, &[Some(&flat), Some(&cube)])
                .is_err()
        );
        let excess = vec![[0.0; 3]; MAX_HULL_POINTS + 1];
        assert!(
            AssemblyWorld::new_with_hulls(&parts, &[], true, 0.6, &[Some(&excess), Some(&cube)])
                .is_err()
        );
    }
}
