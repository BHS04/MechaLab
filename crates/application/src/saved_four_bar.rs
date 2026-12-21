//! Read-only adapter from a deliberately narrow saved 4R assembly to the
//! analytical four-bar solver. Bind again after the project revision changes.
//! The returned transforms are working-preview poses, not document commands.

use std::collections::{HashMap, HashSet};

use mecha_domain::{
    AssemblyJoint, Component, JointType, ProjectDocument, ReferenceFrame, Transform,
};
use mecha_kinematics::{
    AssemblyBranch, FourBarDimensions, FourBarError, FourBarSolution, FourBarSolver,
};
use thiserror::Error;
use uuid::Uuid;

use crate::sketch_placement::{RigidTransform, SketchPlacementError};

const PIVOT_TOLERANCE_M: f64 = 1.0e-7;
const AXIS_SINE_TOLERANCE: f64 = 1.0e-6;
const MIN_LINK_LENGTH_M: f64 = 1.0e-6;
const MAX_PARENT_DEPTH: usize = 512;

type Point = [f64; 3];

#[derive(Debug, Error)]
pub enum SavedFourBarError {
    #[error("invalid saved project: {0}")]
    InvalidProject(String),
    #[error("select four distinct joint IDs including the drive joint")]
    InvalidSelection,
    #[error("joint {0} does not exist")]
    MissingJoint(Uuid),
    #[error("body {0} does not exist")]
    MissingBody(Uuid),
    #[error("reference frame {0} does not exist")]
    MissingFrame(Uuid),
    #[error("component {0} does not exist")]
    MissingComponent(Uuid),
    #[error("joint {0} is not a revolute joint")]
    UnsupportedJoint(Uuid),
    #[error("joint {0} has saved limits; this preview does not infer the limit zero convention")]
    UnsupportedLimits(Uuid),
    #[error("the selected joints must form one simple four-link closed loop")]
    NotFourBar,
    #[error("the loop must have exactly one grounded body, at one endpoint of the drive joint")]
    InvalidGround,
    #[error("joint {0} also constrains a selected link; select an isolated supported loop")]
    ExtraJoint(Uuid),
    #[error(
        "each link must have one distinct leaf component, with all links sharing one immediate parent (or all root-level)"
    )]
    UnsupportedComponentLayout,
    #[error("component hierarchy exceeds the 512-level rigid preview limit")]
    ParentDepth,
    #[error("component/frame {id} is not a supported rigid transform: {source}")]
    NonRigid {
        id: Uuid,
        source: SketchPlacementError,
    },
    #[error("joint {0} does not have coincident mating-frame origins")]
    MisalignedPivot(Uuid),
    #[error("joint {0} axes are not parallel to the loop plane normal")]
    MisalignedAxis(Uuid),
    #[error("joint {0} lies outside the loop plane")]
    NonPlanar(Uuid),
    #[error("the saved four-bar requires finite pivot distances of at least one micrometre")]
    InvalidPivotDistance,
    #[error(
        "the saved mechanism is at a toggle; move the authored pose off the toggle before binding its branch"
    )]
    AmbiguousAuthoredBranch,
    #[error("the analytical solver could not reproduce the authored four-bar pose")]
    AuthoredPoseMismatch,
    #[error("the calculated preview pose is not finite")]
    NonFinitePreview,
    #[error(transparent)]
    Solve(#[from] FourBarError),
}

/// A frozen, validated view of one explicitly selected 4R loop.
#[derive(Clone, Debug)]
pub struct SavedFourBar {
    project_id: Uuid,
    joint_ids: [Uuid; 4],
    links: [Link; 4],
    parent_world: RigidTransform,
    plane: LoopPlane,
    authored_pivots_m: [[f64; 2]; 4],
    authored_angles_rad: [f64; 4],
    solver: FourBarSolver,
    branch: AssemblyBranch,
}

#[derive(Clone, Copy, Debug)]
struct Link {
    body_id: Uuid,
    component_id: Uuid,
    local: RigidTransform,
    world: RigidTransform,
}

#[derive(Clone, Copy, Debug)]
struct LoopPlane {
    origin: Point,
    x: Point,
    y: Point,
    normal: Point,
}

/// One rigid pose. Use the parent-relative transform for a drawing overlay
/// that traverses component hierarchy. Never persist it as part of preview.
#[derive(Clone, Debug, PartialEq)]
pub struct SavedFourBarLinkPose {
    pub body_id: Uuid,
    pub component_id: Uuid,
    pub local_transform: Transform,
    pub project_pose: RigidTransform,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SavedFourBarPreview {
    pub project_id: Uuid,
    /// In ring order: ground/crank, crank/coupler, coupler/rocker, rocker/ground.
    pub joint_ids: [Uuid; 4],
    /// Ring-order pivots in project coordinates.
    pub world_pivots_m: [Point; 4],
    /// Ground, crank, coupler and rocker, in that order.
    pub link_poses: [SavedFourBarLinkPose; 4],
    pub solution: FourBarSolution,
}

impl SavedFourBar {
    /// Bind four joint IDs, in any order. The driver must join ground to crank.
    /// Global document validation is followed by stricter planar-preview gates.
    /// This first adapter supports aligned-frame revolute joints without limits,
    /// and isolated sibling/root leaf components with one uniquely grounded link.
    pub fn bind(
        project: &ProjectDocument,
        selected_joint_ids: [Uuid; 4],
        drive_joint_id: Uuid,
    ) -> Result<Self, SavedFourBarError> {
        mecha_project::validate_project(project)
            .map_err(|error| SavedFourBarError::InvalidProject(error.to_string()))?;
        let selected: HashSet<_> = selected_joint_ids.into_iter().collect();
        if selected.len() != 4 || !selected.contains(&drive_joint_id) {
            return Err(SavedFourBarError::InvalidSelection);
        }

        let joints_by_id: HashMap<_, _> = project
            .joints
            .iter()
            .map(|joint| (joint.id, joint))
            .collect();
        let mut joints = Vec::with_capacity(4);
        for id in selected_joint_ids {
            let joint = joints_by_id
                .get(&id)
                .copied()
                .ok_or(SavedFourBarError::MissingJoint(id))?;
            if joint.kind != JointType::Revolute {
                return Err(SavedFourBarError::UnsupportedJoint(id));
            }
            if joint.limits.is_some() {
                return Err(SavedFourBarError::UnsupportedLimits(id));
            }
            joints.push(joint);
        }
        let bodies_by_id: HashMap<_, _> =
            project.bodies.iter().map(|body| (body.id, body)).collect();
        let selected_bodies: HashSet<_> = joints
            .iter()
            .flat_map(|joint| [joint.body_a_id, joint.body_b_id])
            .collect();
        if selected_bodies.len() != 4 {
            return Err(SavedFourBarError::NotFourBar);
        }
        let mut ground = None;
        for &id in &selected_bodies {
            let body = bodies_by_id
                .get(&id)
                .ok_or(SavedFourBarError::MissingBody(id))?;
            if body.grounded {
                if ground.is_some_and(|other| other != id) {
                    return Err(SavedFourBarError::InvalidGround);
                }
                ground = Some(id);
            }
        }
        let ground = ground.ok_or(SavedFourBarError::InvalidGround)?;
        let drive = joints_by_id[&drive_joint_id];
        if other_endpoint(drive, ground).is_none() {
            return Err(SavedFourBarError::InvalidGround);
        }
        let mut bodies = [ground; 4];
        let mut ring = [drive; 4];
        let mut seen_bodies = HashSet::from([ground]);
        let mut seen_joints = HashSet::new();
        let mut current = ground;
        for slot in 0..4 {
            let joint = if slot == 0 {
                drive
            } else {
                let mut next = joints.iter().copied().filter(|joint| {
                    !seen_joints.contains(&joint.id) && other_endpoint(joint, current).is_some()
                });
                let joint = next.next().ok_or(SavedFourBarError::NotFourBar)?;
                if next.next().is_some() {
                    return Err(SavedFourBarError::NotFourBar);
                }
                joint
            };
            let next_body = other_endpoint(joint, current).ok_or(SavedFourBarError::NotFourBar)?;
            if slot == 3 {
                if next_body != ground {
                    return Err(SavedFourBarError::NotFourBar);
                }
            } else if !seen_bodies.insert(next_body) {
                return Err(SavedFourBarError::NotFourBar);
            }
            bodies[slot] = current;
            ring[slot] = joint;
            seen_joints.insert(joint.id);
            current = next_body;
        }
        if let Some(joint) = project.joints.iter().find(|joint| {
            !selected.contains(&joint.id)
                && (selected_bodies.contains(&joint.body_a_id)
                    || selected_bodies.contains(&joint.body_b_id))
        }) {
            return Err(SavedFourBarError::ExtraJoint(joint.id));
        }

        let components: HashMap<_, _> = project
            .components
            .iter()
            .map(|component| (component.id, component))
            .collect();
        let mut link_components = Vec::with_capacity(4);
        let mut ids = HashSet::new();
        for id in bodies {
            let body = bodies_by_id
                .get(&id)
                .ok_or(SavedFourBarError::MissingBody(id))?;
            let component = components
                .get(&body.component_id)
                .copied()
                .ok_or(SavedFourBarError::MissingComponent(body.component_id))?;
            if !ids.insert(component.id)
                || project
                    .components
                    .iter()
                    .any(|child| child.parent_component_id == Some(component.id))
                || project
                    .bodies
                    .iter()
                    .any(|other| other.component_id == component.id && other.id != id)
            {
                return Err(SavedFourBarError::UnsupportedComponentLayout);
            }
            link_components.push(component);
        }
        let parent = link_components[0].parent_component_id;
        if link_components
            .iter()
            .any(|component| component.parent_component_id != parent)
        {
            return Err(SavedFourBarError::UnsupportedComponentLayout);
        }
        let parent_world = parent_world(&components, parent)?;
        let mut links = Vec::with_capacity(4);
        for (body_id, component) in bodies.into_iter().zip(link_components) {
            let local = checked_rigid(component.id, &component.transform)?;
            links.push(Link {
                body_id,
                component_id: component.id,
                local,
                world: parent_world.compose(local),
            });
        }
        let links: [Link; 4] = links
            .try_into()
            .map_err(|_| SavedFourBarError::NotFourBar)?;

        let frames: HashMap<_, _> = project
            .reference_frames
            .iter()
            .map(|frame| (frame.id, frame))
            .collect();
        let mut pivots = [[0.0; 3]; 4];
        let mut axes = [[[0.0; 3]; 2]; 4];
        for (index, joint) in ring.iter().enumerate() {
            // Orient each edge in loop order even when the saved A and B are swapped.
            let a_id = frame_for_body(joint, links[index].body_id);
            let b_id = frame_for_body(joint, links[(index + 1) % 4].body_id);
            let a = frame_world(&frames, links[index], a_id)?;
            let b = frame_world(&frames, links[(index + 1) % 4], b_id)?;
            if !norm(sub(a.translation_m, b.translation_m)).is_finite()
                || norm(sub(a.translation_m, b.translation_m)) > PIVOT_TOLERANCE_M
            {
                return Err(SavedFourBarError::MisalignedPivot(joint.id));
            }
            pivots[index] = add(
                a.translation_m,
                scale(sub(b.translation_m, a.translation_m), 0.5),
            );
            axes[index] = [
                unit(a.transform_vector([0.0, 0.0, 1.0]))?,
                unit(b.transform_vector([0.0, 0.0, 1.0]))?,
            ];
        }
        let ground_dir = sub(pivots[3], pivots[0]);
        let normal = axes[0][0];
        let x = unit(sub(ground_dir, scale(normal, dot(ground_dir, normal))))?;
        let y = unit(cross(normal, x))?;
        let normal = unit(cross(x, y))?;
        let plane = LoopPlane {
            origin: pivots[0],
            x,
            y,
            normal,
        };
        for (index, pivot) in pivots.iter().copied().enumerate() {
            if dot(sub(pivot, plane.origin), plane.normal).abs() > PIVOT_TOLERANCE_M {
                return Err(SavedFourBarError::NonPlanar(ring[index].id));
            }
            if axes[index]
                .iter()
                .any(|axis| norm(cross(*axis, plane.normal)) > AXIS_SINE_TOLERANCE)
            {
                return Err(SavedFourBarError::MisalignedAxis(ring[index].id));
            }
        }

        let authored_pivots_m = pivots.map(|pivot| plane.project(pivot));
        let directions = [
            sub2(authored_pivots_m[3], authored_pivots_m[0]),
            sub2(authored_pivots_m[1], authored_pivots_m[0]),
            sub2(authored_pivots_m[2], authored_pivots_m[1]),
            sub2(authored_pivots_m[2], authored_pivots_m[3]),
        ];
        let lengths = directions.map(|v| v[0].hypot(v[1]));
        if lengths
            .iter()
            .any(|length| !length.is_finite() || *length < MIN_LINK_LENGTH_M)
        {
            return Err(SavedFourBarError::InvalidPivotDistance);
        }
        let solver = FourBarSolver::new(FourBarDimensions::new(
            lengths[0], lengths[1], lengths[2], lengths[3],
        ))?;
        let authored_angles_rad = directions.map(|v| v[1].atan2(v[0]));
        let positive = solver.solve(authored_angles_rad[1], AssemblyBranch::PositiveNormal)?;
        let negative = solver.solve(authored_angles_rad[1], AssemblyBranch::NegativeNormal)?;
        let matches = |solution: &FourBarSolution| {
            let v = sub2(solution.rocker_pin_m, authored_pivots_m[2]);
            v[0].hypot(v[1]) <= PIVOT_TOLERANCE_M
        };
        let branch = match (matches(&positive), matches(&negative)) {
            (true, false) if !positive.is_singular => AssemblyBranch::PositiveNormal,
            (false, true) if !negative.is_singular => AssemblyBranch::NegativeNormal,
            (false, false) => return Err(SavedFourBarError::AuthoredPoseMismatch),
            _ => return Err(SavedFourBarError::AmbiguousAuthoredBranch),
        };

        Ok(Self {
            project_id: project.project_id,
            joint_ids: ring.map(|joint| joint.id),
            links,
            parent_world,
            plane,
            authored_pivots_m,
            authored_angles_rad,
            solver,
            branch,
        })
    }

    #[must_use]
    pub fn dimensions(&self) -> FourBarDimensions {
        self.solver.dimensions()
    }

    /// Absolute input angle relative to the authored ground-pivot line, in radians.
    #[must_use]
    pub fn authored_input_angle_rad(&self) -> f64 {
        self.authored_angles_rad[1]
    }

    #[must_use]
    pub fn branch(&self) -> AssemblyBranch {
        self.branch
    }

    /// Solve one position on the original branch. Never modifies the document.
    pub fn preview(&self, input_angle_rad: f64) -> Result<SavedFourBarPreview, SavedFourBarError> {
        let solution = self.solver.solve(input_angle_rad, self.branch)?;
        let new_pivots = [
            [0.0, 0.0],
            solution.crank_pin_m,
            solution.rocker_pin_m,
            [self.dimensions().ground_m, 0.0],
        ];
        let world_pivots_m = new_pivots.map(|pivot| self.plane.lift(pivot));
        let (input_sin, input_cos) = input_angle_rad.sin_cos();
        let angles = [
            0.0,
            input_sin.atan2(input_cos),
            solution.coupler_angle_rad,
            solution.rocker_angle_rad,
        ];
        let anchors = [0, 0, 1, 3];
        let link_poses = std::array::from_fn(|i| {
            let link = self.links[i];
            let (world, local) = if i == 0 {
                (link.world, link.local)
            } else {
                let anchor = anchors[i];
                let before_anchor = self.plane.lift(self.authored_pivots_m[anchor]);
                let delta = angles[i] - self.authored_angles_rad[i];
                let (sin, cos) = (delta * 0.5).sin_cos();
                let [x, y, z] = scale(self.plane.normal, sin);
                let rotation = RigidTransform {
                    translation_m: [0.0; 3],
                    rotation_xyzw: [x, y, z, cos],
                };
                let world = RigidTransform {
                    translation_m: add(
                        world_pivots_m[anchor],
                        rotation.transform_vector(sub(link.world.translation_m, before_anchor)),
                    ),
                    rotation_xyzw: rotation.compose(link.world).rotation_xyzw,
                };
                (world, world.relative_to(self.parent_world))
            };
            SavedFourBarLinkPose {
                body_id: link.body_id,
                component_id: link.component_id,
                local_transform: Transform {
                    position_m: local.translation_m,
                    rotation_xyzw: local.rotation_xyzw,
                    scale: [1.0; 3],
                },
                project_pose: world,
            }
        });
        if world_pivots_m.iter().flatten().any(|v| !v.is_finite())
            || link_poses.iter().any(|pose| {
                pose.local_transform
                    .position_m
                    .iter()
                    .chain(pose.local_transform.rotation_xyzw.iter())
                    .any(|v| !v.is_finite())
            })
        {
            return Err(SavedFourBarError::NonFinitePreview);
        }
        Ok(SavedFourBarPreview {
            project_id: self.project_id,
            joint_ids: self.joint_ids,
            world_pivots_m,
            link_poses,
            solution,
        })
    }
}

impl LoopPlane {
    fn project(self, p: Point) -> [f64; 2] {
        let relative = sub(p, self.origin);
        [dot(relative, self.x), dot(relative, self.y)]
    }

    fn lift(self, p: [f64; 2]) -> Point {
        add(self.origin, add(scale(self.x, p[0]), scale(self.y, p[1])))
    }
}

fn other_endpoint(joint: &AssemblyJoint, body_id: Uuid) -> Option<Uuid> {
    if joint.body_a_id == body_id {
        Some(joint.body_b_id)
    } else if joint.body_b_id == body_id {
        Some(joint.body_a_id)
    } else {
        None
    }
}

fn frame_for_body(joint: &AssemblyJoint, body_id: Uuid) -> Uuid {
    if joint.body_a_id == body_id {
        joint.frame_a_id
    } else {
        joint.frame_b_id
    }
}

fn frame_world(
    frames: &HashMap<Uuid, &ReferenceFrame>,
    link: Link,
    frame_id: Uuid,
) -> Result<RigidTransform, SavedFourBarError> {
    let frame = frames
        .get(&frame_id)
        .ok_or(SavedFourBarError::MissingFrame(frame_id))?;
    // Project validation checks the joint endpoint/frame owner relation.
    Ok(link
        .world
        .compose(checked_rigid(frame.id, &frame.transform)?))
}

fn parent_world(
    components: &HashMap<Uuid, &Component>,
    mut current: Option<Uuid>,
) -> Result<RigidTransform, SavedFourBarError> {
    let mut result = RigidTransform::IDENTITY;
    for _ in 0..MAX_PARENT_DEPTH {
        let Some(id) = current else { return Ok(result) };
        let parent = components
            .get(&id)
            .ok_or(SavedFourBarError::MissingComponent(id))?;
        result = checked_rigid(id, &parent.transform)?.compose(result);
        current = parent.parent_component_id;
    }
    if current.is_none() {
        Ok(result)
    } else {
        Err(SavedFourBarError::ParentDepth)
    }
}

fn checked_rigid(id: Uuid, transform: &Transform) -> Result<RigidTransform, SavedFourBarError> {
    let mut rigid = RigidTransform::from_transform(transform)
        .map_err(|source| SavedFourBarError::NonRigid { id, source })?;
    let length = rigid
        .rotation_xyzw
        .into_iter()
        .map(|v| v * v)
        .sum::<f64>()
        .sqrt();
    rigid.rotation_xyzw = rigid.rotation_xyzw.map(|v| v / length);
    Ok(rigid)
}

fn unit(v: Point) -> Result<Point, SavedFourBarError> {
    let length = norm(v);
    if length.is_finite() && length > 0.0 {
        Ok(scale(v, 1.0 / length))
    } else {
        Err(SavedFourBarError::InvalidPivotDistance)
    }
}

fn add(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] + b[i])
}

fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}

fn sub2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    std::array::from_fn(|i| a[i] - b[i])
}

fn scale(v: Point, s: f64) -> Point {
    v.map(|x| s * x)
}

fn dot(a: Point, b: Point) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

fn cross(a: Point, b: Point) -> Point {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(v: Point) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, ComponentKind, GeometryAsset, GeometryFormat, JointLimits, LengthUnit, UpAxis,
    };
    use mecha_project::AssetObject;

    struct TestDirectory(std::path::PathBuf);

    impl Drop for TestDirectory {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    fn mesh_backed_assembly(project: &mut ProjectDocument) -> (Uuid, [AssetObject; 2]) {
        let source =
            AssetObject::from_bytes(b"o Link\nv 0 0 0\nv 0.01 0 0\nv 0 0.01 0\nf 1 2 3\n".to_vec());
        let mut bytes = b"MLMESH01".to_vec();
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for position in [[0.0_f32; 3], [0.01, 0.0, 0.0], [0.0, 0.01, 0.0]] {
            for coordinate in position {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        let mesh = AssetObject::from_bytes(bytes);
        let id = Uuid::new_v4();
        project.geometry_assets.push(GeometryAsset {
            id,
            name: "Reference link mesh".into(),
            source_file_name: "reference-link.obj".into(),
            source_format: GeometryFormat::Obj,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
            importer: "saved-four-bar-fixture".into(),
            importer_version: "1.0.0".into(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        });
        for component in &mut project.components {
            if component.kind == ComponentKind::Placeholder {
                component.kind = ComponentKind::Part;
                component.geometry_asset_id = Some(id);
            }
        }
        (id, [source, mesh])
    }

    fn translated(position_m: Point) -> Transform {
        Transform {
            position_m,
            ..Transform::identity()
        }
    }

    fn fixture(parent: bool, branch: AssemblyBranch) -> (ProjectDocument, [Uuid; 4], Uuid) {
        let mut project = ProjectDocument::new("Saved 4R");
        let parent_id = parent.then(|| {
            let rotation = [
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
            ];
            let assembly = Component::assembly(
                "Rigid base fixture",
                Transform {
                    position_m: [0.8, -1.5, 2.25],
                    rotation_xyzw: rotation,
                    ..Transform::identity()
                },
            );
            let id = assembly.id;
            project.components.push(assembly);
            id
        });
        let solver = FourBarSolver::new(FourBarDimensions::new(0.1, 0.04, 0.09, 0.08)).unwrap();
        let rest = solver.solve(std::f64::consts::FRAC_PI_3, branch).unwrap();
        let pivots = [
            [0.0; 3],
            [rest.crank_pin_m[0], rest.crank_pin_m[1], 0.0],
            [rest.rocker_pin_m[0], rest.rocker_pin_m[1], 0.0],
            [0.1, 0.0, 0.0],
        ];
        let local_offsets = [
            [-0.005, 0.001, 0.008],
            [0.007, 0.0, 0.0],
            [0.013, 0.017, -0.014],
            [-0.011, 0.020, 0.01],
        ];

        let bodies: [Uuid; 4] = std::array::from_fn(|i| {
            let mut comp = Component::placeholder(format!("Link {i}"));
            comp.transform = translated(local_offsets[i]);
            comp.parent_component_id = parent_id;
            let body = AssemblyBody::new(format!("Body {i}"), comp.id, i == 0);
            let id = body.id;
            project.components.push(comp);
            project.bodies.push(body);
            id
        });
        let joints: [Uuid; 4] = std::array::from_fn(|i| {
            let next = (i + 1) % 4;
            let a = ReferenceFrame::new(
                format!("Pivot {i} from link {i}"),
                bodies[i],
                translated(sub(pivots[i], local_offsets[i])),
            );
            let b = ReferenceFrame::new(
                format!("Pivot {i} from link {next}"),
                bodies[next],
                translated(sub(pivots[i], local_offsets[next])),
            );
            // Reverse alternate edges to prove the graph is selected by IDs
            // and not the stored orientation or iteration order.
            let (first, second) = if i % 2 == 0 { (&b, &a) } else { (&a, &b) };
            let joint = AssemblyJoint::new(
                format!("Revolute {i}"),
                JointType::Revolute,
                first.body_id,
                second.body_id,
                first.id,
                second.id,
            );
            let id = joint.id;
            project.reference_frames.extend([a, b]);
            project.joints.push(joint);
            id
        });
        (
            project,
            [joints[2], joints[0], joints[3], joints[1]],
            joints[0],
        )
    }

    #[test]
    fn drives_selected_ids_on_a_tilted_parent_without_document_edits() {
        let (document, joints, drive) = fixture(true, AssemblyBranch::NegativeNormal);
        let original = document.clone();
        let binding = SavedFourBar::bind(&document, joints, drive).unwrap();
        assert!((binding.dimensions().ground_m - 0.1).abs() < 1.0e-12);
        assert!((binding.authored_input_angle_rad() - std::f64::consts::FRAC_PI_3).abs() < 1.0e-12);
        assert_eq!(binding.branch(), AssemblyBranch::NegativeNormal);
        let rest = binding.preview(binding.authored_input_angle_rad()).unwrap();
        let preview = binding.preview(1.5).unwrap();
        assert_eq!(preview.joint_ids[0], drive);
        assert_eq!(preview.link_poses[0], rest.link_poses[0]);
        assert_ne!(
            preview.link_poses[1].project_pose,
            rest.link_poses[1].project_pose
        );
        assert_eq!(preview, binding.preview(1.5).unwrap());
        assert_eq!(document, original);

        for id in joints {
            let j = document.joints.iter().find(|j| j.id == id).unwrap();
            let world_frame = |frame_id| {
                let f = document
                    .reference_frames
                    .iter()
                    .find(|f| f.id == frame_id)
                    .unwrap();
                let body = preview
                    .link_poses
                    .iter()
                    .find(|pose| pose.body_id == f.body_id)
                    .unwrap();
                body.project_pose
                    .compose(checked_rigid(f.id, &f.transform).unwrap())
            };
            let a = world_frame(j.frame_a_id);
            let b = world_frame(j.frame_b_id);
            assert!(norm(sub(a.translation_m, b.translation_m)) < 1.0e-10);
            assert!(
                norm(cross(
                    a.transform_vector([0.0, 0.0, 1.0]),
                    b.transform_vector([0.0, 0.0, 1.0])
                )) < 1.0e-10
            );
        }
    }

    #[test]
    fn saved_assembly_retains_binding_mesh_and_motion_through_close_and_reopen() {
        let (mut before, joints, drive) = fixture(true, AssemblyBranch::PositiveNormal);
        let (asset_id, objects) = mesh_backed_assembly(&mut before);
        let directory =
            TestDirectory(std::env::temp_dir().join(format!("saved-four-bar-{}", Uuid::new_v4())));
        std::fs::create_dir(&directory.0).unwrap();
        let path = directory.0.join("fixture.json");
        mecha_project::save_project_with_assets(&path, &before, &objects).unwrap();
        let after = mecha_project::load_project(&path).unwrap();
        let (_, loaded_mesh) = mecha_project::load_project_geometry_mesh(&path, asset_id).unwrap();
        assert_eq!(loaded_mesh, objects[1]);
        assert_eq!(before.project_id, after.project_id);
        assert_eq!(before.bodies, after.bodies);
        assert_eq!(before.joints, after.joints);
        for (a, b) in before.components.iter().zip(&after.components) {
            assert_eq!(
                (a.id, a.parent_component_id, a.geometry_asset_id),
                (b.id, b.parent_component_id, b.geometry_asset_id)
            );
            assert!(norm(sub(a.transform.position_m, b.transform.position_m)) < 1.0e-12);
        }

        let sample = |project| {
            SavedFourBar::bind(project, joints, drive)
                .unwrap()
                .preview(1.5)
                .unwrap()
        };
        let a = sample(&before);
        let b = sample(&after);
        assert_eq!(a.joint_ids, b.joint_ids);
        assert_eq!(a.solution.branch, b.solution.branch);
        for (p, q) in a.world_pivots_m.into_iter().zip(b.world_pivots_m) {
            assert!(norm(sub(p, q)) < 1.0e-12);
        }
        for (p, q) in a.link_poses.into_iter().zip(b.link_poses) {
            assert_eq!((p.body_id, p.component_id), (q.body_id, q.component_id));
            assert!(
                norm(sub(
                    p.project_pose.translation_m,
                    q.project_pose.translation_m
                )) < 1.0e-12
            );
            assert!(
                norm(sub(
                    p.project_pose.transform_vector([1.0, 1.0, 1.0]),
                    q.project_pose.transform_vector([1.0, 1.0, 1.0])
                )) < 1.0e-12
            );
        }
    }

    #[test]
    fn rejects_ambiguous_or_unsupported_bindings() {
        let (mut document, joints, drive) = fixture(false, AssemblyBranch::PositiveNormal);
        assert!(matches!(
            SavedFourBar::bind(&document, [joints[0]; 4], joints[0]),
            Err(SavedFourBarError::InvalidSelection)
        ));
        let non_ground_joint = document.joints[1].id;
        assert!(matches!(
            SavedFourBar::bind(&document, joints, non_ground_joint),
            Err(SavedFourBarError::InvalidGround)
        ));
        document.joints[0].limits = Some(JointLimits {
            minimum: -0.5,
            maximum: 0.5,
        });
        assert!(matches!(
            SavedFourBar::bind(&document, joints, drive),
            Err(SavedFourBarError::UnsupportedLimits(id)) if id == drive
        ));
        document.joints[0].limits = None;
        let mut extra = document.joints[0].clone();
        extra.id = Uuid::new_v4();
        let extra_id = extra.id;
        document.joints.push(extra);
        assert!(matches!(
            SavedFourBar::bind(&document, joints, drive),
            Err(SavedFourBarError::ExtraJoint(id)) if id == extra_id
        ));
    }

    #[test]
    fn rejects_separated_pivots_tilted_axes_and_nonrigid_parent() {
        let (mut document, joints, drive) = fixture(false, AssemblyBranch::PositiveNormal);
        let joint_id = document.joints[1].id;
        document.reference_frames[2].transform.position_m[2] += 0.0001;
        assert!(matches!(
            SavedFourBar::bind(&document, joints, drive),
            Err(SavedFourBarError::MisalignedPivot(id)) if id == joint_id
        ));
        document.reference_frames[2].transform.position_m[2] -= 0.0001;
        document.reference_frames[2].transform.rotation_xyzw = [
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        assert!(matches!(
            SavedFourBar::bind(&document, joints, drive),
            Err(SavedFourBarError::MisalignedAxis(id)) if id == joint_id
        ));
        let (mut document, joints, drive) = fixture(true, AssemblyBranch::PositiveNormal);
        document.components[0].transform.scale = [1.0, 2.0, 1.0];
        assert!(matches!(
            SavedFourBar::bind(&document, joints, drive),
            Err(SavedFourBarError::NonRigid { id, .. }) if id == document.components[0].id
        ));
    }
}
