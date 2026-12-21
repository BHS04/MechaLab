//! Bounded native assembly dynamics. This module has no CAD, device, or network I/O.
use rapier3d_f64::{
    na::{Quaternion, Translation3, UnitQuaternion},
    prelude::*,
};

use crate::native_3d::{EPISODE_STEPS, MAX_VOLTS, Pose, STEP_S, Setup, circuit_step};

pub const MAX_BODIES: usize = 24;
pub const MAX_JOINTS: usize = 48;
const FRAME_ERROR_M: f64 = 1.0e-4;
const FRAME_ERROR_RAD: f64 = 1.0e-3;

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
    pub ticks: u32,
    pub bodies: Vec<Pose>,
    pub joint_coordinate: Vec<f64>,
    pub active_contacts: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveSample {
    pub current_a: f64,
    pub back_emf_v: f64,
    pub torque_nm: f64,
}

struct Drive {
    joint: usize,
    volts: f64,
    sample: DriveSample,
}

pub struct AssemblyWorld {
    pipeline: PhysicsPipeline,
    settings: IntegrationParameters,
    islands: IslandManager,
    broad: DefaultBroadPhase,
    narrow: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    joints: ImpulseJointSet,
    multibody: MultibodyJointSet,
    ccd: CCDSolver,
    handles: Vec<RigidBodyHandle>,
    relations: Vec<([usize; 2], [Isometry<f64>; 2], JointKind)>,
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

impl AssemblyWorld {
    pub fn new(
        parts: &[Body],
        links: &[Joint],
        floor: bool,
        friction: f64,
    ) -> Result<Self, String> {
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
        if floor {
            colliders.insert(
                ColliderBuilder::cuboid(50.0, 50.0, 0.1)
                    .translation(vector![0.0, 0.0, -0.1])
                    .friction(friction)
                    .build(),
            );
        }
        for (i, body) in parts.iter().enumerate() {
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
                let [x, y, z] = box_.half_m;
                let c = ColliderBuilder::cuboid(x, y, z)
                    .translation(Vector::from(box_.center_m))
                    .friction(friction)
                    .mass(body.mass_kg.unwrap_or(1.0))
                    .build();
                let aabb = c.shape().compute_aabb(
                    &(pose
                        * Isometry::translation(
                            box_.center_m[0],
                            box_.center_m[1],
                            box_.center_m[2],
                        )),
                );
                if floor && body.mass_kg.is_some() && aabb.mins.z < -FRAME_ERROR_M {
                    return Err(format!(
                        "moving body {} starts below the simulation floor",
                        i + 1
                    ));
                }
                colliders.insert_with_parent(c, handle, &mut bodies);
            }
            handles.push(handle);
        }
        let mut joints = ImpulseJointSet::new();
        let mut relations = Vec::with_capacity(links.len());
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
            if ra == rb {
                return Err(fail(
                    "closed loops or repeated constraints are not yet supported",
                ));
            }
            components[rb] = ra;
            let rf = [
                isometry(spec.frames[0]).map_err(fail)? * basis,
                isometry(spec.frames[1]).map_err(fail)? * basis,
            ];
            verify_joint(
                spec.kind,
                *bodies[handles[a]].position() * rf[0],
                *bodies[handles[b]].position() * rf[1],
            )
            .map_err(fail)?;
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
            joints.insert(handles[a], handles[b], builder, true);
            relations.push((spec.endpoints, rf, spec.kind));
        }
        Ok(Self {
            pipeline: PhysicsPipeline::new(),
            settings: IntegrationParameters {
                dt: STEP_S,
                ..Default::default()
            },
            islands: IslandManager::new(),
            broad: DefaultBroadPhase::new(),
            narrow: NarrowPhase::new(),
            bodies,
            colliders,
            joints,
            multibody: MultibodyJointSet::new(),
            ccd: CCDSolver::new(),
            handles,
            relations,
            ticks: 0,
            faulted: false,
            drive: None,
        })
    }

    /// A bounded educational test impulse applied to a selected simulated body.
    pub fn impulse(&mut self, index: usize, ns: [f64; 3]) -> Result<(), &'static str> {
        if self.faulted || self.ticks >= EPISODE_STEPS || ns.iter().any(|v| !bounded(*v, -4.0, 4.0))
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
        if !(-MAX_VOLTS..=MAX_VOLTS).contains(&volts) {
            return Err("test motor voltage is outside the simulation rails");
        }
        let Some(joint) = joint else {
            self.drive = None;
            return Ok(());
        };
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
            &vector![0.0, 0.0, -9.81],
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
        Ok(())
    }

    pub fn frame(&self) -> Frame {
        Frame {
            drive: self.drive.as_ref().map(|drive| drive.sample),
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
        }
    }
}
