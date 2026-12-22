//! In-process 3-D dynamics for the bounded, simulation-only rover workbench.
use rapier3d_f64::{na::Unit, prelude::*};

pub const STEP_S: f64 = 1.0 / 240.0;
pub const EPISODE_STEPS: u32 = 7_200;
pub const MAX_VOLTS: f64 = 12.0;

#[derive(Clone, Copy, Debug)]
pub struct Setup {
    pub start_m: [f64; 3],
    /// [rear, front], expressed in chassis-local metres; positive Y spin.
    pub axles_m: [[f64; 3]; 2],
    pub chassis_half_m: [f64; 3],
    pub chassis_kg: f64,
    pub wheel_radius_m: f64,
    pub wheel_half_width_m: f64,
    pub wheel_kg: f64,
    pub friction: f64,
    pub series_ohm: f64,
    pub winding_ohm: f64,
    pub winding_h: f64,
    pub motor_constant_si: f64,
    pub drag_nm_per_rad_s: f64,
}

impl Default for Setup {
    fn default() -> Self {
        Self {
            start_m: [0.0, 0.0, 0.25],
            axles_m: [[-0.2, 0.0, -0.08], [0.2, 0.0, -0.08]],
            chassis_half_m: [0.28, 0.14, 0.06],
            chassis_kg: 2.0,
            wheel_radius_m: 0.12,
            wheel_half_width_m: 0.03,
            wheel_kg: 0.25,
            friction: 0.9,
            series_ohm: 0.6,
            winding_ohm: 2.0,
            winding_h: 0.02,
            motor_constant_si: 0.06,
            drag_nm_per_rad_s: 0.001,
        }
    }
}

impl Setup {
    /// Conservative initial box overlap only; adjacent self-contact is not run.
    pub fn adjacent_bounds_overlap(self) -> [bool; 2] {
        let limits = [
            self.wheel_radius_m,
            self.wheel_half_width_m,
            self.wheel_radius_m,
        ];
        self.axles_m.map(|axle| {
            axle.iter()
                .zip(self.chassis_half_m)
                .zip(limits)
                .all(|((&center, chassis), wheel)| center.abs() <= chassis + wheel)
        })
    }

    fn validate(self) -> Result<(), &'static str> {
        let in_range = |x: f64, a, b| (a..=b).contains(&x);
        if !self.start_m.iter().all(|x| in_range(*x, -10.0, 10.0))
            || !self
                .axles_m
                .iter()
                .flatten()
                .all(|x| in_range(*x, -2.0, 2.0))
            || !self.chassis_half_m.iter().all(|x| in_range(*x, 0.01, 1.5))
            || !in_range(self.wheel_radius_m, 0.015, 0.6)
            || !in_range(self.wheel_half_width_m, 0.005, 0.5)
            || !in_range(self.wheel_kg, 0.01, 10.0)
            || !in_range(self.chassis_kg, 0.1, 50.0)
            || !in_range(self.friction, 0.0, 2.0)
        {
            return Err("dimensions, positions, mass or friction outside the 3D bench bounds");
        }
        if self.axles_m[0][0] >= self.axles_m[1][0]
            || self
                .axles_m
                .iter()
                .any(|a| self.start_m[2] + a[2] + 1.0e-7 < self.wheel_radius_m)
            || self.start_m[2] < self.chassis_half_m[2]
        {
            return Err("rear/front order or initial floor separation is invalid");
        }
        if !in_range(self.series_ohm, 0.05, 10.0)
            || !in_range(self.winding_ohm, 0.5, 10.0)
            || !in_range(self.winding_h, 0.001, 0.1)
            || !in_range(self.motor_constant_si, 0.01, 0.12)
            || !in_range(self.drag_nm_per_rad_s, 0.0, 0.02)
        {
            return Err("motor or circuit parameters outside the 3D bench bounds");
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub position_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub ticks: u32,
    pub chassis: Pose,
    pub wheels: [Pose; 2],
    pub chassis_velocity_m_s: [f64; 3],
    pub wheel_contacts: [bool; 2],
    pub current_a: f64,
    pub motor_terminal_v: f64,
    pub back_emf_v: f64,
    pub rear_speed_rad_s: f64,
    pub rear_torque_nm: f64,
}

pub struct World {
    setup: Setup,
    pipeline: PhysicsPipeline,
    parameters: IntegrationParameters,
    islands: IslandManager,
    broad: DefaultBroadPhase,
    narrow: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    joints: ImpulseJointSet,
    multibody: MultibodyJointSet,
    ccd: CCDSolver,
    chassis: RigidBodyHandle,
    wheels: [RigidBodyHandle; 2],
    floor: ColliderHandle,
    tyres: [ColliderHandle; 2],
    ticks: u32,
    electrical: [f64; 5],
    faulted: bool,
}

impl World {
    pub fn new(setup: Setup) -> Result<Self, &'static str> {
        setup.validate()?;
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let mut joints = ImpulseJointSet::new();
        // The saved demo visually overlaps adjacent parts. Do not interpret
        // this proxy dynamics run as an adjacent-part interference check.
        let floor_groups = InteractionGroups::new(Group::GROUP_1, Group::GROUP_2);
        let moving_groups = InteractionGroups::new(Group::GROUP_2, Group::GROUP_1);
        let floor = colliders.insert(
            ColliderBuilder::cuboid(50.0, 50.0, 0.1)
                .translation(vector![0.0, 0.0, -0.1])
                .friction(setup.friction)
                .collision_groups(floor_groups)
                .build(),
        );
        let start = Vector::from(setup.start_m);
        let chassis = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(start)
                .can_sleep(false)
                .ccd_enabled(true)
                .build(),
        );
        let [x, y, z] = setup.chassis_half_m;
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(x, y, z)
                .friction(setup.friction)
                .mass(setup.chassis_kg)
                .collision_groups(moving_groups)
                .build(),
            chassis,
            &mut bodies,
        );
        let parts = setup.axles_m.map(|offset| {
            let wheel = bodies.insert(
                RigidBodyBuilder::dynamic()
                    .translation(start + Vector::from(offset))
                    .can_sleep(false)
                    .ccd_enabled(true)
                    .build(),
            );
            let tyre = colliders.insert_with_parent(
                ColliderBuilder::cylinder(setup.wheel_half_width_m, setup.wheel_radius_m)
                    .friction(setup.friction)
                    .mass(setup.wheel_kg)
                    .collision_groups(moving_groups)
                    .build(),
                wheel,
                &mut bodies,
            );
            joints.insert(
                chassis,
                wheel,
                RevoluteJointBuilder::new(Unit::new_unchecked(vector![0.0, 1.0, 0.0]))
                    .local_anchor1(Point::from(offset))
                    .local_anchor2(Point::origin()),
                true,
            );
            (wheel, tyre)
        });
        Ok(Self {
            setup,
            pipeline: PhysicsPipeline::new(),
            parameters: IntegrationParameters {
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
            chassis,
            wheels: parts.map(|p| p.0),
            floor,
            tyres: parts.map(|p| p.1),
            ticks: 0,
            electrical: [0.0; 5],
            faulted: false,
        })
    }

    pub fn setup(&self) -> Setup {
        self.setup
    }

    /// Instantaneous mechanical shaft speed at the current solver tick.
    /// Sample::rear_speed_rad_s instead records the speed used by the last circuit step.
    pub fn rear_shaft_speed_rad_s(&self) -> f64 {
        let chassis = &self.bodies[self.chassis];
        let axis = chassis.rotation() * vector![0.0, 1.0, 0.0];
        (self.bodies[self.wheels[0]].angvel() - chassis.angvel()).dot(&axis)
    }

    /// Voltage and side load are solely solver inputs; no physical endpoints.
    pub fn step(&mut self, voltage_v: f64, lateral_force_n: f64) -> Result<Sample, &'static str> {
        if self.faulted || self.ticks >= EPISODE_STEPS {
            return Err("simulation paused at its episode limit or a fault; reset to continue");
        }
        if !(-MAX_VOLTS..=MAX_VOLTS).contains(&voltage_v)
            || !(-2.0..=2.0).contains(&lateral_force_n)
        {
            return Err("voltage or side force outside the bounded simulation range");
        }
        let chassis = &self.bodies[self.chassis];
        let world_axis = chassis.rotation() * vector![0.0, 1.0, 0.0];
        let speed = self.rear_shaft_speed_rad_s();
        self.electrical = circuit_step(self.setup, self.electrical[0], speed, voltage_v)
            .inspect_err(|_| self.faulted = true)?;
        let torque = self.electrical[4];
        let chassis = &mut self.bodies[self.chassis];
        chassis.reset_torques(false);
        chassis.reset_forces(false);
        chassis.add_torque(-world_axis * torque, true);
        chassis.add_force(vector![0.0, lateral_force_n, 0.0], true);
        let rear = &mut self.bodies[self.wheels[0]];
        rear.reset_torques(false);
        rear.add_torque(world_axis * torque, true);
        self.pipeline.step(
            &vector![0.0, 0.0, -9.81],
            &self.parameters,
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
        if [self.chassis, self.wheels[0], self.wheels[1]]
            .iter()
            .any(|h| {
                let b = &self.bodies[*h];
                b.translation().iter().any(|x| !(-45.0..=45.0).contains(x))
                    || b.linvel().iter().any(|x| !(-30.0..=30.0).contains(x))
                    || b.rotation().coords.iter().any(|x| !x.is_finite())
            })
        {
            self.faulted = true;
            return Err("a rigid body left the simulation envelope");
        }
        Ok(self.sample())
    }

    pub fn sample(&self) -> Sample {
        let pose = |handle| {
            let part: &RigidBody = &self.bodies[handle];
            let q = part.rotation().quaternion();
            Pose {
                position_m: (*part.translation()).into(),
                rotation_xyzw: [q.i, q.j, q.k, q.w],
            }
        };
        Sample {
            ticks: self.ticks,
            chassis: pose(self.chassis),
            wheels: self.wheels.map(pose),
            chassis_velocity_m_s: (*self.bodies[self.chassis].linvel()).into(),
            wheel_contacts: self.tyres.map(|tyre| {
                self.narrow
                    .contact_pair(tyre, self.floor)
                    .is_some_and(|pair| pair.has_any_active_contact)
            }),
            current_a: self.electrical[0],
            motor_terminal_v: self.electrical[1],
            back_emf_v: self.electrical[2],
            rear_speed_rad_s: self.electrical[3],
            rear_torque_nm: self.electrical[4],
        }
    }
}

/// Explicit sample-and-hold series DC approximation shared by native scenes.
pub(crate) fn circuit_step(
    c: Setup,
    previous: f64,
    speed: f64,
    voltage: f64,
) -> Result<[f64; 5], &'static str> {
    let resistance = c.series_ohm + c.winding_ohm;
    let emf = c.motor_constant_si * speed;
    let equilibrium = (voltage - emf) / resistance;
    let current =
        previous + (equilibrium - previous) * -(-resistance * STEP_S / c.winding_h).exp_m1();
    let torque = c.motor_constant_si * current - c.drag_nm_per_rad_s * speed;
    if !speed.is_finite() || speed.abs() > 600.0 || !torque.is_finite() || torque.abs() > 5.0 {
        return Err("motor state left the simulation envelope");
    }
    Ok([
        current,
        voltage - c.series_ohm * current,
        emf,
        speed,
        torque,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(friction: f64, voltage: f64, side_force: f64) -> Sample {
        let mut world = World::new(Setup {
            friction,
            ..Setup::default()
        })
        .unwrap();
        for _ in 0..240 {
            world.step(0.0, 0.0).unwrap();
        }
        assert!(world.sample().wheel_contacts.iter().all(|x| *x));
        for _ in 0..480 {
            world.step(voltage, side_force).unwrap();
        }
        world.sample()
    }

    #[test]
    fn couples_real_3d_traction_and_circuit_with_repeatable_steps() {
        let forward = run(0.9, 6.0, 0.0);
        let reverse = run(0.9, -6.0, 0.0);
        let slip = run(0.0, 6.0, 0.0);
        let lateral = run(0.0, 0.0, 0.4);
        assert!(forward.chassis.position_m[0] > 0.1, "{forward:?}");
        assert!(reverse.chassis.position_m[0] < -0.1, "{reverse:?}");
        assert!(slip.chassis.position_m[0].abs() < 0.05, "{slip:?}");
        assert!(lateral.chassis.position_m[1] > 0.05, "{lateral:?}");
        assert!(
            forward.back_emf_v > 0.05 && forward.current_a < 6.0 / 2.6 - 0.02,
            "{forward:?}"
        );
        assert_eq!(forward, run(0.9, 6.0, 0.0));
    }

    #[test]
    fn rejects_invalid_inputs_without_advancing() {
        assert!(
            World::new(Setup {
                winding_h: f64::NAN,
                ..Setup::default()
            })
            .is_err()
        );
        let mut world = World::new(Setup::default()).unwrap();
        let initial = world.sample();
        assert!(world.step(f64::INFINITY, 0.0).is_err());
        assert!(world.step(0.0, 3.0).is_err());
        assert_eq!(initial, world.sample());
    }
}
