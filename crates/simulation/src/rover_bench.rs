//! Local 2-D bench for an inert chassis and two ideal revolute wheels.
//!
//! SI units throughout. The scene is synthetic, never linked to a CAD document,
//! external control process, or hardware. Positions are +X forward, +Y up;
//! body pitch is positive counterclockwise. Wheel inputs are axle torques, not
//! vehicle commands; a positive input tends to roll that wheel forward.

use std::fmt;

use rapier2d_f64::prelude::*;

pub const STEP_S: f64 = 1.0 / 120.0;
pub const MAX_BATCH_STEPS: u32 = 120;
pub const MAX_EPISODE_STEPS: u32 = 3_600;
pub const MAX_WHEEL_TORQUE_NM: f64 = 2.0;

const GRAVITY_M_S2: f64 = 9.81;
const GROUND_HALF_LENGTH_M: f64 = 500.0;
const POSITION_LIMIT_M: f64 = 100.0;
const SPEED_LIMIT_M_S: f64 = 30.0;
const ANGULAR_SPEED_LIMIT_RAD_S: f64 = 500.0;
const DIMENSION_CLEARANCE_M: f64 = 0.005;

/// Explicit cuboid chassis, two equal solid wheel discs, and a level floor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BenchConfig {
    pub chassis_mass_kg: f64,
    pub chassis_half_length_m: f64,
    pub chassis_half_height_m: f64,
    pub wheel_mass_kg: f64,
    pub wheel_radius_m: f64,
    pub axle_half_spacing_m: f64,
    pub axle_drop_m: f64,
    pub initial_clearance_m: f64,
    pub friction: f64,
}

impl Default for BenchConfig {
    fn default() -> Self {
        Self {
            chassis_mass_kg: 3.0,
            chassis_half_length_m: 0.28,
            chassis_half_height_m: 0.06,
            wheel_mass_kg: 0.25,
            wheel_radius_m: 0.12,
            axle_half_spacing_m: 0.20,
            axle_drop_m: 0.08,
            initial_clearance_m: 0.05,
            friction: 0.7,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BenchError {
    InvalidConfig(&'static str),
    InvalidTorque,
    InvalidStepCount,
    EpisodeBudgetReached,
    OutsideBenchEnvelope,
    ResetRequired,
}

impl fmt::Display for BenchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidConfig(field) => write!(f, "invalid bench configuration: {field}"),
            Self::InvalidTorque => write!(
                f,
                "wheel torques must be finite and within ±{MAX_WHEEL_TORQUE_NM} N·m"
            ),
            Self::InvalidStepCount => write!(f, "step count must be in 1..={MAX_BATCH_STEPS}"),
            Self::EpisodeBudgetReached => f.write_str("episode step budget exceeded"),
            Self::OutsideBenchEnvelope => {
                f.write_str("simulation left the bounded bench envelope; reset required")
            }
            Self::ResetRequired => f.write_str("bench is faulted; reset before advancing"),
        }
    }
}

impl std::error::Error for BenchError {}

impl BenchConfig {
    pub fn validate(self) -> Result<Self, BenchError> {
        fn check(value: f64, min: f64, max: f64, field: &'static str) -> Result<(), BenchError> {
            if (min..=max).contains(&value) {
                Ok(())
            } else {
                Err(BenchError::InvalidConfig(field))
            }
        }
        check(
            self.chassis_mass_kg,
            0.1,
            50.0,
            "chassis mass must be 0.1–50 kg",
        )?;
        check(
            self.chassis_half_length_m,
            0.05,
            1.5,
            "chassis half length must be 0.05–1.5 m",
        )?;
        check(
            self.chassis_half_height_m,
            0.02,
            0.4,
            "chassis half height must be 0.02–0.4 m",
        )?;
        check(
            self.wheel_mass_kg,
            0.01,
            10.0,
            "wheel mass must be 0.01–10 kg",
        )?;
        check(
            self.wheel_radius_m,
            0.025,
            0.5,
            "wheel radius must be 0.025–0.5 m",
        )?;
        check(
            self.axle_half_spacing_m,
            0.03,
            1.5,
            "axle half-spacing must be 0.03–1.5 m",
        )?;
        check(self.axle_drop_m, 0.0, 0.6, "axle drop must be 0–0.6 m")?;
        check(
            self.initial_clearance_m,
            0.0,
            0.5,
            "initial wheel clearance must be 0–0.5 m",
        )?;
        check(self.friction, 0.0, 2.0, "friction coefficient must be 0–2")?;

        if self.axle_half_spacing_m < self.wheel_radius_m + DIMENSION_CLEARANCE_M {
            return Err(BenchError::InvalidConfig(
                "wheel discs overlap in side view",
            ));
        }
        if self.axle_half_spacing_m > self.chassis_half_length_m {
            return Err(BenchError::InvalidConfig(
                "axles must lie within chassis length",
            ));
        }
        if self.axle_drop_m + self.wheel_radius_m
            < self.chassis_half_height_m + DIMENSION_CLEARANCE_M
        {
            return Err(BenchError::InvalidConfig(
                "chassis must clear the floor when wheels are resting",
            ));
        }
        Ok(self)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxleTorques {
    pub rear_nm: f64,
    pub front_nm: f64,
}

impl AxleTorques {
    fn values(self) -> Result<[f64; 2], BenchError> {
        let values = [self.rear_nm, self.front_nm];
        if values
            .iter()
            .all(|v| (-MAX_WHEEL_TORQUE_NM..=MAX_WHEEL_TORQUE_NM).contains(v))
        {
            Ok(values)
        } else {
            Err(BenchError::InvalidTorque)
        }
    }
}

/// Last valid sample, independent of Rapier types. Wheel arrays are [rear, front].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BenchSample {
    pub step: u32,
    pub time_s: f64,
    pub chassis_xy_m: [f64; 2],
    pub chassis_velocity_m_s: [f64; 2],
    pub chassis_pitch_rad: f64,
    pub chassis_pitch_rate_rad_s: f64,
    pub wheel_xy_m: [[f64; 2]; 2],
    /// Positive = rotation that tends to move the wheel forward relative to the chassis.
    pub wheel_axle_speed_rad_s: [f64; 2],
    pub wheel_on_floor: [bool; 2],
    pub chassis_on_floor: bool,
}

pub struct RoverBench {
    cfg: BenchConfig,
    pipeline: PhysicsPipeline,
    settings: IntegrationParameters,
    islands: IslandManager,
    broad: DefaultBroadPhase,
    narrow: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    ccd: CCDSolver,
    floor_collider: ColliderHandle,
    chassis_collider: ColliderHandle,
    wheel_colliders: [ColliderHandle; 2],
    chassis: RigidBodyHandle,
    wheels: [RigidBodyHandle; 2],
    last_sample: BenchSample,
    faulted: bool,
}

impl RoverBench {
    pub fn new(cfg: BenchConfig) -> Result<Self, BenchError> {
        let cfg = cfg.validate()?;
        let floor_group = InteractionGroups::new(Group::GROUP_1, Group::GROUP_2);
        let bench_group = InteractionGroups::new(Group::GROUP_2, Group::GROUP_1);

        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let mut joints = ImpulseJointSet::new();
        let floor_collider = colliders.insert(
            ColliderBuilder::cuboid(GROUND_HALF_LENGTH_M, 0.25)
                .translation(vector![0.0, -0.25])
                .collision_groups(floor_group)
                .friction(cfg.friction)
                .restitution(0.0)
                .build(),
        );
        let y_wheel = cfg.wheel_radius_m + cfg.initial_clearance_m;
        let y_chassis = y_wheel + cfg.axle_drop_m;
        let chassis = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(vector![0.0, y_chassis])
                .ccd_enabled(true)
                .build(),
        );
        let chassis_collider = colliders.insert_with_parent(
            ColliderBuilder::cuboid(cfg.chassis_half_length_m, cfg.chassis_half_height_m)
                .mass(cfg.chassis_mass_kg)
                .collision_groups(bench_group)
                .friction(cfg.friction)
                .restitution(0.0)
                .build(),
            chassis,
            &mut bodies,
        );

        let x_wheels = [-cfg.axle_half_spacing_m, cfg.axle_half_spacing_m];
        let wheel_parts = x_wheels.map(|x| {
            let handle = bodies.insert(
                RigidBodyBuilder::dynamic()
                    .translation(vector![x, y_wheel])
                    .ccd_enabled(true)
                    .build(),
            );
            let collider = colliders.insert_with_parent(
                ColliderBuilder::ball(cfg.wheel_radius_m)
                    .mass(cfg.wheel_mass_kg)
                    .collision_groups(bench_group)
                    .friction(cfg.friction)
                    .restitution(0.0)
                    .build(),
                handle,
                &mut bodies,
            );
            joints.insert(
                chassis,
                handle,
                RevoluteJointBuilder::new()
                    .local_anchor1(point![x, -cfg.axle_drop_m])
                    .local_anchor2(point![0.0, 0.0]),
                true,
            );
            (handle, collider)
        });

        Ok(Self {
            cfg,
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
            multibody_joints: MultibodyJointSet::new(),
            ccd: CCDSolver::new(),
            floor_collider,
            chassis_collider,
            wheel_colliders: wheel_parts.map(|part| part.1),
            chassis,
            wheels: wheel_parts.map(|part| part.0),
            last_sample: BenchSample {
                step: 0,
                time_s: 0.0,
                chassis_xy_m: [0.0, y_chassis],
                chassis_velocity_m_s: [0.0; 2],
                chassis_pitch_rad: 0.0,
                chassis_pitch_rate_rad_s: 0.0,
                wheel_xy_m: x_wheels.map(|x| [x, y_wheel]),
                wheel_axle_speed_rad_s: [0.0; 2],
                wheel_on_floor: [false; 2],
                chassis_on_floor: false,
            },
            faulted: false,
        })
    }

    pub fn config(&self) -> BenchConfig {
        self.cfg
    }

    pub fn sample(&self) -> BenchSample {
        self.last_sample
    }

    /// Rebuild from the validated configuration, clearing all contact/joint caches.
    pub fn reset(&mut self) {
        *self = Self::new(self.cfg).expect("stored configuration was validated at construction");
    }

    /// Advance an explicit number of fixed ticks; no wall-clock state is consumed.
    /// Invalid requests do not advance the bench. If a later tick leaves the
    /// envelope, previously successful ticks stay inspectable and reset is required.
    pub fn advance(&mut self, steps: u32, torques: AxleTorques) -> Result<BenchSample, BenchError> {
        if self.faulted {
            return Err(BenchError::ResetRequired);
        }
        let [rear, front] = torques.values()?;
        if !(1..=MAX_BATCH_STEPS).contains(&steps) {
            return Err(BenchError::InvalidStepCount);
        }
        if steps > MAX_EPISODE_STEPS - self.last_sample.step {
            return Err(BenchError::EpisodeBudgetReached);
        }

        for _ in 0..steps {
            // Each motor applies opposite internal torques to rotor and chassis.
            // Positive axle torque corresponds to clockwise wheel rotation here.
            for (handle, torque) in self.wheels.into_iter().zip([rear, front]) {
                let wheel = &mut self.bodies[handle];
                wheel.reset_torques(false);
                wheel.add_torque(-torque, torque != 0.0);
            }
            let chassis = &mut self.bodies[self.chassis];
            chassis.reset_torques(false);
            chassis.add_torque(rear + front, rear != 0.0 || front != 0.0);

            self.pipeline.step(
                &vector![0.0, -GRAVITY_M_S2],
                &self.settings,
                &mut self.islands,
                &mut self.broad,
                &mut self.narrow,
                &mut self.bodies,
                &mut self.colliders,
                &mut self.joints,
                &mut self.multibody_joints,
                &mut self.ccd,
                None,
                &(),
                &(),
            );

            if !self.in_envelope() {
                self.faulted = true;
                return Err(BenchError::OutsideBenchEnvelope);
            }
            self.last_sample = self.capture(self.last_sample.step + 1);
        }

        Ok(self.last_sample)
    }

    fn in_envelope(&self) -> bool {
        [self.chassis, self.wheels[0], self.wheels[1]]
            .into_iter()
            .all(|handle| {
                let body = &self.bodies[handle];
                body.translation()
                    .iter()
                    .all(|p| (-POSITION_LIMIT_M..=POSITION_LIMIT_M).contains(p))
                    && body
                        .linvel()
                        .iter()
                        .all(|v| (-SPEED_LIMIT_M_S..=SPEED_LIMIT_M_S).contains(v))
                    && body.rotation().angle().is_finite()
                    && (-ANGULAR_SPEED_LIMIT_RAD_S..=ANGULAR_SPEED_LIMIT_RAD_S)
                        .contains(&body.angvel())
            })
    }

    fn capture(&self, step: u32) -> BenchSample {
        let chassis = &self.bodies[self.chassis];
        let ground_contact = |handle| {
            self.narrow
                .contact_pair(handle, self.floor_collider)
                .is_some_and(|p| p.has_any_active_contact)
        };
        BenchSample {
            step,
            time_s: f64::from(step) * STEP_S,
            chassis_xy_m: [chassis.translation().x, chassis.translation().y],
            chassis_velocity_m_s: [chassis.linvel().x, chassis.linvel().y],
            chassis_pitch_rad: chassis.rotation().angle(),
            chassis_pitch_rate_rad_s: chassis.angvel(),
            wheel_xy_m: self.wheels.map(|h| {
                let p = self.bodies[h].translation();
                [p.x, p.y]
            }),
            wheel_axle_speed_rad_s: self
                .wheels
                .map(|h| chassis.angvel() - self.bodies[h].angvel()),
            wheel_on_floor: self.wheel_colliders.map(ground_contact),
            chassis_on_floor: ground_contact(self.chassis_collider),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn falls_to_floor_on_both_wheels_and_preserves_prop_mass() {
        let cfg = BenchConfig::default();
        let mut bench = RoverBench::new(cfg).unwrap();
        let initial = bench.sample();
        assert!(!initial.wheel_on_floor[0] && !initial.wheel_on_floor[1]);
        let settled = bench.advance(120, AxleTorques::default()).unwrap();
        let total_mass = bench.bodies[bench.chassis].mass()
            + bench
                .wheels
                .into_iter()
                .map(|h| bench.bodies[h].mass())
                .sum::<f64>();
        assert!((total_mass - (cfg.chassis_mass_kg + 2.0 * cfg.wheel_mass_kg)).abs() < 1e-12);
        assert_eq!(settled.wheel_on_floor, [true; 2]);
        assert!(!settled.chassis_on_floor);
        assert!(settled.chassis_xy_m[1] < initial.chassis_xy_m[1] - 0.02);
        assert!(
            settled
                .wheel_xy_m
                .iter()
                .all(|p| (p[1] - cfg.wheel_radius_m).abs() < 0.004)
        );
        assert!(settled.chassis_velocity_m_s[1].abs() < 0.01);
        assert_eq!(settled.time_s, 1.0);
    }

    #[test]
    fn reset_and_batching_replay_fixed_samples_exactly() {
        let mut bench = RoverBench::new(BenchConfig::default()).unwrap();
        let initial = bench.sample();
        let torques = AxleTorques {
            rear_nm: 0.10,
            front_nm: 0.13,
        };
        bench.advance(120, AxleTorques::default()).unwrap();
        let expected = bench.advance(60, torques).unwrap();
        bench.reset();
        assert_eq!(bench.sample(), initial);
        for _ in 0..4 {
            bench.advance(30, AxleTorques::default()).unwrap();
        }
        bench.advance(20, torques).unwrap();
        let actual = bench.advance(40, torques).unwrap();
        assert_eq!(actual, expected);
        assert!(actual.chassis_xy_m[0] > 0.04);
        assert!(actual.wheel_axle_speed_rad_s.iter().all(|w| *w > 0.1));
    }

    #[test]
    fn friction_is_required_for_translation_from_wheel_torque() {
        let mut bench = RoverBench::new(BenchConfig {
            friction: 0.0,
            ..BenchConfig::default()
        })
        .unwrap();
        let start = bench.advance(120, AxleTorques::default()).unwrap();
        let actual = bench
            .advance(
                60,
                AxleTorques {
                    rear_nm: 0.1,
                    front_nm: 0.1,
                },
            )
            .unwrap();
        let center_of_mass_x = |s: BenchSample| {
            let cfg = bench.config();
            (cfg.chassis_mass_kg * s.chassis_xy_m[0]
                + cfg.wheel_mass_kg * (s.wheel_xy_m[0][0] + s.wheel_xy_m[1][0]))
                / (cfg.chassis_mass_kg + 2.0 * cfg.wheel_mass_kg)
        };
        assert!((center_of_mass_x(actual) - center_of_mass_x(start)).abs() < 0.001);
        assert!(actual.wheel_axle_speed_rad_s.iter().all(|w| *w > 0.1));
    }

    #[test]
    fn invalid_requests_leave_state_unchanged_and_episode_is_bounded() {
        assert!(matches!(
            RoverBench::new(BenchConfig {
                friction: f64::NAN,
                ..BenchConfig::default()
            }),
            Err(BenchError::InvalidConfig(_))
        ));
        assert!(matches!(
            RoverBench::new(BenchConfig {
                wheel_radius_m: 0.3,
                ..BenchConfig::default()
            }),
            Err(BenchError::InvalidConfig(_))
        ));
        let mut bench = RoverBench::new(BenchConfig::default()).unwrap();
        let initial = bench.sample();
        assert_eq!(
            bench.advance(0, AxleTorques::default()),
            Err(BenchError::InvalidStepCount)
        );
        assert_eq!(
            bench.advance(MAX_BATCH_STEPS + 1, AxleTorques::default()),
            Err(BenchError::InvalidStepCount)
        );
        assert_eq!(
            bench.advance(
                1,
                AxleTorques {
                    rear_nm: f64::INFINITY,
                    front_nm: 0.0
                }
            ),
            Err(BenchError::InvalidTorque)
        );
        assert_eq!(
            bench.advance(
                1,
                AxleTorques {
                    rear_nm: 2.001,
                    front_nm: 0.0
                }
            ),
            Err(BenchError::InvalidTorque)
        );
        assert_eq!(bench.sample(), initial);
        for _ in 0..MAX_EPISODE_STEPS / MAX_BATCH_STEPS {
            bench
                .advance(MAX_BATCH_STEPS, AxleTorques::default())
                .unwrap();
        }
        let end = bench.sample();
        assert_eq!(end.step, MAX_EPISODE_STEPS);
        assert_eq!(
            bench.advance(1, AxleTorques::default()),
            Err(BenchError::EpisodeBudgetReached)
        );
        assert_eq!(bench.sample(), end);
    }
}
