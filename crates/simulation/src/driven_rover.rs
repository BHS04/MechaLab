//! Explicit one-motor coupling for the synthetic inert rover bench.
//! A rear direct-drive shaft (1:1, no gearbox) supplies torque to the rear
//! wheel; the front wheel rolls passively. This is not a hardware controller.

use std::fmt;

use crate::dc_motor::{
    DcMotor, DcMotorError, DcMotorInput, DcMotorParameters, DcMotorSample, DcMotorState,
};
use crate::rover_bench::{AxleTorques, BenchConfig, BenchError, BenchSample, RoverBench, STEP_S};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrivenRoverSample {
    pub motion: BenchSample,
    /// End-of-winding-step values at the shaft speed measured at the start of
    /// the corresponding mechanical step. None before the first successful step.
    pub motor: Option<DcMotorSample>,
}

#[derive(Debug)]
pub enum DrivenRoverError {
    Motor(DcMotorError),
    Bench(BenchError),
}

impl fmt::Display for DrivenRoverError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Motor(err) => write!(f, "motor: {err}"),
            Self::Bench(err) => write!(f, "bench: {err}"),
        }
    }
}

impl std::error::Error for DrivenRoverError {}

pub struct DrivenRover {
    bench: RoverBench,
    motor: DcMotor,
    current: DcMotorState,
    telemetry: Option<DcMotorSample>,
}

impl DrivenRover {
    pub fn new(config: BenchConfig, motor: DcMotorParameters) -> Result<Self, DrivenRoverError> {
        Ok(Self {
            bench: RoverBench::new(config).map_err(DrivenRoverError::Bench)?,
            motor: DcMotor::new(motor).map_err(DrivenRoverError::Motor)?,
            current: DcMotorState::default(),
            telemetry: None,
        })
    }

    pub fn demonstration() -> Result<Self, DrivenRoverError> {
        Self::new(BenchConfig::default(), demonstration_motor_parameters())
    }

    pub fn sample(&self) -> DrivenRoverSample {
        DrivenRoverSample {
            motion: self.bench.sample(),
            motor: self.telemetry,
        }
    }

    pub fn step(&mut self, voltage_command_v: f64) -> Result<DrivenRoverSample, DrivenRoverError> {
        let shaft_speed = self.bench.sample().wheel_axle_speed_rad_s[0];
        let pending = self
            .motor
            .step(
                self.current,
                DcMotorInput {
                    voltage_command_v,
                    shaft_speed_rad_per_s: shaft_speed,
                    dt_s: STEP_S,
                },
            )
            .map_err(DrivenRoverError::Motor)?;
        let motion = self
            .bench
            .advance(
                1,
                AxleTorques {
                    rear_nm: pending.shaft_torque_nm,
                    front_nm: 0.0,
                },
            )
            .map_err(DrivenRoverError::Bench)?;
        self.current = pending.state;
        self.telemetry = Some(pending);
        Ok(DrivenRoverSample {
            motion,
            motor: self.telemetry,
        })
    }

    pub fn reset(&mut self) {
        self.bench.reset();
        self.current = DcMotorState::default();
        self.telemetry = None;
    }
}

/// Explicit synthetic motor ratings for the repeatable engineering example;
/// these are not a datasheet or validated hardware limits.
#[must_use]
pub const fn demonstration_motor_parameters() -> DcMotorParameters {
    DcMotorParameters {
        resistance_ohm: 2.0,
        inductance_h: 0.02,
        torque_constant_nm_per_a: 0.06,
        viscous_drag_nm_per_rad_s: 0.001,
        max_terminal_voltage_v: 12.0,
        max_abs_winding_current_a: 4.0,
        max_abs_electromagnetic_torque_nm: 0.24,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn voltage_causes_wheel_rotation_and_displacement_and_replays_after_reset() {
        let mut rover = DrivenRover::demonstration().unwrap();
        let start = rover.sample();
        for _ in 0..240 {
            rover.step(6.0).unwrap();
        }
        let powered = rover.sample();
        assert_eq!(powered.motion.step, 240);
        assert!(powered.motion.chassis_xy_m[0] > start.motion.chassis_xy_m[0] + 0.02);
        assert!(powered.motion.wheel_axle_speed_rad_s[0] > 0.0);
        let electrical = powered.motor.unwrap();
        assert!(electrical.state.current_a > 0.0);
        assert!(electrical.shaft_torque_nm > 0.0);
        rover.reset();
        assert_eq!(rover.sample(), start);
        for _ in 0..240 {
            rover.step(6.0).unwrap();
        }
        assert_eq!(rover.sample(), powered);
    }

    #[test]
    fn invalid_voltage_advances_neither_subsystem() {
        let mut rover = DrivenRover::demonstration().unwrap();
        let before = rover.step(1.0).unwrap();
        assert!(matches!(
            rover.step(f64::NAN),
            Err(DrivenRoverError::Motor(_))
        ));
        assert_eq!(rover.sample(), before);
    }
}
