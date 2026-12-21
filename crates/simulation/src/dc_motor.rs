//! Bounded permanent-magnet brushed DC motor, in SI units.
//!
//! Model: V = R I + L dI/dt + K ω and τ_em = K I. The numeric values
//! of Kt (N·m/A) and Ke (V·s/rad) match for this lossless electromagnetic
//! coupling. Viscous drag is separate from the electromagnetic torque limit.
//! The caller owns shaft inertia, load, gear losses and the mechanical step.
//! Shaft speed and commanded voltage are held constant over each electrical
//! step; the winding is integrated analytically, without Euler instability.
//!
//! The optional ideal four-quadrant drive behavior represented by the limits
//! assumes it can source and sink current within both voltage rails. It can
//! reduce the applied voltage to hold a current limit, but cannot invent bus
//! headroom when an external load forces overspeed. It then returns an error
//! instead of silently clipping to an unphysical current. Zero command is a
//! driven zero terminal voltage (dynamic braking), not an open circuit.
//!
//! No PWM switching, thermal drift, static friction, commutation, rotor
//! inertia, or battery/bus model is included. Limits are modeling inputs,
//! not hardware protection. Reported powers are instantaneous at the end of
//! the step, not energies or step averages.

use std::fmt;

/// Ratings/coefficients for one motor and its ideal terminal-voltage drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DcMotorParameters {
    pub resistance_ohm: f64,
    pub inductance_h: f64,
    pub torque_constant_nm_per_a: f64,
    pub viscous_drag_nm_per_rad_s: f64,
    pub max_terminal_voltage_v: f64,
    pub max_abs_winding_current_a: f64,
    pub max_abs_electromagnetic_torque_nm: f64,
}

/// Persistent electrical state. Use zero current for an idle startup.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DcMotorState {
    pub current_a: f64,
}

/// Inputs measured/commanded at the motor shaft and winding, not after gearing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DcMotorInput {
    pub voltage_command_v: f64,
    pub shaft_speed_rad_per_s: f64,
    pub dt_s: f64,
}

/// Signed end-of-step telemetry. Positive current and torque follow the same
/// shaft convention. Positive terminal power is power drawn by the motor;
/// negative terminal power is returned to the ideal drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DcMotorSample {
    pub state: DcMotorState,
    pub shaft_speed_rad_per_s: f64,
    pub terminal_voltage_v: f64,
    pub back_emf_v: f64,
    pub electromagnetic_torque_nm: f64,
    /// Torque delivered to the external shaft, after the modeled viscous drag.
    pub shaft_torque_nm: f64,
    pub terminal_power_w: f64,
    pub winding_loss_w: f64,
    pub drag_loss_w: f64,
    /// Signed rate of change of the energy stored in the winding inductance.
    pub winding_storage_power_w: f64,
    pub shaft_power_w: f64,
    pub voltage_command_clipped: bool,
    /// True when the ideal regulator holds the combined current/torque bound.
    pub current_limited: bool,
}

/// Invalid data and cases outside the model's available drive authority.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DcMotorError {
    InvalidParameter(&'static str),
    InvalidInput(&'static str),
    InvalidState,
    CannotHoldCurrentWithinVoltageRails,
    NonFiniteResult,
}

impl fmt::Display for DcMotorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter(name) => write!(f, "invalid DC motor parameter: {name}"),
            Self::InvalidInput(name) => write!(f, "invalid DC motor input: {name}"),
            Self::InvalidState => write!(
                f,
                "DC motor current state is not finite or exceeds its bound"
            ),
            Self::CannotHoldCurrentWithinVoltageRails => {
                write!(
                    f,
                    "drive voltage rails cannot hold the winding current limit at this shaft speed"
                )
            }
            Self::NonFiniteResult => {
                write!(f, "DC motor step overflows the finite numerical range")
            }
        }
    }
}

impl std::error::Error for DcMotorError {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DcMotor {
    parameters: DcMotorParameters,
    effective_current_limit_a: f64,
    electrical_time_constant_s: f64,
}

impl DcMotor {
    pub fn new(parameters: DcMotorParameters) -> Result<Self, DcMotorError> {
        for (name, value) in [
            ("resistance_ohm", parameters.resistance_ohm),
            ("inductance_h", parameters.inductance_h),
            (
                "torque_constant_nm_per_a",
                parameters.torque_constant_nm_per_a,
            ),
            ("max_terminal_voltage_v", parameters.max_terminal_voltage_v),
            (
                "max_abs_winding_current_a",
                parameters.max_abs_winding_current_a,
            ),
            (
                "max_abs_electromagnetic_torque_nm",
                parameters.max_abs_electromagnetic_torque_nm,
            ),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(DcMotorError::InvalidParameter(name));
            }
        }
        if !parameters.viscous_drag_nm_per_rad_s.is_finite()
            || parameters.viscous_drag_nm_per_rad_s < 0.0
        {
            return Err(DcMotorError::InvalidParameter("viscous_drag_nm_per_rad_s"));
        }
        let electrical_time_constant_s = parameters.inductance_h / parameters.resistance_ohm;
        if !electrical_time_constant_s.is_finite() || electrical_time_constant_s <= 0.0 {
            return Err(DcMotorError::InvalidParameter(
                "inductance_h / resistance_ohm",
            ));
        }
        let effective_current_limit_a = parameters.max_abs_winding_current_a.min(
            parameters.max_abs_electromagnetic_torque_nm / parameters.torque_constant_nm_per_a,
        );
        if effective_current_limit_a <= 0.0 {
            return Err(DcMotorError::InvalidParameter(
                "max_abs_electromagnetic_torque_nm / torque_constant_nm_per_a",
            ));
        }
        Ok(Self {
            parameters,
            effective_current_limit_a,
            electrical_time_constant_s,
        })
    }

    pub fn parameters(&self) -> DcMotorParameters {
        self.parameters
    }

    pub fn effective_current_limit_a(&self) -> f64 {
        self.effective_current_limit_a
    }

    pub fn electrical_time_constant_s(&self) -> f64 {
        self.electrical_time_constant_s
    }

    /// Advance one constant-input step. A zero-duration step only observes
    /// the given state and the drive's instantaneous limit behavior.
    ///
    /// The caller can commit the returned state only after the mechanical
    /// step succeeds; this method does not mutate the model or input state.
    pub fn step(
        &self,
        state: DcMotorState,
        input: DcMotorInput,
    ) -> Result<DcMotorSample, DcMotorError> {
        for (name, value) in [
            ("voltage_command_v", input.voltage_command_v),
            ("shaft_speed_rad_per_s", input.shaft_speed_rad_per_s),
            ("dt_s", input.dt_s),
        ] {
            if !value.is_finite() {
                return Err(DcMotorError::InvalidInput(name));
            }
        }
        if input.dt_s < 0.0 {
            return Err(DcMotorError::InvalidInput("dt_s"));
        }
        let current_limit = self.effective_current_limit_a;
        if !state.current_a.is_finite() || state.current_a.abs() > current_limit {
            return Err(DcMotorError::InvalidState);
        }

        let p = self.parameters;
        let rail = p.max_terminal_voltage_v;
        let requested_voltage = input.voltage_command_v.clamp(-rail, rail);
        let back_emf = p.torque_constant_nm_per_a * input.shaft_speed_rad_per_s;
        let steady_current = (requested_voltage - back_emf) / p.resistance_ohm;
        if !back_emf.is_finite() || !steady_current.is_finite() {
            return Err(DcMotorError::NonFiniteResult);
        }

        // exp_m1 avoids cancellation for short steps; an overflowing positive
        // dt/tau is benign here and correctly yields complete settling.
        let alpha = -(-input.dt_s / self.electrical_time_constant_s).exp_m1();
        let unconstrained = steady_current.mul_add(alpha, state.current_a * (1.0 - alpha));
        if !unconstrained.is_finite() {
            return Err(DcMotorError::NonFiniteResult);
        }
        let current_a = unconstrained.clamp(-current_limit, current_limit);
        let limiting = (current_a == current_limit && steady_current > current_limit)
            || (current_a == -current_limit && steady_current < -current_limit);
        let resistive_drop = p.resistance_ohm * current_a;
        let terminal_voltage_v = if limiting {
            let hold_voltage = back_emf + resistive_drop;
            if !hold_voltage.is_finite() {
                return Err(DcMotorError::NonFiniteResult);
            }
            // Allow only a few floating-point units at the rails, not
            // material voltage headroom. The returned voltage is still clamped.
            let rail_tolerance = rail * (8.0 * f64::EPSILON);
            if hold_voltage.abs() - rail > rail_tolerance {
                return Err(DcMotorError::CannotHoldCurrentWithinVoltageRails);
            }
            hold_voltage.clamp(-rail, rail)
        } else {
            requested_voltage
        };

        let electromagnetic_torque_nm = p.torque_constant_nm_per_a * current_a;
        let drag_torque = p.viscous_drag_nm_per_rad_s * input.shaft_speed_rad_per_s;
        let shaft_torque_nm = electromagnetic_torque_nm - drag_torque;
        let terminal_power_w = terminal_voltage_v * current_a;
        let winding_loss_w = resistive_drop * current_a;
        let drag_loss_w = drag_torque * input.shaft_speed_rad_per_s;
        let winding_storage_power_w = (terminal_voltage_v - back_emf - resistive_drop) * current_a;
        let shaft_power_w = shaft_torque_nm * input.shaft_speed_rad_per_s;
        if ![
            terminal_voltage_v,
            electromagnetic_torque_nm,
            shaft_torque_nm,
            terminal_power_w,
            winding_loss_w,
            drag_loss_w,
            winding_storage_power_w,
            shaft_power_w,
        ]
        .into_iter()
        .all(f64::is_finite)
        {
            return Err(DcMotorError::NonFiniteResult);
        }

        Ok(DcMotorSample {
            state: DcMotorState { current_a },
            shaft_speed_rad_per_s: input.shaft_speed_rad_per_s,
            terminal_voltage_v,
            back_emf_v: back_emf,
            electromagnetic_torque_nm,
            shaft_torque_nm,
            terminal_power_w,
            winding_loss_w,
            drag_loss_w,
            winding_storage_power_w,
            shaft_power_w,
            voltage_command_clipped: requested_voltage != input.voltage_command_v,
            current_limited: limiting,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parameters() -> DcMotorParameters {
        DcMotorParameters {
            resistance_ohm: 2.0,
            inductance_h: 0.2,
            torque_constant_nm_per_a: 0.2,
            viscous_drag_nm_per_rad_s: 0.01,
            max_terminal_voltage_v: 12.0,
            max_abs_winding_current_a: 20.0,
            max_abs_electromagnetic_torque_nm: 3.0,
        }
    }

    fn input(voltage_command_v: f64, shaft_speed_rad_per_s: f64, dt_s: f64) -> DcMotorInput {
        DcMotorInput {
            voltage_command_v,
            shaft_speed_rad_per_s,
            dt_s,
        }
    }

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
    }

    #[test]
    fn rl_stall_step_matches_the_closed_form_and_dc_steady_state() {
        let motor = DcMotor::new(parameters()).unwrap();
        let initial = DcMotorState::default();
        close(motor.electrical_time_constant_s(), 0.1);

        let short = motor.step(initial, input(12.0, 0.0, 0.1)).unwrap();
        close(short.state.current_a, 6.0 * (1.0 - (-1.0_f64).exp()));
        close(short.shaft_torque_nm, short.state.current_a * 0.2);
        assert!(!short.current_limited);

        let settled = motor.step(initial, input(12.0, 0.0, 10.0)).unwrap();
        close(settled.state.current_a, 6.0);
        close(settled.shaft_torque_nm, 1.2);
        close(settled.terminal_power_w, 72.0);
        close(settled.winding_loss_w, 72.0);
        close(settled.shaft_power_w, 0.0);
    }

    #[test]
    fn two_partial_steps_match_one_step_from_nonzero_current() {
        let motor = DcMotor::new(parameters()).unwrap();
        let initial = DcMotorState { current_a: -0.5 };
        let full = motor.step(initial, input(8.0, 10.0, 0.14)).unwrap();
        let first = motor.step(initial, input(8.0, 10.0, 0.04)).unwrap();
        let second = motor.step(first.state, input(8.0, 10.0, 0.10)).unwrap();
        close(full.state.current_a, second.state.current_a);

        let tiny = motor
            .step(DcMotorState::default(), input(8.0, 10.0, 1e-18))
            .unwrap();
        assert!(
            tiny.state.current_a > 0.0,
            "short steps must not round to zero"
        );
    }

    #[test]
    fn torque_bound_limits_current_by_reducing_applied_voltage() {
        let mut p = parameters();
        p.max_abs_electromagnetic_torque_nm = 0.3;
        let motor = DcMotor::new(p).unwrap();
        close(motor.effective_current_limit_a(), 1.5);

        let sample = motor
            .step(DcMotorState::default(), input(30.0, 0.0, 1.0))
            .unwrap();
        assert!(sample.voltage_command_clipped && sample.current_limited);
        close(sample.state.current_a, 1.5);
        close(sample.terminal_voltage_v, 3.0);
        close(sample.electromagnetic_torque_nm, 0.3);
        close(sample.winding_storage_power_w, 0.0);

        let flipped = motor
            .step(DcMotorState::default(), input(-30.0, -0.0, 1.0))
            .unwrap();
        close(flipped.state.current_a, -sample.state.current_a);
        close(flipped.shaft_torque_nm, -sample.shaft_torque_nm);
    }

    #[test]
    fn winding_current_rating_is_independent_of_torque_rating() {
        let mut p = parameters();
        p.max_abs_winding_current_a = 1.0;
        let motor = DcMotor::new(p).unwrap();
        let sample = motor
            .step(DcMotorState::default(), input(12.0, 0.0, 1.0))
            .unwrap();
        close(sample.state.current_a, 1.0);
        close(sample.electromagnetic_torque_nm, 0.2);
        assert!(sample.current_limited);
    }

    #[test]
    fn regenerative_and_transient_power_are_accounted_for() {
        let motor = DcMotor::new(parameters()).unwrap();
        let regen = motor
            .step(DcMotorState::default(), input(2.0, 20.0, 10.0))
            .unwrap();
        close(regen.back_emf_v, 4.0);
        close(regen.state.current_a, -1.0);
        close(regen.terminal_power_w, -2.0);
        close(regen.shaft_power_w, -8.0);
        close(regen.winding_loss_w, 2.0);
        close(regen.drag_loss_w, 4.0);

        let transient = motor
            .step(DcMotorState::default(), input(6.0, 12.0, 0.03))
            .unwrap();
        close(
            transient.terminal_power_w,
            transient.shaft_power_w
                + transient.winding_loss_w
                + transient.drag_loss_w
                + transient.winding_storage_power_w,
        );
        assert!(transient.winding_storage_power_w > 0.0);
    }

    #[test]
    fn zero_voltage_brakes_and_zero_time_preserves_state() {
        let motor = DcMotor::new(parameters()).unwrap();
        let initial = DcMotorState { current_a: 0.5 };
        let observed = motor.step(initial, input(0.0, 20.0, 0.0)).unwrap();
        assert_eq!(observed.state, initial);
        let braking = motor.step(initial, input(0.0, 20.0, 1.0)).unwrap();
        assert!(braking.state.current_a < 0.0 && braking.shaft_torque_nm < 0.0);
        close(braking.terminal_power_w, 0.0);
    }

    #[test]
    fn forced_overspeed_cannot_invent_rail_headroom() {
        let mut p = parameters();
        p.max_abs_winding_current_a = 1.0;
        let motor = DcMotor::new(p).unwrap();
        let state = DcMotorState::default();
        assert_eq!(
            motor.step(state, input(12.0, 1_000.0, 1.0)),
            Err(DcMotorError::CannotHoldCurrentWithinVoltageRails)
        );
        assert_eq!(state.current_a, 0.0);
    }

    #[test]
    fn malformed_state_inputs_and_coefficients_return_typed_errors() {
        let mut p = parameters();
        p.inductance_h = 0.0;
        assert_eq!(
            DcMotor::new(p),
            Err(DcMotorError::InvalidParameter("inductance_h"))
        );
        p = parameters();
        p.viscous_drag_nm_per_rad_s = -1.0;
        assert_eq!(
            DcMotor::new(p),
            Err(DcMotorError::InvalidParameter("viscous_drag_nm_per_rad_s"))
        );

        let motor = DcMotor::new(parameters()).unwrap();
        let state = DcMotorState::default();
        assert_eq!(
            motor.step(state, input(f64::NAN, 0.0, 1.0)),
            Err(DcMotorError::InvalidInput("voltage_command_v"))
        );
        assert_eq!(
            motor.step(state, input(0.0, 0.0, -1.0)),
            Err(DcMotorError::InvalidInput("dt_s"))
        );
        assert_eq!(
            motor.step(DcMotorState { current_a: 16.0 }, input(0.0, 0.0, 1.0)),
            Err(DcMotorError::InvalidState)
        );
        let mut p = parameters();
        p.torque_constant_nm_per_a = 2.0;
        let high_k = DcMotor::new(p).unwrap();
        assert_eq!(
            high_k.step(state, input(0.0, f64::MAX, 1.0)),
            Err(DcMotorError::NonFiniteResult)
        );
    }
}
