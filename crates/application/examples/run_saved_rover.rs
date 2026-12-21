//! Run a deterministic synthetic direct-drive scenario on a validated saved
//! rover binding. The output is a local engineering record, not robot control.
use mecha_application::mechasim_replay::{
    MECHASIM_MAX_RECORDING_BYTES, MECHASIM_REVISION, MechaSimMotorBinding, MechaSimReplayOrigin,
    decode_mechasim_motor_replay,
};
use mecha_application::saved_rover_bench::{
    RoverBodies, SavedRoverBenchPlan, SimplifiedRoverMassAndShape,
};
use mecha_simulation::{driven_rover::demonstration_motor_parameters, rover_bench::STEP_S};
use serde_json::{Value, json};
use std::{error::Error, fs::File, io::Read, path::PathBuf};
use uuid::Uuid;

const USAGE: &str = "usage: run_saved_rover PROJECT CHASSIS_BODY REAR_BODY FRONT_BODY REAR_AXLE FRONT_AXLE [--replay RECORDING LOCAL_PORT_UUID EXACT_MECHASIM_COMPONENT] [--limits MAX_V MAX_A MAX_NM]";
const DRIVE_VOLTAGE_V: f64 = 6.0;
const STEPS: u32 = 240;

const LIMIT_NAMES: [&str; 3] = ["terminal_voltage_v", "winding_current_a", "shaft_torque_nm"];

#[derive(Default)]
struct LimitObservation {
    peak_magnitude: f64,
    signed_value_at_peak: f64,
    peak_step: u32,
    first_exceeded_step: Option<u32>,
}

struct RunLimits {
    ratings: [f64; 3],
    observations: [LimitObservation; 3],
    step_count: u32,
}

impl RunLimits {
    fn new(ratings: [f64; 3]) -> Result<Self, Box<dyn Error>> {
        if ratings
            .iter()
            .any(|rating| !rating.is_finite() || *rating <= 0.0)
        {
            return Err("demo ratings must be finite and strictly positive (V, A, N·m)".into());
        }
        Ok(Self {
            ratings,
            observations: std::array::from_fn(|_| LimitObservation::default()),
            step_count: 0,
        })
    }

    fn observe(&mut self, step: u32, values: [f64; 3]) -> Result<(), Box<dyn Error>> {
        if step != self.step_count + 1 || values.iter().any(|value| !value.is_finite()) {
            return Err("limit checks require finite telemetry at consecutive fixed steps".into());
        }
        for ((value, rating), seen) in values
            .into_iter()
            .zip(self.ratings)
            .zip(&mut self.observations)
        {
            let magnitude = value.abs();
            if seen.peak_step == 0 || magnitude > seen.peak_magnitude {
                seen.peak_magnitude = magnitude;
                seen.signed_value_at_peak = value;
                seen.peak_step = step;
            }
            if magnitude > rating {
                seen.first_exceeded_step.get_or_insert(step);
            }
        }
        self.step_count = step;
        Ok(())
    }

    fn report(&self) -> Value {
        let checks: Vec<_> = LIMIT_NAMES.into_iter().zip(self.ratings).zip(&self.observations)
            .map(|((quantity, rating), seen)| json!({
                "quantity": quantity,
                "absolute_limit": rating,
                "peak_magnitude": seen.peak_magnitude,
                "signed_value_at_peak": seen.signed_value_at_peak,
                "peak_step": seen.peak_step,
                "first_exceeded_step": seen.first_exceeded_step,
                "status": if seen.first_exceeded_step.is_some() { "exceeded" } else { "within_limit" },
            }))
            .collect();
        json!({
            "status": if self.observations.iter().any(|seen| seen.first_exceeded_step.is_some()) {
                "exceeded"
            } else {
                "within_limits"
            },
            "checked_steps": self.step_count,
            "basis": "caller-supplied absolute simulation limits, checked after every fixed solver step",
            "checks": checks,
        })
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let path = PathBuf::from(args.next().ok_or(USAGE)?);
    let mut id = || -> Result<Uuid, Box<dyn Error>> {
        Ok(args.next().ok_or(USAGE)?.to_str().ok_or(USAGE)?.parse()?)
    };
    let ids = RoverBodies {
        chassis_body: id()?,
        rear_wheel_body: id()?,
        front_wheel_body: id()?,
        rear_axle_joint: id()?,
        front_axle_joint: id()?,
    };
    let mut replay_input = None;
    let mut limits = None;
    while let Some(flag) = args.next() {
        match flag.to_str() {
            Some("--replay") if replay_input.is_none() => {
                let path = PathBuf::from(args.next().ok_or(USAGE)?);
                let port = args.next().ok_or(USAGE)?;
                let port = port.to_str().ok_or(USAGE)?.parse::<Uuid>()?;
                let motor = args.next().ok_or(USAGE)?.into_string().map_err(|_| USAGE)?;
                replay_input = Some((path, port, motor));
            }
            Some("--limits") if limits.is_none() => {
                let mut ratings = [0.0; 3];
                for rating in &mut ratings {
                    let raw = args.next().ok_or(USAGE)?;
                    *rating = raw.to_str().ok_or(USAGE)?.parse()?;
                }
                limits = Some(RunLimits::new(ratings)?);
            }
            _ => return Err(USAGE.into()),
        }
    }
    let (project, version) = mecha_project::load_project_with_fingerprint(&path)?;
    let plan = SavedRoverBenchPlan::bind(&project, ids, SimplifiedRoverMassAndShape::default())?;
    let (voltage, electrical_source) = if let Some((recording, port, motor)) = replay_input {
        // The mechanical binding already selected a valid rear wheel body.
        // This version accepts a declared port UUID, not a hardware mapping.
        let wheel = project
            .bodies
            .iter()
            .find(|body| body.id == ids.rear_wheel_body)
            .ok_or("rear wheel is not present in the verified project")?;
        let binding = MechaSimMotorBinding {
            mechalab_component_id: wheel.component_id,
            mechalab_port_id: port,
            mechasim_component_id: motor,
        };
        let mut bytes = Vec::new();
        File::open(recording)?
            .take(MECHASIM_MAX_RECORDING_BYTES as u64 + 1)
            .read_to_end(&mut bytes)?;
        let sample = decode_mechasim_motor_replay(&bytes, &binding)?;
        if sample.origin != MechaSimReplayOrigin::LocalElectricalDemo {
            return Err("this bench requires an explicit electrical-mode recording, not an MCP batch with unspecified mode".into());
        }
        if sample.voltage_v.abs() > demonstration_motor_parameters().max_terminal_voltage_v {
            return Err("recorded motor voltage exceeds this bench's example motor rails".into());
        }
        (
            sample.voltage_v,
            json!({
                "mode": "constant_final_voltage_from_pinned_mechasim_electrical_recording",
                "revision": MECHASIM_REVISION,
                "source_component": sample.binding.mechasim_component_id,
                "rear_wheel_component": sample.binding.mechalab_component_id,
                "declared_port": sample.binding.mechalab_port_id,
                "steps": sample.steps_executed,
                "duration_ms": sample.simulated_duration_ms,
                "recorded_current_magnitude_a": sample.current_magnitude_a,
                "recorded_signed_speed_rpm": sample.signed_speed_rpm
            }),
        )
    } else {
        (DRIVE_VOLTAGE_V, json!({"mode": "synthetic_fixed_voltage"}))
    };
    let mut bench = plan.start(demonstration_motor_parameters())?;
    let mut trace = Vec::new();
    for step in 1..=STEPS {
        let sample = bench.step(voltage)?;
        let motor = sample
            .motor
            .ok_or("a powered bench step did not report motor telemetry")?;
        if let Some(limits) = &mut limits {
            limits.observe(
                step,
                [
                    motor.terminal_voltage_v,
                    motor.state.current_a,
                    motor.shaft_torque_nm,
                ],
            )?;
        }
        if step % 12 == 0 {
            trace.push(json!({
                "step": sample.motion.step,
                "time_s": sample.motion.time_s,
                "chassis_project_x_m": sample.motion.chassis_xy_m[0] + plan.authored_chassis_x_m,
                "chassis_project_z_m": sample.motion.chassis_xy_m[1],
                "forward_velocity_m_s": sample.motion.chassis_velocity_m_s[0],
                "rear_drive_shaft_rad_s": motor.shaft_speed_rad_per_s,
                "shaft_torque_nm": motor.shaft_torque_nm,
                "winding_current_a": motor.state.current_a,
                "terminal_voltage_v": motor.terminal_voltage_v,
                "wheel_contacts": sample.motion.wheel_on_floor
            }));
        }
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "schema": "mechalab.saved-rover-bench.v1",
            "project_id": plan.project_id,
            "manifest_sha256": version,
            "chassis": ids.chassis_body,
            "wheels": [ids.rear_wheel_body, ids.front_wheel_body],
            "axles": [ids.rear_axle_joint, ids.front_axle_joint],
            "fixed_step_s": STEP_S,
            "voltage_command_v": voltage,
            "electrical_source": electrical_source,
            "simulation_limits": limits.as_ref().map_or_else(
                || json!({ "status": "not_evaluated", "reason": "no limits supplied" }),
                RunLimits::report,
            ),
            "assumptions": [
                "synthetic motor ratings and explicit example masses",
                "fixed 2D side view, level floor, chassis box and two equal discs",
                "rear direct drive and passive front axle; no steering, load controller or hardware"
            ],
            "samples": trace
        }))?
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compares_signed_samples_by_magnitude_and_retains_first_exceedance() {
        let mut limits = RunLimits::new([12.0, 2.0, 1.0]).unwrap();
        limits.observe(1, [12.0, -2.5, 0.0]).unwrap();
        limits.observe(2, [11.0, 3.0, -1.1]).unwrap();
        limits.observe(3, [-10.0, -3.0, -1.0]).unwrap();
        let report = limits.report();
        assert_eq!(report["status"], "exceeded");
        assert_eq!(report["checked_steps"], 3);
        assert_eq!(report["checks"][0]["status"], "within_limit");
        assert_eq!(report["checks"][1]["first_exceeded_step"], 1);
        assert_eq!(report["checks"][1]["signed_value_at_peak"], 3.0);
        assert_eq!(report["checks"][1]["peak_step"], 2);
        assert_eq!(report["checks"][2]["signed_value_at_peak"], -1.1);
    }

    #[test]
    fn rejects_nonfinite_nonpositive_and_skipped_inputs() {
        for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(RunLimits::new([10.0, 1.0, invalid]).is_err());
        }
        let mut limits = RunLimits::new([10.0, 1.0, 1.0]).unwrap();
        assert!(limits.observe(2, [0.0; 3]).is_err());
        assert!(limits.observe(1, [0.0, f64::INFINITY, 0.0]).is_err());
        limits.observe(1, [0.0; 3]).unwrap();
        assert_eq!(limits.report()["status"], "within_limits");
    }
}
