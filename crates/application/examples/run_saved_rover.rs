//! Run a deterministic synthetic direct-drive scenario on a validated saved
//! rover binding. The output is a local engineering record, not robot control.
use mecha_application::saved_rover_bench::{
    RoverBodies, SavedRoverBenchPlan, SimplifiedRoverMassAndShape,
};
use mecha_simulation::{driven_rover::demonstration_motor_parameters, rover_bench::STEP_S};
use serde_json::json;
use std::{error::Error, path::PathBuf};
use uuid::Uuid;

const USAGE: &str =
    "usage: run_saved_rover PROJECT CHASSIS_BODY REAR_BODY FRONT_BODY REAR_AXLE FRONT_AXLE";
const DRIVE_VOLTAGE_V: f64 = 6.0;
const STEPS: u32 = 240;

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
    if args.next().is_some() {
        return Err(USAGE.into());
    }
    let (project, version) = mecha_project::load_project_with_fingerprint(&path)?;
    let plan = SavedRoverBenchPlan::bind(&project, ids, SimplifiedRoverMassAndShape::default())?;
    let mut bench = plan.start(demonstration_motor_parameters())?;
    let mut trace = Vec::new();
    for step in 1..=STEPS {
        let sample = bench.step(DRIVE_VOLTAGE_V)?;
        if step % 12 == 0 {
            let motor = sample
                .motor
                .expect("a successful powered bench step includes telemetry");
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
            "voltage_command_v": DRIVE_VOLTAGE_V,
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
