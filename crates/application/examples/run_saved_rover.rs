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
use serde_json::json;
use std::{error::Error, fs::File, io::Read, path::PathBuf};
use uuid::Uuid;

const USAGE: &str = "usage: run_saved_rover PROJECT CHASSIS_BODY REAR_BODY FRONT_BODY REAR_AXLE FRONT_AXLE [--replay RECORDING LOCAL_PORT_UUID EXACT_MECHASIM_COMPONENT]";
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
    let replay_input = if let Some(flag) = args.next() {
        if flag != "--replay" {
            return Err(USAGE.into());
        }
        let path = PathBuf::from(args.next().ok_or(USAGE)?);
        let port = args.next().ok_or(USAGE)?;
        let port = port.to_str().ok_or(USAGE)?.parse::<Uuid>()?;
        let motor = args.next().ok_or(USAGE)?.into_string().map_err(|_| USAGE)?;
        if args.next().is_some() {
            return Err(USAGE.into());
        }
        Some((path, port, motor))
    } else {
        None
    };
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
            "voltage_command_v": voltage,
        "electrical_source": electrical_source,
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
