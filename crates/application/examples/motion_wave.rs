use mecha_application::motion_rehearsal::{Arm, CUPCAKE_WAVE, rehearse};
use serde_json::json;

fn main() -> Result<(), &'static str> {
    let wave = rehearse(Arm::default(), &CUPCAKE_WAVE)?;
    println!(
        "{}",
        json!({
            "mode": "single-joint placeholder arm; simulation only",
            "elapsed_s": wave.duration_s(),
            "peak_tracking_error_deg": wave.peak_error_deg,
            "final_tracking_error_deg": wave.final_error_deg,
            "peak_torque_nm": wave.peak_torque_nm,
            "torque_limited_steps": wave.torque_limited_steps,
            "rate_limited_steps": wave.rate_limited_steps,
            "hard_stop_steps": wave.hard_stop_steps,
        })
    );
    Ok(())
}
