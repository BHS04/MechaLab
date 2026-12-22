use mecha_application::motion_rehearsal::{Arm, CUPCAKE_WAVE, ShoulderModel, rehearse_with_model};
use serde_json::json;

fn main() -> Result<(), &'static str> {
    let mode = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => ShoulderModel::Placeholder,
        [option] if option == "--cupcake-cad" => ShoulderModel::CupCakeReverseT,
        _ => return Err("Usage: motion_wave [--cupcake-cad]"),
    };
    let wave = rehearse_with_model(Arm::for_model(mode), &CUPCAKE_WAVE, mode)?;
    println!(
        "{}",
        json!({
            "mode": format!("{mode:?}; simulation only"),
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
