use mecha_application::motion_rehearsal::{Arm, CUPCAKE_WAVE, ShoulderModel, rehearse_with_model};
use serde_json::json;

fn main() -> Result<(), &'static str> {
    let (mode, mass) = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => (ShoulderModel::Placeholder, None),
        [option] if option == "--cupcake-cad" => (ShoulderModel::CupCakeReverseT, None),
        [option, flag, mass] if option == "--cupcake-cad" && flag == "--mass-kg" => (
            ShoulderModel::CupCakeReverseT,
            Some(mass.parse::<f64>().map_err(|_| "Invalid mass")?),
        ),
        _ => return Err("Usage: motion_wave [--cupcake-cad [--mass-kg MASS]]"),
    };
    let mut arm = Arm::for_model(mode);
    if let Some(mass_kg) = mass {
        arm.mass_kg = mass_kg;
    }
    let wave = rehearse_with_model(arm, &CUPCAKE_WAVE, mode)?;
    println!(
        "{}",
        json!({
            "mode": format!("{mode:?}; simulation only"),
            "elapsed_s": wave.duration_s(),
            "moving_mass_kg": arm.mass_kg,
            "motion_rms_error_deg": wave.motion_rms_error_deg,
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
