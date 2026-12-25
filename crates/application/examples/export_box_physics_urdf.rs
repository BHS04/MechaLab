use mecha_application::{
    native_assembly::AssemblySettings, urdf_export::UrdfMotionLimits,
    urdf_visuals::review_saved_box_physics_urdf,
};
use std::path::Path;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    if args.len() != 8 {
        return Err("Usage: export_box_physics_urdf PROJECT.json SETTINGS.json NEW_DIRECTORY ROTARY_EFFORT_NM ROTARY_SPEED_RAD_S LINEAR_EFFORT_N LINEAR_SPEED_M_S".into());
    }
    let source = Path::new(&args[1]);
    let settings = AssemblySettings::load(Path::new(&args[2]))?;
    let bundle = review_saved_box_physics_urdf(
        source,
        None,
        UrdfMotionLimits {
            rotary_effort_nm: args[4].parse()?,
            rotary_velocity_rad_s: args[5].parse()?,
            linear_effort_n: args[6].parse()?,
            linear_velocity_m_s: args[7].parse()?,
        },
        &settings,
    )?;
    let model = bundle.write_new_directory(source, Path::new(&args[3]))?;
    println!(
        "Exported {} collision boxes and {} moving-body inertias: {}",
        bundle.collision_count,
        bundle.inertial_count,
        model.display()
    );
    Ok(())
}
