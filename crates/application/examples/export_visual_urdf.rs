use mecha_application::{urdf_export::UrdfMotionLimits, urdf_visuals::review_saved_visual_urdf};
use std::path::Path;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    if args.len() != 7 {
        return Err("Usage: export_visual_urdf PROJECT.json NEW_DIRECTORY ROTARY_EFFORT_NM ROTARY_SPEED_RAD_S LINEAR_EFFORT_N LINEAR_SPEED_M_S".into());
    }
    let source = Path::new(&args[1]);
    let bundle = review_saved_visual_urdf(
        source,
        None,
        UrdfMotionLimits {
            rotary_effort_nm: args[3].parse()?,
            rotary_velocity_rad_s: args[4].parse()?,
            linear_effort_n: args[5].parse()?,
            linear_velocity_m_s: args[6].parse()?,
        },
    )?;
    let urdf = bundle.write_new_directory(source, Path::new(&args[2]))?;
    println!(
        "Exported {} body visuals, {} distinct meshes, {} triangles. URDF: {}",
        bundle.visual_count,
        bundle.unique_mesh_count,
        bundle.triangle_count,
        urdf.display()
    );
    Ok(())
}
