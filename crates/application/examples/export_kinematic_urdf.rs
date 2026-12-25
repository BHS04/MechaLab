use mecha_application::urdf_export::{UrdfMotionLimits, export_kinematic_urdf, write_new_urdf};
use std::path::Path;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().collect();
    if args.len() != 7 {
        return Err("Usage: export_kinematic_urdf PROJECT.json OUTPUT.urdf ROTARY_EFFORT_NM ROTARY_SPEED_RAD_S LINEAR_EFFORT_N LINEAR_SPEED_M_S".into());
    }
    let (doc, sha) = mecha_project::load_project_with_fingerprint(Path::new(&args[1]))?;
    let limits = UrdfMotionLimits {
        rotary_effort_nm: args[3].parse()?,
        rotary_velocity_rad_s: args[4].parse()?,
        linear_effort_n: args[5].parse()?,
        linear_velocity_m_s: args[6].parse()?,
    };
    let mut export = export_kinematic_urdf(&doc, limits)?;
    // Bind this CLI export to the exact saved revision, not editable labels.
    export.xml = export.xml.replacen(
        "<?xml version=\"1.0\"?>",
        &format!("<?xml version=\"1.0\"?>\n<!-- mechalab_manifest_sha256: {sha} -->"),
        1,
    );
    write_new_urdf(Path::new(&args[2]), &export)?;
    println!(
        "Exported kinematic tree: {} bodies, {} joints, {} reversed edges.",
        export.body_count, export.joint_count, export.reversed_joint_count
    );
    Ok(())
}
