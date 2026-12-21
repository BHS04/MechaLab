//! Write a selected inert visual subset of a saved project to a new GLB file.
use mecha_application::rover_visual_export::{InertRoverSelection, export_saved_inert_rover_glb};
use std::{error::Error, fs::OpenOptions, io::Write, path::PathBuf};
use uuid::Uuid;

const USAGE: &str = "usage: export_inert_rover PROJECT OUTPUT.glb CHASSIS_ROOT_UUID [--chassis-visual UUID] --wheel UUID [--wheel UUID ...]";

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let project = PathBuf::from(args.next().ok_or(USAGE)?);
    let output = PathBuf::from(args.next().ok_or(USAGE)?);
    if !output
        .extension()
        .and_then(|s| s.to_str())
        .is_some_and(|s| s.eq_ignore_ascii_case("glb"))
    {
        return Err("output filename must end in .glb".into());
    }
    let root = args.next().ok_or(USAGE)?;
    let mut selection = InertRoverSelection {
        chassis_root: root.to_str().ok_or(USAGE)?.parse::<Uuid>()?,
        chassis_visuals: Vec::new(),
        wheel_visuals: Vec::new(),
    };
    while let Some(flag) = args.next() {
        let value = args.next().ok_or(USAGE)?;
        let id = value.to_str().ok_or(USAGE)?.parse::<Uuid>()?;
        match flag.to_str() {
            Some("--chassis-visual") => selection.chassis_visuals.push(id),
            Some("--wheel") => selection.wheel_visuals.push(id),
            _ => return Err(USAGE.into()),
        }
    }
    let bytes = export_saved_inert_rover_glb(&project, &selection)?;
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&output)?;
    file.write_all(&bytes)?;
    file.sync_all()?;
    println!("Wrote {} bytes to {}", bytes.len(), output.display());
    Ok(())
}
