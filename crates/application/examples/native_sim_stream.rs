//! Emit an opt-in, bounded live stream from MechaLab's bundled Rapier solver.
use mecha_application::native_assembly::{demo, read_saved};
use mecha_simulation::{assembly_3d::JointKind, native_3d::STEP_S};
use serde_json::json;
use std::{
    io::{self, BufWriter, Write},
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};

const STEPS_PER_SAMPLE: u32 = 12;
const SAMPLE_COUNT: u32 = 100;
const USAGE: &str = "usage: native_sim_stream [--fast] [SAVED_PROJECT.json]";

fn write_record(out: &mut impl Write, record: &serde_json::Value) -> io::Result<()> {
    serde_json::to_writer(&mut *out, record)?;
    out.write_all(b"\n")?;
    out.flush()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut fast = false;
    let mut path = None;
    for arg in std::env::args_os().skip(1) {
        if arg == "--fast" && !fast {
            fast = true;
        } else if arg == "--help" && path.is_none() {
            println!("{USAGE}");
            return Ok(());
        } else if path.is_none() && !arg.to_string_lossy().starts_with('-') {
            path = Some(PathBuf::from(arg));
        } else {
            return Err(USAGE.into());
        }
    }
    let input = match path {
        Some(path) => read_saved(&path, None, 1.0)?,
        None => demo(),
    };
    let moving: Vec<_> = input
        .joints
        .iter()
        .enumerate()
        .filter_map(|(index, (name, joint))| match joint.kind {
            JointKind::Fixed => None,
            JointKind::Revolute { .. } => Some((index, name, "rad")),
            JointKind::Prismatic { .. } => Some((index, name, "m")),
        })
        .collect();
    let mut names = std::collections::BTreeSet::new();
    if moving.is_empty()
        || moving.iter().any(|(_, name, _)| {
            name.trim().is_empty()
                || name.len() > 160
                || name.chars().any(char::is_control)
                || !names.insert(*name)
        })
    {
        return Err(
            "Use 1 or more movable joints with unique, nonempty names (maximum 160 bytes).".into(),
        );
    }
    let mut world = input.start(true, 0.6)?;
    if input.saved_sha256.is_none() {
        world.impulse(3, [0.7, 0.0, 0.0])?;
    }
    let mut out = BufWriter::new(io::stdout().lock());
    write_record(
        &mut out,
        &json!({
            "type": "header",
            "schema": "mechalab.native-sim-stream.v1",
            "engine": "rapier3d-f64",
            "manifest_sha256": input.saved_sha256,
            "step_ns": (STEP_S * 1_000_000_000.0).round() as u64,
            "sample_period_ns": (f64::from(STEPS_PER_SAMPLE) * STEP_S * 1_000_000_000.0).round() as u64,
            "sample_count": SAMPLE_COUNT,
            "joints": moving.iter().map(|(_, name, unit)| json!({"name": name, "unit": unit})).collect::<Vec<_>>(),
        }),
    )?;
    let start = Instant::now();
    for _ in 0..SAMPLE_COUNT {
        for _ in 0..STEPS_PER_SAMPLE {
            world.step()?;
        }
        let frame = world.frame();
        let position: Vec<_> = moving
            .iter()
            .map(|(index, _, _)| frame.joint_coordinate[*index])
            .collect();
        if position.iter().any(|p| !p.is_finite()) {
            return Err("Rapier produced a non-finite joint position".into());
        }
        let sim_elapsed = Duration::from_secs_f64(f64::from(frame.ticks) * STEP_S);
        if !fast && let Some(wait) = (start + sim_elapsed).checked_duration_since(Instant::now()) {
            thread::sleep(wait);
        }
        write_record(
            &mut out,
            &json!({
                "type": "sample",
                "tick": frame.ticks,
                "sim_time_ns": sim_elapsed.as_nanos() as u64,
                "position": position,
                "active_contact_pairs": frame.active_contacts,
            }),
        )?;
    }
    Ok(())
}
