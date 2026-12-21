//! Native saved-rover acceptance check. No external interpreter or simulator.
use mecha_application::{native_3d::bind_verified_meshes, saved_rover_bench::RoverBodies};
use mecha_simulation::native_3d::{Sample, Setup};
use serde_json::json;
use std::path::{Path, PathBuf};
use uuid::Uuid;

fn run(
    path: &Path,
    doc: &mecha_domain::ProjectDocument,
    ids: RoverBodies,
    friction: f64,
    voltage: f64,
    side_n: f64,
) -> Result<(Sample, f64), String> {
    let mut world = bind_verified_meshes(
        path,
        doc,
        ids,
        Setup {
            friction,
            ..Setup::default()
        },
    )?;
    for _ in 0..240 {
        world.step(0.0, 0.0)?;
    }
    if world.sample().wheel_contacts != [true, true] {
        return Err("failed to settle onto both native wheel contacts".into());
    }
    let start_x = world.sample().chassis.position_m[0];
    for _ in 0..480 {
        world.step(voltage, side_n)?;
    }
    Ok((world.sample(), start_x))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut input = std::env::args_os().skip(1);
    let path = PathBuf::from(
        input
            .next()
            .ok_or("usage: native_3d_rover SAVED_DEMO_PROJECT")?,
    );
    if input.next().is_some() {
        return Err("usage: native_3d_rover SAVED_DEMO_PROJECT".into());
    }
    let (doc, sha) = mecha_project::load_project_with_fingerprint(&path)?;
    let id = |value: u128| Uuid::from_u128(0x4d4c_524f_5645_4000_8000_0000_0000_0000 | value);
    let ids = RoverBodies {
        chassis_body: id(0x14),
        rear_wheel_body: id(0x16),
        front_wheel_body: id(0x15),
        rear_axle_joint: id(0x29),
        front_axle_joint: id(0x28),
    };
    let adjacent = bind_verified_meshes(&path, &doc, ids, Setup::default())?
        .setup()
        .adjacent_bounds_overlap();
    let (forward, x0) = run(&path, &doc, ids, 0.9, 6.0, 0.0)?;
    let (reverse, x1) = run(&path, &doc, ids, 0.9, -6.0, 0.0)?;
    let (slip, x2) = run(&path, &doc, ids, 0.0, 6.0, 0.0)?;
    let (side, _) = run(&path, &doc, ids, 0.0, 0.0, 0.4)?;
    let x = forward.chassis.position_m[0] - x0;
    let rev_x = reverse.chassis.position_m[0] - x1;
    let no_grip_x = slip.chassis.position_m[0] - x2;
    if x <= 0.1
        || rev_x >= -0.1
        || no_grip_x.abs() >= 0.05
        || side.chassis.position_m[1].abs() <= 0.05
        || forward.back_emf_v <= 0.05
        || forward != run(&path, &doc, ids, 0.9, 6.0, 0.0)?.0
    {
        return Err(format!("3D verification failed: forward={x}, reverse={rev_x}, no_traction={no_grip_x}, side={side:?}").into());
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "schema": "mechalab.native-3d-rover.v1",
            "engine": "embedded Rapier 3D f64",
            "project_sha256": sha,
            "forward_m": x, "reverse_m": rev_x, "no_traction_m": no_grip_x,
            "unpowered_side_force_y_m": side.chassis.position_m[1],
            "back_emf_v": forward.back_emf_v, "current_a": forward.current_a,
            "exact_repeat": true,
            "collision_dimensions_from_verified_meshes": true,
            "adjacent_initial_bounds_overlap_rear_front": adjacent,
            "limitations": "Synthetic circuit and simplified shapes; adjacent CAD interference and hardware not evaluated."
        }))?
    );
    Ok(())
}
