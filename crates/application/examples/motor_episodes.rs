//! Produce deterministic, simulation-only motor-response training episodes.
use mecha_application::{native_3d::bind_verified_meshes, saved_rover_bench::RoverBodies};
use mecha_simulation::native_3d::{STEP_S, Sample, Setup};
use serde_json::{Value, json};
use std::{
    io::{self, BufWriter, Write},
    path::PathBuf,
};
use uuid::Uuid;

const WARMUP: u32 = 240;
const SAMPLES: u32 = 360;
const SEGMENT: u32 = 90;

fn recorded_state(sample: Sample, instantaneous_speed: f64) -> Value {
    json!({
        "current_a": sample.current_a,
        "rear_speed_rad_s": instantaneous_speed,
        "chassis_x_m": sample.chassis.position_m[0],
        "wheel_contacts": sample.wheel_contacts,
    })
}

fn record(out: &mut impl Write, value: Value) -> io::Result<()> {
    serde_json::to_writer(&mut *out, &value)?;
    out.write_all(b"\n")
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let path = PathBuf::from(
        args.next()
            .ok_or("usage: motor_episodes SAVED_INERT_ROVER.json")?,
    );
    if args.next().is_some() {
        return Err("usage: motor_episodes SAVED_INERT_ROVER.json".into());
    }
    let (doc, sha) = mecha_project::load_project_with_fingerprint(&path)?;
    // Explicit bindings to the generated inert fixture. No guessed names or axes.
    let id = |x: u128| Uuid::from_u128(0x4d4c_524f_5645_4000_8000_0000_0000_0000 | x);
    let ids = RoverBodies {
        chassis_body: id(0x14),
        rear_wheel_body: id(0x16),
        front_wheel_body: id(0x15),
        rear_axle_joint: id(0x29),
        front_axle_joint: id(0x28),
    };
    let train = [
        [0., 3., 6., 0.],
        [0., -3., -6., 0.],
        [2., 4., 6., 8.],
        [-2., -4., -6., -8.],
        [6., 0., -6., 0.],
        [-6., 0., 6., 0.],
        [3., -3., 3., -3.],
        [8., 4., 0., 2.],
        [0., 0., 0., 0.],
        [-8., -4., 0., -2.],
        [4., 6., -2., 2.],
        [2., -8., 3., 0.],
    ];
    let test = [
        [1., 5., -5., 0.],
        [-1., -5., 5., 0.],
        [7., 2., 7., -4.],
        [0., -7., 0., 4.],
    ];
    let setup = Setup::default();
    let mut out = BufWriter::new(io::stdout().lock());
    record(
        &mut out,
        json!({
            "type": "header",
            "schema": "mechalab.motor-episodes.v1",
            "engine": "native Rapier 3D + synthetic winding model",
            "project_sha256": sha,
            "step_s": STEP_S,
            "settle_steps": WARMUP,
            "samples_per_episode": SAMPLES,
            "episode_count": train.len() + test.len(),
            "rear_axle": ids.rear_axle_joint,
            "limitations": "Fixed synthetic circuit and simplified collision shapes; not Altronics or hardware data."
        }),
    )?;
    let mut reset_reference: Option<Sample> = None;
    for (split, profiles) in [("train", train.as_slice()), ("test", test.as_slice())] {
        for (index, profile) in profiles.iter().enumerate() {
            let mut world = bind_verified_meshes(&path, &doc, ids, setup)?;
            for _ in 0..WARMUP {
                world.step(0., 0.)?;
            }
            let reset = world.sample();
            if reset.wheel_contacts != [true, true] || reset.current_a.abs() > 0.01 {
                return Err(format!(
                    "fresh simulation failed settling: contacts={:?}, current={} A",
                    reset.wheel_contacts, reset.current_a
                )
                .into());
            }
            if reset_reference.is_some_and(|sample| sample != reset) {
                return Err("fresh episodes did not reset to an identical state".into());
            }
            reset_reference = Some(reset);
            let episode = format!("{}-{:02}", split, index + 1);
            record(
                &mut out,
                json!({
                    "type": "episode",
                    "episode": episode,
                    "split": split,
                    "voltage_profile_v": profile,
                    "steps_per_segment": SEGMENT,
                    "state": recorded_state(reset, world.rear_shaft_speed_rad_s()),
                }),
            )?;
            for step in 0..SAMPLES {
                let before = world.sample();
                let before_speed = world.rear_shaft_speed_rad_s();
                let voltage = profile[(step / SEGMENT) as usize];
                let next = world.step(voltage, 0.)?;
                let next_speed = world.rear_shaft_speed_rad_s();
                if next.ticks != before.ticks + 1
                    || before_speed != next.rear_speed_rad_s
                    || [next.current_a, next_speed, next.rear_torque_nm]
                        .iter()
                        .any(|x| !x.is_finite())
                {
                    return Err("invalid sample from native physics".into());
                }
                record(
                    &mut out,
                    json!({
                        "type": "transition",
                        "episode": episode,
                        "step": step,
                        "voltage_v": voltage,
                        "obs": recorded_state(before, before_speed),
                        "next": recorded_state(next, next_speed)
                    }),
                )?;
            }
        }
    }
    record(
        &mut out,
        json!({"type":"complete", "rows": (train.len() + test.len()) * SAMPLES as usize}),
    )?;
    out.flush()?;
    Ok(())
}
