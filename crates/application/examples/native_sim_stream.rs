//! Emit an opt-in, bounded live stream from MechaLab's bundled Rapier solver.
use mecha_application::native_assembly::{AssemblySettings, demo, read_saved};
use mecha_simulation::{
    assembly_3d::{JointKind, PositionDrive},
    native_3d::STEP_S,
};
use serde_json::json;
use std::{
    io::{self, BufWriter, Write},
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};

const STEPS_PER_SAMPLE: u32 = 12;
const SAMPLE_COUNT: u32 = 100;
const USAGE: &str = "usage: native_sim_stream [--fast] [--body-poses] [--urdf-joints] [--exercise] [--passive-articulated|--articulated-motors|--articulated-floor|--articulated-floor-motors --drive-joint joint_UUID] [--settings SETTINGS.json] [SAVED_PROJECT.json]";

fn write_record(out: &mut impl Write, record: &serde_json::Value) -> io::Result<()> {
    serde_json::to_writer(&mut *out, record)?;
    out.write_all(b"\n")?;
    out.flush()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut fast = false;
    let mut body_poses = false;
    let mut path = None;
    let mut urdf_joints = false;
    let mut exercise = false;
    let mut passive_articulated = false;
    let mut articulated_motors = false;
    let mut articulated_floor = false;
    let mut floor_motors = false;
    let mut drive_joint = None;
    let mut settings_path = None;
    let mut args = std::env::args_os().skip(1);
    while let Some(arg) = args.next() {
        if arg == "--fast" && !fast {
            fast = true;
        } else if arg == "--body-poses" && !body_poses {
            body_poses = true;
        } else if arg == "--urdf-joints" && !urdf_joints {
            urdf_joints = true;
        } else if arg == "--exercise" && !exercise {
            exercise = true;
        } else if arg == "--passive-articulated" && !passive_articulated {
            passive_articulated = true;
        } else if arg == "--articulated-motors" && !articulated_motors {
            articulated_motors = true;
        } else if arg == "--articulated-floor" && !articulated_floor {
            articulated_floor = true;
        } else if arg == "--articulated-floor-motors" && !floor_motors {
            floor_motors = true;
        } else if arg == "--drive-joint" && drive_joint.is_none() {
            drive_joint = Some(
                args.next()
                    .ok_or(USAGE)?
                    .into_string()
                    .map_err(|_| "invalid joint ID")?,
            );
        } else if arg == "--settings" && settings_path.is_none() {
            settings_path = Some(PathBuf::from(args.next().ok_or(USAGE)?));
        } else if arg == "--help" && path.is_none() {
            println!("{USAGE}");
            return Ok(());
        } else if path.is_none() && !arg.to_string_lossy().starts_with('-') {
            path = Some(PathBuf::from(arg));
        } else {
            return Err(USAGE.into());
        }
    }
    if ((urdf_joints || settings_path.is_some()) && path.is_none()) || (exercise && !urdf_joints) {
        return Err(
            "--urdf-joints and --settings need a saved project; --exercise is only for its simulation test."
                .into(),
        );
    }
    if floor_motors
        && (passive_articulated
            || articulated_motors
            || articulated_floor
            || !urdf_joints
            || !body_poses
            || !exercise
            || settings_path.is_none()
            || drive_joint.is_none())
    {
        return Err("--articulated-floor-motors requires saved floor settings, --body-poses, --urdf-joints, --exercise, and --drive-joint joint_UUID without other profiles".into());
    }
    if drive_joint.is_some() && !floor_motors {
        return Err("--drive-joint is for --articulated-floor-motors only".into());
    }
    let floor_profile = articulated_floor || floor_motors;
    let motor_profile = articulated_motors || floor_motors;
    if articulated_floor
        && (passive_articulated
            || articulated_motors
            || !urdf_joints
            || !body_poses
            || exercise
            || settings_path.is_none())
    {
        return Err("--articulated-floor requires saved settings, --urdf-joints and --body-poses, without other articulated profiles or --exercise".into());
    }
    if articulated_motors
        && (passive_articulated
            || !urdf_joints
            || !body_poses
            || !exercise
            || settings_path.is_none())
    {
        return Err("--articulated-motors requires saved settings, --urdf-joints, --body-poses and --exercise; not --passive-articulated".into());
    }
    if passive_articulated && (!urdf_joints || !body_poses || exercise || settings_path.is_none()) {
        return Err("--passive-articulated requires saved settings, --urdf-joints and --body-poses, without --exercise".into());
    }
    let mut ids = Vec::new();
    let original = match path {
        Some(path) if urdf_joints => {
            let (doc, sha) = mecha_project::load_project_with_fingerprint(&path)?;
            let snapshot = read_saved(&path, Some(&doc), 1.0)?;
            if snapshot.saved_sha256.as_deref() != Some(sha.as_str()) {
                return Err("Saved revision changed while binding joint identities.".into());
            }
            // read_saved preserves doc.joints order. Never resolve via display labels.
            ids = doc
                .joints
                .iter()
                .map(|j| format!("joint_{}", j.id.simple()))
                .collect();
            snapshot
        }
        Some(path) => read_saved(&path, None, 1.0)?,
        None => demo(),
    };
    let (input, floor, friction, binding) = if let Some(path) = settings_path {
        let settings = AssemblySettings::load(&path)?;
        let applied = settings.apply_to(&original)?;
        let canonical =
            AssemblySettings::from_snapshot(&applied, settings.floor, settings.friction)?;
        let json = canonical.binding_json()?;
        (applied, settings.floor, settings.friction, Some(json))
    } else {
        (original, true, 0.6, None)
    };
    let moving: Vec<_> = input
        .joints
        .iter()
        .enumerate()
        .filter_map(|(index, (name, joint))| match joint.kind {
            JointKind::Fixed => None,
            JointKind::Revolute { .. } => {
                Some((index, if urdf_joints { &ids[index] } else { name }, "rad"))
            }
            JointKind::Prismatic { .. } => {
                Some((index, if urdf_joints { &ids[index] } else { name }, "m"))
            }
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
    if (passive_articulated || articulated_motors)
        && (floor
            || input.collision_mode() != mecha_application::native_assembly::CollisionMode::Boxes)
    {
        return Err("articulated mode supports saved box settings without a floor only".into());
    }
    if floor_profile
        && (!floor
            || input.collision_mode() != mecha_application::native_assembly::CollisionMode::Boxes)
    {
        return Err(
            "articulated floor mode requires saved box settings with the floor enabled".into(),
        );
    }
    let selected = if let Some(name) = &drive_joint {
        let (index, _, unit) = moving
            .iter()
            .find(|(_, id, _)| *id == name)
            .ok_or("selected drive joint does not exist in the saved movable joint table")?;
        if *unit != "m" {
            return Err("floor motor exercise requires a selected prismatic joint".into());
        }
        let JointKind::Prismatic {
            metres: Some([lo, hi]),
        } = input.joints[*index].1.kind
        else {
            return Err("selected drive requires explicit authored prismatic limits".into());
        };
        if lo > 0. || hi < 0.4 {
            return Err("floor motor exercise requires authored travel from zero to +0.4 m".into());
        }
        Some(*index)
    } else {
        None
    };
    let mut world = input.start(floor, friction)?;
    if floor_motors {
        world.enable_articulated_floor_motor_tree()?;
    } else if articulated_floor {
        world.enable_articulated_floor_tree()?;
    } else if articulated_motors {
        world.enable_articulated_motor_tree()?;
    } else if passive_articulated {
        world.enable_passive_articulated_tree()?;
    }
    if input.saved_sha256.is_none() {
        world.impulse(3, [0.7, 0.0, 0.0])?;
    }
    // A bounded, synthetic position rehearsal; only actual measured coordinates are emitted.
    let drives = |phase: f64| -> Result<Vec<Option<PositionDrive>>, Box<dyn std::error::Error>> {
        input
            .joints
            .iter()
            .map(|(_, joint)| {
                let magnitude = match joint.kind {
                    JointKind::Fixed => return Ok(None),
                    JointKind::Revolute { .. } => 0.25,
                    JointKind::Prismatic { .. } => 0.02,
                };
                PositionDrive::defaults(joint.kind, phase * magnitude)
                    .map(Some)
                    .ok_or_else(|| "Joint has unsupported position motor limits.".into())
            })
            .collect()
    };
    // A separate benchmark profile leaves the other joints free. Settle
    // for one second, then apply the bounded horizontal-stage command.
    let floor_commands = |moving: bool| -> Vec<Option<PositionDrive>> {
        let mut commands = vec![None; input.joints.len()];
        if moving {
            if let Some(i) = selected {
                commands[i] = Some(PositionDrive {
                    target: 0.4,
                    stiffness: 100.,
                    damping: 0.01,
                    max_effort: 1.5,
                });
            }
        }
        commands
    };
    if exercise {
        if floor_motors {
            world.configure_articulated_position_drives(&floor_commands(false))?;
        } else if articulated_motors {
            world.configure_articulated_position_drives(&drives(0.0)?)?;
        } else {
            world.configure_position_drives(&drives(0.0)?)?;
        }
    }
    let mut out = BufWriter::new(io::stdout().lock());
    let mut header = json!({
            "type": "header",
            "schema": "mechalab.native-sim-stream.v1",
            "engine": if floor_motors { "rapier3d-f64-articulated-floor-motors-v1" } else if articulated_floor { "rapier3d-f64-articulated-floor-v1" } else if articulated_motors { "rapier3d-f64-articulated-motors-v1" } else if passive_articulated { "rapier3d-f64-articulated-passive-v1" } else { "rapier3d-f64" },
            "manifest_sha256": input.saved_sha256,
            "step_ns": (STEP_S * 1_000_000_000.0).round() as u64,
            "sample_period_ns": (f64::from(STEPS_PER_SAMPLE) * STEP_S * 1_000_000_000.0).round() as u64,
            "sample_count": SAMPLE_COUNT,
            "joints": moving.iter().map(|(_, name, unit)| json!({"name": name, "unit": unit})).collect::<Vec<_>>(),
    });
    if motor_profile {
        header["motor_effort_measurement"] = json!("unavailable");
    }
    if floor_motors {
        header["drive_joint"] = json!(drive_joint);
    }
    if let Some(settings_json) = binding {
        header["physics_settings_sha256"] =
            json!(mecha_project::sha256_hex(settings_json.as_bytes()));
        header["physics_settings_json"] = json!(settings_json);
    }
    if urdf_joints {
        header["joint_identity"] = json!("urdf_uuid_v1");
    }
    if body_poses {
        if input
            .bodies
            .iter()
            .any(|body| body.name.len() > 160 || body.name.chars().any(char::is_control))
        {
            return Err("Body labels must be at most 160 bytes with no control characters.".into());
        }
        header["body_frames"] = json!(
            input
                .bodies
                .iter()
                .enumerate()
                .map(|(index, body)| {
                    let frame = match body.id {
                        Some(id) => format!("mechalab_body_{}", id.simple()),
                        None => format!("mechalab_demo_body_{index}"),
                    };
                    json!({"frame": frame, "body_id": body.id, "name": body.name})
                })
                .collect::<Vec<_>>()
        );
    }
    write_record(&mut out, &header)?;
    let start = Instant::now();
    for number in 0..SAMPLE_COUNT {
        if exercise {
            let phase =
                (std::f64::consts::TAU * f64::from(number + 1) / f64::from(SAMPLE_COUNT)).sin();
            if floor_motors {
                world.configure_articulated_position_drives(&floor_commands(number >= 20))?;
            } else if articulated_motors {
                world.configure_articulated_position_drives(&drives(phase)?)?;
            } else {
                world.configure_position_drives(&drives(phase)?)?;
            }
        }
        let mut floor_impulses = if floor_profile {
            vec![0.; input.bodies.len()]
        } else {
            Vec::new()
        };
        let mut tangent_impulses = if floor_motors {
            vec![0.; input.bodies.len()]
        } else {
            Vec::new()
        };
        for _ in 0..STEPS_PER_SAMPLE {
            world.step()?;
            if floor_profile {
                for observation in world
                    .articulated_floor_observations()
                    .ok_or("invalid floor observation")?
                {
                    floor_impulses[observation.body_index] += observation.solver_normal_impulse_n_s;
                    if floor_motors {
                        tangent_impulses[observation.body_index] +=
                            observation.solver_tangent_impulse_sum_n_s;
                    }
                }
            }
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
        let mut sample = json!({
                "type": "sample",
                "tick": frame.ticks,
                "sim_time_ns": sim_elapsed.as_nanos() as u64,
                "position": position,
                "active_contact_pairs": frame.active_contacts,
        });
        if floor_profile {
            let observations = world
                .articulated_floor_observations()
                .ok_or("invalid floor observation")?;
            sample["floor_contacts"] = json!(
                observations
                    .iter()
                    .map(|o| {
                        let mut row = json!({
                "body_id":input.bodies[o.body_index].id,
                "gap_m":o.gap_m,
                "vertical_com_velocity_m_s":o.vertical_com_velocity_m_s,
                "active_pair":o.active_pair,
                "solver_normal_impulse_n_s":o.solver_normal_impulse_n_s,
                "interval_normal_impulse_n_s":floor_impulses[o.body_index]});
                        if floor_motors {
                            row["horizontal_com_velocity_m_s"] =
                                json!(o.horizontal_com_velocity_m_s);
                            row["solver_tangent_impulse_sum_n_s"] =
                                json!(o.solver_tangent_impulse_sum_n_s);
                            row["interval_tangent_impulse_sum_n_s"] =
                                json!(tangent_impulses[o.body_index]);
                        }
                        row
                    })
                    .collect::<Vec<_>>()
            );
        }
        if let Some(commands) = world.articulated_position_commands() {
            sample["motor_commands"] = json!(moving.iter().map(|(index, _, _)| {
                commands[*index].map(|d| json!({"target":d.target,"stiffness":d.stiffness,"damping":d.damping,"max_effort":d.max_effort}))
            }).collect::<Vec<_>>());
        }
        if body_poses {
            if frame.bodies.iter().any(|p| {
                p.position_m
                    .into_iter()
                    .chain(p.rotation_xyzw)
                    .any(|v| !v.is_finite())
            }) {
                return Err("Rapier produced a non-finite body pose.".into());
            }
            sample["body_poses"] =
                json!(frame.bodies.iter().map(|p|
                json!({"translation_m": p.position_m, "rotation_xyzw": p.rotation_xyzw})
            ).collect::<Vec<_>>());
        }
        write_record(&mut out, &sample)?;
    }
    Ok(())
}
