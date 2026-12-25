use std::{
    fmt::Write as _,
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, TryRecvError},
    time::{Duration, Instant},
};

use eframe::egui::{self, Color32, Stroke};
use mecha_application::{
    DocumentSession,
    native_assembly::{
        AssemblySettings, AssemblySnapshot, CollisionMode, SolverProfile, SolverSettings, check_four_bar_demo, demo,
        four_bar_demo, read_saved,
    },
    position_timeline::{MAX_KEYFRAMES, PositionTimeline},
};
use mecha_simulation::{
    assembly_3d::{AssemblyWorld, Frame, JointKind, MAX_POSITION_DRIVES, PositionDrive},
    native_3d::STEP_S,
    virtual_encoder::{EncoderMount, Resolution},
    virtual_imu::ImuMount,
};
use sha2::{Digest, Sha256};
use uuid::Uuid;

use super::{
    encoder_recording::{EncoderRecording, MAX_ENCODERS},
    encoder_measurement::EncoderErrorProfile,
    episode_sensors::EpisodeSensors,
    imu_recording::ImuRecording,
    imu_noise::NoiseProfile,
    motion_tracking::{TrackingBaseline, TrackingReview, draw_comparison},
    native_3d_workbench::rotate,
    prediction_review::{Action as PredictionAction, PredictionPanel},
    recording_binding::SampleBinding,
    training_dataset::{ArticulatedContract, TrainingDataset},
    measured_dataset::MeasuredDataset,
    training_baseline::SharedReplayContext,
};

#[derive(Default)]
struct RunTrace {
    csv: String,
    samples: usize,
    assumptions_csv: String,
    collision_model: &'static str,
    position_columns: Vec<usize>,
    tracking: TrackingReview,
    profile: SolverProfile,
    floor_columns: Vec<usize>,
    replay_binding: Option<(String, String)>,
    sample_binding: Option<SampleBinding>,
}

impl RunTrace {
    fn new(input: &AssemblySnapshot, floor: bool, friction: f64) -> Self {
        let mut csv = String::from(
            "tick,time_s,active_contact_pairs,drive_joint,drive_voltage_v,current_a,back_emf_v,torque_nm,hinge_gap_m,off_plane_m",
        );
        for (i, (_, j)) in input.joints.iter().enumerate() {
            let unit = match j.kind {
                JointKind::Fixed => "fixed",
                JointKind::Revolute { .. } => "rad",
                JointKind::Prismatic { .. } => "m",
            };
            let _ = write!(csv, ",joint_{:02}_{unit}", i + 1);
        }
        // Keep the existing joint columns stable. Append applied assumptions
        // to every row so an exported trace is interpretable after resetting.
        csv.push_str(",floor_enabled,friction");
        let mut assumptions_csv = format!(",{floor},{friction:.12}");
        for (i, body) in input.bodies.iter().enumerate() {
            let _ = write!(csv, ",body_{:02}_mass_kg", i + 1);
            if let Some(mass) = body.input.mass_kg {
                let _ = write!(assumptions_csv, ",{mass:.12}");
            } else {
                assumptions_csv.push(',');
            }
        }
        // Stable provenance for saved projects; blank for built-in demo scenes.
        csv.push_str(",source_sha256");
        assumptions_csv.push(',');
        if let Some(sha) = &input.saved_sha256 {
            assumptions_csv.push_str(sha);
        }
        for (i, body) in input.bodies.iter().enumerate() {
            let _ = write!(csv, ",body_{:02}_uuid", i + 1);
            assumptions_csv.push(',');
            if let Some(id) = body.id {
                let _ = write!(assumptions_csv, "{id}");
            }
        }
        // Append body motion columns, preserving existing joint/mass columns.
        for i in 1..=input.bodies.len() {
            for field in [
                "origin_x_m",
                "origin_y_m",
                "origin_z_m",
                "qx",
                "qy",
                "qz",
                "qw",
                "com_vx_m_s",
                "com_vy_m_s",
                "com_vz_m_s",
                "wx_rad_s",
                "wy_rad_s",
                "wz_rad_s",
            ] {
                let _ = write!(csv, ",body_{i:02}_{field}");
            }
        }
        csv.push_str(",collision_model");
        let position_columns: Vec<_> = input
            .joints
            .iter()
            .enumerate()
            .filter_map(|(i, (_, joint))| {
                let fields = match joint.kind {
                    JointKind::Fixed => return None,
                    JointKind::Revolute { .. } => [
                        "target_rad",
                        "stiffness_nm_rad",
                        "damping_nms_rad",
                        "effort_limit_nm",
                        "last_impulse_abs_nms",
                    ],
                    JointKind::Prismatic { .. } => [
                        "target_m",
                        "stiffness_n_m",
                        "damping_ns_m",
                        "effort_limit_n",
                        "last_impulse_abs_ns",
                    ],
                };
                for field in fields {
                    let _ = write!(csv, ",position_joint_{:02}_{field}", i + 1);
                }
                Some(i)
            })
            .collect();
        csv.push('\n');
        Self {
            csv,
            samples: 0,
            assumptions_csv,
            collision_model: input.collision_mode().csv_name(),
            position_columns,
            tracking: TrackingReview::new(input),
            profile: SolverProfile::Legacy,
            floor_columns: Vec::new(),
            replay_binding: None,
            sample_binding: None,
        }
    }

    fn new_profile(
        input: &AssemblySnapshot,
        floor: bool,
        friction: f64,
        profile: SolverProfile,
    ) -> Result<Self, String> {
        let mut trace = Self::new(input, floor, friction);
        trace.profile = profile;
        if profile.is_legacy() {
            return Ok(trace);
        }
        trace.sample_binding = Some(SampleBinding::new(input, floor, friction, profile)?);
        trace.csv.pop();
        trace
            .csv
            .push_str(",articulated_solver_profile,motor_effort_measurement");
        for &i in &trace.position_columns {
            for field in ["target_si", "stiffness_si", "damping_si", "effort_limit_si"] {
                let _ = write!(trace.csv, ",articulated_joint_{:02}_{field}", i + 1);
            }
        }
        if profile.floor() {
            trace.floor_columns = input
                .bodies
                .iter()
                .enumerate()
                .filter_map(|(i, b)| b.input.mass_kg.is_some().then_some(i))
                .collect();
            for &i in &trace.floor_columns {
                for field in [
                    "gap_m",
                    "com_vx_m_s",
                    "com_vy_m_s",
                    "com_vz_m_s",
                    "active_pair",
                    "normal_impulse_n_s",
                    "tangent_impulse_sum_n_s",
                ] {
                    let _ = write!(trace.csv, ",floor_body_{:02}_{field}", i + 1);
                }
            }
        }
        trace.csv.push_str(
            ",recording_schema,effective_solver_settings_sha256,simulation_sample_sha256\n",
        );
        Ok(trace)
    }
    fn bind_articulated_replay(
        &mut self,
        input: &AssemblySnapshot,
        floor: bool,
        friction: f64,
        timeline: &PositionTimeline,
    ) -> Result<(), String> {
        if self.profile.is_legacy() || self.samples != 0 || self.replay_binding.is_some() {
            return Err(
                "Replay identity must be bound before the first articulated sample.".into(),
            );
        }
        let settings = SolverSettings::from_snapshot(input, floor, friction, self.profile)?;
        let settings_sha = format!("{:x}", Sha256::digest(settings.binding_json()?.as_bytes()));
        let timeline_sha = format!(
            "{:x}",
            Sha256::digest(timeline.binding_json(input)?.as_bytes())
        );
        self.replay_binding = Some((settings_sha, timeline_sha));
        let suffix =
            ",recording_schema,effective_solver_settings_sha256,simulation_sample_sha256\n";
        let prefix_len = self.csv.len() - suffix.len();
        self.csv.truncate(prefix_len);
        self.csv
            .push_str(",replay_settings_sha256,replay_timeline_sha256,timeline_sample_applied");
        self.csv.push_str(suffix);
        Ok(())
    }

    fn append_world(
        &mut self,
        world: &AssemblyWorld,
        frame: &Frame,
        drive: Option<(usize, f64)>,
        timeline_sample_applied: bool,
    ) {
        let row_start = self.csv.len();
        self.append(frame, drive);
        if self.profile.is_legacy() {
            return;
        }
        self.csv.pop();
        let _ = write!(self.csv, ",{},unavailable", self.profile.engine());
        let commands = world.articulated_position_commands();
        for &i in &self.position_columns {
            if let Some(d) = commands.and_then(|c| c.get(i)).copied().flatten() {
                let _ = write!(
                    self.csv,
                    ",{:.12},{:.12},{:.12},{:.12}",
                    d.target, d.stiffness, d.damping, d.max_effort
                );
            } else {
                self.csv.push_str(",,,,");
            }
        }
        let observations = world.articulated_floor_observations();
        for &i in &self.floor_columns {
            if let Some(o) = observations
                .as_ref()
                .and_then(|os| os.iter().find(|o| o.body_index == i))
            {
                let _ = write!(
                    self.csv,
                    ",{:.12},{:.12},{:.12},{:.12},{},{:.12},{:.12}",
                    o.gap_m,
                    o.horizontal_com_velocity_m_s[0],
                    o.horizontal_com_velocity_m_s[1],
                    o.vertical_com_velocity_m_s,
                    o.active_pair,
                    o.solver_normal_impulse_n_s,
                    o.solver_tangent_impulse_sum_n_s
                );
            } else {
                self.csv.push_str(",,,,,,,");
            }
        }
        if let Some((settings, timeline)) = &self.replay_binding {
            let _ = write!(self.csv, ",{settings},{timeline},{timeline_sample_applied}");
        }
        if let Some(binding) = &mut self.sample_binding {
            binding.advance(frame.ticks, &self.csv[row_start..]);
            let _ = write!(
                self.csv,
                ",2,{},{}",
                binding.settings_sha256, binding.sample_sha256
            );
        }
        self.csv.push('\n');
    }

    fn append(&mut self, frame: &Frame, drive: Option<(usize, f64)>) {
        let s = &mut self.csv;
        let _ = write!(
            s,
            "{},{:.12},{}",
            frame.ticks,
            f64::from(frame.ticks) * STEP_S,
            frame.active_contacts
        );
        if let Some((d, (i, volts))) = frame.drive.zip(drive) {
            let _ = write!(
                s,
                ",{},{volts:.12},{:.12},{:.12},{:.12}",
                i + 1,
                d.current_a,
                d.back_emf_v,
                d.torque_nm
            );
        } else {
            s.push_str(",,,,,");
        }
        if let Some(r) = frame.closed_loop {
            let _ = write!(s, ",{:.12},{:.12}", r.anchor_gap_m, r.off_plane_m);
        } else {
            s.push_str(",,");
        }
        for q in &frame.joint_coordinate {
            let _ = write!(s, ",{q:.12}");
        }
        s.push_str(&self.assumptions_csv);
        for (pose, velocity) in frame.bodies.iter().zip(&frame.body_velocity) {
            for v in pose
                .position_m
                .into_iter()
                .chain(pose.rotation_xyzw)
                .chain(velocity.linear_com_m_s)
                .chain(velocity.angular_rad_s)
            {
                let _ = write!(s, ",{v:.9}");
            }
        }
        let _ = write!(s, ",{}", self.collision_model);
        for &index in &self.position_columns {
            if let Some(motor) = frame.position_drives.get(index).copied().flatten() {
                let command = motor.command;
                let _ = write!(
                    s,
                    ",{:.12},{:.12},{:.12},{:.12},{:.12}",
                    command.target,
                    command.stiffness,
                    command.damping,
                    command.max_effort,
                    motor.last_solver_impulse_abs
                );
            } else {
                s.push_str(",,,,,");
            }
        }
        s.push('\n');
        self.samples += 1;
        if self.profile.is_legacy() { self.tracking.observe(frame); }
    }

    fn save(&self, path: &Path) -> std::io::Result<()> {
        use std::io::Write as _;
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(self.csv.as_bytes())
    }
}

/// Apply a command recipe to the selected simulated motor interface.
fn configure_profile_drives(
    profile: SolverProfile,
    world: &mut AssemblyWorld,
    commands: &[Option<PositionDrive>],
) -> Result<(), &'static str> {
    if profile.is_legacy() {
        world.configure_position_drives(commands)
    } else if profile.motors() {
        world.configure_articulated_position_drives(commands)
    } else {
        Err("Choose a motor-capable solver profile.")
    }
}

fn prepare_articulated_replay(
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    profile: SolverProfile,
    timeline: &PositionTimeline,
) -> Result<(AssemblyWorld, RunTrace), String> {
    if profile.is_legacy() || !profile.motors() || !timeline.can_play() {
        return Err("Articulated replay needs a motor profile and at least two keyframes.".into());
    }
    timeline.validate_for(input)?;
    let mut world = profile.start(input, floor, friction)?;
    configure_profile_drives(profile, &mut world, &timeline.sample_at(input, 0)?)?;
    let mut trace = RunTrace::new_profile(input, floor, friction, profile)?;
    trace.bind_articulated_replay(input, floor, friction, timeline)?;
    trace.append_world(&world, &world.frame(), None, true);
    Ok((world, trace))
}

/// Headless replay intentionally exports only measured simulation state and
/// labelled commands. It is not a qualified IMU/encoder training export.
pub fn export_articulated_timeline(
    project: &Path,
    settings_path: &Path,
    timeline_path: &Path,
    output: &Path,
) -> Result<usize, String> {
    if output.exists() {
        return Err("Choose a new output filename; existing files are not overwritten.".into());
    }
    let settings = SolverSettings::load(settings_path)?;
    let input = settings.apply_to(&read_saved(project, None, 1.0)?)?;
    let timeline = PositionTimeline::load(&input, timeline_path)?;
    let profile = settings.profile();
    let (mut world, mut trace) = prepare_articulated_replay(
        &input,
        settings.assumptions().floor,
        settings.assumptions().friction,
        profile,
        &timeline,
    )?;
    for tick in 1..=timeline.last_tick() {
        configure_profile_drives(profile, &mut world, &timeline.sample_at(&input, tick)?)?;
        world
            .step()
            .map_err(|error| format!("Physics failed at tick {tick}: {error}"))?;
        trace.append_world(&world, &world.frame(), None, true);
    }
    trace
        .save(output)
        .map_err(|error| format!("Could not save replay: {error}"))?;
    Ok(trace.samples)
}

/// Record an entire articulated motor replay with the same bound samples as
/// the desktop. Only create output after all physics and sensor ticks succeed.
pub fn export_articulated_sensor_replay(
    project: &Path,
    settings_path: &Path,
    timeline_path: &Path,
    sensors_path: &Path,
    output: &Path,
) -> Result<usize, String> {
    if output.exists() {
        return Err("Choose a new recording directory.".into());
    }
    let settings = SolverSettings::load(settings_path)?;
    let input = settings.apply_to(&read_saved(project, None, 1.0)?)?;
    let timeline = PositionTimeline::load(&input, timeline_path)?;
    let sensors = EpisodeSensors::load(&input, sensors_path)?;
    let (mount, mounts) = sensors.mounts(&input)?;
    let profile = settings.profile();
    let (floor, friction) = (
        settings.assumptions().floor,
        settings.assumptions().friction,
    );
    let (trace, imu, enc) = simulate_articulated_recording(
        &input,
        floor,
        friction,
        profile,
        &timeline,
        mount,
        mounts,
        &|| false,
    )?;
    std::fs::create_dir(output).map_err(|e| format!("Cannot create recording directory: {e}"))?;
    let paths = [
        output.join("run.csv"),
        output.join("imu.csv"),
        output.join("encoders.csv"),
    ];
    let result = trace
        .save(&paths[0])
        .and_then(|_| imu.save_new(&paths[1]))
        .and_then(|_| enc.save_new(&paths[2]));
    if let Err(error) = result {
        for path in &paths {
            let _ = std::fs::remove_file(path);
        }
        let _ = std::fs::remove_dir(output);
        return Err(format!("Recording not exported: {error}"));
    }
    Ok(trace.samples)
}

/// Versioned measured overlay saved alongside untouched ideal recordings.
pub fn export_articulated_imu_measurements(
    project:&Path,settings_path:&Path,timeline_path:&Path,sensors_path:&Path,noise_path:&Path,output:&Path,
) -> Result<usize,String> {
    if output.exists() {return Err("Choose a new measurement directory.".into());}
    let noise=NoiseProfile::load(noise_path)?;
    let profile_bytes=noise.canonical_bytes()?;
    let settings=SolverSettings::load(settings_path)?;
    let input=settings.apply_to(&read_saved(project,None,1.)?)?;
    let timeline=PositionTimeline::load(&input,timeline_path)?;
    let sensors=EpisodeSensors::load(&input,sensors_path)?;
    let (mount,mounts)=sensors.mounts(&input)?;
    let (trace,imu,enc)=simulate_articulated_recording_with_noise(&input,
        settings.assumptions().floor,settings.assumptions().friction,settings.profile(),
        &timeline,mount,mounts,&||false,Some(noise),None)?;
    std::fs::create_dir(output).map_err(|e|e.to_string())?;
    let paths=[output.join("run.csv"),output.join("imu.csv"),output.join("encoders.csv"),output.join("imu-measured.csv"),output.join("imu-profile.json")];
    let result=trace.save(&paths[0]).and_then(|_|imu.save_new(&paths[1]))
        .and_then(|_|enc.save_new(&paths[2])).and_then(|_|imu.save_measured_new(&paths[3]))
        .and_then(|_|{ use std::io::Write as _; std::fs::OpenOptions::new().write(true).create_new(true).open(&paths[4])?.write_all(&profile_bytes) });
    if let Err(e)=result {
        for path in &paths {let _=std::fs::remove_file(path);}
        let _=std::fs::remove_dir(output);
        return Err(format!("Measurement recording not exported: {e}"));
    }
    Ok(trace.samples)
}

/// A separate causal encoder stream, alongside unchanged ideal traces.
pub fn export_articulated_encoder_measurements(
    project:&Path,settings_path:&Path,timeline_path:&Path,sensors_path:&Path,profile_path:&Path,output:&Path,
)->Result<usize,String>{
    if output.exists(){return Err("Choose a new encoder measurement directory.".into());}
    let errors=EncoderErrorProfile::load(profile_path)?;
    let profile_bytes=errors.canonical_bytes()?;
    let settings=SolverSettings::load(settings_path)?;
    let input=settings.apply_to(&read_saved(project,None,1.)?)?;
    let timeline=PositionTimeline::load(&input,timeline_path)?;
    let sensors=EpisodeSensors::load(&input,sensors_path)?;
    let (mount,mounts)=sensors.mounts(&input)?;
    let (trace,imu,enc)=simulate_articulated_recording_with_noise(&input,
        settings.assumptions().floor,settings.assumptions().friction,settings.profile(),
        &timeline,mount,mounts,&||false,None,Some(errors))?;
    std::fs::create_dir(output).map_err(|e|e.to_string())?;
    let paths=[output.join("run.csv"),output.join("imu.csv"),output.join("encoders.csv"),output.join("encoders-measured.csv"),output.join("encoder-profile.json")];
    let result=trace.save(&paths[0]).and_then(|_|imu.save_new(&paths[1]))
        .and_then(|_|enc.save_new(&paths[2])).and_then(|_|enc.save_measured_new(&paths[3]))
        .and_then(|_|{use std::io::Write as _;std::fs::OpenOptions::new().write(true).create_new(true).open(&paths[4])?.write_all(&profile_bytes)});
    if let Err(e)=result {
        for path in &paths{let _=std::fs::remove_file(path);}
        let _=std::fs::remove_dir(output);
        return Err(format!("Encoder measurement recording not exported: {e}"));
    }
    Ok(trace.samples)
}

/// Replay both sensors together and export the separate schema-3 data.
pub fn export_articulated_measured_episode(project:&Path,settings_path:&Path,timeline_path:&Path,sensors_path:&Path,
    imu_profile:&Path,encoder_profile:&Path,output:&Path)->Result<usize,String>{
    if output.exists(){return Err("Choose a new measured episode directory.".into());}
    let noise=NoiseProfile::load(imu_profile)?;
    let errors=EncoderErrorProfile::load(encoder_profile)?;
    let settings=SolverSettings::load(settings_path)?;
    let input=settings.apply_to(&read_saved(project,None,1.)?)?;
    let timeline=PositionTimeline::load(&input,timeline_path)?;
    let sensors=EpisodeSensors::load(&input,sensors_path)?;
    let (mount,mounts)=sensors.mounts(&input)?;
    let (floor,friction,profile)=(settings.assumptions().floor,settings.assumptions().friction,settings.profile());
    let (trace,imu,enc)=simulate_articulated_recording_with_noise(&input,floor,friction,profile,&timeline,mount,mounts,&||false,Some(noise.clone()),Some(errors.clone()))?;
    let contract=ArticulatedContract{input:&input,floor,friction,profile,timeline:&timeline};
    let measured=crate::measured_dataset::build(&trace.csv,imu.csv(),enc.csv(),&imu.measured.as_ref().ok_or("Missing measured IMU")?.csv,
        &enc.measured.as_ref().ok_or("Missing measured encoders")?.csv,enc.mounts(),&noise,&errors,contract)?;
    let ideal=TrainingDataset::build_articulated(&trace.csv,imu.csv(),enc.csv(),enc.mounts().len(),
        ArticulatedContract{input:&input,floor,friction,profile,timeline:&timeline})?;
    let ib=noise.canonical_bytes()?;let eb=errors.canonical_bytes()?;
    std::fs::create_dir(output).map_err(|e|e.to_string())?;
    let paths=["run.csv","imu.csv","encoders.csv","imu-measured.csv","encoders-measured.csv","imu-profile.json","encoder-profile.json","ideal-transitions.csv","measured-transitions.csv"].map(|n|output.join(n));
    let write_new=|p:&Path,bytes:&[u8]|{use std::io::Write as _;std::fs::OpenOptions::new().write(true).create_new(true).open(p)?.write_all(bytes)};
    let result=trace.save(&paths[0]).and_then(|_|imu.save_new(&paths[1])).and_then(|_|enc.save_new(&paths[2]))
        .and_then(|_|imu.save_measured_new(&paths[3])).and_then(|_|enc.save_measured_new(&paths[4]))
        .and_then(|_|write_new(&paths[5],&ib)).and_then(|_|write_new(&paths[6],&eb))
        .and_then(|_|ideal.save_new(&paths[7])).and_then(|_|measured.save_new(&paths[8]));
    if let Err(e)=result{for path in &paths{let _=std::fs::remove_file(path);}let _=std::fs::remove_dir(output);return Err(format!("Measured episode not exported: {e}"));}
    Ok(measured.transitions)
}

fn simulate_articulated_recording(
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    profile: SolverProfile,
    timeline: &PositionTimeline,
    mount: ImuMount,
    mounts: Vec<EncoderMount>,
    cancelled: &dyn Fn() -> bool,
) -> Result<(RunTrace, ImuRecording, EncoderRecording), String> {
    simulate_articulated_recording_with_noise(input,floor,friction,profile,timeline,mount,mounts,cancelled,None,None)
}

fn simulate_articulated_recording_with_noise(
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    profile: SolverProfile,
    timeline: &PositionTimeline,
    mount: ImuMount,
    mounts: Vec<EncoderMount>,
    cancelled: &dyn Fn() -> bool,
    noise: Option<NoiseProfile>,
    encoder_errors: Option<EncoderErrorProfile>,
) -> Result<(RunTrace, ImuRecording, EncoderRecording), String> {
    if cancelled() {
        return Err("Training cancelled before simulation.".into());
    }
    let (mut world, mut trace) =
        prepare_articulated_replay(input, floor, friction, profile, timeline)?;
    let initial = world.frame();
    let mut imu = ImuRecording::new_bound(
        input,
        mount,
        &initial,
        floor,
        friction,
        trace.sample_binding.as_ref(),
    )?;
    if noise.is_some() {imu.configure_noise(noise)?;}
    let mut enc = EncoderRecording::new_bound(
        input,
        mounts,
        &initial,
        floor,
        friction,
        trace.sample_binding.as_ref(),
    )?;
    if encoder_errors.is_some(){enc.configure_errors(encoder_errors)?;}
    for tick in 1..=timeline.last_tick() {
        if tick % 16 == 0 && cancelled() {
            return Err("Training cancelled during simulation.".into());
        }
        configure_profile_drives(profile, &mut world, &timeline.sample_at(input, tick)?)?;
        world
            .step()
            .map_err(|error| format!("Physics failed at tick {tick}: {error}"))?;
        let frame = world.frame();
        trace.append_world(&world, &frame, None, true);
        imu.observe_bound(&frame, trace.sample_binding.as_ref());
        enc.observe_bound(&frame, trace.sample_binding.as_ref());
        if let Some(error) = imu.error.as_ref().or(enc.error.as_ref()).or(imu.measured.as_ref().and_then(|m|m.error.as_ref())).or(enc.measured.as_ref().and_then(|m|m.error.as_ref())) {
            return Err(format!("Sensor failed at tick {tick}: {error}"));
        }
    }
    Ok((trace, imu, enc))
}

/// Generate a verified measured corpus directly in memory for CPU fitting.
pub(crate) fn simulate_measured_training_episode(
    input:&AssemblySnapshot,floor:bool,friction:f64,profile:SolverProfile,timeline:&PositionTimeline,
    mount:ImuMount,mounts:Vec<EncoderMount>,noise:NoiseProfile,errors:EncoderErrorProfile,
    cancelled:&dyn Fn()->bool,
)->Result<MeasuredDataset,String>{
    let (trace,imu,enc)=simulate_articulated_recording_with_noise(input,floor,friction,profile,timeline,mount,mounts,cancelled,Some(noise.clone()),Some(errors.clone()))?;
    crate::measured_dataset::build(&trace.csv,imu.csv(),enc.csv(),
        &imu.measured.as_ref().ok_or("Missing measured IMU")?.csv,&enc.measured.as_ref().ok_or("Missing measured encoders")?.csv,
        enc.mounts(),&noise,&errors,ArticulatedContract{input,floor,friction,profile,timeline})
}

/// Generate a version-2 dataset from a completed, validated articulated
/// motor replay. The legacy CPU trainer never silently consumes this schema.
pub fn export_articulated_training_episode(
    project: &Path,
    settings_path: &Path,
    timeline_path: &Path,
    sensors_path: &Path,
    output: &Path,
) -> Result<usize, String> {
    if output.exists() {
        return Err("Choose a new training dataset filename.".into());
    }
    let settings = SolverSettings::load(settings_path)?;
    let input = settings.apply_to(&read_saved(project, None, 1.0)?)?;
    let timeline = PositionTimeline::load(&input, timeline_path)?;
    let sensors = EpisodeSensors::load(&input, sensors_path)?;
    let (mount, mounts) = sensors.mounts(&input)?;
    let (floor, friction, profile) = (
        settings.assumptions().floor,
        settings.assumptions().friction,
        settings.profile(),
    );
    let dataset = simulate_articulated_training_episode(
        &input, floor, friction, profile, &timeline, mount, mounts,
    )?;
    dataset
        .save_new(output)
        .map_err(|e| format!("Could not save articulated training episode: {e}"))?;
    Ok(dataset.transitions)
}

pub(crate) fn simulate_articulated_training_episode(
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    profile: SolverProfile,
    timeline: &PositionTimeline,
    mount: ImuMount,
    mounts: Vec<EncoderMount>,
) -> Result<TrainingDataset, String> {
    simulate_articulated_training_episode_controlled(
        input,
        floor,
        friction,
        profile,
        timeline,
        mount,
        mounts,
        &|| false,
    )
}

pub(crate) fn simulate_articulated_training_episode_controlled(
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    profile: SolverProfile,
    timeline: &PositionTimeline,
    mount: ImuMount,
    mounts: Vec<EncoderMount>,
    cancelled: &dyn Fn() -> bool,
) -> Result<TrainingDataset, String> {
    let (trace, imu, enc) = simulate_articulated_recording(
        input, floor, friction, profile, timeline, mount, mounts, cancelled,
    )?;
    if cancelled() {
        return Err("Training cancelled before transition validation.".into());
    }
    TrainingDataset::build_articulated(
        &trace.csv,
        imu.csv(),
        enc.csv(),
        enc.mounts().len(),
        ArticulatedContract {
            input,
            floor,
            friction,
            profile,
            timeline,
        },
    )
}

/// Replay a validated timeline from authored state without initializing a desktop
/// display. All actuator commands remain inside the simulation.
pub(crate) fn simulate_training_episode(
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    timeline: &PositionTimeline,
    imu_mount: ImuMount,
    encoder_mounts: Vec<EncoderMount>,
) -> Result<TrainingDataset, String> {
    timeline.validate_for(input)?;
    if !timeline.can_play() || timeline.last_tick() < 2 {
        return Err("Training timeline must cover at least two native solver ticks.".into());
    }
    let mut world = input.start(floor, friction)?;
    world.configure_position_drives(&timeline.sample_at(input, 0)?)?;
    let initial = world.frame();
    let mut trace = RunTrace::new(input, floor, friction);
    trace.append(&initial, None);
    let mut imu = ImuRecording::new(input, imu_mount, &initial, floor, friction)?;
    let mut enc = EncoderRecording::new(input, encoder_mounts, &initial, floor, friction)?;
    for tick in 1..=timeline.last_tick() {
        world.configure_position_drives(&timeline.sample_at(input, tick)?)?;
        world
            .step()
            .map_err(|err| format!("Physics failed at tick {tick}: {err}"))?;
        let frame = world.frame();
        trace.append(&frame, None);
        imu.observe(&frame);
        enc.observe(&frame);
        if let Some(err) = imu.error.as_ref().or(enc.error.as_ref()) {
            return Err(format!("Sensor failed at tick {tick}: {err}"));
        }
    }
    TrainingDataset::build(&trace.csv, imu.csv(), enc.csv(), enc.mounts().len(), false)
}

pub fn export_headless_episode(
    project: &Path,
    settings_path: &Path,
    timeline_path: &Path,
    sensors_path: &Path,
    output: &Path,
) -> Result<usize, String> {
    if output.exists() {
        return Err("Choose a new output filename; existing files are not overwritten.".into());
    }
    let settings = AssemblySettings::load(settings_path)?;
    let input = settings.apply_to(&read_saved(project, None, 1.0)?)?;
    let timeline = PositionTimeline::load(&input, timeline_path)?;
    let sensors = EpisodeSensors::load(&input, sensors_path)?;
    let (imu, mounts) = sensors.mounts(&input)?;
    let dataset = simulate_training_episode(
        &input,
        settings.floor,
        settings.friction,
        &timeline,
        imu,
        mounts,
    )?;
    dataset
        .save_new(output)
        .map_err(|err| format!("Could not save dataset: {err}"))?;
    Ok(dataset.transitions)
}

struct Scene {
    profile: SolverProfile,
    inputs: AssemblySnapshot,
    world: AssemblyWorld,
    trace: RunTrace,
    imu: Option<ImuRecording>,
    encoders: Option<EncoderRecording>,
    nudged: bool,
    source: Option<(Uuid, u64)>,
    floor: bool,
    friction: f64,
}

struct PreparedSharedContext {
    label: String,
    trace: RunTrace,
    imu: ImuRecording,
    encoders: EncoderRecording,
    mount: ImuMount,
    euler: [f64; 3],
    timeline: Option<PositionTimeline>,
}

struct BuiltScene {
    profile: SolverProfile,
    inputs: AssemblySnapshot,
    world: AssemblyWorld,
    floor: bool,
    friction: f64,
    shared: Option<PreparedSharedContext>,
}

impl BuiltScene {
    fn build(inputs: AssemblySnapshot, floor: bool, friction: f64) -> Result<Self, String> {
        Self::build_profile(inputs, floor, friction, SolverProfile::Legacy)
    }
    fn build_profile(
        inputs: AssemblySnapshot,
        floor: bool,
        friction: f64,
        profile: SolverProfile,
    ) -> Result<Self, String> {
        let world = profile.start(&inputs, floor, friction)?;
        Ok(Self {
            profile,
            inputs,
            world,
            floor,
            friction,
            shared: None,
        })
    }
}

struct PendingBuild {
    source: (Uuid, u64),
    project_path: PathBuf,
    receiver: Receiver<Result<BuiltScene, String>>,
    cancelled: bool,
    started: Instant,
    settings_load: bool,
    shared_load: bool,
}

pub struct AssemblyPhysicsWorkbench {
    open: bool,
    scene: Option<Scene>,
    pending_build: Option<PendingBuild>,
    last: Option<Instant>,
    debt_s: f64,
    selected: usize,
    drive_joint: Option<usize>,
    drive_voltage: f64,
    position_draft: Vec<Option<PositionDrive>>,
    position_status: Option<String>,
    imu_body: usize,
    imu_offset: [f64; 3],
    imu_euler: [f64; 3],
    imu_status: Option<String>,
    encoder_joint: usize,
    encoder_counts: u32,
    encoder_mm: f64,
    encoder_status: Option<String>,
    timeline: Option<PositionTimeline>,
    timeline_active: bool,
    next_keyframe_s: f64,
    timeline_status: Option<String>,
    moving_mass: f64,
    /// Draft assumptions bound to the current snapshot body ordering.
    pending_masses: Vec<Option<f64>>,
    friction: f64,
    floor: bool,
    yaw: f64,
    zoom: f64,
    show_collision_boxes: bool,
    error: Option<String>,
    export_status: Option<(bool, String)>,
    settings_status: Option<(bool, String)>,
    prediction: PredictionPanel,
    tracking_baseline: Option<TrackingBaseline>,
    sensor_setup_status: Option<(bool, String)>,
}

impl Default for AssemblyPhysicsWorkbench {
    fn default() -> Self {
        Self {
            open: false,
            scene: None,
            pending_build: None,
            last: None,
            debt_s: 0.0,
            selected: 0,
            drive_joint: None,
            drive_voltage: 6.0,
            position_draft: Vec::new(),
            position_status: None,
            imu_body: 0,
            imu_offset: [0.; 3],
            imu_euler: [0.; 3],
            imu_status: None,
            encoder_joint: 0,
            encoder_counts: 4096,
            encoder_mm: 0.1,
            encoder_status: None,
            timeline: None,
            timeline_active: false,
            next_keyframe_s: 1.0,
            timeline_status: None,
            moving_mass: 1.0,
            pending_masses: Vec::new(),
            friction: 0.6,
            floor: true,
            yaw: 0.55,
            zoom: 1.0,
            show_collision_boxes: false,
            error: None,
            export_status: None,
            settings_status: None,
            prediction: PredictionPanel::default(),
            tracking_baseline: None,
            sensor_setup_status: None,
        }
    }
}

impl AssemblyPhysicsWorkbench {
    pub fn open(&mut self) {
        self.open = true;
        if self.scene.is_none() {
            self.set_scene(Ok(demo()), None);
        }
    }

    fn pause(&mut self) {
        self.last = None;
        self.debt_s = 0.0;
    }

    fn start_build(
        &mut self,
        source: (Uuid, u64),
        project_path: PathBuf,
        settings_load: bool,
        job: impl FnOnce() -> Result<BuiltScene, String> + Send + 'static,
    ) {
        // One job at a time, even if the old job's result has been cancelled.
        if self.pending_build.is_some() {
            return;
        }
        self.pause();
        self.error = None;
        let (tx, rx) = mpsc::sync_channel(1);
        match std::thread::Builder::new()
            .name("mechalab-assembly-build".into())
            .spawn(move || {
                let _ = tx.send(job());
            }) {
            Ok(_) => {
                self.pending_build = Some(PendingBuild {
                    source,
                    project_path,
                    receiver: rx,
                    cancelled: false,
                    started: Instant::now(),
                    settings_load,
                    shared_load:false,
                })
            }
            Err(e) => self.error = Some(format!("Could not start assembly build: {e}")),
        }
    }

    fn poll_build(&mut self, current: (Uuid, u64), path: Option<&Path>) {
        let Some(pending) = &mut self.pending_build else {
            return;
        };
        if !self.open || pending.source != current || path != Some(pending.project_path.as_path()) {
            pending.cancelled = true;
        }
        let result = match pending.receiver.try_recv() {
            Ok(result) => result,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => {
                Err("Assembly build worker stopped unexpectedly.".into())
            }
        };
        let pending = self.pending_build.take().unwrap();
        if pending.cancelled {
            // The old world, trace and assumptions remain available.
            self.settings_status = Some((
                false,
                "Build discarded; previous simulation retained.".into(),
            ));
            return;
        }
        match result {
            Ok(built) => {
                let shared=built.shared;
                if let Err(error) = self.commit_profile_scene(
                    built.inputs,
                    Some(pending.source),
                    built.world,
                    built.floor,
                    built.friction,
                    built.profile,
                ) {
                    if pending.shared_load {
                        self.settings_status=Some((false,format!("Shared context not applied; prior run retained: {error}")));
                        return;
                    }
                    self.error = Some(error);
                    if pending.settings_load {
                        self.settings_status = Some((false, "Settings not loaded; previous simulation retained.".into()));
                    }
                    return;
                }
                if let Some(prepared)=shared {
                    let selected=prepared.encoders.mounts()[0];
                    let count=prepared.encoders.mounts().len();
                    let scene=self.scene.as_mut().expect("committed scene");
                    scene.trace=prepared.trace;
                    scene.imu=Some(prepared.imu);
                    scene.encoders=Some(prepared.encoders);
                    self.imu_body=prepared.mount.body_index;
                    self.imu_offset=prepared.mount.offset_from_com_body_m;
                    self.imu_euler=prepared.euler;
                    self.encoder_joint=selected.joint_index;
                    match selected.resolution {
                        Resolution::Rotary {counts_per_turn}=>self.encoder_counts=counts_per_turn,
                        Resolution::Linear {metres_per_count}=>self.encoder_mm=metres_per_count*1000.,
                    }
                    self.imu_status=Some("Matching IMU restored from full-precision sensor setup.".into());
                    self.encoder_status=Some(format!("{count} matching encoders restored."));
                    self.timeline=prepared.timeline;
                    if let Some(t)=&self.timeline {
                        self.next_keyframe_s=(f64::from(t.last_tick())*STEP_S+1.).min(30.);
                        self.timeline_status=Some("Captured timeline retained; press Play explicitly.".into());
                    }
                    self.settings_status=Some((true,format!("Applied {} at tick 0 with matching sensors. Motors disconnected.",prepared.label)));
                } else if pending.settings_load {
                    self.settings_status =
                        Some((true, "Settings loaded; ready to start a fresh run.".into()));
                }
            }
            Err(error) => {
                if pending.shared_load {
                    self.settings_status=Some((false,format!("Shared context not applied; prior run retained: {error}")));
                    return;
                }
                self.error = Some(error);
                if pending.settings_load {
                    self.settings_status = Some((
                        false,
                        "Settings not loaded; previous simulation retained.".into(),
                    ));
                }
            }
        }
    }

    fn draw_pending(&mut self, ui: &mut egui::Ui) -> bool {
        let Some(pending) = &mut self.pending_build else {
            return false;
        };
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(if pending.cancelled {
                "Discarding build result when worker finishes…"
            } else {
                "Preparing simulation geometry in background…"
            });
            ui.weak(format!("{:.1} s", pending.started.elapsed().as_secs_f64()));
            if ui
                .add_enabled(!pending.cancelled, egui::Button::new("Discard result"))
                .clicked()
            {
                pending.cancelled = true;
            }
        });
        ui.weak("Previous simulation and trace are preserved until a validated build is accepted. CAD editing remains available.");
        true
    }

    fn set_scene(&mut self, config: Result<AssemblySnapshot, String>, source: Option<(Uuid, u64)>) {
        self.pause();
        if let Err(error) =
            config.and_then(|inputs| self.install_scene(inputs, source, self.floor, self.friction))
        {
            self.error = Some(error);
        }
    }

    /// Build and validate the new world before replacing any current state.
    fn install_scene(
        &mut self,
        inputs: AssemblySnapshot,
        source: Option<(Uuid, u64)>,
        floor: bool,
        friction: f64,
    ) -> Result<(), String> {
        let world = inputs.start(floor, friction)?;
        self.commit_scene(inputs, source, world, floor, friction);
        Ok(())
    }

    fn commit_scene(
        &mut self,
        inputs: AssemblySnapshot,
        source: Option<(Uuid, u64)>,
        world: AssemblyWorld,
        floor: bool,
        friction: f64,
    ) {
        self.commit_profile_scene(
            inputs,
            source,
            world,
            floor,
            friction,
            SolverProfile::Legacy,
        )
        .expect("legacy trace requires no saved binding");
    }

    fn commit_profile_scene(
        &mut self,
        inputs: AssemblySnapshot,
        source: Option<(Uuid, u64)>,
        world: AssemblyWorld,
        floor: bool,
        friction: f64,
        profile: SolverProfile,
    ) -> Result<(), String> {
        let mut trace = RunTrace::new_profile(&inputs, floor, friction, profile)?;
        trace.append_world(&world, &world.frame(), None, false);
        self.prediction.invalidate();
        if self.scene.as_ref().is_some_and(|s| s.profile != profile) {
            self.tracking_baseline = None;
        }
        let scene = Scene {
            profile,
            inputs,
            world,
            source,
            trace,
            imu: None,
            encoders: None,
            nudged: false,
            floor,
            friction,
        };
        self.pause();
        self.selected = scene
            .inputs
            .bodies
            .iter()
            .position(|b| b.input.mass_kg.is_some())
            .unwrap_or(0);
        self.pending_masses = scene
            .inputs
            .bodies
            .iter()
            .map(|b| b.input.mass_kg)
            .collect();
        self.imu_body = self.selected;
        self.imu_offset = [0.; 3];
        self.imu_euler = [0.; 3];
        self.imu_status = None;
        self.encoder_joint = scene
            .inputs
            .joints
            .iter()
            .position(|(_, j)| j.kind != JointKind::Fixed)
            .unwrap_or(0);
        self.encoder_status = None;
        self.position_draft = scene
            .world
            .articulated_position_commands()
            .unwrap_or_else(|| scene.world.position_drives())
            .to_vec();
        self.position_status = None;
        self.timeline = None;
        self.timeline_active = false;
        self.next_keyframe_s = 1.0;
        self.timeline_status = None;
        self.scene = Some(scene);
        self.floor = floor;
        self.friction = friction;
        self.export_status = None;
        self.settings_status = None;
        self.sensor_setup_status = None;
        self.drive_joint = None;
        self.error = None;
        Ok(())
    }

    /// Derive the new snapshot only from the current scene. New CAD and
    /// collision modes use install_scene and rebuild their geometry.
    fn restart_current(&mut self, mass_edits: Option<Vec<Option<f64>>>) {
        self.pause();
        let Some(scene) = &self.scene else { return };
        let source = scene.source;
        let profile = scene.profile;
        let imu_mount = scene.imu.as_ref().map(ImuRecording::mount);
        let noise = scene.imu.as_ref().and_then(ImuRecording::noise_profile);
        let imu_draft = (self.imu_body, self.imu_offset, self.imu_euler);
        let mounts = scene.encoders.as_ref().map(|e| e.mounts().to_vec());
        let encoder_errors=scene.encoders.as_ref().and_then(EncoderRecording::error_profile);
        let encoder_draft = (self.encoder_joint, self.encoder_counts, self.encoder_mm);
        let revised = match mass_edits {
            Some(masses) => scene.inputs.with_body_masses(&masses),
            None => Ok(scene.inputs.clone()),
        };
        let result = revised.and_then(|input| {
            let masses: Vec<_> = input.bodies.iter().map(|b| b.input.mass_kg).collect();
            let world = if profile.is_legacy() {
                scene.world.restart(&masses, self.floor, self.friction)
            } else {
                profile.start(&input, self.floor, self.friction)
            };
            world.map(|world| (input, world))
        });
        match result {
            Ok((input, world)) => {
                if let Err(error) = self.commit_profile_scene(
                    input,
                    source,
                    world,
                    self.floor,
                    self.friction,
                    profile,
                ) {
                    self.error = Some(error);
                    return;
                }
                if let Some(mount) = imu_mount {
                    self.restore_imu(mount);
                    if noise.is_some() {
                        if let Some(rec)=self.scene.as_mut().and_then(|s|s.imu.as_mut()) {
                            if let Err(e)=rec.configure_noise(noise) {self.imu_status=Some(format!("IMU errors not restored: {e}"));}
                        }
                    }
                    (self.imu_body, self.imu_offset, self.imu_euler) = imu_draft;
                }
                if let Some(mounts) = mounts {
                    self.restore_encoders(mounts);
                    if encoder_errors.is_some(){
                        if let Some(rec)=self.scene.as_mut().and_then(|s|s.encoders.as_mut()){
                            if let Err(e)=rec.configure_errors(encoder_errors){self.encoder_status=Some(format!("Encoder errors not restored: {e}"));}
                        }
                    }
                    (self.encoder_joint, self.encoder_counts, self.encoder_mm) = encoder_draft;
                }
            }
            Err(error) => self.error = Some(error),
        }
    }

    fn load_four_bar_demo(&mut self) {
        self.set_scene(Ok(four_bar_demo()), None);
        if self.error.is_none()
            && let Some(scene) = &mut self.scene
        {
            self.drive_voltage = 2.0;
            match scene.world.configure_drive(Some(0), self.drive_voltage) {
                Ok(()) => self.drive_joint = Some(0),
                Err(error) => self.error = Some(error.to_owned()),
            }
        }
    }

    fn bind(&mut self, session: &DocumentSession, path: Option<&Path>) {
        let Some(path) = path else {
            self.pause();
            self.error =
                Some("Save the assembly first so its mesh sidecars can be verified.".into());
            return;
        };
        let source = (session.document().project_id, session.revision());
        let expected = session.document().clone();
        let (floor, friction, mass) = (self.floor, self.friction, self.moving_mass);
        let path = path.to_path_buf();
        self.start_build(source, path.clone(), false, move || {
            BuiltScene::build(read_saved(&path, Some(&expected), mass)?, floor, friction)
        });
    }

    fn mass_draft_changed(&self) -> bool {
        self.scene.as_ref().is_some_and(|scene| {
            self.pending_masses.iter().copied().ne(scene
                .inputs
                .bodies
                .iter()
                .map(|b| b.input.mass_kg))
        })
    }

    fn discard_mass_draft(&mut self) {
        if let Some(scene) = &self.scene {
            self.pending_masses = scene
                .inputs
                .bodies
                .iter()
                .map(|b| b.input.mass_kg)
                .collect();
        }
    }

    fn apply_mass_draft(&mut self, current_source: (Uuid, u64)) {
        let Some(scene) = &self.scene else { return };
        if scene.source.is_some_and(|source| source != current_source) {
            self.pause();
            self.error = Some("CAD changed. Reload the assembly to edit assumptions.".into());
            return;
        }
        self.restart_current(Some(self.pending_masses.clone()));
    }

    #[cfg(test)]
    fn switch_collision_mode(&mut self, current: (Uuid, u64), mode: CollisionMode) {
        let Some(scene) = &self.scene else { return };
        if scene.source != Some(current) {
            self.error = Some("Load a saved CAD assembly before switching collision mode.".into());
            return;
        }
        let revised = scene.inputs.with_collision_mode(mode);
        let (floor, friction) = (scene.floor, scene.friction);
        let result =
            revised.and_then(|input| self.install_scene(input, Some(current), floor, friction));
        if let Err(error) = result {
            self.pause();
            self.error = Some(error);
        }
    }

    fn request_collision_mode(
        &mut self,
        current: (Uuid, u64),
        path: Option<&Path>,
        mode: CollisionMode,
    ) {
        let Some(scene) = &self.scene else { return };
        if !scene.profile.is_legacy() {self.error=Some("Switch to original solver before changing collision geometry.".into());return;}
        let Some(path) = path else {
            self.error = Some("Save or reopen the CAD assembly.".into());
            return;
        };
        if scene.source != Some(current) {
            self.error =
                Some("Load the current saved CAD assembly before switching collision mode.".into());
            return;
        }
        let revised = scene.inputs.with_collision_mode(mode);
        let (floor, friction) = (scene.floor, scene.friction);
        self.start_build(current, path.to_path_buf(), false, move || {
            BuiltScene::build(revised?, floor, friction)
        });
    }

    fn request_solver_profile(
        &mut self,
        current: (Uuid, u64),
        path: Option<&Path>,
        profile: SolverProfile,
    ) {
        let Some(scene) = &self.scene else {
            return;
        };
        let Some(path) = path else {
            self.error = Some("Save the current CAD before selecting a solver.".into());
            return;
        };
        if scene.source != Some(current)
            || self.mass_draft_changed()
            || self.last.is_some()
            || self.pending_build.is_some()
        {
            self.error = Some(
                "Pause and load the current saved CAD; apply or discard mass edits first.".into(),
            );
            return;
        }
        let input = scene.inputs.clone();
        let floor = if profile.is_legacy() {
            scene.floor
        } else {
            profile.floor()
        };
        let friction = scene.friction;
        self.start_build(current, path.to_path_buf(), false, move || {
            BuiltScene::build_profile(input, floor, friction, profile)
        });
    }

    fn reset_scene(&mut self, session: &DocumentSession, path: Option<&Path>) {
        let Some(scene) = &self.scene else { return };
        if scene
            .source
            .is_some_and(|source| source != (session.document().project_id, session.revision()))
        {
            self.bind(session, path);
        } else {
            self.restart_current(None);
        }
    }

    fn save_settings_to_path(
        &self,
        path: &Path,
        current_source: (Uuid, u64),
    ) -> Result<(), String> {
        let scene = self
            .scene
            .as_ref()
            .ok_or("Load a saved CAD assembly first.")?;
        if scene.source != Some(current_source) {
            return Err("Load the current saved CAD assembly before saving settings.".into());
        }
        // Save applied values, never an uncommitted mass/floor/friction edit.
        SolverSettings::from_snapshot(&scene.inputs, scene.floor, scene.friction, scene.profile)?
            .save_new(path)
    }

    fn save_settings(&mut self, current_source: (Uuid, u64)) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Assembly settings", &["json"])
            .set_file_name(
                if self.scene.as_ref().is_some_and(|s| !s.profile.is_legacy()) {
                    "mechalab-solver-settings.json"
                } else {
                    "mechalab-assembly-settings.json"
                },
            )
            .save_file()
        else {
            return;
        };
        self.settings_status = Some(match self.save_settings_to_path(&path, current_source) {
            Ok(()) => (true, "Saved applied simulation settings.".into()),
            Err(error) => (false, error),
        });
    }

    fn load_settings(&mut self, session: &DocumentSession, project_path: Option<&Path>) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Assembly settings", &["json"])
            .pick_file()
        else {
            return;
        };
        self.request_settings_load(path, session, project_path);
    }

    fn request_settings_load(
        &mut self,
        path: PathBuf,
        session: &DocumentSession,
        project_path: Option<&Path>,
    ) {
        let Some(project_path) = project_path else {
            self.settings_status = Some((
                false,
                "Save the current CAD assembly before loading settings.".into(),
            ));
            return;
        };
        let source = (session.document().project_id, session.revision());
        let expected = session.document().clone();
        let project_path = project_path.to_path_buf();
        let mass = self.moving_mass;
        self.start_build(source, project_path.clone(), true, move || {
            let settings = SolverSettings::load(&path)?;
            let input = read_saved(&project_path, Some(&expected), mass)?;
            BuiltScene::build_profile(
                settings.apply_to(&input)?,
                settings.assumptions().floor,
                settings.assumptions().friction,
                settings.profile(),
            )
        });
    }

    fn can_apply_shared_context(&self, source: (Uuid, u64), path: Option<&Path>) -> bool {
        path.is_some()
            && self.last.is_none()
            && self.pending_build.is_none()
            && !self.timeline_active
            && !self.mass_draft_changed()
            && !self.position_draft_changed()
            && self.error.is_none()
            && self
                .scene
                .as_ref()
                .is_some_and(|s| s.source == Some(source) && s.inputs.saved_sha256.is_some())
    }

    fn request_shared_context(
        &mut self,
        context: SharedReplayContext,
        sensor_path: Option<PathBuf>,
        session: &DocumentSession,
        project_path: Option<&Path>,
    ) -> Result<(), String> {
        let source = (session.document().project_id, session.revision());
        if !self.can_apply_shared_context(source, project_path) {
            return Err("Pause, stop timeline playback, load current saved CAD, and apply or discard drafts first.".into());
        }
        let scene = self.scene.as_ref().unwrap();
        let matching_current = if sensor_path.is_none() {
            let imu = scene
                .imu
                .as_ref()
                .ok_or("Choose the original saved sensor setup.")?;
            let enc = scene
                .encoders
                .as_ref()
                .ok_or("Choose the original saved sensor setup.")?;
            Some(EpisodeSensors::new(
                &scene.inputs,
                imu.mount(),
                enc.mounts(),
            )?)
        } else {
            None
        };
        let timeline = self.timeline.clone();
        let expected = session.document().clone();
        let project = project_path.unwrap().to_path_buf();
        let mass = self.moving_mass;
        self.start_build(source, project.clone(), true, move || {
            let current = read_saved(&project, Some(&expected), mass)?;
            let input = context.apply_to(&current)?;
            let floor = context.settings.assumptions().floor;
            let friction = context.settings.assumptions().friction;
            let profile = context.settings.profile();
            let config = match (sensor_path, matching_current) {
                (Some(path), _) => EpisodeSensors::load(&input, &path)?,
                (None, Some(config)) => config,
                _ => return Err("Missing complete sensor setup".into()),
            };
            let (mount, mounts) = config.mounts(&input)?;
            let euler = mount.euler_degrees().map_err(str::to_owned)?;
            if let Some(t) = &timeline {
                t.validate_for(&input)?;
            }
            let mut built = BuiltScene::build_profile(input, floor, friction, profile)?;
            let initial = built.world.frame();
            let mut trace = RunTrace::new_profile(&built.inputs, floor, friction, profile)?;
            trace.append_world(&built.world, &initial, None, false);
            let imu = ImuRecording::new_bound(
                &built.inputs,
                mount,
                &initial,
                floor,
                friction,
                trace.sample_binding.as_ref(),
            )?;
            let encoders = EncoderRecording::new_bound(
                &built.inputs,
                mounts,
                &initial,
                floor,
                friction,
                trace.sample_binding.as_ref(),
            )?;
            context.validate_sensor_recorders(imu.csv(), encoders.csv())?;
            built.shared = Some(PreparedSharedContext {
                label: context.label(),
                trace,
                imu,
                encoders,
                mount,
                euler,
                timeline,
            });
            Ok(built)
        });
        if let Some(p) = &mut self.pending_build {
            p.shared_load = true;
            Ok(())
        } else {
            Err("Could not start shared context build.".into())
        }
    }

    fn training_dataset(&self) -> Result<TrainingDataset, String> {
        let scene = self.scene.as_ref().ok_or("No assembly simulation")?;
        let imu = scene
            .imu
            .as_ref()
            .ok_or("Attach an IMU and encoders before replay.")?;
        let enc = scene
            .encoders
            .as_ref()
            .ok_or("Attach an IMU and encoders before replay.")?;
        if imu.error.is_some() || enc.error.is_some() || self.error.is_some() {
            return Err(
                "A solver or sensor error occurred; reset and replay before exporting.".into(),
            );
        }
        if scene.profile.is_legacy() {
            TrainingDataset::build(
                &scene.trace.csv,
                imu.csv(),
                enc.csv(),
                enc.mounts().len(),
                scene.nudged,
            )
        } else {
            if self.timeline_active || scene.nudged {
                return Err(
                    "Complete the articulated motor timeline before exporting training data."
                        .into(),
                );
            }
            let timeline = self
                .timeline
                .as_ref()
                .ok_or("Replay a saved articulated motion timeline first.")?;
            TrainingDataset::build_articulated(
                &scene.trace.csv,
                imu.csv(),
                enc.csv(),
                enc.mounts().len(),
                ArticulatedContract {
                    input: &scene.inputs,
                    floor: scene.floor,
                    friction: scene.friction,
                    profile: scene.profile,
                    timeline,
                },
            )
        }
    }

    fn measured_training_dataset(&self)->Result<MeasuredDataset,String>{
        let scene=self.scene.as_ref().ok_or("No assembly simulation")?;
        if scene.profile.is_legacy()||!scene.profile.motors()||self.timeline_active||self.last.is_some()||scene.nudged||self.error.is_some(){
            return Err("Complete and pause an articulated motor timeline without nudges.".into());
        }
        let imu=scene.imu.as_ref().ok_or("Attach an IMU")?;
        let enc=scene.encoders.as_ref().ok_or("Attach encoders")?;
        let mi=imu.measured.as_ref().ok_or("Configure IMU errors at reset")?;
        let me=enc.measured.as_ref().ok_or("Configure encoder errors at reset")?;
        if imu.error.is_some()||enc.error.is_some()||mi.error.is_some()||me.error.is_some()||mi.samples!=imu.samples||me.samples!=enc.samples{
            return Err("Incomplete sensor recording; reset and replay.".into());
        }
        let timeline=self.timeline.as_ref().ok_or("Replay a saved timeline")?;
        crate::measured_dataset::build(&scene.trace.csv,imu.csv(),enc.csv(),&mi.csv,&me.csv,enc.mounts(),
            &imu.noise_profile().ok_or("Missing IMU error profile")?,&enc.error_profile().ok_or("Missing encoder error profile")?,
            ArticulatedContract{input:&scene.inputs,floor:scene.floor,friction:scene.friction,profile:scene.profile,timeline})
    }

    fn export_measured_training(&mut self){
        self.pause();
        let data=match self.measured_training_dataset(){Ok(d)=>d,Err(e)=>{self.export_status=Some((false,e));return;}};
        if let Some(path)=rfd::FileDialog::new().add_filter("Measured transitions CSV",&["csv"]).set_file_name("mechalab-measured-transitions.csv").save_file(){
            self.export_status=Some(match data.save_new(&path){
                Ok(())=>(true,format!("Saved {} measured transitions; {} have delivered encoder observations.",data.transitions,data.available_rows)),
                Err(e)=>(false,format!("Measured transition export refused: {e}"))
            });
        }
    }

    fn save_episode_sensors(&mut self) {
        self.pause();
        let Some(scene) = &self.scene else { return };
        let Some(imu) = &scene.imu else { return };
        let Some(enc) = &scene.encoders else { return };
        let config = match EpisodeSensors::new(&scene.inputs, imu.mount(), enc.mounts()) {
            Ok(c) => c,
            Err(err) => {
                self.export_status = Some((false, err));
                return;
            }
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter("JSON", &["json"])
            .set_file_name("mechalab-episode-sensors.json")
            .save_file()
        else {
            return;
        };
        self.export_status = Some(match config.save_new(&path) {
            Ok(()) => (
                true,
                "Saved sensor configuration for headless replay.".into(),
            ),
            Err(err) => (false, format!("Sensor configuration not saved: {err}")),
        });
    }

    /// Validate the whole saved sensor configuration and prepare both sensor
    /// recorders on a fresh authored-state world before replacing the scene.
    /// No partially applied mount or lost trace on a rejected setup.
    fn load_episode_sensors_from_path(
        &mut self,
        path: &Path,
        current: (Uuid, u64),
    ) -> Result<(), String> {
        let prepared = (|| {
            if self.last.is_some() || self.pending_build.is_some() || self.mass_draft_changed() {
                return Err("Pause and apply or discard mass edits before loading sensors.".into());
            }
            let scene = self
                .scene
                .as_ref()
                .ok_or("Load a saved CAD assembly first.")?;
            if scene.source != Some(current) || scene.inputs.saved_sha256.is_none() {
                return Err("Reload the current saved CAD before loading sensors.".into());
            }
            let config = EpisodeSensors::load(&scene.inputs, path)?;
            let (mount, encoders) = config.mounts(&scene.inputs)?;
            // Euler values are only for the UI draft. The exact quaternion
            // stored in the configuration is passed directly to the recorder.
            let euler = mount.euler_degrees().map_err(str::to_owned)?;
            let input = scene.inputs.clone();
            let masses: Vec<_> = input.bodies.iter().map(|b| b.input.mass_kg).collect();
            let world = if scene.profile.is_legacy() {
                scene.world.restart(&masses, scene.floor, scene.friction)?
            } else {
                scene.profile.start(&input, scene.floor, scene.friction)?
            };
            let initial = world.frame();
            let mut trace =
                RunTrace::new_profile(&input, scene.floor, scene.friction, scene.profile)?;
            trace.append_world(&world, &initial, None, false);
            let imu = ImuRecording::new_bound(
                &input,
                mount,
                &initial,
                scene.floor,
                scene.friction,
                trace.sample_binding.as_ref(),
            )?;
            let enc = EncoderRecording::new_bound(
                &input,
                encoders,
                &initial,
                scene.floor,
                scene.friction,
                trace.sample_binding.as_ref(),
            )?;
            let timeline = self.timeline.clone();
            if let Some(t) = &timeline {
                t.validate_for(&input)?;
            }
            Ok((
                input,
                world,
                scene.source,
                scene.floor,
                scene.friction,
                imu,
                enc,
                mount,
                euler,
                timeline,
                scene.profile,
                trace,
            ))
        })();
        let (
            input,
            world,
            source,
            floor,
            friction,
            imu,
            enc,
            mount,
            euler,
            timeline,
            profile,
            trace,
        ) = match prepared {
            Ok(value) => value,
            Err(e) => {
                self.sensor_setup_status = Some((
                    false,
                    format!("Sensor setup not loaded; prior run retained: {e}"),
                ));
                return Err(e);
            }
        };
        let selected_encoder = enc.mounts()[0];
        let count = enc.mounts().len();
        self.commit_profile_scene(input, source, world, floor, friction, profile)?;
        let scene = self.scene.as_mut().expect("committed scene");
        scene.trace = trace;
        scene.imu = Some(imu);
        scene.encoders = Some(enc);
        self.imu_body = mount.body_index;
        self.imu_offset = mount.offset_from_com_body_m;
        self.imu_euler = euler;
        self.encoder_joint = selected_encoder.joint_index;
        match selected_encoder.resolution {
            Resolution::Rotary { counts_per_turn } => self.encoder_counts = counts_per_turn,
            Resolution::Linear { metres_per_count } => self.encoder_mm = metres_per_count * 1000.,
        }
        self.timeline = timeline;
        if let Some(t) = &self.timeline {
            self.next_keyframe_s = (f64::from(t.last_tick()) * STEP_S + 1.0).min(30.);
            self.timeline_status =
                Some("Captured timeline retained; play explicitly to start.".into());
        }
        self.imu_status = Some("Exact saved IMU quaternion restored at tick 0.".into());
        self.encoder_status = Some(format!("{count} saved encoders restored at tick 0."));
        self.sensor_setup_status = Some((
            true,
            format!("Loaded IMU and {count} encoders. Recording reset; replay explicitly."),
        ));
        Ok(())
    }

    fn evaluate_prediction(&mut self, current: (Uuid, u64)) {
        self.evaluate_prediction_mode(current,false);
    }

    fn evaluate_prediction_mode(&mut self,current:(Uuid,u64), measured:bool) {
        if self.last.is_some()
            || self.pending_build.is_some()
            || self.mass_draft_changed()
            || !self
                .scene
                .as_ref()
                .is_some_and(|s| s.source == Some(current) && s.inputs.saved_sha256.is_some())
        {
            let error="Pause and load the current saved CAD before evaluating.".to_owned();
            if measured {let _=self.prediction.evaluate_measured(Err(error));}
            else {let _=self.prediction.evaluate(Err(error));}
            return;
        }
        let dataset = self.training_dataset();
        if measured {
            let data=dataset.as_ref().map_err(Clone::clone).and_then(|d| {
                let imu=self.scene.as_ref().and_then(|s|s.imu.as_ref()).ok_or("No IMU recording")?;
                let m=imu.measured.as_ref().ok_or("Attach a measurement profile and replay from reset")?;
                if imu.error.is_some()||m.error.is_some()||m.samples!=imu.samples {
                    return Err("Measured IMU recording incomplete; reset and replay.".into());
                }
                Ok((d.csv(),m.csv.as_str()))
            });
            let _=self.prediction.evaluate_measured(data);
        }else{
            let _=self.prediction.evaluate(dataset.as_ref().map(|d|d.csv()).map_err(Clone::clone));
        }
    }

    fn export_training(&mut self) {
        self.pause();
        let dataset = match self.training_dataset() {
            Ok(d) => d,
            Err(e) => {
                self.export_status = Some((false, e));
                return;
            }
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name(
                if self.scene.as_ref().is_some_and(|s| !s.profile.is_legacy()) {
                    "mechalab-articulated-transitions-v2.csv"
                } else {
                    "mechalab-training-transitions.csv"
                },
            )
            .save_file()
        else {
            return;
        };
        self.export_status = Some(match dataset.save_new(&path) {
            Ok(()) => (
                true,
                format!(
                    "Saved {} synchronized training transitions.",
                    dataset.transitions
                ),
            ),
            Err(e) => (false, format!("Training dataset not exported: {e}")),
        });
    }

    fn export_run(&mut self) {
        let Some(scene) = &self.scene else { return };
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name(if scene.profile.is_legacy() {"mechalab-assembly-run.csv"} else {"mechalab-articulated-run.csv"})
            .save_file()
        else {
            return;
        };
        self.export_status = Some(match scene.trace.save(&path) {
            Ok(()) => (true, format!("Saved {} samples.", scene.trace.samples)),
            Err(error) => (
                false,
                format!("Could not export: {error}. Choose a new filename if it already exists."),
            ),
        });
    }

    fn position_draft_changed(&self) -> bool {
        self.scene
            .as_ref()
            .is_some_and(|scene| self.position_draft.as_slice() != scene.world.articulated_position_commands().unwrap_or_else(||scene.world.position_drives()))
    }

    fn apply_position_draft(&mut self) {
        self.pause();
        if let Some(scene) = &mut self.scene {
            self.position_status = Some(
                match configure_profile_drives(
                    scene.profile,
                    &mut scene.world,
                    &self.position_draft,
                ) {
                    Ok(()) => format!(
                        "Applied {} simulated position targets.",
                        self.position_draft.iter().flatten().count()
                    ),
                    Err(err) => format!("Targets not applied: {err}"),
                },
            );
        }
    }

    fn discard_position_draft(&mut self) {
        if let Some(scene) = &self.scene {
            self.position_draft = scene
                .world
                .articulated_position_commands()
                .unwrap_or_else(|| scene.world.position_drives())
                .to_vec();
        }
        self.position_status = None;
    }

    fn capture_keyframe(&mut self) {
        if self.timeline_active || self.last.is_some() {
            return;
        }
        let Some(scene) = &self.scene else { return };
        if !scene.profile.motors() {
            self.timeline_status = Some("Choose a motor-capable solver for a timeline.".into());
            return;
        }
        let result = if let Some(timeline) = &mut self.timeline {
            if !self.next_keyframe_s.is_finite() || !(0.0..=30.0).contains(&self.next_keyframe_s) {
                Err("Enter a keyframe time from 0 to 30 seconds.".into())
            } else {
                let tick = (self.next_keyframe_s / STEP_S).round() as u32;
                timeline.append(&scene.inputs, tick, &self.position_draft)
            }
        } else {
            PositionTimeline::new(&scene.inputs, &self.position_draft).map(|t| {
                self.timeline = Some(t);
            })
        };
        self.timeline_status = Some(match result {
            Ok(()) => {
                let timeline = self.timeline.as_ref().unwrap();
                self.next_keyframe_s = (f64::from(timeline.last_tick()) * STEP_S + 1.0).min(30.0);
                format!("Captured {} keyframe(s).", timeline.len())
            }
            Err(err) => format!("Keyframe not captured: {err}"),
        });
    }

    fn start_timeline(&mut self, now: Instant) {
        if self.timeline_active
            || self.last.is_some()
            || self.mass_draft_changed()
            || self.pending_build.is_some()
        {
            return;
        }
        let Some(timeline) = self.timeline.clone().filter(PositionTimeline::can_play) else {
            return;
        };
        let Some(scene) = &self.scene else { return };
        if !scene.profile.motors() {
            self.timeline_status = Some("Choose a motor-capable solver for a timeline.".into());
            return;
        }
        let imu_mount = scene.imu.as_ref().map(ImuRecording::mount);
        let noise = scene.imu.as_ref().and_then(ImuRecording::noise_profile);
        let imu_draft = (self.imu_body, self.imu_offset, self.imu_euler);
        let mounts = scene.encoders.as_ref().map(|e| e.mounts().to_vec());
        let encoder_errors=scene.encoders.as_ref().and_then(EncoderRecording::error_profile);
        let encoder_draft = (self.encoder_joint, self.encoder_counts, self.encoder_mm);
        let result = (|| {
            timeline.validate_for(&scene.inputs)?;
            let masses = scene
                .inputs
                .bodies
                .iter()
                .map(|b| b.input.mass_kg)
                .collect::<Vec<_>>();
            let (world, replay_trace) = if scene.profile.is_legacy() {
                let mut world = scene.world.restart(&masses, scene.floor, scene.friction)?;
                configure_profile_drives(
                    scene.profile,
                    &mut world,
                    &timeline.sample_at(&scene.inputs, 0)?,
                )?;
                (world, None)
            } else {
                let (world, trace) = prepare_articulated_replay(
                    &scene.inputs,
                    scene.floor,
                    scene.friction,
                    scene.profile,
                    &timeline,
                )?;
                (world, Some(trace))
            };
            Ok::<_, String>((
                scene.inputs.clone(),
                scene.source,
                world,
                scene.floor,
                scene.friction,
                scene.profile,
                replay_trace,
            ))
        })();
        match result {
            Ok((input, source, world, floor, friction, profile, replay_trace)) => {
                if let Err(error) = self.commit_profile_scene(input, source, world, floor, friction, profile) {
                    self.timeline_status = Some(format!("Timeline not started: {error}"));
                    return;
                }
                if let Some(trace) = replay_trace {
                    self.scene.as_mut().unwrap().trace = trace;
                }
                if let Some(mount) = imu_mount {
                    self.restore_imu(mount);
                    if noise.is_some() {
                        if let Some(rec)=self.scene.as_mut().and_then(|s|s.imu.as_mut()) {
                            if let Err(e)=rec.configure_noise(noise) {self.imu_status=Some(format!("IMU errors not restored: {e}"));}
                        }
                    }
                    (self.imu_body, self.imu_offset, self.imu_euler) = imu_draft;
                }
                if let Some(mounts) = mounts {
                    self.restore_encoders(mounts);
                    if encoder_errors.is_some(){
                        if let Some(rec)=self.scene.as_mut().and_then(|s|s.encoders.as_mut()){
                            if let Err(e)=rec.configure_errors(encoder_errors){self.encoder_status=Some(format!("Encoder errors not restored: {e}"));}
                        }
                    }
                    (self.encoder_joint, self.encoder_counts, self.encoder_mm) = encoder_draft;
                }
                self.next_keyframe_s = (f64::from(timeline.last_tick()) * STEP_S + 1.0).min(30.0);
                self.timeline = Some(timeline);
                self.timeline_active = true;
                self.last = Some(now);
                self.timeline_status = Some(
                    "Playing from the authored pose and applied simulation assumptions.".into(),
                );
            }
            Err(err) => self.timeline_status = Some(format!("Timeline not started: {err}")),
        }
    }

    fn stop_timeline(&mut self) {
        self.pause();
        self.timeline_active = false;
        self.timeline_status =
            Some("Timeline stopped; current position targets remain applied.".into());
    }

    fn restore_imu(&mut self, mount: ImuMount) {
        self.prediction.invalidate();
        let Some(scene) = &mut self.scene else { return };
        match ImuRecording::new_bound(
            &scene.inputs,
            mount,
            &scene.world.frame(),
            scene.floor,
            scene.friction,
            scene.trace.sample_binding.as_ref(),
        ) {
            Ok(rec) => {
                scene.imu = Some(rec);
                self.imu_status =
                    Some("IMU attached; acceleration needs the next solver tick.".into());
            }
            Err(err) => self.imu_status = Some(format!("IMU not attached: {err}")),
        }
    }

    fn configure_imu_noise(&mut self, profile:Option<NoiseProfile>)->Result<(),String>{
        if self.last.is_some()||self.timeline_active||self.pending_build.is_some()||self.mass_draft_changed() {
            return Err("Pause and reset the articulated simulation before changing IMU measurement errors.".into());
        }
        let scene=self.scene.as_mut().ok_or("Load an articulated assembly first.")?;
        if scene.profile.is_legacy() {return Err("Measured IMU currently requires an articulated solver profile.".into());}
        let imu=scene.imu.as_mut().ok_or("Attach an IMU at tick zero.")?;
        imu.configure_noise(profile)?;
        self.imu_status=Some(if imu.measured.is_some() {"Measured IMU enabled; ideal trace retained.".into()}else{"Measured overlay disabled.".into()});
        Ok(())
    }

    fn attach_imu(&mut self) {
        if self.last.is_some() {
            return;
        }
        match ImuMount::from_euler_degrees(self.imu_body, self.imu_offset, self.imu_euler) {
            Ok(mount) => self.restore_imu(mount),
            Err(err) => self.imu_status = Some(err.into()),
        }
    }

    fn restore_encoders(&mut self, mounts: Vec<EncoderMount>) {
        self.prediction.invalidate();
        let Some(scene) = &mut self.scene else { return };
        if mounts.is_empty() {
            scene.encoders = None;
            self.encoder_status = Some("All encoders detached.".into());
            return;
        }
        match EncoderRecording::new_bound(
            &scene.inputs,
            mounts,
            &scene.world.frame(),
            scene.floor,
            scene.friction,
            scene.trace.sample_binding.as_ref(),
        ) {
            Ok(rec) => {
                scene.encoders = Some(rec);
                self.encoder_status = Some("Encoder recording started at current tick.".into());
            }
            Err(e) => self.encoder_status = Some(format!("Encoder set unchanged: {e}")),
        }
    }

    fn configure_encoder_errors(&mut self, profile:Option<EncoderErrorProfile>)->Result<(),String>{
        if self.last.is_some()||self.timeline_active||self.pending_build.is_some()||self.mass_draft_changed(){
            return Err("Pause and reset the articulated simulation before changing encoder errors.".into());
        }
        let scene=self.scene.as_mut().ok_or("Load an articulated assembly first.")?;
        if scene.profile.is_legacy(){return Err("Measured encoder timing requires an articulated solver.".into());}
        let e=scene.encoders.as_mut().ok_or("Attach encoders at reset tick zero.")?;
        e.configure_errors(profile)?;
        self.encoder_status=Some(if e.measured.is_some(){"Measured encoder overlay enabled; ideal stream retained.".into()}else{"Measured encoder overlay disabled.".into()});
        Ok(())
    }

    fn edit_encoder(&mut self, attach: bool) {
        if self.last.is_some() || self.pending_build.is_some() {
            return;
        }
        let Some(scene) = &self.scene else { return };
        let mut mounts = scene
            .encoders
            .as_ref()
            .map(|e| e.mounts().to_vec())
            .unwrap_or_default();
        mounts.retain(|m| m.joint_index != self.encoder_joint);
        if attach {
            let Some((_, j)) = scene.inputs.joints.get(self.encoder_joint) else {
                return;
            };
            let resolution = match j.kind {
                JointKind::Fixed => return,
                JointKind::Revolute { .. } => Resolution::Rotary {
                    counts_per_turn: self.encoder_counts,
                },
                JointKind::Prismatic { .. } => Resolution::Linear {
                    metres_per_count: self.encoder_mm * 0.001,
                },
            };
            mounts.push(EncoderMount {
                joint_index: self.encoder_joint,
                resolution,
            });
        }
        self.restore_encoders(mounts);
    }

    fn step(&mut self) {
        self.prediction.invalidate();
        if let Some(scene) = &mut self.scene {
            if self.timeline_active {
                let Some(timeline) = &self.timeline else {
                    self.timeline_active = false;
                    self.pause();
                    return;
                };
                let next = scene.world.ticks() + 1;
                if next > timeline.last_tick() {
                    self.stop_timeline();
                    return;
                }
                let result = timeline
                    .sample_at(&scene.inputs, next)
                    .and_then(|commands| {
                        configure_profile_drives(scene.profile, &mut scene.world, &commands)
                            .map_err(str::to_owned)?;
                        Ok(commands)
                    });
                match result {
                    Ok(commands) => self.position_draft = commands,
                    Err(err) => {
                        self.timeline_active = false;
                        self.pause();
                        self.error = Some(err);
                        return;
                    }
                }
            }
            match scene.world.step() {
                Ok(()) => {
                    let frame = scene.world.frame();
                    scene
                        .trace
                        .append_world(&scene.world,&frame, self.drive_joint.map(|i| (i, self.drive_voltage)),self.timeline_active);
                    if let Some(imu) = &mut scene.imu {
                        imu.observe_bound(&frame, scene.trace.sample_binding.as_ref());
                    }
                    if let Some(rec) = &mut scene.encoders {
                        rec.observe_bound(&frame, scene.trace.sample_binding.as_ref());
                    }
                    if self.timeline_active
                        && self
                            .timeline
                            .as_ref()
                            .is_some_and(|t| scene.world.ticks() >= t.last_tick())
                    {
                        self.timeline_active = false;
                        self.pause();
                        self.timeline_status=Some("Timeline complete. Final targets remain applied; export the trace or replay from reset.".into());
                    }
                }
                Err(err) => {
                    self.timeline_active = false;
                    self.pause();
                    self.error = Some(err.to_owned());
                }
            }
        }
    }

    fn tick(&mut self, now: Instant) {
        if let Some(last) = self.last {
            self.last = Some(now);
            self.debt_s += now.saturating_duration_since(last).as_secs_f64().min(0.05);
            for _ in 0..12 {
                if self.last.is_none() || self.debt_s < STEP_S {
                    break;
                }
                self.debt_s -= STEP_S;
                self.step();
            }
        }
    }

    pub fn draw(&mut self, ctx: &egui::Context, session: &DocumentSession, path: Option<&Path>) {
        self.poll_build((session.document().project_id, session.revision()), path);
        if self.pending_build.is_some() {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
        if !self.open {
            self.pause();
            return;
        }
        let stale = self
            .scene
            .as_ref()
            .and_then(|scene| scene.source)
            .is_some_and(|source| source != (session.document().project_id, session.revision()));
        if stale {
            self.prediction.invalidate();
            self.pause();
        }
        let now = Instant::now();
        self.tick(now);
        let mut open = self.open;
        egui::Window::new("Assembly Physics").open(&mut open).default_width(720.0).vscroll(true).show(ctx, |ui| {
            ui.label("Bundled 3D rigid-body solver • Fixed, revolute and prismatic constraints");
            ui.weak("Read-only simulation snapshot. Adjacent body contacts are filtered. Closed-loop support is limited to one planar four-bar without joint limits.");
            if self.draw_pending(ui) { return; }
            ui.horizontal_wrapped(|ui| {
                if ui.button("Load demo mechanism").clicked() { self.set_scene(Ok(demo()),None); }
                if ui.button("Load four-bar demo").clicked() { self.load_four_bar_demo(); }
                if ui.button("Load saved CAD assembly").clicked() { self.bind(session,path); }
                if ui.button("Reset simulation").clicked() { self.reset_scene(session, path); }
            });
            if self.draw_pending(ui) { return; }
            ui.collapsing("Assumptions (apply by loading or resetting)",|ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.add_enabled(self.scene.as_ref().is_none_or(|s|s.profile.is_legacy()),egui::Checkbox::new(&mut self.floor,"Add level floor"));
                    ui.label("Friction");
                    ui.add(egui::DragValue::new(&mut self.friction).range(0.0..=2.0).speed(0.02));
                    ui.label("Default mass when loading CAD");
                    ui.add(egui::DragValue::new(&mut self.moving_mass).range(0.025..=250.0).speed(0.05).suffix(" kg"));
                });
                ui.weak("CAD boxes come from verified mesh bounds. They do not measure material properties or exact part interference.");
            });
            if stale { ui.colored_label(Color32::YELLOW,"CAD changed. Reload the saved assembly before running."); }
            if let Some(scene) = &self.scene {
                ui.collapsing("Individual body masses (simulation only)", |ui| {
                    ui.weak("Pause to edit. Applying resets the run and disconnects the simulated drive. Save any trace first.");
                    egui::Grid::new("assembly_body_masses").striped(true).show(ui, |ui| {
                        ui.strong("Body");
                        ui.strong("Mass");
                        ui.end_row();
                        for (index, body) in scene.inputs.bodies.iter().enumerate() {
                            ui.label(format!("{}. {}", index + 1, body.name));
                            if let Some(Some(mass)) = self.pending_masses.get_mut(index) {
                                ui.add_enabled(!stale && self.last.is_none(), egui::DragValue::new(mass)
                                    .range(0.025..=250.0).speed(0.025).suffix(" kg"));
                            } else {
                                ui.weak("Fixed");
                            }
                            ui.end_row();
                        }
                    });
                });
            }
            let pending = self.mass_draft_changed();
            if let Some(scene) = &self.scene {
                let current = (session.document().project_id, session.revision());
                let mode = scene.inputs.collision_mode();
                let can_switch = scene.source == Some(current) && !pending && self.last.is_none() && scene.profile.is_legacy();
                ui.label(match mode {
                    CollisionMode::Boxes => "Collision: box proxies",
                    CollisionMode::ConvexHulls => "Collision: convex hulls",
                    CollisionMode::FixedMeshes => "Collision: fixed triangle meshes / moving hulls",
                    CollisionMode::MovingCompounds => "Collision: fixed triangle meshes / moving island hulls",
                    CollisionMode::ApproximateDecomposition => "Collision: fixed triangle meshes / approximate moving decomposition",
                    CollisionMode::OrthogonalCells => "Collision: fixed triangle meshes / moving orthogonal cells",
                });
                ui.horizontal_wrapped(|ui| {
                    for (choice, label) in [
                        (CollisionMode::Boxes, "Boxes"),
                        (CollisionMode::ConvexHulls, "Convex hulls"),
                        (CollisionMode::FixedMeshes, "Fixed mesh contacts"),
                        (CollisionMode::MovingCompounds, "Moving compounds"),
                        (CollisionMode::ApproximateDecomposition, "Approximate decomposition"),
                        (CollisionMode::OrthogonalCells, "Orthogonal cells"),
                    ] {
                        if ui.add_enabled(can_switch && choice != mode, egui::Button::new(label)).clicked() {
                            self.request_collision_mode(current,path,choice);
                        }
                    }
                });
                ui.weak("Switching resets the run; export CSV first. Fixed meshes preserve grounded openings. Moving compounds use one hull per closed indexed island (up to 16); holes inside an individual island are still filled. Approximate decomposition is experimental (up to 4 moving bodies), may take several seconds and cannot certify clearances. Orthogonal cells preserve openings aligned to the saved local mesh axes. Assembly rotation is supported; diagonal, curved or otherwise unsupported local meshes are rejected.");
            }
            if self.draw_pending(ui) { return; }
            if let Some(scene)=&self.scene {
                let current=(session.document().project_id,session.revision());
                let profile=scene.profile;
                let can_switch=scene.source==Some(current) && path.is_some() && !pending && self.last.is_none();
                let boxes=scene.inputs.collision_mode()==CollisionMode::Boxes;
                ui.group(|ui| {
                    ui.strong(format!("Solver: {}",profile.name()));
                    ui.weak("Switching rebuilds from saved zero pose, disconnects drives and resets the run. Floor modes select the floor automatically. Export the run before switching.");
                    ui.horizontal_wrapped(|ui| {
                        for choice in [SolverProfile::Legacy,SolverProfile::ArticulatedPassive,SolverProfile::ArticulatedMotors,SolverProfile::ArticulatedFloor,SolverProfile::ArticulatedFloorMotors] {
                            if ui.add_enabled(can_switch && choice!=profile && (choice.is_legacy() || boxes),egui::Button::new(choice.name())).clicked() {
                                self.request_solver_profile(current,path,choice);
                            }
                        }
                    });
                    if !profile.is_legacy() {
                        ui.weak("Articulated: grounded, exactly aligned open-tree box assemblies only. New mode controls and labelled run CSV are available; profile settings, motor timelines and synchronized sensor recordings can be saved. Completed motor replay supports version-2 ML datasets; the saved forecast panel supports exact profile-bound models.");
                    } else {
                        ui.weak("Articulated profiles require a current saved CAD box assembly. Demos, closed loops and other collision modes use the original solver.");
                    }
                });
            }
            if self.draw_pending(ui) { return; }
            if pending {
                ui.colored_label(Color32::YELLOW, "Unapplied mass assumptions. Apply or discard before running.");
                ui.horizontal_wrapped(|ui| {
                    if ui.add_enabled(!stale && self.last.is_none(), egui::Button::new("Apply masses and reset")).clicked() {
                        self.apply_mass_draft((session.document().project_id, session.revision()));
                    }
                    if ui.button("Discard mass edits").clicked() { self.discard_mass_draft(); }
                });
            }
            ui.horizontal_wrapped(|ui| {
                let current = (session.document().project_id, session.revision());
                let can_save = !stale && self.scene.as_ref().is_some_and(|s| s.source == Some(current) && s.inputs.saved_sha256.is_some());
                if ui.add_enabled(can_save, egui::Button::new("Save applied settings…")).clicked() {
                    self.pause();
                    self.save_settings(current);
                }
                if ui.add_enabled(path.is_some(), egui::Button::new("Load applied settings…")).clicked() {
                    self.pause();
                    self.load_settings(session, path);
                }
            });
            if self.draw_pending(ui) { return; }
            ui.weak("Settings preserve the selected solver and applied assumptions for an exact saved CAD revision. Original settings files select the original solver. Loading resets the run; save CSV first. No drive or live state is stored.");
            if let Some((saved, message)) = &self.settings_status {
                ui.colored_label(if *saved { Color32::LIGHT_GREEN } else { Color32::LIGHT_RED }, message);
            }
            if let Some(error) = &self.error { ui.colored_label(Color32::LIGHT_RED,error); }
            if let Some((saved, message)) = &self.export_status {
                ui.colored_label(if *saved { Color32::LIGHT_GREEN } else { Color32::LIGHT_RED }, message);
            }
            if ui.add_enabled(self.scene.as_ref().is_some_and(|s| s.trace.samples > 1), egui::Button::new("Export run CSV")).clicked() {
                self.pause();
                self.export_run();
            }
            if ui.add_enabled(self.scene.as_ref().is_some_and(|s|s.profile.motors() && s.trace.samples>=3 && s.imu.is_some() && s.encoders.is_some()),egui::Button::new("Export training transitions CSV…")).clicked(){
                self.export_training();
            }
            if ui.add_enabled(self.scene.as_ref().is_some_and(|s|!s.profile.is_legacy()&&s.profile.motors()&&s.imu.as_ref().is_some_and(|i|i.measured.is_some())&&s.encoders.as_ref().is_some_and(|e|e.measured.is_some())) && !self.timeline_active && self.last.is_none(),egui::Button::new("Export age-aware measured transitions CSV…")).clicked(){
                self.export_measured_training();
            }
            ui.weak("Measured transitions are a distinct schema with explicit encoder availability/age, causal measurement history and ideal endpoint labels.");
            ui.weak("Training CSV: observation at tick t, command applied over the next tick, then next observation. Attach IMU/encoders before reset or replay; no nudges. Ground-truth poses and contact labels are excluded.");
            let current = (session.document().project_id, session.revision());
            ui.horizontal_wrapped(|ui| {
                let saved = self.scene.as_ref().is_some_and(|s| s.source == Some(current) && s.inputs.saved_sha256.is_some());
                if ui.add_enabled(saved && self.scene.as_ref().is_some_and(|s|s.imu.is_some() && s.encoders.is_some()),egui::Button::new("Save episode sensor setup…")).clicked(){self.save_episode_sensors();}
                let can_load = saved && self.last.is_none() && self.pending_build.is_none() && !self.mass_draft_changed();
                if ui.add_enabled(can_load,egui::Button::new("Load sensor setup & reset recording…")).clicked() {
                    if let Some(path) = rfd::FileDialog::new().add_filter("MechaLab sensor setup",&["json"]).pick_file() {
                        let _ = self.load_episode_sensors_from_path(&path,current);
                    }
                }
            });
            ui.weak("Loading a sensor setup replaces the run at tick 0 and disconnects drives, but retains the captured timeline and applied physics settings. Export the old recording first. Invalid files leave the previous run intact.");
            if let Some((ok,message)) = &self.sensor_setup_status {
                ui.colored_label(if *ok { Color32::LIGHT_GREEN } else { Color32::LIGHT_RED }, message);
            }
            ui.weak("Original solver: --training-episode. Articulated motor profiles: --solver-sensor-replay for raw synchronized CSVs, or --solver-training-episode for validated version-2 transitions.");
            let stale_now = self.scene.as_ref().and_then(|s| s.source).is_some_and(|source| source != current);
            let enabled = !stale_now && !self.mass_draft_changed() && self.error.is_none() && self.scene.is_some();
            let can_review = enabled && self.last.is_none() && self.scene.as_ref().is_some_and(|s|
                s.profile.motors() && (s.profile.is_legacy() || !self.timeline_active) && s.inputs.saved_sha256.is_some() && s.trace.samples >= 4 && s.imu.is_some() && s.encoders.is_some() && !s.nudged);
            let source = self.scene.as_ref().and_then(|s| s.inputs.saved_sha256.as_deref());
            let engine = self.scene.as_ref().and_then(|s| (!s.profile.is_legacy()).then_some(s.profile.engine()));
            let can_apply_context=self.can_apply_shared_context(current,path);
            let has_sensors=self.scene.as_ref().is_some_and(|s|s.imu.is_some()&&s.encoders.is_some());
            let has_measurements=self.scene.as_ref().and_then(|s|s.imu.as_ref()).is_some_and(|i|i.measured.as_ref().is_some_and(|m|i.error.is_none()&&m.error.is_none()&&m.samples==i.samples));
            match self.prediction.draw(ui, can_review, source, engine,can_apply_context,has_sensors,has_measurements) {
                PredictionAction::Load => {
                    self.pause();
                    if let Some(path) = rfd::FileDialog::new().add_filter("Saved forecast model",&["json"]).pick_file() {
                        let _ = self.prediction.load(&path);
                    }
                }
                PredictionAction::ExportShared => {
                    self.pause();
                    if let Some(study)=rfd::FileDialog::new().add_filter("Shared study report",&["json"]).pick_file() {
                        if let Some(output)=rfd::FileDialog::new().add_filter("Shared forecast model",&["json"]).set_file_name("shared-model.json").save_file() {
                            let _=self.prediction.export_shared_from_study(&study,&output);
                        }
                    }
                }
                PredictionAction::ExportImu => {
                    self.pause();
                    if let Some(study)=rfd::FileDialog::new().add_filter("IMU augmentation study",&["json"]).pick_file() {
                        if let Some(output)=rfd::FileDialog::new().add_filter("Noise-trained forecast model",&["json"]).set_file_name("imu-augmented-model.json").save_file() {
                            let _=self.prediction.export_imu_from_study(&study,&output);
                        }
                    }
                }
                PredictionAction::LoadImuProfile => {
                    self.pause();
                    if let Some(profile)=rfd::FileDialog::new().add_filter("Synthetic IMU profile",&["json"]).pick_file() {
                        let _=self.prediction.load_imu_profile(&profile);
                    }
                }
                PredictionAction::ApplyShared(context,with_file) => {
                    let sensor_path=if with_file{rfd::FileDialog::new().add_filter("MechaLab sensor setup",&["json"]).pick_file()}else{None};
                    if !with_file||sensor_path.is_some(){
                        if let Err(error)=self.request_shared_context(context,sensor_path,session,path){
                            self.settings_status=Some((false,error));
                        }
                    }
                }
                PredictionAction::SaveContext(context) => {
                    if let Some(output)=rfd::FileDialog::new().add_filter("Solver settings",&["json"]).set_file_name(format!("{}-settings.json",context.id)).save_file(){
                        self.settings_status=Some(match context.settings.save_new(&output){
                            Ok(())=>(true,"Saved exact trained context settings.".into()),
                            Err(error)=>(false,error)
                        });
                    }
                }
                PredictionAction::Evaluate => { self.evaluate_prediction(current); }
                PredictionAction::EvaluateMeasured => { self.evaluate_prediction_mode(current,true); }
                PredictionAction::None => {}
            }
            if self.draw_pending(ui){return;}
            let position_changed = self.position_draft_changed();
            let run_enabled = enabled && !position_changed;
            if position_changed {
                ui.colored_label(Color32::YELLOW,"Unapplied position targets. Apply or discard before running.");
            }
            ui.horizontal_wrapped(|ui| {
                let label = if self.last.is_some() {"Pause"} else {"Run"};
                if ui.add_enabled(run_enabled,egui::Button::new(label)).clicked() {
                    if self.last.is_some() { self.pause(); } else { self.prediction.invalidate(); self.last = Some(now); }
                }
                if ui.add_enabled(run_enabled && self.last.is_none(),egui::Button::new("Step")).clicked() { self.step(); }
                if let Some(scene) = &mut self.scene {
                    let name = scene.inputs.bodies.get(self.selected).map_or("Select body", |body| body.name.as_str());
                    egui::ComboBox::from_id_salt("assembly_physics_body").selected_text(name).show_ui(ui, |ui| {
                        for (i, p) in scene.inputs.bodies.iter().enumerate().filter(|(_,p)| p.input.mass_kg.is_some()) {
                            ui.selectable_value(&mut self.selected,i, &p.name);
                        }
                    });
                    if ui.add_enabled(run_enabled && !self.timeline_active && scene.profile.is_legacy(),egui::Button::new("Nudge +X")).clicked() {
                        match scene.world.impulse(self.selected,[0.5,0.0,0.0]){
                            Ok(())=>{scene.nudged=true; self.prediction.invalidate();},
                            Err(err)=>self.error=Some(err.to_owned()),
                        }
                    }
                }
            });
            let mut apply_targets = false;
            let mut discard_targets = false;
            if let Some(scene) = &self.scene {
                let frame = scene.world.frame();
                ui.collapsing("Joint position control", |ui| {
                    ui.weak("Ideal force-based simulated motors, not electrical or hardware commands. Up to eight independent targets, in open-chain assemblies only. Limited hinge travel must be 180° or less.");
                    if !scene.profile.motors() { ui.weak("Passive profile: position motors disabled. Select a motor profile to drive joints."); return; }
                    if frame.closed_loop.is_some() {
                        ui.weak("Closed loops use the existing four-bar/DC circuit workflow.");
                        return;
                    }
                    let can_edit = enabled && self.last.is_none() && !self.timeline_active;
                    if self.drive_joint.is_some() {
                        ui.weak("Disconnect the simulated hinge circuit before applying position motors.");
                    }
                    ui.add_enabled_ui(can_edit, |ui| {
                        for (i, (name, joint)) in scene.inputs.joints.iter().enumerate() {
                            let Some([lo, hi]) = PositionDrive::target_range(joint.kind) else { continue };
                            let [max_k, max_d, max_effort] = PositionDrive::parameter_maxima(joint.kind).expect("movable joint");
                            let Some(draft) = self.position_draft.get_mut(i) else { continue };
                            let mut on = draft.is_some();
                            ui.group(|ui| {
                                if ui.checkbox(&mut on, format!("{}. {name}", i + 1)).changed() {
                                    *draft = if on { PositionDrive::defaults(joint.kind, frame.joint_coordinate[i]) } else { None };
                                }
                                if let Some(command) = draft {
                                    let (scale, unit, effort_unit) = match joint.kind {
                                        JointKind::Revolute { .. } => (180.0 / std::f64::consts::PI, "°", "N·m"),
                                        JointKind::Prismatic { .. } => (1000.0, " mm", "N"),
                                        JointKind::Fixed => unreachable!(),
                                    };
                                    let mut target = command.target * scale;
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label("Target");
                                        if ui.add(egui::DragValue::new(&mut target).range(lo*scale..=hi*scale).speed(0.5).suffix(unit)).changed() {
                                            command.target = (target / scale).clamp(lo, hi);
                                        }
                                        ui.label(format!("Actual: {:.2}{unit}",frame.joint_coordinate[i]*scale));
                                        ui.label("Effort limit");
                                        ui.add(egui::DragValue::new(&mut command.max_effort).range(0.001..=max_effort).speed(0.1).suffix(format!(" {effort_unit}")));
                                    });
                                    ui.horizontal_wrapped(|ui| {
                                        let (k_unit, d_unit) = if matches!(joint.kind, JointKind::Revolute { .. }) { (" N·m/rad", " N·m·s/rad") } else { (" N/m", " N·s/m") };
                                        ui.label("Stiffness");
                                        ui.add(egui::DragValue::new(&mut command.stiffness).range(0.001..=max_k).speed(1.0).suffix(k_unit));
                                        ui.label("Damping");
                                        ui.add(egui::DragValue::new(&mut command.damping).range(0.001..=max_d).speed(0.1).suffix(d_unit));
                                    });
                                }
                                let applied = scene.world.articulated_position_commands().and_then(|c|c[i]).or(frame.position_drives[i].map(|s|s.command));
                                if let Some(command) = applied {
                                    let error = command.target - frame.joint_coordinate[i];
                                    let (scale, unit) = if matches!(joint.kind, JointKind::Revolute{..}) {(180.0/std::f64::consts::PI,"°")} else {(1000.0," mm")};
                                    let error = if matches!(joint.kind, JointKind::Revolute{..}) {
                                        (error + std::f64::consts::PI).rem_euclid(2.0*std::f64::consts::PI)-std::f64::consts::PI
                                    } else {error};
                                    ui.weak(format!("Applied target {:.2}{unit} | error {:+.2}{unit}",command.target*scale,error*scale));
                                }
                            });
                        }
                        ui.horizontal_wrapped(|ui| {
                            let count = self.position_draft.iter().flatten().count();
                            if ui.add_enabled(self.drive_joint.is_none() && count <= MAX_POSITION_DRIVES && self.position_draft.as_slice() != scene.world.articulated_position_commands().unwrap_or_else(||scene.world.position_drives()),
                                egui::Button::new("Apply joint targets")).clicked() {
                                apply_targets = true;
                            }
                            if ui.button("Discard edits").clicked() { discard_targets = true; }
                            if ui.button("Clear all targets (draft)").clicked() { self.position_draft.fill(None); }
                            ui.label(format!("{count}/{MAX_POSITION_DRIVES} targets"));
                        });
                    });
                    if let Some(status) = &self.position_status { ui.label(status); }
                    ui.weak(if scene.profile.is_legacy() { "Apply while paused. Resets and CAD reloads disconnect all motors. CSV includes applied targets, parameters and the last solver impulse, not hardware measurements." } else { "Apply while paused. Articulated commands use saved A-to-B coordinates and configured limits; actual motor effort is unavailable. Reset disconnects all drives. Single-turn rehearsal only." });
                });
            }
            if let Some(scene)=&self.scene && scene.profile.is_legacy() {
                scene.trace.tracking.draw(ui, &scene.inputs, stale_now, scene.nudged);
                let eligible = !stale_now && !scene.nudged && self.last.is_none() && self.error.is_none();
                draw_comparison(ui,&mut self.tracking_baseline,&scene.trace.tracking,&scene.inputs,scene.floor,scene.friction,eligible);
            }
            if apply_targets { self.apply_position_draft(); }
            if discard_targets { self.discard_position_draft(); }
            let mut capture=false;
            let mut start_timeline=false;
            let mut stop_timeline=false;
            let mut remove_last=false;
            let mut clear_timeline=false;
            let mut save_timeline=false;
            let mut load_timeline=false;
            let mut pose_to_draft=None;
            if let Some(scene)=&self.scene {
                ui.collapsing("Joint-motion timeline",|ui|{
                    if !scene.profile.motors() { ui.weak("Choose a motor-capable solver to capture and replay a timeline.");return; }
                    ui.weak("Set draft joint targets above, capture a pose at time zero, then add later keyframes. Keep the same enabled motors and gains. Targets interpolate at 240 Hz through real simulation, not by teleporting CAD.");
                    if scene.world.frame().closed_loop.is_some() {
                        ui.weak("Position timelines currently require an open-chain assembly.");
                        return;
                    }
                    if let Some(timeline)=&self.timeline {
                        ui.label(format!("{} / {MAX_KEYFRAMES} keyframes | {:.3} s", timeline.len(),f64::from(timeline.last_tick())*STEP_S));
                        if self.timeline_active {
                            let now=f64::from(scene.world.ticks())*STEP_S;
                            ui.add(egui::ProgressBar::new((scene.world.ticks() as f32/timeline.last_tick().max(1) as f32).clamp(0.0,1.0)).text(format!("{now:.3} s")));
                            ui.weak("Use Run/Pause or Step to continue the timeline. Editing targets and nudging are disabled.");
                            if ui.button("Stop timeline").clicked(){stop_timeline=true;}
                        }
                        egui::ScrollArea::vertical().max_height(160.0).show(ui, |ui|{
                            for tick in timeline.ticks() {
                                ui.horizontal_wrapped(|ui|{
                                    ui.strong(format!("{:.3} s",f64::from(tick)*STEP_S));
                                    if let Ok(pose)=timeline.sample_at(&scene.inputs,tick) {
                                        for (i,drive) in pose.iter().enumerate(){
                                            if let Some(d)=drive {
                                                let (scale,unit)=if matches!(scene.inputs.joints[i].1.kind,JointKind::Revolute{..}){(180.0/std::f64::consts::PI,"°")}else{(1000.0," mm")};
                                                ui.label(format!("{} {:.2}{unit}",scene.inputs.joints[i].0,d.target*scale));
                                            }
                                        }
                                        if ui.add_enabled(enabled && !self.timeline_active && self.last.is_none(),egui::Button::new("Copy to draft")).clicked(){pose_to_draft=Some(pose);}
                                    }
                                });
                            }
                        });
                    }
                    let edit=enabled && self.last.is_none() && !self.timeline_active;
                    ui.add_enabled_ui(edit,|ui|{
                        ui.horizontal_wrapped(|ui|{
                            if self.timeline.is_some(){
                                ui.label("Next time");
                                ui.add(egui::DragValue::new(&mut self.next_keyframe_s).range(0.0..=30.0).speed(STEP_S).suffix(" s"));
                            }
                            let label=if self.timeline.is_some(){"Capture next pose"}else{"Capture initial pose (0 s)"};
                            if ui.button(label).clicked(){capture=true;}
                            if ui.add_enabled(self.timeline.as_ref().is_some_and(|t|t.len()>1),egui::Button::new("Remove last keyframe")).clicked(){remove_last=true;}
                            if ui.add_enabled(self.timeline.is_some(),egui::Button::new("Clear timeline")).clicked(){clear_timeline=true;}
                        });
                        ui.horizontal_wrapped(|ui|{
                            if ui.add_enabled(self.timeline.as_ref().is_some_and(PositionTimeline::can_play),egui::Button::new("Play timeline from reset")).clicked(){start_timeline=true;}
                            let saved=scene.inputs.saved_sha256.is_some() && scene.source.is_some();
                            if ui.add_enabled(saved && self.timeline.is_some(),egui::Button::new("Save timeline…")).clicked(){save_timeline=true;}
                            if ui.add_enabled(saved,egui::Button::new("Load timeline…")).clicked(){load_timeline=true;}
                        });
                    });
                    ui.weak("Playing starts from the authored pose with the selected solver and applied assumptions. Export any trace first. Timeline files are reusable command recipes for the exact saved CAD; save the solver settings separately for reproducible replay. Resetting/reloading normally clears the in-memory timeline.");
                    if let Some(status)=&self.timeline_status {ui.label(status);}
                });
            }
            if let Some(pose)=pose_to_draft {self.position_draft=pose;}
            if capture {self.capture_keyframe();}
            if remove_last {
                if let Some(t)=&mut self.timeline {t.remove_last(); self.next_keyframe_s=(f64::from(t.last_tick())*STEP_S+1.0).min(30.0);}
            }
            if clear_timeline {self.timeline=None;self.timeline_status=None;self.next_keyframe_s=1.0;}
            if stop_timeline {self.stop_timeline();}
            if start_timeline {self.start_timeline(now);}
            if save_timeline
                && let Some(scene)=&self.scene
                && let Some(timeline)=&self.timeline
                && let Some(path)=rfd::FileDialog::new().add_filter("MechaLab timeline",&["json"]).set_file_name("position-timeline.json").save_file()
            {
                self.timeline_status=Some(match timeline.save_new(&scene.inputs,&path){
                    Ok(())=>"Saved timeline to a new file.".into(),
                    Err(err)=>format!("Timeline not saved: {err}"),
                });
            }
            if load_timeline
                && let Some(scene)=&self.scene
                && let Some(path)=rfd::FileDialog::new().add_filter("MechaLab timeline",&["json"]).pick_file()
            {
                self.timeline_status=Some(match PositionTimeline::load(&scene.inputs,&path){
                    Ok(timeline)=>{
                        self.next_keyframe_s=(f64::from(timeline.last_tick())*STEP_S+1.0).min(30.0);
                        self.timeline=Some(timeline);
                        "Loaded timeline for this saved assembly. Play explicitly to start.".into()
                    }
                    Err(err)=>format!("Timeline not loaded: {err}"),
                });
            }
            let mut attach_imu=false;
            let mut detach_imu=false;
            let mut export_imu=false;
            let mut load_noise=false;
            let mut clear_noise=false;
            let mut export_measured=false;
            if let Some(scene)=&self.scene{
                ui.collapsing("Virtual IMU (accelerometer + gyro)",|ui|{
                    ui.weak("Ideal sensor axes, specific force and angular velocity at native solver ticks. Optional separate measurement errors for articulated solvers; no fusion or hardware. A level supported sensor reads +9.81 m/s² on Z; free fall reads near zero.");
                    ui.add_enabled_ui(enabled && self.last.is_none(),|ui|{
                        let label=scene.inputs.bodies.get(self.imu_body).map_or("Select body",|b|b.name.as_str());
                        egui::ComboBox::from_id_salt("imu_body").selected_text(label).show_ui(ui,|ui|{
                            for (i,b) in scene.inputs.bodies.iter().enumerate(){ui.selectable_value(&mut self.imu_body,i,&b.name);}
                        });
                        ui.label("Sensor offset from solver COM, in body-local metres");
                        ui.horizontal_wrapped(|ui|{
                            for (i,axis) in ["X","Y","Z"].iter().enumerate(){
                                ui.label(*axis);
                                ui.add(egui::DragValue::new(&mut self.imu_offset[i]).range(-2.0..=2.0).speed(0.001).suffix(" m"));
                            }
                        });
                        ui.label("Sensor-to-body Euler orientation (roll X, pitch Y, yaw Z)");
                        ui.horizontal_wrapped(|ui|{
                            for (i,axis) in ["X","Y","Z"].iter().enumerate(){
                                ui.label(*axis);
                                ui.add(egui::DragValue::new(&mut self.imu_euler[i]).range(-180.0..=180.0).speed(1.).suffix("°"));
                            }
                        });
                        ui.horizontal_wrapped(|ui|{
                            if ui.button("Attach / replace IMU").clicked(){attach_imu=true;}
                            if ui.add_enabled(scene.imu.is_some(),egui::Button::new("Detach IMU")).clicked(){detach_imu=true;}
                        });
                    });
                    if let Some(rec)=&scene.imu{
                        let mount=rec.mount();
                        ui.strong(format!("Attached: {}",scene.inputs.bodies[mount.body_index].name));
                        ui.monospace(format!("Tick {} | {} samples | offset {:?} m",rec.latest.tick,rec.samples,mount.offset_from_com_body_m));
                        ui.monospace(format!("Applied sensor-to-body XYZW: {:.3?}",mount.sensor_to_body_xyzw));
                        if let Some(a)=rec.latest.specific_force_sensor_m_s2{
                            ui.monospace(format!("Specific force {:+.3}, {:+.3}, {:+.3} m/s²",a[0],a[1],a[2]));
                        }else{ui.weak("Specific force: unknown until consecutive solver ticks.");}
                        let g=rec.latest.gyro_sensor_rad_s;
                        ui.monospace(format!("Gyro {:+.3}, {:+.3}, {:+.3} rad/s",g[0],g[1],g[2]));
                        if let Some(err)=&rec.error{ui.colored_label(Color32::LIGHT_RED,format!("Sensor stopped: {err}"));}
                        if ui.button("Export ideal IMU CSV…").clicked(){export_imu=true;}
                        let can_noise=enabled && self.last.is_none() && !self.timeline_active && self.pending_build.is_none() && !scene.profile.is_legacy() && rec.latest.tick==0;
                        ui.horizontal_wrapped(|ui|{
                            if ui.add_enabled(can_noise,egui::Button::new("Load IMU error profile…")).clicked(){load_noise=true;}
                            if ui.add_enabled(can_noise && rec.measured.is_some(),egui::Button::new("Disable measurement errors")).clicked(){clear_noise=true;}
                        });
                        if let Some(m)=&rec.measured {
                            ui.strong(format!("Measured IMU (synthetic) • {} samples",m.samples));
                            if let Some(a)=m.latest.specific_force_sensor_m_s2 {ui.monospace(format!("Measured force {a:+.3?} m/s²"));}
                            ui.monospace(format!("Measured gyro {:+.3?} rad/s",m.latest.gyro_sensor_rad_s));
                            if let Some(e)=&m.error {ui.colored_label(Color32::LIGHT_RED,e);}
                            if ui.add_enabled(m.error.is_none()&&rec.error.is_none(),egui::Button::new("Export measured IMU CSV…")).clicked(){export_measured=true;}
                        }
                        ui.weak("Configure at tick zero. Timeline playback retains the profile; new sensor setup or context requires reloading it. Measured CSV is not the ideal training dataset.");
                    }
                    if let Some(status)=&self.imu_status{ui.label(status);}
                    ui.weak("Export before replacing/detaching. Reset or replay of this scene retains the mount but starts fresh sensor history; new CAD and collision-mode builds disconnect it.");
                });
            }
            if attach_imu {self.attach_imu();}
            if detach_imu {self.prediction.invalidate();if let Some(scene)=&mut self.scene{scene.imu=None;}self.imu_status=Some("IMU detached.".into());}
            if load_noise {
                if let Some(path)=rfd::FileDialog::new().add_filter("IMU error profile",&["json"]).pick_file(){
                    if let Err(e)=NoiseProfile::load(&path).and_then(|p|self.configure_imu_noise(Some(p))){self.imu_status=Some(format!("Profile unchanged: {e}"));}
                }
            }
            if clear_noise {if let Err(e)=self.configure_imu_noise(None){self.imu_status=Some(e);}}
            if export_measured {
                self.pause();
                if let Some(rec)=self.scene.as_ref().and_then(|s|s.imu.as_ref())
                    && let Some(path)=rfd::FileDialog::new().add_filter("CSV",&["csv"]).set_file_name("mechalab-imu-measured.csv").save_file()
                {
                    self.imu_status=Some(match rec.save_measured_new(&path){
                        Ok(())=>"Saved synthetic measurement stream separately.".into(),
                        Err(e)=>format!("Measured IMU not exported: {e}"),
                    });
                }
            }
            if export_imu {
                self.pause();
                if let Some(rec)=self.scene.as_ref().and_then(|s|s.imu.as_ref())
                    && let Some(path)=rfd::FileDialog::new().add_filter("CSV",&["csv"]).set_file_name("mechalab-imu.csv").save_file()
                {
                    self.imu_status=Some(match rec.save_new(&path){
                        Ok(())=>format!("Saved {} ideal sensor samples.",rec.samples),
                        Err(err)=>format!("IMU trace not exported: {err}"),
                    });
                }
            }
            let mut edit_encoder=None;
            let mut export_encoder=false;
            let mut load_encoder_errors=false;
            let mut clear_encoder_errors=false;
            let mut export_measured_encoders=false;
            if let Some(scene)=&self.scene {
                ui.collapsing("Virtual joint encoders",|ui|{
                    ui.weak("Ideal absolute encoder readings at 240 Hz: wrapped rotary radians or signed linear metres. Optional synthetic count errors and delivery timing; no hardware or feedback.");
                    ui.add_enabled_ui(enabled && self.last.is_none(), |ui|{
                        let label=scene.inputs.joints.get(self.encoder_joint).map_or("Select movable joint",|(name,_)|name.as_str());
                        egui::ComboBox::from_id_salt("encoder_joint").selected_text(label).show_ui(ui,|ui|{
                            for (i,(name,j)) in scene.inputs.joints.iter().enumerate(){
                                if j.kind!=JointKind::Fixed {ui.selectable_value(&mut self.encoder_joint,i,name);}
                            }
                        });
                        let kind=scene.inputs.joints.get(self.encoder_joint).map(|(_,j)|j.kind);
                        match kind {
                            Some(JointKind::Revolute{..})=>{ui.add(egui::DragValue::new(&mut self.encoder_counts).range(2..=1_048_576).speed(1).suffix(" counts/turn"));}
                            Some(JointKind::Prismatic{..})=>{ui.add(egui::DragValue::new(&mut self.encoder_mm).range(0.001..=100.0).speed(0.001).suffix(" mm/count"));}
                            _=>{ui.weak("No movable joint selected.");}
                        }
                        let existing=scene.encoders.as_ref().is_some_and(|e| e.mounts().iter().any(|m|m.joint_index==self.encoder_joint));
                        let count=scene.encoders.as_ref().map_or(0,|e|e.mounts().len());
                        ui.horizontal_wrapped(|ui|{
                            if ui.add_enabled(kind.is_some_and(|k|k!=JointKind::Fixed) && (existing || count<MAX_ENCODERS),egui::Button::new("Attach / replace encoder")).clicked(){edit_encoder=Some(true);}
                            if ui.add_enabled(existing,egui::Button::new("Detach selected")).clicked(){edit_encoder=Some(false);}
                        });
                    });
                    if let Some(rec)=&scene.encoders{
                        ui.strong(format!("{} encoders | {} sampled ticks",rec.mounts().len(),rec.samples));
                        for (m,s) in rec.mounts().iter().zip(&rec.latest){
                            let unit=match m.resolution{Resolution::Rotary{..}=>"rad",Resolution::Linear{..}=>"m"};
                            ui.monospace(format!("{}: count {} | {:.6} {unit} | tick {}",scene.inputs.joints[m.joint_index].0,s.count,s.position,s.tick));
                        }
                        if let Some(err)=&rec.error{ui.colored_label(Color32::LIGHT_RED,err);}
                        if ui.button("Export ideal encoder CSV…").clicked(){export_encoder=true;}
                        let can_errors=enabled && self.last.is_none() && !self.timeline_active && self.pending_build.is_none() && !scene.profile.is_legacy() && rec.samples==1 && scene.world.ticks()==0;
                        ui.horizontal_wrapped(|ui|{
                            if ui.add_enabled(can_errors,egui::Button::new("Load encoder error profile…")).clicked(){load_encoder_errors=true;}
                            if ui.add_enabled(can_errors&&rec.measured.is_some(),egui::Button::new("Disable encoder errors")).clicked(){clear_encoder_errors=true;}
                        });
                        if let Some(m)=&rec.measured{
                            ui.strong("Measured encoders (synthetic)");
                            if let Some(t)=m.latest_source_tick {
                                ui.label(format!("Acquired tick {t}, current tick {}, age {} ticks ({})",m.latest_tick,m.latest_tick-t,if m.fresh{"fresh"}else{"held"}));
                                for (mount,value) in rec.mounts().iter().zip(&m.latest){
                                    ui.monospace(format!("Joint {}: count {} • position {:.6}",mount.joint_index+1,value.count,value.position));
                                }
                            }else{ui.weak("No measurement delivered yet.");}
                            if let Some(e)=&m.error{ui.colored_label(Color32::LIGHT_RED,e);}
                            if ui.add_enabled(m.error.is_none()&&rec.error.is_none(),egui::Button::new("Export measured encoder CSV…")).clicked(){export_measured_encoders=true;}
                        }
                        ui.weak("Profile fixed from reset; capture ticks and delivery age are explicit. Editing encoder mounts or loading a different solver/sensor setup clears the overlay.");
                    }
                    if let Some(status)=&self.encoder_status{ui.label(status);}
                    ui.weak("Up to eight joints. Export before changing the set: any change starts a new trace. Same-scene reset and replay retain encoder settings; new CAD/collision builds disconnect them.");
                });
            }
            if let Some(attach)=edit_encoder {self.edit_encoder(attach);}
            if load_encoder_errors{
                if let Some(path)=rfd::FileDialog::new().add_filter("Encoder error profile",&["json"]).pick_file(){
                    if let Err(e)=EncoderErrorProfile::load(&path).and_then(|p|self.configure_encoder_errors(Some(p))){self.encoder_status=Some(format!("Profile unchanged: {e}"));}
                }
            }
            if clear_encoder_errors{if let Err(e)=self.configure_encoder_errors(None){self.encoder_status=Some(e);}}
            if export_measured_encoders{
                self.pause();
                if let Some(rec)=self.scene.as_ref().and_then(|s|s.encoders.as_ref())
                    && let Some(path)=rfd::FileDialog::new().add_filter("CSV",&["csv"]).set_file_name("mechalab-encoders-measured.csv").save_file(){
                    self.encoder_status=Some(match rec.save_measured_new(&path){Ok(())=>"Saved measured encoder stream separately.".into(),Err(e)=>format!("Measured encoders not exported: {e}")});
                }
            }
            if export_encoder {
                self.pause();
                if let Some(rec)=self.scene.as_ref().and_then(|s|s.encoders.as_ref())
                    && let Some(path)=rfd::FileDialog::new().add_filter("CSV",&["csv"]).set_file_name("mechalab-encoders.csv").save_file(){
                    self.encoder_status=Some(match rec.save_new(&path){
                        Ok(())=>format!("Saved {} encoder ticks.",rec.samples),
                        Err(err)=>format!("Encoder CSV not exported: {err}"),
                    });
                }
            }
            if let Some(scene) = &mut self.scene {
                ui.collapsing("Simulated hinge circuit", |ui| {
                    if !scene.profile.is_legacy() { ui.weak("DC circuit coupling is not qualified in articulated profiles.");return; }
                    let before = self.drive_joint;
                    let label = self.drive_joint.and_then(|i| scene.inputs.joints.get(i))
                        .map_or("Disconnected", |(name,_)| name.as_str());
                    let position_active = scene.world.position_drives().iter().any(Option::is_some);
                    if position_active { ui.weak("Clear and apply position targets before connecting this circuit."); }
                    ui.add_enabled_ui(enabled && !position_active && !self.timeline_active, |ui| ui.horizontal_wrapped(|ui| {
                        egui::ComboBox::from_id_salt("assembly_hinge_motor").selected_text(label).show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.drive_joint,None,"Disconnected");
                            for (i,(label,j)) in scene.inputs.joints.iter().enumerate() {
                                if matches!(j.kind,JointKind::Revolute { .. }) {
                                    ui.selectable_value(&mut self.drive_joint,Some(i),label);
                                }
                            }
                        });
                        let changed = ui.add(egui::DragValue::new(&mut self.drive_voltage).range(-12.0..=12.0).speed(0.1).suffix(" V")).changed();
                        if (changed || self.drive_joint != before) && let Err(err) = scene.world.configure_drive(self.drive_joint,self.drive_voltage) {
                            self.error = Some(err.to_owned());
                        }
                    }));
                    ui.weak("Synthetic DC circuit only. This does not talk to controllers or hardware.");
                });
                let frame = scene.world.frame();
                if let Some(loop_) = frame.closed_loop {
                    ui.monospace(format!("Four-bar | hinge gap {:.3} mm | off-plane {:.3} mm",
                        loop_.anchor_gap_m * 1000.0, loop_.off_plane_m * 1000.0));
                }
                if let Some(sample)=frame.drive {
                    ui.monospace(format!("Motor {:+.3} A | back-EMF {:+.2} V | torque {:+.3} N·m",
                        sample.current_a,sample.back_emf_v,sample.torque_nm));
                }
                if let Some(observations)=scene.world.articulated_floor_observations() {
                    ui.collapsing("Floor contact observations",|ui|{
                        ui.weak("Signed minimum box gap, COM velocity and latest tick solver impulse magnitudes. Active pairs may be predictive; not calibrated forces.");
                        for o in observations {
                            ui.monospace(format!("{} | gap {:+.3} mm | Vz {:+.4} m/s | pair {}",
                                scene.inputs.bodies[o.body_index].name,o.gap_m*1000.,o.vertical_com_velocity_m_s,o.active_pair));
                            ui.monospace(format!("normal {:.6} N·s | tangent sum {:.6} N·s",
                                o.solver_normal_impulse_n_s,o.solver_tangent_impulse_sum_n_s));
                        }
                    });
                }
                ui.monospace(format!("t {:.3} s | {} bodies | {} active contact pairs",
                    f64::from(frame.ticks)*STEP_S,frame.bodies.len(),frame.active_contacts));
                if let Some(body) = scene.inputs.bodies.get(self.selected)
                    && let Some(velocity) = frame.body_velocity.get(self.selected)
                {
                    let norm = |v: [f64; 3]| v.into_iter().map(|x| x*x).sum::<f64>().sqrt();
                    ui.monospace(format!("{} | COM speed {:.4} m/s | angular speed {:.4} rad/s",
                        body.name, norm(velocity.linear_com_m_s), norm(velocity.angular_rad_s)));
                }
                for (i, ((name, joint), displacement)) in scene.inputs.joints.iter().zip(&frame.joint_coordinate).enumerate() {
                    let detail = match joint.kind {
                        JointKind::Fixed => "fixed".into(),
                        JointKind::Revolute { .. } => format!("{:+.2}°",displacement.to_degrees()),
                        JointKind::Prismatic { .. } => format!("{:+.2} mm",displacement*1000.0),
                    };
                    ui.monospace(format!("{}. {name}: {detail}", i + 1));
                }
                let meshes = scene.inputs.bodies.iter().filter(|b| b.preview.is_some()).count();
                let sampled = scene.inputs.bodies.iter().filter(|b| b.preview.as_ref().is_some_and(|m| m.sampled())).count();
                if meshes > 0 {
                    ui.label(format!("CAD wireframe: {meshes}/{} bodies • {sampled} sampled", scene.inputs.bodies.len()));
                    ui.checkbox(&mut self.show_collision_boxes, if scene.inputs.convex_hulls { "Overlay mesh bounds (orange; not contact shapes)" } else { "Overlay collision boxes (orange)" });
                    ui.weak(match scene.inputs.collision_mode() {
                        CollisionMode::Boxes => "Physics uses box proxies; display meshes may omit detail.",
                        CollisionMode::ConvexHulls => "Contacts use convex hulls; display meshes may omit detail.",
                        CollisionMode::FixedMeshes => "Grounded contacts use full triangle surfaces; moving contacts use hulls.",
                        CollisionMode::MovingCompounds => "Grounded contacts use triangle surfaces; moving contacts use one hull per closed indexed island.",
                        CollisionMode::ApproximateDecomposition => "Grounded contacts use full triangles; moving collision shapes are approximate decomposed hulls, not the displayed CAD.",
                        CollisionMode::OrthogonalCells => "Grounded contacts use full triangles; moving collision shapes are reconstructed orthogonal solid cells.",
                    });
                } else {
                    ui.weak("Collision boxes only (no saved mesh preview).");
                }
                let (response,painter) = ui.allocate_painter(egui::vec2(ui.available_width().max(240.0),300.0),egui::Sense::drag());
                if response.dragged() { self.yaw += f64::from(ui.input(|i| i.pointer.delta().x))*0.012; }
                ui.add(egui::Slider::new(&mut self.zoom,0.35..=3.0).text("Preview zoom"));
                paint(&painter,response.rect,&scene.inputs,&frame,self.yaw,self.zoom,self.show_collision_boxes);
                ui.weak(if scene.profile.is_legacy() { "Drag the preview to orbit. Nudge applies a simulated impulse, not a hardware command." } else { "Drag the preview to orbit. Articulated modes stop at unqualified contacts; no nudges or hardware commands." });
            }
        });
        self.open = open;
        if !open {
            self.pause();
            if let Some(pending) = &mut self.pending_build {
                pending.cancelled = true;
            }
        }
        if self.pending_build.is_some() {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
        if self.last.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
}

fn proxy_corners(
    pose: mecha_simulation::native_3d::Pose,
    bounds: mecha_simulation::assembly_3d::BoxProxy,
) -> [[f64; 3]; 8] {
    std::array::from_fn(|i| {
        rotate(
            pose,
            std::array::from_fn(|axis| {
                bounds.center_m[axis]
                    + if i & (1 << axis) == 0 {
                        -bounds.half_m[axis]
                    } else {
                        bounds.half_m[axis]
                    }
            }),
        )
    })
}

fn paint(
    p: &egui::Painter,
    rect: egui::Rect,
    input: &AssemblySnapshot,
    frame: &Frame,
    yaw: f64,
    zoom: f64,
    show_collision_boxes: bool,
) {
    let p = p.with_clip_rect(rect);
    p.rect_filled(rect, 8.0, Color32::from_rgb(17, 24, 35));
    let first = input.bodies[0].input.pose.position_m;
    let mut extent = 0.25_f64;
    for body in &input.bodies {
        let m = body.input.pose.position_m;
        extent = extent
            .max((m[0] - first[0]).abs())
            .max((m[1] - first[1]).abs())
            .max((m[2] - first[2]).abs());
        if let Some(c) = body.input.collider {
            // Include off-centre meshes in the stable initial camera extent.
            for corner in proxy_corners(body.input.pose, c) {
                for axis in 0..3 {
                    extent = extent.max((corner[axis] - first[axis]).abs());
                }
            }
        }
    }
    let target = [first[0], first[1], first[2] - 0.2 * extent];
    let scale = f64::from(rect.width().min(rect.height())) * 0.38 * zoom / extent;
    let (s, c) = yaw.sin_cos();
    let project = |[x, y, z]: [f64; 3]| {
        let [a, b, d] = [x - target[0], y - target[1], z - target[2]];
        rect.center()
            + egui::vec2(
                (scale * (a * c - b * s)) as f32,
                (-scale * (d + (a * s + b * c) * 0.37)) as f32,
            )
    };
    for (body, pose) in input.bodies.iter().zip(&frame.bodies) {
        let color = if body.input.mass_kg.is_none() {
            Color32::GRAY
        } else {
            Color32::LIGHT_BLUE
        };
        if let Some(mesh) = &body.preview {
            for triangle in mesh.triangles.iter() {
                let points = triangle.map(|point| project(rotate(*pose, point.map(f64::from))));
                // A single closed wire path per triangle; never invent missing faces.
                p.add(egui::Shape::closed_line(
                    points.to_vec(),
                    Stroke::new(0.8, color),
                ));
            }
            if !show_collision_boxes {
                continue;
            }
        }
        let color = if body.preview.is_some() {
            Color32::from_rgb(255, 158, 66)
        } else {
            color
        };
        if let Some(b) = body.input.collider {
            let points = proxy_corners(*pose, b);
            for i in 0..8 {
                for bit in [1, 2, 4] {
                    if i & bit == 0 {
                        p.line_segment(
                            [project(points[i]), project(points[i | bit])],
                            Stroke::new(2.0, color),
                        );
                    }
                }
            }
        } else {
            p.circle_filled(project(pose.position_m), 3.0, color);
        }
    }
    if frame.closed_loop.is_some() {
        for (_, joint) in &input.joints {
            let a = rotate(frame.bodies[joint.endpoints[0]], joint.frames[0].position_m);
            let b = rotate(frame.bodies[joint.endpoints[1]], joint.frames[1].position_m);
            let pivot = std::array::from_fn(|axis| (a[axis] + b[axis]) / 2.0);
            p.circle_filled(project(pivot), 4.0, Color32::GOLD);
        }
    }
}

pub fn check_embedded_assembly() -> Result<(), String> {
    let mut world = demo()
        .start(true, 0.6)
        .map_err(|_| "cannot start bundled assembly")?;
    world.impulse(3, [0.7, 0.0, 0.0])?;
    for _ in 0..240 {
        world.step()?;
    }
    let frame = world.frame();
    if !(0.15..=0.185).contains(&frame.joint_coordinate[2])
        || !(0.2..=1.23).contains(&frame.joint_coordinate[1])
    {
        return Err("bundled mechanism did not respect its slide and hinge".into());
    }
    check_four_bar_demo()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wait_for_worker(panel: &mut AssemblyPhysicsWorkbench, source: (Uuid, u64), path: &Path) {
        let until = Instant::now() + Duration::from_secs(5);
        while panel.pending_build.is_some() {
            panel.poll_build(source, Some(path));
            assert!(Instant::now() < until, "background build did not finish");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_shared_context_switch_and_replay() {
        let folder =
            PathBuf::from(std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap());
        let project = folder.join("assembly.json");
        let (doc, _) = mecha_project::load_project_with_fingerprint(&project).unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let source = (session.document().project_id, session.revision());
        let raw = read_saved(&project, Some(session.document()), 1.).unwrap();
        let assumptions = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = assumptions.apply_to(&raw).unwrap();
        let profile = SolverProfile::ArticulatedFloorMotors;
        let temp = std::env::temp_dir().join(format!("shared-context-replay-{}", Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let settings = temp.join("settings.json");
        SolverSettings::from_snapshot(&input, true, assumptions.friction, profile)
            .unwrap()
            .save_new(&settings)
            .unwrap();
        let mount = ImuMount::from_euler_degrees(2, [0.01, 0.002, 0.003], [10., 20., 30.]).unwrap();
        let mounts = vec![EncoderMount {
            joint_index: 1,
            resolution: Resolution::Linear {
                metres_per_count: 0.00001,
            },
        }];
        let sensors = temp.join("sensors.json");
        EpisodeSensors::new(&input, mount, &mounts)
            .unwrap()
            .save_new(&sensors)
            .unwrap();
        let bad_sensors = temp.join("wrong-sensors.json");
        EpisodeSensors::new(
            &input,
            mount,
            &[EncoderMount {
                joint_index: 1,
                resolution: Resolution::Linear {
                    metres_per_count: 0.00002,
                },
            }],
        )
        .unwrap()
        .save_new(&bad_sensors)
        .unwrap();
        let commands = |q| {
            vec![
                None,
                Some(PositionDrive {
                    target: q,
                    stiffness: 100.,
                    damping: 0.01,
                    max_effort: 1.5,
                }),
            ]
        };
        let mut cases = Vec::new();
        for (id, split, a, b) in [
            ("training", "train", 0.21, -0.12),
            ("validation", "validation", -0.19, 0.13),
            ("test", "test", 0.25, -0.16),
        ] {
            let mut t = PositionTimeline::new(&input, &commands(0.)).unwrap();
            t.append(&input, 40, &commands(0.)).unwrap();
            t.append(&input, 100, &commands(a)).unwrap();
            t.append(&input, 160, &commands(b)).unwrap();
            let name = format!("{id}.json");
            t.save_new(&input, &temp.join(&name)).unwrap();
            cases.push(serde_json::json!({"id":id,"family":id,"split":split,"timeline":name}));
        }
        let plan = temp.join("plan.json");
        std::fs::write(
            &plan,
            serde_json::to_vec(&serde_json::json!({"version":1,"episodes":cases})).unwrap(),
        )
        .unwrap();
        let grid = temp.join("grid.json");
        std::fs::write(&grid,serde_json::to_vec(&serde_json::json!({"version":1,"mass_body_uuid":input.bodies[2].id.unwrap(),"heavy_percent":125,"lower_friction":0.2})).unwrap()).unwrap();
        let report = temp.join("shared.json");
        crate::training_baseline::train_shared_context_study(
            &project, &settings, &sensors, &plan, &grid, 2, &report,
        )
        .unwrap();
        let model = temp.join("model.json");
        crate::training_baseline::export_shared_forecast(&report, &model).unwrap();
        let old_project = std::fs::read(&project).unwrap();
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        panel
            .install_scene(input.clone(), Some(source), true, assumptions.friction)
            .unwrap();
        panel.prediction.load(&model).unwrap();
        let timeline = PositionTimeline::load(&input, &temp.join("test.json")).unwrap();
        panel.timeline = Some(timeline.clone());
        panel.step();
        let before = panel.scene.as_ref().unwrap().trace.csv.clone();
        // Bad sensor configuration is rejected before replacing the old scene.
        let c = panel.prediction.shared_context(0).unwrap();
        panel
            .request_shared_context(c.clone(), Some(bad_sensors), &session, Some(&project))
            .unwrap();
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, before);
        wait_for_worker(&mut panel, source, &project);
        assert!(!panel.settings_status.as_ref().unwrap().0);
        assert!(panel.error.is_none());
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, before);
        assert_eq!(panel.timeline.as_ref(), Some(&timeline));
        // A cancelled background build also leaves the old scene intact.
        panel
            .request_shared_context(c, Some(sensors.clone()), &session, Some(&project))
            .unwrap();
        panel.pending_build.as_mut().unwrap().cancelled = true;
        wait_for_worker(&mut panel, source, &project);
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, before);
        for i in 0..4 {
            let c = panel.prediction.shared_context(i).unwrap();
            let old_trace = panel.scene.as_ref().unwrap().trace.csv.clone();
            panel
                .request_shared_context(
                    c.clone(),
                    (i == 0).then(|| sensors.clone()),
                    &session,
                    Some(&project),
                )
                .unwrap();
            assert_eq!(panel.scene.as_ref().unwrap().trace.csv, old_trace);
            wait_for_worker(&mut panel, source, &project);
            assert!(
                panel.settings_status.as_ref().unwrap().0,
                "{:?}",
                panel.settings_status
            );
            let scene = panel.scene.as_ref().unwrap();
            assert_eq!(scene.profile, profile);
            assert_eq!(scene.world.ticks(), 0);
            assert!(
                scene
                    .world
                    .articulated_position_commands()
                    .unwrap()
                    .iter()
                    .all(Option::is_none)
            );
            assert_eq!(scene.imu.as_ref().unwrap().mount(), mount);
            assert_eq!(scene.encoders.as_ref().unwrap().mounts(), mounts.as_slice());
            assert_eq!(panel.timeline.as_ref(), Some(&timeline));
            assert!(panel.last.is_none() && !panel.timeline_active);
            assert!(panel.prediction.review.is_none());
            let actual = SolverSettings::from_snapshot(
                &scene.inputs,
                scene.floor,
                scene.friction,
                scene.profile,
            )
            .unwrap();
            assert_eq!(
                actual.binding_json().unwrap(),
                c.settings.binding_json().unwrap()
            );
            let archived = temp.join(format!("{}-settings.json", c.id));
            c.settings.save_new(&archived).unwrap();
            assert!(c.settings.save_new(&archived).is_err());
            assert_eq!(
                SolverSettings::load(&archived)
                    .unwrap()
                    .binding_json()
                    .unwrap(),
                actual.binding_json().unwrap()
            );
            let direct = simulate_articulated_training_episode(
                &scene.inputs,
                scene.floor,
                scene.friction,
                profile,
                &timeline,
                mount,
                mounts.clone(),
            )
            .unwrap();
            panel.start_timeline(Instant::now());
            for _ in 0..timeline.last_tick() {
                panel.step();
            }
            assert!(!panel.timeline_active && panel.last.is_none());
            let data = panel.training_dataset().unwrap();
            assert_eq!(data.csv(), direct.csv());
            panel.evaluate_prediction(source);
            assert_eq!(panel.prediction.review.as_ref().unwrap().points.len(), 158);
            // Simulate measurement errors separately from the exact physics trace.
            let trace = temp.join(format!("{}-robustness.csv", c.id));
            data.save_new(&trace).unwrap();
            let original = std::fs::read(&trace).unwrap();
            let noise = temp.join(format!("{}-noise.json", c.id));
            let mut p = serde_json::json!({
                "version":1,"seed":42,
                "accel_bias_m_s2":[0.,0.,0.],"accel_uniform_half_width_m_s2":[0.,0.,0.],
                "gyro_bias_rad_s":[0.,0.,0.],"gyro_uniform_half_width_rad_s":[0.,0.,0.]
            });
            let run = |p: &serde_json::Value, name: &str| {
                std::fs::write(&noise, serde_json::to_vec(p).unwrap()).unwrap();
                let output = temp.join(format!("{}-{name}.json", c.id));
                assert_eq!(
                    crate::training_baseline::run_imu_robustness(&model, &trace, &noise, &output).unwrap(),
                    158
                );
                let bytes = std::fs::read(&output).unwrap();
                assert!(
                    crate::training_baseline::run_imu_robustness(&model, &trace, &noise, &output).is_err()
                );
                assert_eq!(std::fs::read(&output).unwrap(), bytes);
                serde_json::from_slice::<serde_json::Value>(&bytes).unwrap()
            };
            let zero = run(&p, "zero");
            assert_eq!(zero["clean"], zero["noisy_imu"]);
            assert_eq!(zero["identical_prediction_rows"], 158);
            let review = panel.prediction.review.as_ref().unwrap();
            assert_eq!(
                zero["clean"]["all"]["fallback_samples"],
                review.fallback_count
            );
            assert!(
                (zero["clean"]["moving"]["guarded_rmse_m"].as_f64().unwrap() - review.moving_rmse.unwrap())
                    .abs()
                    < 1e-12
            );
            p["accel_bias_m_s2"] = serde_json::json!([0.1, -0.05, 0.02]);
            p["accel_uniform_half_width_m_s2"] = serde_json::json!([0.03, 0.03, 0.03]);
            p["gyro_bias_rad_s"] = serde_json::json!([0.002, -0.003, 0.001]);
            p["gyro_uniform_half_width_rad_s"] = serde_json::json!([0.01, 0.01, 0.01]);
            let noisy = run(&p, "noisy");
            assert_eq!(noisy, run(&p, "repeat"));
            assert_eq!(noisy["clean"], zero["clean"]);
            assert_eq!(
                noisy["clean"]["all"]["constant_velocity_rmse_m"],
                noisy["noisy_imu"]["all"]["constant_velocity_rmse_m"]
            );
            p["seed"] = serde_json::json!(43);
            assert_ne!(
                noisy["perturbed_imu_sha256"],
                run(&p, "new-seed")["perturbed_imu_sha256"]
            );
            p["gyro_uniform_half_width_rad_s"] = serde_json::json!([-1., 0., 0.]);
            std::fs::write(&noise, serde_json::to_vec(&p).unwrap()).unwrap();
            let refused = temp.join("invalid-robustness.json");
            assert!(
                crate::training_baseline::run_imu_robustness(&model, &trace, &noise, &refused).is_err()
            );
            assert!(!refused.exists());
            assert_eq!(std::fs::read(&trace).unwrap(), original);
            println!("IMU_ROBUSTNESS {} {}", c.id, noisy);
            println!(
                "SHARED_CONTEXT_REPLAY {} {} transitions",
                c.id, data.transitions
            );
        }
        let scene = panel.scene.as_ref().unwrap();
        let before = scene.trace.csv.clone();
        let current_mass = panel.pending_masses[2];
        panel.pending_masses[2] = Some(0.33);
        assert!(
            panel
                .request_shared_context(
                    panel.prediction.shared_context(0).unwrap(),
                    None,
                    &session,
                    Some(&project)
                )
                .is_err()
        );
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, before);
        assert_eq!(panel.pending_masses[2], Some(0.33));
        panel.pending_masses[2] = current_mass;
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, Some(&project))
        });
        output.textures_delta.clear();
        assert_eq!(std::fs::read(&project).unwrap(), old_project);
        std::fs::remove_dir_all(temp).unwrap();
    }

    #[test]
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_timeline_headless_replay_matches_changing_targets() {
        let folder =
            PathBuf::from(std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap());
        let project = folder.join("assembly.json");
        let (doc, _) = mecha_project::load_project_with_fingerprint(&project).unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let source = (session.document().project_id, session.revision());
        let input = read_saved(&project, Some(session.document()), 1.).unwrap();
        let settings = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = settings.apply_to(&input).unwrap();
        let temp = std::env::temp_dir().join(format!("articulated-timeline-{}", Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        panel
            .install_scene(
                input.clone(),
                Some(source),
                settings.floor,
                settings.friction,
            )
            .unwrap();
        let mut digests = Vec::new();
        let mut previous_imu: Option<String> = None;
        for profile in [
            SolverProfile::ArticulatedFloorMotors,
            SolverProfile::ArticulatedMotors,
        ] {
            panel.request_solver_profile(source, Some(&project), profile);
            wait_for_worker(&mut panel, source, &project);
            assert!(panel.error.is_none());
            // Hold initial target through the settling period, then ramp
            // to 0.4 m and reverse. Adjacent nonconstant command samples
            // detect accidentally recording the previous tick's target.
            panel.position_draft[1] = Some(PositionDrive {
                target: 0.,
                stiffness: 100.,
                damping: 0.01,
                max_effort: 1.5,
            });
            panel.capture_keyframe();
            panel.next_keyframe_s = 1.;
            panel.capture_keyframe();
            panel.position_draft[1].as_mut().unwrap().target = 0.4;
            panel.next_keyframe_s = 1.25;
            panel.capture_keyframe();
            panel.position_draft[1].as_mut().unwrap().target = 0.1;
            panel.next_keyframe_s = 1.5;
            panel.capture_keyframe();
            let timeline = panel.timeline.clone().unwrap();
            assert_eq!(timeline.last_tick(), 360);
            let stem = profile.engine();
            let settings_path = temp.join(format!("{stem}-settings.json"));
            let timeline_path = temp.join(format!("{stem}-timeline.json"));
            let output_path = temp.join(format!("{stem}-run.csv"));
            let second_path = temp.join(format!("{stem}-repeat.csv"));
            panel.save_settings_to_path(&settings_path, source).unwrap();
            timeline.save_new(&input, &timeline_path).unwrap();
            // Explicitly reload the reusable recipe before playback.
            panel.timeline = Some(PositionTimeline::load(&input, &timeline_path).unwrap());
            let mount = ImuMount::from_euler_degrees(2, [0.; 3], [0.; 3]).unwrap();
            let mounts = vec![
                EncoderMount {
                    joint_index: 0,
                    resolution: Resolution::Linear {
                        metres_per_count: 0.0001,
                    },
                },
                EncoderMount {
                    joint_index: 1,
                    resolution: Resolution::Linear {
                        metres_per_count: 0.0001,
                    },
                },
            ];
            let sensor_path = temp.join(format!("{stem}-sensors.json"));
            EpisodeSensors::new(&input, mount, &mounts)
                .unwrap()
                .save_new(&sensor_path)
                .unwrap();
            panel
                .load_episode_sensors_from_path(&sensor_path, source)
                .unwrap();
            assert_eq!(panel.scene.as_ref().unwrap().profile, profile);
            assert_eq!(panel.timeline.as_ref().unwrap(), &timeline);
            let noise:NoiseProfile=serde_json::from_value(serde_json::json!({
                "version":1,"seed":42,
                "accel_bias_m_s2":[0.1,-0.05,0.02],"accel_uniform_half_width_m_s2":[0.03,0.03,0.03],
                "gyro_bias_rad_s":[0.002,-0.003,0.001],"gyro_uniform_half_width_rad_s":[0.01,0.01,0.01]
            })).unwrap();
            let noise_path=temp.join(format!("{stem}-imu-profile.json"));
            std::fs::write(&noise_path,noise.canonical_bytes().unwrap()).unwrap();
            let ideal_tick_zero=panel.scene.as_ref().unwrap().imu.as_ref().unwrap().csv().to_owned();
            panel.configure_imu_noise(Some(noise.clone())).unwrap();
            assert_eq!(panel.scene.as_ref().unwrap().imu.as_ref().unwrap().csv(),ideal_tick_zero);
            let encoder_errors=EncoderErrorProfile{version:1,seed:23,sample_period_ticks:4,delay_ticks:3,bias_counts:-2,noise_half_width_counts:3};
            let encoder_profile=temp.join(format!("{stem}-encoder-profile.json"));
            std::fs::write(&encoder_profile,encoder_errors.canonical_bytes().unwrap()).unwrap();
            panel.configure_encoder_errors(Some(encoder_errors.clone())).unwrap();
            assert!(panel.scene.as_ref().unwrap().encoders.as_ref().unwrap().measured.as_ref().unwrap().latest.is_empty());
            panel.start_timeline(Instant::now());
            assert!(panel.timeline_active);
            assert_eq!(panel.scene.as_ref().unwrap().profile, profile);
            for _ in 0..243 {
                panel.step();
            }
            panel.pause();
            assert!(panel.timeline_active);
            assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 243);
            assert!(!panel.position_draft_changed());
            for _ in 243..360 {
                panel.step();
            }
            assert!(!panel.timeline_active);
            assert!(panel.last.is_none());
            assert!(panel.error.is_none());
            let scene = panel.scene.as_ref().unwrap();
            let csv = scene.trace.csv.clone();
            assert_eq!(scene.trace.samples, 361);
            let imu = scene.imu.as_ref().unwrap();
            let enc = scene.encoders.as_ref().unwrap();
            assert_eq!((imu.samples, enc.samples), (361, 361));
            assert!(imu.error.is_none() && enc.error.is_none());
            let imu_csv = imu.csv().to_owned();
            let enc_csv = enc.csv().to_owned();
            let measured=imu.measured.as_ref().unwrap();
            assert_eq!(measured.samples,361);
            assert!(measured.error.is_none());
            let measured_csv=measured.csv.clone();
            let read_rows=|data:&str|->Vec<Vec<String>> {data.lines().map(|r|r.split(',').map(str::to_owned).collect()).collect()};
            let ideal_rows=read_rows(&imu_csv);
            let measured_rows=read_rows(&measured_csv);
            assert_eq!(ideal_rows.len(),measured_rows.len());
            let ic=|key:&str|ideal_rows[0].iter().position(|x|x==key).unwrap();
            let mc=|key:&str|measured_rows[0].iter().position(|x|x==key).unwrap();
            let hash=format!("{:x}",Sha256::digest(noise.canonical_bytes().unwrap()));
            for (tick,(a,b)) in ideal_rows.iter().skip(1).zip(measured_rows.iter().skip(1)).enumerate() {
                assert_eq!(b.len(),measured_rows[0].len());
                assert_eq!(b[mc("imu_profile_sha256")],hash);
                for key in ["tick","time_s","source_sha256","body_uuid","effective_solver_settings_sha256","simulation_sample_sha256"] {
                    assert_eq!(a[ic(key)],b[mc(key)]);
                }
                for (axis,key) in ["specific_force_sensor_x_m_s2","specific_force_sensor_y_m_s2","specific_force_sensor_z_m_s2","gyro_sensor_x_rad_s","gyro_sensor_y_rad_s","gyro_sensor_z_rad_s"].iter().enumerate() {
                    let v=&a[ic(key)];
                    let actual=&b[mc(&format!("measured_{key}"))];
                    if v.is_empty(){assert!(actual.is_empty());}
                    else {
                        // Ideal CSV has 9 decimals, live measurement uses the
                        // unrounded solver sample; allow only serialization error.
                        let expected=noise.perturb_axis(v.parse().unwrap(),tick,axis);
                        assert!((actual.parse::<f64>().unwrap()-expected).abs()<1e-9);
                    }
                }
            }
            assert!(TrainingDataset::build_articulated(&csv,&measured_csv,&enc_csv,enc.mounts().len(),
                ArticulatedContract{input:&scene.inputs,floor:scene.floor,friction:scene.friction,profile,timeline:&timeline}).is_err());
            let measured_out=temp.join(format!("{stem}-measured"));
            let measured_repeat=temp.join(format!("{stem}-measured-repeat"));
            for out in [&measured_out,&measured_repeat] {
                assert_eq!(export_articulated_imu_measurements(&project,&settings_path,&timeline_path,&sensor_path,&noise_path,out).unwrap(),361);
                assert_eq!(std::fs::read_to_string(out.join("run.csv")).unwrap(),csv);
                assert_eq!(std::fs::read_to_string(out.join("imu.csv")).unwrap(),imu_csv);
                assert_eq!(std::fs::read_to_string(out.join("encoders.csv")).unwrap(),enc_csv);
                assert_eq!(std::fs::read_to_string(out.join("imu-measured.csv")).unwrap(),measured_csv);
                assert_eq!(std::fs::read(out.join("imu-profile.json")).unwrap(),noise.canonical_bytes().unwrap());
            }
            assert!(export_articulated_imu_measurements(&project,&settings_path,&timeline_path,&sensor_path,&noise_path,&measured_out).is_err());
            let bad=temp.join("invalid-measurement-profile.json");
            let mut invalid=noise.clone();
            invalid.accel_uniform_half_width_m_s2[0]=-1.;
            std::fs::write(&bad,serde_json::to_vec(&invalid).unwrap()).unwrap();
            let refused=temp.join("refused-measured");
            assert!(export_articulated_imu_measurements(&project,&settings_path,&timeline_path,&sensor_path,&bad,&refused).is_err());
            assert!(!refused.exists());
            println!("LIVE_IMU_MEASUREMENT {} {} synchronized samples",stem,measured.samples);
            let measured_enc=enc.measured.as_ref().unwrap();
            assert_eq!(measured_enc.samples,361);
            assert!(measured_enc.error.is_none());
            let measured_enc_csv=measured_enc.csv.clone();
            let ideal_enc_rows=read_rows(&enc_csv);
            let measured_enc_rows=read_rows(&measured_enc_csv);
            assert_eq!(measured_enc_rows.len(),723);
            let ienc=|key:&str|ideal_enc_rows[0].iter().position(|x|x==key).unwrap();
            let menc=|key:&str|measured_enc_rows[0].iter().position(|x|x==key).unwrap();
            let digest=format!("{:x}",Sha256::digest(encoder_errors.canonical_bytes().unwrap()));
            for (index,row) in measured_enc_rows.iter().skip(1).enumerate(){
                let tick=index/2;
                let channel=index%2;
                assert_eq!(row.len(),measured_enc_rows[0].len());
                assert_eq!(row[menc("encoder_profile_sha256")],digest);
                assert_eq!(row[menc("tick")],tick.to_string());
                let current=&ideal_enc_rows[index+1];
                for key in ["source_sha256","joint_index","effective_solver_settings_sha256","simulation_sample_sha256"] {
                    assert_eq!(row[menc(key)],current[ienc(key)]);
                }
                if tick<3{
                    assert_eq!(row[menc("measurement_status")],"unavailable");
                    for key in ["acquisition_tick","acquisition_time_s","age_ticks","measured_count","measured_position","acquisition_sample_sha256"]{assert!(row[menc(key)].is_empty());}
                }else{
                    let captured=(tick-3)/4*4;
                    assert_eq!(row[menc("acquisition_tick")],captured.to_string());
                    assert_eq!(row[menc("age_ticks")],(tick-captured).to_string());
                    assert_eq!(row[menc("measurement_status")],if (tick-3)%4==0{"fresh"}else{"held"});
                    let source=&ideal_enc_rows[1+captured*2+channel];
                    assert_eq!(row[menc("acquisition_sample_sha256")],source[ienc("simulation_sample_sha256")]);
                    let joint=source[ienc("joint_index")].parse::<usize>().unwrap()-1;
                    let count=source[ienc("count")].parse::<i64>().unwrap()+encoder_errors.error(captured as u32,joint);
                    assert_eq!(row[menc("measured_count")].parse::<i64>().unwrap(),count);
                    let step=source[ienc("metres_per_count")].parse::<f64>().unwrap();
                    assert!((row[menc("measured_position")].parse::<f64>().unwrap()-count as f64*step).abs()<1e-10);
                }
            }
            assert!(TrainingDataset::build_articulated(&csv,&imu_csv,&measured_enc_csv,enc.mounts().len(),
                ArticulatedContract{input:&scene.inputs,floor:scene.floor,friction:scene.friction,profile,timeline:&timeline}).is_err());
            let encoder_out=temp.join(format!("{stem}-encoder-measured"));
            let encoder_repeat=temp.join(format!("{stem}-encoder-measured-repeat"));
            for out in [&encoder_out,&encoder_repeat] {
                assert_eq!(export_articulated_encoder_measurements(&project,&settings_path,&timeline_path,&sensor_path,&encoder_profile,out).unwrap(),361);
                assert_eq!(std::fs::read_to_string(out.join("run.csv")).unwrap(),csv);
                assert_eq!(std::fs::read_to_string(out.join("imu.csv")).unwrap(),imu_csv);
                assert_eq!(std::fs::read_to_string(out.join("encoders.csv")).unwrap(),enc_csv);
                assert_eq!(std::fs::read_to_string(out.join("encoders-measured.csv")).unwrap(),measured_enc_csv);
                assert_eq!(std::fs::read(out.join("encoder-profile.json")).unwrap(),encoder_errors.canonical_bytes().unwrap());
            }
            assert!(export_articulated_encoder_measurements(&project,&settings_path,&timeline_path,&sensor_path,&encoder_profile,&encoder_out).is_err());
            let bad_encoder=temp.join("invalid-encoder-profile.json");
            let invalid=EncoderErrorProfile{sample_period_ticks:0,..encoder_errors.clone()};
            std::fs::write(&bad_encoder,serde_json::to_vec(&invalid).unwrap()).unwrap();
            let refused=temp.join("refused-encoder-measurement");
            assert!(export_articulated_encoder_measurements(&project,&settings_path,&timeline_path,&sensor_path,&bad_encoder,&refused).is_err());
            assert!(!refused.exists());
            let age_data=panel.measured_training_dataset().unwrap();
            let ideal_data=panel.training_dataset().unwrap();
            assert_eq!(age_data.transitions,359);
            assert_eq!(age_data.available_rows,357);
            let age_rows=read_rows(age_data.csv());
            let old_rows=read_rows(ideal_data.csv());
            let ac=|key:&str|age_rows[0].iter().position(|x|x==key).unwrap();
            let oc=|key:&str|old_rows[0].iter().position(|x|x==key).unwrap();
            assert_eq!(age_rows.len(),360);
            assert!(!age_rows[0].iter().any(|x|x.starts_with("obs_encoder_")||x.starts_with("obs_imu_")||x.starts_with("next_obs_")));
            for t in 1..=359{
                let row=&age_rows[t];
                let old=&old_rows[t];
                assert_eq!(row[ac("schema_version")],"3");
                assert_eq!(row[ac("tick")],t.to_string());
                assert_eq!(row[ac("label_tick")],(t+1).to_string());
                assert_eq!(row[ac("label_sample_sha256")],old[oc("meta_next_sample_sha256")]);
                for (j,mount) in enc.mounts().iter().enumerate(){
                    let tag=format!("obs_measured_encoder_{:02}",mount.joint_index+1);
                    let mr=&measured_enc_rows[1+t*2+j];
                    let col=|suffix:&str|ac(&format!("{tag}_{suffix}"));
                    assert_eq!(row[col("status")],mr[menc("measurement_status")]);
                    assert_eq!(row[col("acquisition_tick")],mr[menc("acquisition_tick")]);
                    assert_eq!(row[col("age_ticks")],mr[menc("age_ticks")]);
                    if t<3{assert_eq!(row[col("available")],"0");assert!(row[col("position")].is_empty());}
                    else{
                        assert_eq!(row[col("available")],"1");
                        assert_eq!(row[col("count")],mr[menc("measured_count")]);
                        assert_eq!(row[col("position")].parse::<f64>().unwrap(),mr[menc("measured_position")].parse::<f64>().unwrap());
                        if t<7{assert_eq!(row[col("velocity_valid")],"0");assert!(row[col("velocity_si")].is_empty());}
                        else{
                            assert_eq!(row[col("velocity_valid")],"1");
                            let current=row[col("acquisition_tick")].parse::<usize>().unwrap();
                            let prior=row[col("previous_acquisition_tick")].parse::<usize>().unwrap();
                            assert_eq!(current-prior,4);
                            let v=(row[col("position")].parse::<f64>().unwrap()-row[col("previous_position")].parse::<f64>().unwrap())*240./4.;
                            assert!((row[col("velocity_si")].parse::<f64>().unwrap()-v).abs()<1e-12);
                        }
                    }
                    assert_eq!(row[ac(&format!("label_ideal_encoder_{:02}_position",mount.joint_index+1))],old[oc(&format!("next_obs_encoder_{:02}_position",mount.joint_index+1))]);
                }
            }
            let combined=temp.join(format!("{stem}-combined"));
            let combined_repeat=temp.join(format!("{stem}-combined-repeat"));
            for out in [&combined,&combined_repeat]{
                assert_eq!(export_articulated_measured_episode(&project,&settings_path,&timeline_path,&sensor_path,&noise_path,&encoder_profile,out).unwrap(),359);
                for (name,expected) in [("run.csv",csv.as_str()),("imu.csv",imu_csv.as_str()),("encoders.csv",enc_csv.as_str()),
                    ("imu-measured.csv",measured_csv.as_str()),("encoders-measured.csv",measured_enc_csv.as_str()),
                    ("ideal-transitions.csv",ideal_data.csv()),("measured-transitions.csv",age_data.csv())]{
                    assert_eq!(std::fs::read_to_string(out.join(name)).unwrap(),expected);
                }
            }
            assert!(export_articulated_measured_episode(&project,&settings_path,&timeline_path,&sensor_path,&noise_path,&encoder_profile,&combined).is_err());
            let mutate=|trace:&str,name:&str,value:&str,row:usize|{
                let mut lines=trace.lines();let head=lines.next().unwrap();
                let col=head.split(',').position(|x|x==name).unwrap();
                let mut out=format!("{head}\n");
                for (i,line) in lines.enumerate(){let mut fields=line.split(',').collect::<Vec<_>>();if i==row{fields[col]=value;}out.push_str(&fields.join(","));out.push('\n');}
                out
            };
            let build=|mi:&str,me:&str|crate::measured_dataset::build(&csv,&imu_csv,&enc_csv,mi,me,enc.mounts(),&noise,&encoder_errors,
                ArticulatedContract{input:&scene.inputs,floor:scene.floor,friction:scene.friction,profile,timeline:&timeline});
            for (field,value) in [("acquisition_tick","99"),("measured_count","999999"),("age_ticks","999"),("measurement_status","fresh"),("acquisition_sample_sha256","bad")] {
                assert!(build(&measured_csv,&mutate(&measured_enc_csv,field,value,8)).is_err());
            }
            assert!(build(&mutate(&measured_csv,"measured_gyro_sensor_x_rad_s","99",4),&measured_enc_csv).is_err());
            println!("AGE_AWARE_DATASET {} {} transitions {} available",stem,age_data.transitions,age_data.available_rows);
            println!("MEASURED_ENCODERS {} {} ticks {} channel rows",stem,measured_enc.samples,measured_enc_rows.len()-1);
            let sensor_output = temp.join(format!("{stem}-recording"));
            let sensor_repeat = temp.join(format!("{stem}-recording-repeat"));
            for output in [&sensor_output, &sensor_repeat] {
                assert_eq!(
                    export_articulated_sensor_replay(
                        &project,
                        &settings_path,
                        &timeline_path,
                        &sensor_path,
                        output
                    )
                    .unwrap(),
                    361
                );
                assert_eq!(
                    std::fs::read_to_string(output.join("run.csv")).unwrap(),
                    csv
                );
                assert_eq!(
                    std::fs::read_to_string(output.join("imu.csv")).unwrap(),
                    imu_csv
                );
                assert_eq!(
                    std::fs::read_to_string(output.join("encoders.csv")).unwrap(),
                    enc_csv
                );
            }
            assert!(
                export_articulated_sensor_replay(
                    &project,
                    &settings_path,
                    &timeline_path,
                    &sensor_path,
                    &sensor_output
                )
                .is_err()
            );
            assert_eq!(
                export_articulated_timeline(&project, &settings_path, &timeline_path, &output_path)
                    .unwrap(),
                361
            );
            assert_eq!(
                export_articulated_timeline(&project, &settings_path, &timeline_path, &second_path)
                    .unwrap(),
                361
            );
            assert_eq!(std::fs::read_to_string(&output_path).unwrap(), csv);
            assert_eq!(std::fs::read_to_string(&second_path).unwrap(), csv);
            assert!(
                export_articulated_timeline(&project, &settings_path, &timeline_path, &output_path)
                    .is_err()
            );
            let rows: Vec<Vec<&str>> = csv.lines().map(|l| l.split(',').collect()).collect();
            let col = |name: &str| rows[0].iter().position(|v| *v == name).unwrap();
            let target = col("articulated_joint_02_target_si");
            let measured = col("joint_02_m");
            let settings_sha = col("replay_settings_sha256");
            let timeline_sha = col("replay_timeline_sha256");
            let applied = col("timeline_sample_applied");
            let effort = col("position_joint_02_last_impulse_abs_ns");
            let actual_effort = col("motor_effort_measurement");
            let sample_hash = col("simulation_sample_sha256");
            let effective_settings = col("effective_solver_settings_sha256");
            let imu_rows: Vec<Vec<&str>> =
                imu_csv.lines().map(|r| r.split(',').collect()).collect();
            let enc_rows: Vec<Vec<&str>> =
                enc_csv.lines().map(|r| r.split(',').collect()).collect();
            let ic = |name| imu_rows[0].iter().position(|v| *v == name).unwrap();
            let ec = |name| enc_rows[0].iter().position(|v| *v == name).unwrap();
            assert_eq!(imu_rows.len(), 362);
            assert_eq!(enc_rows.len(), 723);
            let az = ic("specific_force_sensor_z_m_s2");
            assert!(imu_rows[1][az].is_empty());
            // Rapier's first step has a startup transient (the measured
            // velocity increment is three quarters of g*dt in this fixture).
            // Do not hide it or force an artificial zero IMU reading.
            let first_vz = rows[2][col("body_03_com_vz_m_s")].parse::<f64>().unwrap();
            let first_az = imu_rows[2][az].parse::<f64>().unwrap();
            assert!((first_az - (first_vz / STEP_S + 9.81)).abs() < 1e-6);
            for tick in 2..=10 {
                assert!(imu_rows[tick + 1][az].parse::<f64>().unwrap().abs() < 0.1);
            }
            if profile.floor() {
                let settled = imu_rows[241][az].parse::<f64>().unwrap();
                assert!((settled - 9.81).abs() < 0.2, "supported imu: {settled}");
            }
            digests.push((
                rows[1][settings_sha].to_owned(),
                rows[1][timeline_sha].to_owned(),
            ));
            for tick in 0..=360 {
                let row = &rows[tick as usize + 1];
                assert_eq!(row.len(), rows[0].len());
                assert_eq!(row[0].parse::<u32>().unwrap(), tick);
                let expected = timeline.sample_at(&input, tick).unwrap()[1].unwrap().target;
                assert!((row[target].parse::<f64>().unwrap() - expected).abs() < 1e-11);
                assert_eq!(row[applied], "true");
                assert_eq!(row[settings_sha], rows[1][settings_sha]);
                assert_eq!(row[timeline_sha], rows[1][timeline_sha]);
                assert_eq!(row[actual_effort], "unavailable");
                assert!(row[effort].is_empty());
                assert_eq!(row[settings_sha], row[effective_settings]);
                let imu_row = &imu_rows[tick as usize + 1];
                assert_eq!(imu_row.len(), imu_rows[0].len());
                assert_eq!(imu_row[0], row[0]);
                assert_eq!(imu_row[1], row[1]);
                assert_eq!(imu_row[ic("simulation_sample_sha256")], row[sample_hash]);
                assert_eq!(
                    imu_row[ic("effective_solver_settings_sha256")],
                    row[effective_settings]
                );
                for j in 0..2 {
                    let enc_row = &enc_rows[2 * tick as usize + 1 + j];
                    assert_eq!(enc_row.len(), enc_rows[0].len());
                    assert_eq!(enc_row[0], row[0]);
                    assert_eq!(enc_row[1], row[1]);
                    assert_eq!(enc_row[ec("simulation_sample_sha256")], row[sample_hash]);
                    assert_eq!(
                        enc_row[ec("effective_solver_settings_sha256")],
                        row[effective_settings]
                    );
                    let actual = row[col(&format!("joint_{:02}_m", j + 1))]
                        .parse::<f64>()
                        .unwrap();
                    let observed = enc_row[ec("position")].parse::<f64>().unwrap();
                    assert!((actual - observed).abs() <= 0.000050001);
                }
                if tick > 0 {
                    assert_ne!(row[sample_hash], rows[tick as usize][sample_hash]);
                }
            }
            assert_ne!(rows[242][target], rows[243][target]);
            assert!((rows[301][measured].parse::<f64>().unwrap() - 0.4).abs() > 0.001);
            // Train on *post-step* observations and the actual command
            // for the next integration interval, not the present one.
            let dataset = panel.training_dataset().unwrap();
            assert_eq!(dataset.transitions, 359);
            let training_path = temp.join(format!("{stem}-training-v2.csv"));
            assert_eq!(
                export_articulated_training_episode(
                    &project,
                    &settings_path,
                    &timeline_path,
                    &sensor_path,
                    &training_path
                )
                .unwrap(),
                359
            );
            assert_eq!(
                std::fs::read_to_string(&training_path).unwrap(),
                dataset.csv()
            );
            assert!(
                export_articulated_training_episode(
                    &project,
                    &settings_path,
                    &timeline_path,
                    &sensor_path,
                    &training_path
                )
                .is_err()
            );
            let training: Vec<Vec<&str>> = dataset
                .csv()
                .lines()
                .map(|l| l.split(',').collect())
                .collect();
            let tc = |name: &str| training[0].iter().position(|v| *v == name).unwrap();
            let action = tc("action_articulated_joint_02_target_si");
            assert!(
                !training[0]
                    .iter()
                    .any(|v| v.contains("last_impulse") || v.contains("action_position_joint_"))
            );
            for tick in 1..360 {
                let row = &training[tick];
                assert_eq!(row[tc("schema_version")], "2");
                assert_eq!(row[tc("meta_action_joint_02_position_unit")], "m");
                assert_eq!(row[tc("tick")].parse::<usize>().unwrap(), tick);
                assert_eq!(row[tc("next_tick")].parse::<usize>().unwrap(), tick + 1);
                assert_eq!(row[action], rows[tick + 2][target]);
                assert_eq!(
                    row[tc("meta_observation_sample_sha256")],
                    rows[tick + 1][sample_hash]
                );
                assert_eq!(
                    row[tc("meta_next_sample_sha256")],
                    rows[tick + 2][sample_hash]
                );
            }
            // Tick 240 crosses from hold to ramp; using row t rather
            // than t+1 would silently choose the wrong action here.
            assert_ne!(training[240][action], rows[241][target]);
            let contract = || ArticulatedContract {
                input: &input,
                floor: profile.floor(),
                friction: settings.friction,
                profile,
                timeline: &timeline,
            };
            assert!(TrainingDataset::build(&csv, &imu_csv, &enc_csv, 2, false).is_err());
            if let Some(wrong_imu) = &previous_imu {
                assert!(
                    TrainingDataset::build_articulated(&csv, wrong_imu, &enc_csv, 2, contract())
                        .is_err()
                );
            }
            previous_imu = Some(imu_csv.clone());
            if profile.floor() {
                // Same CAD, solver, duration and mounts, but a different
                // command history must not be accepted as this episode.
                let mut alternative =
                    PositionTimeline::new(&input, &timeline.sample_at(&input, 0).unwrap()).unwrap();
                for tick in [240, 300, 360] {
                    let mut commands = timeline.sample_at(&input, tick).unwrap();
                    if tick == 300 {
                        commands[1].as_mut().unwrap().target = 0.35;
                    }
                    alternative.append(&input, tick, &commands).unwrap();
                }
                let alternative_path = temp.join("different-history-timeline.json");
                alternative.save_new(&input, &alternative_path).unwrap();
                let alternate_recording = temp.join("different-history-recording");
                export_articulated_sensor_replay(
                    &project,
                    &settings_path,
                    &alternative_path,
                    &sensor_path,
                    &alternate_recording,
                )
                .unwrap();
                let alternative_enc =
                    std::fs::read_to_string(alternate_recording.join("encoders.csv")).unwrap();
                assert!(
                    TrainingDataset::build_articulated(
                        &csv,
                        &imu_csv,
                        &alternative_enc,
                        2,
                        contract()
                    )
                    .is_err()
                );
            }
            let truncate =
                |text: &str, n: usize| text.lines().take(n).collect::<Vec<_>>().join("\n");
            assert!(
                TrainingDataset::build_articulated(
                    &truncate(&csv, 361),
                    &truncate(&imu_csv, 361),
                    &truncate(&enc_csv, 721),
                    2,
                    contract()
                )
                .is_err()
            );
            let edit = |text: &str, index: usize, column: usize, value: &str| {
                let mut owned: Vec<String> = text.lines().map(str::to_owned).collect();
                let mut row: Vec<&str> = owned[index].split(',').collect();
                row[column] = value;
                owned[index] = row.join(",");
                owned.join("\n")
            };
            let changed = edit(&csv, 242, target, "0.123456789000");
            assert!(
                TrainingDataset::build_articulated(&changed, &imu_csv, &enc_csv, 2, contract())
                    .err()
                    .unwrap()
                    .contains("hash mismatch")
            );
            let wrong_hash = edit(
                &imu_csv,
                242,
                ic("simulation_sample_sha256"),
                &"0".repeat(64),
            );
            assert!(
                TrainingDataset::build_articulated(&csv, &wrong_hash, &enc_csv, 2, contract())
                    .is_err()
            );
            let fake_initial = edit(&imu_csv, 1, az, "0.000000000");
            assert!(
                TrainingDataset::build_articulated(&csv, &fake_initial, &enc_csv, 2, contract())
                    .is_err()
            );
            let wrong_count = edit(&enc_csv, 242, ec("count"), "99999");
            assert!(
                TrainingDataset::build_articulated(&csv, &imu_csv, &wrong_count, 2, contract())
                    .is_err()
            );
            // Beyond the planned timeline, held targets are still real motor
            // commands, but must not be labelled as applied recipe samples.
            panel.step();
            assert_eq!(
                panel
                    .scene
                    .as_ref()
                    .unwrap()
                    .trace
                    .csv
                    .lines()
                    .last()
                    .unwrap()
                    .split(',')
                    .nth(applied),
                Some("false")
            );
            assert!(panel.training_dataset().is_err());
            // Legacy and passive settings cannot silently select a motor.
            let passive = temp.join(format!("{stem}-passive.json"));
            let passive_profile = if profile.floor() {
                SolverProfile::ArticulatedFloor
            } else {
                SolverProfile::ArticulatedPassive
            };
            SolverSettings::from_snapshot(
                &input,
                profile.floor(),
                settings.friction,
                passive_profile,
            )
            .unwrap()
            .save_new(&passive)
            .unwrap();
            let rejected = temp.join(format!("{stem}-rejected.csv"));
            assert!(
                export_articulated_timeline(&project, &passive, &timeline_path, &rejected).is_err()
            );
            assert!(!rejected.exists());
            assert!(
                export_articulated_timeline(
                    &project,
                    &folder.join("settings.json"),
                    &timeline_path,
                    &rejected
                )
                .is_err()
            );
            assert!(!rejected.exists());
        }
        assert_ne!(digests[0].0, digests[1].0);
        assert_eq!(digests[0].1, digests[1].1);
        std::fs::remove_dir_all(temp).unwrap();
    }

    #[test]
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_profiles_switch_drive_export_and_reset() {
        let folder = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE")
                .expect("Set fixture directory"),
        );
        let path = folder.join("assembly.json");
        let (doc, _) = mecha_project::load_project_with_fingerprint(&path).unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let source = (session.document().project_id, session.revision());
        let input = read_saved(&path, Some(session.document()), 1.).unwrap();
        let settings = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = settings.apply_to(&input).unwrap();
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        panel
            .install_scene(
                input.clone(),
                Some(source),
                settings.floor,
                settings.friction,
            )
            .unwrap();
        panel.step();
        let old_frame = panel.scene.as_ref().unwrap().world.frame();
        let old_csv = panel.scene.as_ref().unwrap().trace.csv.clone();
        panel.request_solver_profile(source, Some(&path), SolverProfile::ArticulatedFloorMotors);
        assert!(panel.pending_build.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), old_frame);
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, old_csv);
        wait_for_worker(&mut panel, source, &path);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.profile, SolverProfile::ArticulatedFloorMotors);
        assert!(scene.floor && panel.error.is_none());
        assert_eq!(scene.world.ticks(), 0);
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |root| {
            panel.draw(root.ctx(), &session, Some(&path))
        });
        output.textures_delta.clear();
        for _ in 0..240 {
            panel.step();
        }
        assert!(panel.error.is_none());
        panel.position_draft[1] = Some(PositionDrive {
            target: 0.4,
            stiffness: 100.,
            damping: 0.01,
            max_effort: 1.5,
        });
        assert!(panel.position_draft_changed());
        panel.apply_position_draft();
        assert!(!panel.position_draft_changed());
        for _ in 0..60 {
            panel.step();
        }
        let scene = panel.scene.as_ref().unwrap();
        assert!(panel.error.is_none());
        assert!((scene.world.frame().joint_coordinate[1] - 0.081487956).abs() < 0.0001);
        let frame = scene.world.frame();
        assert!(frame.position_drives.iter().all(Option::is_none));
        assert!(scene.world.articulated_floor_observations().unwrap()[1].active_pair);
        let csv = scene.trace.csv.clone();
        let mut lines = csv.lines();
        let header = lines.next().unwrap().split(',').collect::<Vec<_>>();
        let row = lines.last().unwrap().split(',').collect::<Vec<_>>();
        assert_eq!(row.len(), header.len());
        let col = |key| header.iter().position(|v| *v == key).unwrap();
        assert_eq!(
            row[col("articulated_solver_profile")],
            SolverProfile::ArticulatedFloorMotors.engine()
        );
        assert_eq!(row[col("motor_effort_measurement")], "unavailable");
        assert_eq!(row[col("articulated_joint_02_target_si")], "0.400000000000");
        assert!(row[col("position_joint_02_last_impulse_abs_ns")].is_empty());
        assert!(
            row[col("floor_body_03_normal_impulse_n_s")]
                .parse::<f64>()
                .unwrap()
                > 0.
        );
        assert!(panel.training_dataset().is_err());
        assert!(
            TrainingDataset::build(&csv, "", "", 1, false)
                .err()
                .unwrap()
                .contains("Articulated")
        );
        let out = std::env::temp_dir().join(format!("mecha-articulated-{}.csv", Uuid::new_v4()));
        scene.trace.save(&out).unwrap();
        assert_eq!(std::fs::read_to_string(&out).unwrap(), csv);
        assert!(panel.save_settings_to_path(&out, source).is_err());
        std::fs::remove_file(out).unwrap();
        // Save actual applied assumptions, not draft mass or friction changes.
        let settings_path =
            std::env::temp_dir().join(format!("mecha-art-settings-{}.json", Uuid::new_v4()));
        panel.pending_masses[2] = Some(0.4);
        panel.friction = 1.2;
        panel.save_settings_to_path(&settings_path, source).unwrap();
        let saved = SolverSettings::load(&settings_path).unwrap();
        assert_eq!(saved.profile(), SolverProfile::ArticulatedFloorMotors);
        assert_eq!(saved.assumptions().friction, settings.friction);
        assert_eq!(
            saved.apply_to(&input).unwrap().bodies[2].input.mass_kg,
            input.bodies[2].input.mass_kg
        );
        panel.discard_mass_draft();
        panel.friction = settings.friction;
        // Reject a mismatched CAD fingerprint without replacing the live run.
        let invalid_path = settings_path.with_extension("invalid.json");
        let mut invalid: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&settings_path).unwrap()).unwrap();
        invalid["assumptions"]["source_sha256"] = serde_json::json!("0".repeat(64));
        std::fs::write(&invalid_path, serde_json::to_vec(&invalid).unwrap()).unwrap();
        panel.request_settings_load(invalid_path.clone(), &session, Some(&path));
        wait_for_worker(&mut panel, source, &path);
        assert!(panel.error.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, csv);
        // Switch away, then reload from disk; starting recipe has no live commands.
        panel.request_solver_profile(source, Some(&path), SolverProfile::Legacy);
        wait_for_worker(&mut panel, source, &path);
        panel.request_settings_load(settings_path.clone(), &session, Some(&path));
        wait_for_worker(&mut panel, source, &path);
        assert_eq!(
            panel.scene.as_ref().unwrap().profile,
            SolverProfile::ArticulatedFloorMotors
        );
        assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 0);
        assert!(panel.position_draft.iter().all(Option::is_none));
        for _ in 0..240 {
            panel.step();
        }
        panel.position_draft[1] = Some(PositionDrive {
            target: 0.4,
            stiffness: 100.,
            damping: 0.01,
            max_effort: 1.5,
        });
        panel.apply_position_draft();
        for _ in 0..60 {
            panel.step();
        }
        assert!(panel.error.is_none());
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, csv);
        std::fs::remove_file(settings_path).unwrap();
        std::fs::remove_file(invalid_path).unwrap();
        // Reset keeps the chosen solver, exact settings and fresh disarmed state.
        panel.reset_scene(&session, Some(&path));
        assert_eq!(
            panel.scene.as_ref().unwrap().profile,
            SolverProfile::ArticulatedFloorMotors
        );
        assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 0);
        assert!(panel.position_draft.iter().all(Option::is_none));
        for _ in 0..240 {
            panel.step();
        }
        panel.position_draft[1] = Some(PositionDrive {
            target: 0.4,
            stiffness: 100.,
            damping: 0.01,
            max_effort: 1.5,
        });
        panel.apply_position_draft();
        for _ in 0..60 {
            panel.step();
        }
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, csv);
        for profile in [
            SolverProfile::ArticulatedPassive,
            SolverProfile::ArticulatedMotors,
            SolverProfile::ArticulatedFloor,
            SolverProfile::Legacy,
        ] {
            panel.request_solver_profile(source, Some(&path), profile);
            wait_for_worker(&mut panel, source, &path);
            let scene = panel.scene.as_ref().unwrap();
            assert_eq!(scene.profile, profile);
            assert_eq!(scene.world.ticks(), 0);
            assert!(panel.error.is_none());
            if !profile.is_legacy() {
                assert_eq!(scene.floor, profile.floor());
                assert!(panel.position_draft.iter().all(Option::is_none));
            }
            let profile_path =
                std::env::temp_dir().join(format!("mecha-profile-{}.json", Uuid::new_v4()));
            panel.save_settings_to_path(&profile_path, source).unwrap();
            panel.request_settings_load(profile_path.clone(), &session, Some(&path));
            wait_for_worker(&mut panel, source, &path);
            assert_eq!(panel.scene.as_ref().unwrap().profile, profile);
            assert!(panel.error.is_none());
            assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 0);
            if !profile.motors() {
                panel.restore_imu(ImuMount::from_euler_degrees(2, [0.;3], [0.;3]).unwrap());
                panel.restore_encoders(vec![EncoderMount { joint_index: 0, resolution: Resolution::Linear { metres_per_count: 0.0001 } }]);
                for _ in 0..10 { panel.step(); }
                let scene = panel.scene.as_ref().unwrap();
                assert!(scene.imu.as_ref().unwrap().error.is_none());
                assert!(scene.encoders.as_ref().unwrap().error.is_none());
                assert_eq!(scene.imu.as_ref().unwrap().samples, 11);
                assert_eq!(scene.encoders.as_ref().unwrap().samples, 11);
            }
            std::fs::remove_file(profile_path).unwrap();
            let mut output = ctx.run_ui(egui::RawInput::default(), |root| {
                panel.draw(root.ctx(), &session, Some(&path))
            });
            output.textures_delta.clear();
        }
    }

    #[test]
    fn desktop_articulated_invalid_tree_preserves_original_run() {
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Rejected solver"))
                .unwrap();
        let source = (session.document().project_id, session.revision());
        let path = PathBuf::from("synthetic-four-bar.json");
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        let mut input = four_bar_demo();
        input.saved_sha256 = Some("a".repeat(64));
        panel
            .install_scene(input, Some(source), false, 0.4)
            .unwrap();
        panel.step();
        let frame = panel.scene.as_ref().unwrap().world.frame();
        let csv = panel.scene.as_ref().unwrap().trace.csv.clone();
        panel.request_solver_profile(source, Some(&path), SolverProfile::ArticulatedMotors);
        wait_for_worker(&mut panel, source, &path);
        assert!(panel.error.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().profile, SolverProfile::Legacy);
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), frame);
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, csv);
    }

    #[test]
    fn background_build_keeps_ui_and_old_trace_until_current_result_is_ready() {
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Worker test")).unwrap();
        let source = (session.document().project_id, session.revision());
        let path = PathBuf::from("worker-test.json");
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        panel.step();
        let old = panel.scene.as_ref().unwrap().world.frame();
        let trace = panel.scene.as_ref().unwrap().trace.csv.clone();
        let (release, wait) = mpsc::channel::<()>();
        panel.start_build(source, path.clone(), false, move || {
            wait.recv().map_err(|e| e.to_string())?;
            BuiltScene::build(four_bar_demo(), false, 0.31)
        });
        // Render while the worker is intentionally blocked. Must not wait for
        // it or replace prior scene; a second launch must be ignored.
        panel.start_build(source, path.clone(), false, || {
            panic!("second worker launched")
        });
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |root| {
            panel.draw(root.ctx(), &session, Some(&path))
        });
        output.textures_delta.clear();
        assert!(panel.pending_build.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), old);
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, trace);
        release.send(()).unwrap();
        wait_for_worker(&mut panel, source, &path);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.source, Some(source));
        assert_eq!(scene.world.frame().ticks, 0);
        assert_eq!(scene.trace.samples, 1);
        assert_eq!(scene.friction, 0.31);
        assert!(!scene.floor);
        assert!(panel.error.is_none());
    }

    #[test]
    fn background_build_discards_stale_cancelled_closed_and_failed_results() {
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        panel.step();
        let old = panel.scene.as_ref().unwrap().world.frame();
        let trace = panel.scene.as_ref().unwrap().trace.csv.clone();
        let path = PathBuf::from("worker-test.json");
        let source = (Uuid::new_v4(), 1);
        for scenario in 0..4 {
            let (release, wait) = mpsc::channel::<()>();
            panel.open = true;
            panel.start_build(source, path.clone(), true, move || {
                wait.recv().map_err(|e| e.to_string())?;
                if scenario == 3 {
                    return Err("test build failed".into());
                }
                BuiltScene::build(four_bar_demo(), true, 0.6)
            });
            let observed = if scenario == 0 { (source.0, 2) } else { source };
            if scenario == 1 {
                panel.pending_build.as_mut().unwrap().cancelled = true;
            }
            if scenario == 2 {
                panel.open = false;
            }
            // Detect invalidation before worker finishes.
            panel.poll_build(observed, Some(&path));
            release.send(()).unwrap();
            wait_for_worker(&mut panel, observed, &path);
            assert_eq!(panel.scene.as_ref().unwrap().world.frame(), old);
            assert_eq!(panel.scene.as_ref().unwrap().trace.csv, trace);
            if scenario == 3 {
                assert_eq!(panel.error.as_deref(), Some("test build failed"));
            } else {
                assert!(panel.error.is_none());
            }
        }
        // Path change for the same UUID/revision also invalidates the result.
        panel.open = true;
        panel.start_build(source, path.clone(), false, || {
            BuiltScene::build(demo(), true, 0.6)
        });
        wait_for_worker(&mut panel, source, Path::new("other.json"));
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, trace);
    }

    #[test]
    fn collision_mode_switch_is_atomic_and_records_the_applied_mode() {
        let mut inputs = demo();
        inputs.saved_sha256 = Some("a".repeat(64));
        for (i, body) in inputs.bodies.iter_mut().enumerate() {
            body.id = Some(Uuid::from_u128(i as u128 + 1));
        }
        let source = (Uuid::new_v4(), 0);
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel
            .install_scene(inputs.clone(), Some(source), true, 0.27)
            .unwrap();
        panel.step();
        panel.switch_collision_mode(source, CollisionMode::ConvexHulls);
        assert!(panel.error.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame().ticks, 1);
        assert!(!panel.scene.as_ref().unwrap().inputs.convex_hulls);

        for body in &mut inputs.bodies {
            if let Some(bounds) = body.input.collider {
                body.hull_points = Some(
                    proxy_corners(
                        mecha_simulation::native_3d::Pose {
                            position_m: [0.0; 3],
                            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
                        },
                        bounds,
                    )
                    .map(|point| point.map(|x| x as f32))
                    .to_vec()
                    .into(),
                );
            }
        }
        panel
            .install_scene(inputs, Some(source), true, 0.27)
            .unwrap();
        panel.step();
        panel.friction = 1.0; // unapplied edit must not be included
        panel.switch_collision_mode(source, CollisionMode::ConvexHulls);
        let scene = panel.scene.as_ref().unwrap();
        assert!(panel.error.is_none(), "{:?}", panel.error);
        assert!(scene.inputs.convex_hulls);
        assert_eq!(scene.world.frame().ticks, 0);
        assert_eq!(scene.friction, 0.27);
        assert_eq!(panel.drive_joint, None);
        assert!(
            scene
                .trace
                .csv
                .lines()
                .last()
                .unwrap()
                .contains(",convex_hulls,")
        );
        let path = std::env::temp_dir().join(format!("mecha-hull-ui-{}.json", Uuid::new_v4()));
        panel.save_settings_to_path(&path, source).unwrap();
        assert!(
            AssemblySettings::load(&path)
                .unwrap()
                .apply_to(&scene.inputs)
                .unwrap()
                .convex_hulls
        );
        std::fs::remove_file(path).unwrap();
        panel.step();
        panel.switch_collision_mode(source, CollisionMode::FixedMeshes);
        assert!(panel.error.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame().ticks, 1);
        assert_eq!(
            panel.scene.as_ref().unwrap().inputs.collision_mode(),
            CollisionMode::ConvexHulls
        );
        panel.scene.as_mut().unwrap().inputs.bodies[0].mesh_faces = Some(
            vec![
                [0, 2, 1],
                [1, 2, 3],
                [4, 5, 6],
                [5, 7, 6],
                [0, 1, 4],
                [1, 5, 4],
                [2, 6, 3],
                [3, 6, 7],
                [0, 4, 2],
                [2, 4, 6],
                [1, 3, 5],
                [3, 7, 5],
            ]
            .into(),
        );
        panel.switch_collision_mode(source, CollisionMode::FixedMeshes);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.world.frame().ticks, 0);
        assert_eq!(scene.inputs.collision_mode(), CollisionMode::FixedMeshes);
        assert!(
            scene
                .trace
                .csv
                .lines()
                .last()
                .unwrap()
                .contains(",fixed_meshes_moving_hulls,")
        );
        panel.switch_collision_mode(source, CollisionMode::MovingCompounds);
        assert!(panel.error.is_some());
        assert_eq!(
            panel.scene.as_ref().unwrap().inputs.collision_mode(),
            CollisionMode::FixedMeshes
        );
        let bodies = &mut panel.scene.as_mut().unwrap().inputs.bodies;
        let faces = bodies[0].mesh_faces.clone();
        for body in bodies {
            body.mesh_faces = faces.clone();
        }
        panel.switch_collision_mode(source, CollisionMode::MovingCompounds);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(
            scene.inputs.collision_mode(),
            CollisionMode::MovingCompounds
        );
        assert!(
            scene
                .trace
                .csv
                .lines()
                .last()
                .unwrap()
                .contains(",fixed_meshes_moving_island_hulls,")
        );
        panel.switch_collision_mode(source, CollisionMode::ApproximateDecomposition);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(
            scene.inputs.collision_mode(),
            CollisionMode::ApproximateDecomposition
        );
        assert!(
            scene
                .trace
                .csv
                .lines()
                .last()
                .unwrap()
                .contains(",fixed_meshes_moving_vhacd32,")
        );
        panel.switch_collision_mode(source, CollisionMode::OrthogonalCells);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(
            scene.inputs.collision_mode(),
            CollisionMode::OrthogonalCells
        );
        assert!(
            scene
                .trace
                .csv
                .lines()
                .last()
                .unwrap()
                .contains(",fixed_meshes_moving_orthogonal_cells,")
        );
        panel.switch_collision_mode(source, CollisionMode::Boxes);
        assert!(!panel.scene.as_ref().unwrap().inputs.convex_hulls);
        assert!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .trace
                .csv
                .lines()
                .last()
                .unwrap()
                .contains(",box_proxies,")
        );
    }

    #[test]
    fn failed_cached_restart_keeps_prior_scene_and_trace() {
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Restart test")).unwrap();
        let mut model = demo();
        for body in &mut model.bodies {
            body.input.pose.position_m[2] -= 1.0;
        }
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.install_scene(model, None, false, 0.6).unwrap();
        panel.step();
        let before = panel.scene.as_ref().unwrap().world.frame();
        let trace = panel.scene.as_ref().unwrap().trace.csv.clone();
        panel.floor = true;
        panel.reset_scene(&session, None);
        assert!(panel.error.is_some());
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.world.frame(), before);
        assert_eq!(scene.trace.csv, trace);
        assert!(!scene.floor);
        panel.floor = false;
        panel.reset_scene(&session, None);
        assert!(panel.error.is_none());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame().ticks, 0);
        assert_eq!(panel.scene.as_ref().unwrap().trace.samples, 1);
    }

    #[test]
    fn wireframe_draws_local_mesh_at_live_solver_pose_with_optional_box_overlay() {
        use mecha_application::native_assembly::PreviewMesh;
        let mut inputs = demo();
        let local = [
            [0.001, 0.002, 0.003],
            [0.02, 0.005, 0.01],
            [0.008, 0.025, 0.001],
        ];
        // Deliberately asymmetric; cannot be reconstructed from a proxy box.
        inputs.bodies[3].preview = Some(PreviewMesh {
            triangles: vec![local].into(),
            source_triangles: 1,
        });
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.install_scene(inputs, None, true, 0.6).unwrap();
        let initial = panel.scene.as_ref().unwrap().world.frame();
        panel
            .scene
            .as_mut()
            .unwrap()
            .world
            .impulse(3, [0.05, 0.0, 0.0])
            .unwrap();
        for _ in 0..24 {
            panel.step();
        }
        let scene = panel.scene.as_ref().unwrap();
        let moved = scene.world.frame();
        assert_ne!(initial.bodies[3], moved.bodies[3]);

        // Observe the actual shapes submitted by the preview painter.
        let render = |frame: &Frame, overlay| {
            let ctx = egui::Context::default();
            let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(640.0, 480.0));
            let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
                paint(ui.painter(), rect, &scene.inputs, frame, 0.0, 1.0, overlay);
            });
            let paths: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Path(path) if path.closed && path.points.len() == 3 => {
                        Some(path.points.clone())
                    }
                    _ => None,
                })
                .collect();
            let box_edges = output
                .shapes
                .iter()
                .filter(|s| matches!(s.shape, egui::Shape::LineSegment { .. }))
                .count();
            let mesh = ctx.tessellate(output.shapes, output.pixels_per_point);
            output.textures_delta.clear();
            assert!(!mesh.is_empty());
            assert_eq!(paths.len(), 1);
            (paths[0].clone(), box_edges)
        };
        let (before, edges) = render(&initial, false);
        let (after, _) = render(&moved, false);
        let (with_boxes, overlay_edges) = render(&moved, true);
        assert_eq!(after, with_boxes);
        assert_eq!(overlay_edges, edges + 12);
        assert_ne!(before, after);
        // At yaw zero the projected x displacement must follow the live x
        // translation, with the same pixel/metre scale for every vertex.
        let shift = after[0].x - before[0].x;
        assert!(shift > 0.0);
        for i in 1..3 {
            assert!(((after[i].x - before[i].x) - shift).abs() < 0.01);
        }
    }

    #[test]
    fn telemetry_records_world_velocity_and_saved_body_ids() {
        let mut inputs = demo();
        inputs.saved_sha256 = Some("c".repeat(64));
        for (i, body) in inputs.bodies.iter_mut().enumerate() {
            body.id = Some(Uuid::from_u128(i as u128 + 1));
        }
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.install_scene(inputs, None, true, 0.6).unwrap();
        panel
            .scene
            .as_mut()
            .unwrap()
            .world
            .impulse(3, [0.05, 0.0, 0.0])
            .unwrap();
        panel.step();
        let scene = panel.scene.as_ref().unwrap();
        let frame = scene.world.frame();
        let mut rows = scene.trace.csv.lines();
        let header: Vec<_> = rows.next().unwrap().split(',').collect();
        let zero: Vec<_> = rows.next().unwrap().split(',').collect();
        let sample: Vec<_> = rows.next().unwrap().split(',').collect();
        let column = |name| header.iter().position(|&h| h == name).unwrap();
        assert_eq!(sample[column("source_sha256")], "c".repeat(64));
        assert_eq!(
            sample[column("body_04_uuid")],
            Uuid::from_u128(4).to_string()
        );
        let vx = column("body_04_com_vx_m_s");
        assert_eq!(zero[vx].parse::<f64>().unwrap(), 0.0);
        assert!((sample[vx].parse::<f64>().unwrap() - 0.125).abs() < 1e-9);
        assert!((frame.body_velocity[3].linear_com_m_s[0] - 0.125).abs() < 1e-9);
        assert_eq!(sample.len(), header.len());
    }

    #[test]
    fn settings_save_applied_not_draft_and_failed_load_preserves_world() {
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Settings test"))
                .unwrap();
        let source = (session.document().project_id, session.revision());
        let mut inputs = demo();
        inputs.saved_sha256 = Some("a".repeat(64));
        for (i, body) in inputs.bodies.iter_mut().enumerate() {
            body.id = Some(Uuid::from_u128(i as u128 + 1));
        }
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel
            .install_scene(inputs.clone(), Some(source), false, 0.27)
            .unwrap();
        panel.step();
        panel.floor = true;
        panel.friction = 1.5;
        panel.pending_masses[3] = Some(1.2);
        let path =
            std::env::temp_dir().join(format!("mechalab-ui-settings-{}.json", Uuid::new_v4()));
        panel.save_settings_to_path(&path, source).unwrap();
        let settings = AssemblySettings::load(&path).unwrap();
        assert!(!settings.floor);
        assert_eq!(settings.friction, 0.27);
        assert_eq!(
            settings.apply_to(&inputs).unwrap().bodies[3].input.mass_kg,
            Some(0.4)
        );
        assert!(
            panel
                .save_settings_to_path(&path, (source.0, source.1 + 1))
                .is_err()
        );
        panel.request_settings_load(path.clone(), &session, None);
        assert!(panel.pending_build.is_none());
        assert!(!panel.settings_status.as_ref().unwrap().0);
        assert_eq!(panel.scene.as_ref().unwrap().world.frame().ticks, 1);
        assert_eq!(panel.pending_masses[3], Some(1.2));
        assert_eq!(panel.friction, 1.5);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    #[ignore = "requires generated coupled CAD and 16-case load benchmark; see qualification docs"]
    fn desktop_train_save_reload_and_review_held_out_saved_cad() {
        let fixture = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_FIXTURE").expect("Set fixture directory"),
        );
        let batch_root = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_BATCH_ROOT")
                .expect("Set benchmark directory"),
        );
        let output =
            std::env::temp_dir().join(format!("mecha-desktop-train-e2e-{}", Uuid::new_v4()));
        std::fs::create_dir(&output).unwrap();
        let report =
            crate::training_workbench::check_fixture_training(&batch_root.join("dataset"), &output);
        let project = fixture.join("assembly.json");
        let (doc, _) = mecha_project::load_project_with_fingerprint(&project).unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let source = (session.document().project_id, session.revision());
        let settings = AssemblySettings::load(&batch_root.join("settings-middle.json")).unwrap();
        let snapshot = settings
            .apply_to(&read_saved(&project, Some(session.document()), 0.1).unwrap())
            .unwrap();
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel
            .install_scene(snapshot, Some(source), settings.floor, settings.friction)
            .unwrap();
        panel.open = true;
        panel
            .load_episode_sensors_from_path(&batch_root.join("sensors.json"), source)
            .unwrap();
        let timeline = PositionTimeline::load(
            &panel.scene.as_ref().unwrap().inputs,
            &batch_root.join("test-weave.json"),
        )
        .unwrap();
        panel.timeline = Some(timeline);
        panel
            .prediction
            .load(&output.join("desktop-model.json"))
            .unwrap();
        panel.start_timeline(Instant::now());
        for _ in 0..480 {
            panel.step();
        }
        assert!(panel.last.is_none());
        let csv = panel.training_dataset().unwrap();
        let heldout = batch_root.join("dataset/test-weave-middle.csv");
        assert_eq!(csv.csv().as_bytes(), std::fs::read(heldout).unwrap());
        let before = panel.scene.as_ref().unwrap().world.frame();
        panel.evaluate_prediction(source);
        let review = panel.prediction.review.as_ref().unwrap();
        let metrics = report["per_episode"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["id"] == "test-weave-middle")
            .unwrap();
        assert_eq!(metrics["split"], "test");
        let moving = &metrics["metrics"]["moving"];
        assert_eq!(review.scored, 473);
        assert_eq!(
            review.moving_scored,
            moving["samples"].as_u64().unwrap() as usize
        );
        assert!(
            (review.moving_rmse.unwrap() - moving["guarded_rmse_rad"].as_f64().unwrap()).abs()
                < 1e-10
        );
        let fallbacks = review
            .points
            .iter()
            .filter(|p| p.fallback && p.actual_delta.is_some_and(|d| d.abs() > 1e-12))
            .count();
        assert_eq!(
            fallbacks,
            moving["fallback_samples"].as_u64().unwrap() as usize
        );
        println!(
            "Held-out desktop replay: {} scored windows, {} moving, {} moving fallbacks, RMSE {:.6} deg",
            review.scored,
            review.moving_scored,
            fallbacks,
            review.moving_rmse.unwrap().to_degrees()
        );
        let ctx = egui::Context::default();
        let mut frame = ctx.run_ui(egui::RawInput::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| panel.prediction.draw_review(ui));
        });
        assert!(!frame.shapes.is_empty());
        frame.textures_delta.clear();
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        std::fs::remove_dir_all(output).unwrap();
    }

    #[test]
    fn sensor_setup_load_is_atomic_and_replays_exact_saved_mounts() {
        use crate::training_baseline::SavedForecast;
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Sensor restore test"))
                .unwrap();
        let source = (session.document().project_id, session.revision());
        let mut input = demo();
        let hash = "d".repeat(64);
        input.saved_sha256 = Some(hash.clone());
        for (i, b) in input.bodies.iter_mut().enumerate() {
            b.id = Some(Uuid::from_u128(i as u128 + 1));
        }
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel
            .install_scene(input, Some(source), false, 0.31)
            .unwrap();
        panel.open = true;
        panel.imu_body = 2;
        panel.attach_imu();
        panel.encoder_joint = 1;
        panel.edit_encoder(true);
        panel.encoder_joint = 2;
        panel.edit_encoder(true);
        panel.position_draft = vec![
            None,
            Some(PositionDrive {
                target: 0.,
                stiffness: 120.,
                damping: 8.,
                max_effort: 15.,
            }),
            Some(PositionDrive {
                target: 0.,
                stiffness: 200.,
                damping: 20.,
                max_effort: 30.,
            }),
        ];
        panel.capture_keyframe();
        panel.position_draft[1].as_mut().unwrap().target = 0.5;
        panel.position_draft[2].as_mut().unwrap().target = 0.05;
        panel.next_keyframe_s = 0.5;
        panel.capture_keyframe();
        panel.start_timeline(Instant::now());
        for _ in 0..120 {
            panel.step();
        }
        assert!(panel.last.is_none());
        let old = panel.scene.as_ref().unwrap();
        let before = old.world.frame();
        let trace = old.trace.csv.clone();
        let imu_csv = old.imu.as_ref().unwrap().csv().to_owned();
        let encoder_csv = old.encoders.as_ref().unwrap().csv().to_owned();
        let dir = std::env::temp_dir().join(format!("mecha-load-sensors-{}", Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("sensors.json");
        let model = dir.join("model.json");
        let mut mount =
            ImuMount::from_euler_degrees(2, [0.012, -0.003, 0.02], [37., -25., 91.]).unwrap();
        // Equivalent orientation with a different quaternion sign. Do not
        // reconstruct through Euler display values when restoring this file.
        mount.sensor_to_body_xyzw = mount.sensor_to_body_xyzw.map(|v| -v);
        let mounts = vec![
            EncoderMount {
                joint_index: 2,
                resolution: Resolution::Linear {
                    metres_per_count: 0.00007,
                },
            },
            EncoderMount {
                joint_index: 1,
                resolution: Resolution::Rotary {
                    counts_per_turn: 8192,
                },
            },
        ];
        EpisodeSensors::new(&old.inputs, mount, &mounts)
            .unwrap()
            .save_new(&path)
            .unwrap();
        let (expected_imu, mut expected_enc) = EpisodeSensors::load(&old.inputs, &path)
            .unwrap()
            .mounts(&old.inputs)
            .unwrap();
        expected_enc.sort_by_key(|e| e.joint_index);
        let prior_dataset = panel.training_dataset().unwrap();
        SavedForecast::test_save_from_trace(prior_dataset.csv(), &hash, 2, 6, &model).unwrap();
        panel.prediction.load(&model).unwrap();
        panel.evaluate_prediction(source);
        assert!(panel.prediction.review.is_some());
        let original: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        let wrong_source = dir.join("wrong-source.json");
        let duplicate = dir.join("duplicate.json");
        let invalid_imu = dir.join("invalid-imu.json");
        let mut bad = original.clone();
        bad["source_sha256"] = serde_json::json!("a".repeat(64));
        std::fs::write(&wrong_source, serde_json::to_vec(&bad).unwrap()).unwrap();
        bad = original.clone();
        bad["encoders"][1] = bad["encoders"][0].clone();
        std::fs::write(&duplicate, serde_json::to_vec(&bad).unwrap()).unwrap();
        bad = original.clone();
        bad["imu"]["sensor_to_body_xyzw"] = serde_json::json!([0., 0., 0., 0.]);
        std::fs::write(&invalid_imu, serde_json::to_vec(&bad).unwrap()).unwrap();
        for invalid in [&wrong_source, &duplicate, &invalid_imu] {
            assert!(
                panel
                    .load_episode_sensors_from_path(invalid, source)
                    .is_err()
            );
            let scene = panel.scene.as_ref().unwrap();
            assert_eq!(scene.world.frame(), before);
            assert_eq!(scene.trace.csv, trace);
            assert_eq!(scene.imu.as_ref().unwrap().csv(), imu_csv);
            assert_eq!(scene.encoders.as_ref().unwrap().csv(), encoder_csv);
            assert!(panel.prediction.review.is_some());
        }
        assert!(
            panel
                .load_episode_sensors_from_path(&path, (source.0, source.1 + 1))
                .is_err()
        );
        panel.last = Some(Instant::now());
        assert!(panel.load_episode_sensors_from_path(&path, source).is_err());
        panel.pause();
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        panel.load_episode_sensors_from_path(&path, source).unwrap();
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.world.ticks(), 0);
        assert_eq!(scene.trace.samples, 1);
        assert!(!scene.floor);
        assert_eq!(scene.friction, 0.31);
        assert_eq!(scene.imu.as_ref().unwrap().mount(), expected_imu);
        assert_eq!(scene.imu.as_ref().unwrap().samples, 1);
        assert!(
            scene
                .imu
                .as_ref()
                .unwrap()
                .latest
                .specific_force_sensor_m_s2
                .is_none()
        );
        assert_eq!(scene.encoders.as_ref().unwrap().mounts(), expected_enc);
        assert_eq!(scene.encoders.as_ref().unwrap().samples, 1);
        assert!(scene.world.position_drives().iter().all(Option::is_none));
        assert!(
            panel.last.is_none() && !panel.timeline_active && panel.prediction.review.is_none()
        );
        assert_eq!(panel.timeline.as_ref().unwrap().last_tick(), 120);
        assert_eq!(panel.imu_body, expected_imu.body_index);
        assert_eq!(panel.imu_offset, expected_imu.offset_from_com_body_m);
        assert_eq!(panel.encoder_counts, 8192);
        let headless = simulate_training_episode(
            &scene.inputs,
            scene.floor,
            scene.friction,
            panel.timeline.as_ref().unwrap(),
            expected_imu,
            expected_enc,
        )
        .unwrap();
        panel.start_timeline(Instant::now());
        for _ in 0..120 {
            panel.step();
        }
        assert_eq!(panel.training_dataset().unwrap().csv(), headless.csv());
        let ctx = egui::Context::default();
        let mut frame = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, None)
        });
        frame.textures_delta.clear();
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn frozen_prediction_review_preserves_solver_and_invalidates_recording() {
        use crate::training_baseline::{SavedForecast, origin_trace, predict_trace};
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Forecast preview test"))
                .unwrap();
        let source = (session.document().project_id, session.revision());
        let mut inputs = demo();
        let hash = "a".repeat(64);
        inputs.saved_sha256 = Some(hash.clone());
        for (i, b) in inputs.bodies.iter_mut().enumerate() {
            b.id = Some(Uuid::from_u128(i as u128 + 1));
        }
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel
            .install_scene(inputs, Some(source), false, 0.4)
            .unwrap();
        panel.open = true;
        panel.imu_body = 2;
        panel.attach_imu();
        panel.encoder_joint = 1;
        panel.encoder_counts = 4096;
        panel.edit_encoder(true);
        panel.position_draft = vec![
            None,
            Some(PositionDrive {
                target: 0.,
                stiffness: 120.,
                damping: 8.,
                max_effort: 15.,
            }),
            None,
        ];
        panel.capture_keyframe();
        panel.position_draft[1].as_mut().unwrap().target = 0.6;
        panel.next_keyframe_s = 0.5;
        panel.capture_keyframe();
        panel.start_timeline(Instant::now());
        for _ in 0..120 {
            panel.step();
        }
        assert!(panel.last.is_none());
        let dataset = panel.training_dataset().unwrap();
        let csv = dataset.csv().to_owned();
        let dir = std::env::temp_dir().join(format!("mecha-forecast-review-{}", Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let model = dir.join("model.json");
        let episode = dir.join("episode.csv");
        let origins = dir.join("origins.csv");
        let predictions = dir.join("predictions.csv");
        // The test fits on this recording just to verify desktop/CLI parity;
        // it makes no held-out accuracy claim.
        SavedForecast::test_save_from_trace(&csv, &hash, 2, 6, &model).unwrap();
        dataset.save_new(&episode).unwrap();
        origin_trace(&episode, &origins).unwrap();
        predict_trace(&model, &origins, &predictions).unwrap();
        let before = panel.scene.as_ref().unwrap().world.frame();
        let trace = panel.scene.as_ref().unwrap().trace.csv.clone();
        panel.prediction.load(&model).unwrap();
        panel.evaluate_prediction(source);
        let review = panel.prediction.review.as_ref().unwrap();
        assert_eq!(review.points.len(), 118);
        assert_eq!(review.scored, 113);
        assert!(review.points.last().unwrap().actual_delta.is_none());
        let output = std::fs::read_to_string(&predictions).unwrap();
        for (row, point) in output.lines().skip(1).zip(&review.points) {
            let fields = row.split(',').collect::<Vec<_>>();
            assert_eq!(fields[0].parse::<usize>().unwrap(), point.origin_tick);
            assert_eq!(fields[1].parse::<usize>().unwrap(), point.endpoint_tick);
            assert!((fields[5].parse::<f64>().unwrap() - point.guarded_delta).abs() < 1e-9);
            assert_eq!(fields[7] != "none", point.fallback);
        }
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, trace);
        let ctx = egui::Context::default();
        let mut rendered = ctx.run_ui(egui::RawInput::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| panel.prediction.draw_review(ui));
        });
        assert!(!rendered.shapes.is_empty());
        rendered.textures_delta.clear();
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        // A step, reset, sensor change, or stale CAD must never keep a stale plot.
        panel.step();
        assert!(panel.prediction.review.is_none());
        panel.evaluate_prediction(source);
        assert!(panel.prediction.review.is_some());
        let other =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Other CAD")).unwrap();
        let mut stale_render = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &other, None)
        });
        stale_render.textures_delta.clear();
        assert!(panel.prediction.review.is_none());
        panel.evaluate_prediction((other.document().project_id, other.revision()));
        assert!(panel.prediction.review.is_none());
        panel.evaluate_prediction(source);
        assert!(panel.prediction.review.is_some());
        panel.restore_imu(ImuMount::from_euler_degrees(2, [0.001, 0., 0.], [0.; 3]).unwrap());
        assert!(panel.prediction.review.is_none());
        panel.evaluate_prediction(source);
        assert!(panel.prediction.review.is_none());
        panel.restart_current(None);
        assert!(panel.prediction.review.is_none());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn desktop_timeline_capture_pause_replay_and_csv_are_repeatable() {
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.set_scene(Ok(demo()), None);
        panel.open = true;
        panel.imu_body = 2;
        panel.imu_offset = [0.08, 0.0, 0.0];
        panel.imu_euler = [0.0, 90.0, 0.0];
        panel.attach_imu();
        panel.encoder_joint = 1;
        panel.encoder_counts = 2048;
        panel.edit_encoder(true);
        panel.encoder_joint = 2;
        panel.encoder_mm = 0.05;
        panel.edit_encoder(true);
        assert!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .imu
                .as_ref()
                .unwrap()
                .latest
                .specific_force_sensor_m_s2
                .is_none()
        );
        let hinge = PositionDrive {
            target: 0.,
            stiffness: 120.,
            damping: 8.,
            max_effort: 15.,
        };
        let slide = PositionDrive {
            target: 0.,
            stiffness: 200.,
            damping: 20.,
            max_effort: 30.,
        };
        panel.position_draft = vec![None, Some(hinge), Some(slide)];
        panel.capture_keyframe();
        panel.position_draft[1].as_mut().unwrap().target = 0.6;
        panel.position_draft[2].as_mut().unwrap().target = 0.1;
        panel.next_keyframe_s = 1.;
        panel.capture_keyframe();
        panel.position_draft[1].as_mut().unwrap().target = -0.3;
        panel.position_draft[2].as_mut().unwrap().target = -0.1;
        panel.next_keyframe_s = 2.;
        panel.capture_keyframe();
        assert_eq!(panel.timeline.as_ref().unwrap().len(), 3);
        panel.start_timeline(Instant::now());
        assert!(panel.timeline_active);
        assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 0);
        for _ in 0..120 {
            panel.step();
        }
        panel.pause();
        assert!(panel.timeline_active);
        assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 120);
        assert!(!panel.position_draft_changed());
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Timeline test"))
                .unwrap();
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, None)
        });
        output.textures_delta.clear();
        assert_eq!(panel.scene.as_ref().unwrap().world.ticks(), 120);
        for _ in 120..480 {
            panel.step();
        }
        assert!(!panel.timeline_active);
        assert!(panel.last.is_none());
        let scene = panel.scene.as_ref().unwrap();
        let first = scene.world.frame();
        let csv = scene.trace.csv.clone();
        let imu = scene.imu.as_ref().unwrap();
        assert_eq!(imu.samples, 481);
        assert!(imu.error.is_none());
        assert!(imu.latest.specific_force_sensor_m_s2.is_some());
        let imu_csv = imu.csv().to_owned();
        let enc = scene.encoders.as_ref().unwrap();
        assert_eq!(enc.samples, 481);
        assert_eq!(enc.latest.len(), 2);
        assert!(enc.error.is_none());
        assert!(enc.latest.iter().all(|s| s.tick == 480));
        let encoder_csv = enc.csv().to_owned();
        assert_eq!(encoder_csv.lines().count(), 1 + 2 * 481);
        let dataset = panel.training_dataset().unwrap();
        assert_eq!(dataset.transitions, 479);
        let training_csv = dataset.csv().to_owned();
        let headless = simulate_training_episode(
            &scene.inputs,
            scene.floor,
            scene.friction,
            panel.timeline.as_ref().unwrap(),
            imu.mount(),
            enc.mounts().to_vec(),
        )
        .unwrap();
        assert_eq!(headless.csv(), training_csv);

        let mut rows = training_csv.lines();
        let columns = rows.next().unwrap().split(',').collect::<Vec<_>>();
        let row = rows.next().unwrap().split(',').collect::<Vec<_>>();
        let col = |name: &str| columns.iter().position(|c| *c == name).unwrap();
        assert_eq!(row[col("tick")], "1");
        assert_eq!(row[col("next_tick")], "2");
        assert_eq!(
            row[col("action_position_joint_02_target_rad")],
            "0.005000000000"
        );
        assert!(!columns.iter().any(|c| c.contains("origin_x")
            || c.contains("active_contact_pairs")
            || c.contains("last_impulse")));
        let last = rows.last().unwrap().split(',').collect::<Vec<_>>();
        assert_eq!(last[col("next_tick")], "480");
        assert_eq!(
            last[col("next_obs_encoder_02_count")],
            enc.latest[0].count.to_string()
        );
        assert_eq!(
            last[col("next_obs_encoder_03_count")],
            enc.latest[1].count.to_string()
        );
        assert!(TrainingDataset::build(&csv, &imu_csv, &encoder_csv, 2, true).is_err());
        assert!(TrainingDataset::build(&csv, &imu_csv, &encoder_csv, 1, false).is_err());
        let mut damaged = encoder_csv.lines().map(str::to_owned).collect::<Vec<_>>();
        damaged[3] = damaged[3].replacen("1,", "2,", 1);
        assert!(TrainingDataset::build(&csv, &imu_csv, &damaged.join("\n"), 2, false).is_err());
        let short_imu = imu_csv.lines().skip(1).collect::<Vec<_>>().join("\n");
        assert!(TrainingDataset::build(&csv, &short_imu, &encoder_csv, 2, false).is_err());

        let path = std::env::temp_dir().join(format!("mecha-training-{}.csv", Uuid::new_v4()));
        dataset.save_new(&path).unwrap();
        assert!(dataset.save_new(&path).is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), training_csv);
        std::fs::remove_file(path).unwrap();

        let mut sensor_rows = imu_csv.lines();
        let header = sensor_rows.next().unwrap().split(',').collect::<Vec<_>>();
        let initial = sensor_rows.next().unwrap().split(',').collect::<Vec<_>>();
        let last = sensor_rows.last().unwrap().split(',').collect::<Vec<_>>();
        let index = |name| header.iter().position(|&h| h == name).unwrap();
        assert_eq!(initial[index("specific_force_sensor_x_m_s2")], "");
        assert_eq!(initial[index("tick")], "0");
        assert_eq!(last[index("tick")], "480");
        assert_eq!(last.len(), header.len());
        assert_eq!(scene.trace.samples, 481);
        let mut lines = csv.lines();
        let header: Vec<_> = lines.next().unwrap().split(',').collect();
        let target = header
            .iter()
            .position(|&name| name == "position_joint_02_target_rad")
            .unwrap();
        let row = lines.nth(120).unwrap().split(',').collect::<Vec<_>>();
        assert_eq!(row[target], "0.300000000000");
        panel.start_timeline(Instant::now());
        for _ in 0..480 {
            panel.step();
        }
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.world.frame(), first);
        assert_eq!(scene.trace.csv, csv);
        assert_eq!(scene.imu.as_ref().unwrap().csv(), imu_csv);
        assert_eq!(scene.encoders.as_ref().unwrap().csv(), encoder_csv);
        assert_eq!(panel.training_dataset().unwrap().csv(), training_csv);
        panel.reset_scene(&session, None);
        assert!(panel.timeline.is_none());
        assert!(!panel.timeline_active);
        let reset = panel.scene.as_ref().unwrap().imu.as_ref().unwrap();
        assert_eq!(reset.samples, 1);
        assert_eq!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .encoders
                .as_ref()
                .unwrap()
                .samples,
            1
        );
        assert!(reset.latest.specific_force_sensor_m_s2.is_none());
    }

    // Independently score exported decimal telemetry to verify the online
    // review uses the actual applied target and corresponding post-step pose.
    fn verify_tracking_csv(scene: &Scene, joint_index: usize) {
        let stats = &scene.trace.tracking.joints[joint_index];
        let hinge = matches!(
            scene.inputs.joints[joint_index].1.kind,
            JointKind::Revolute { .. }
        );
        let unit = if hinge { "rad" } else { "m" };
        let effort = if hinge { "nm" } else { "n" };
        let impulse = if hinge { "nms" } else { "ns" };
        let j = joint_index + 1;
        let mut lines = scene.trace.csv.lines();
        let header = lines.next().unwrap().split(',').collect::<Vec<_>>();
        let col = |name: &str| header.iter().position(|v| *v == name).unwrap();
        let target = col(&format!("position_joint_{j:02}_target_{unit}"));
        let actual = col(&format!("joint_{j:02}_{unit}"));
        let cap = col(&format!("position_joint_{j:02}_effort_limit_{effort}"));
        let observed = col(&format!("position_joint_{j:02}_last_impulse_abs_{impulse}"));
        let mut errors = Vec::new();
        let mut caps = 0;
        for line in lines {
            let fields = line.split(',').collect::<Vec<_>>();
            let tick = fields[0].parse::<u32>().unwrap();
            if tick == 0 || fields[target].is_empty() {
                continue;
            }
            let mut error =
                fields[target].parse::<f64>().unwrap() - fields[actual].parse::<f64>().unwrap();
            if hinge {
                error = error.sin().atan2(error.cos());
            }
            errors.push((tick, error));
            if fields[observed].parse::<f64>().unwrap()
                >= 0.95 * fields[cap].parse::<f64>().unwrap() * STEP_S / 4.0
            {
                caps += 1;
            }
        }
        assert!(!errors.is_empty());
        let rms = (errors.iter().map(|(_, e)| e * e).sum::<f64>() / errors.len() as f64).sqrt();
        let peak = errors.iter().map(|(_, e)| e.abs()).fold(0.0, f64::max);
        assert_eq!(stats.count as usize, errors.len());
        assert_eq!(stats.omitted, 0);
        assert!((stats.rms() - rms).abs() < 1e-10);
        assert!((stats.peak_abs - peak).abs() < 1e-10);
        assert!((stats.last_error - errors.last().unwrap().1).abs() < 1e-10);
        assert_eq!(stats.last_tick, errors.last().unwrap().0);
        assert_eq!(stats.near_effort_cap, caps);
    }

    #[test]
    fn motion_tracking_handles_driven_and_disconnected_ticks_and_reset() {
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.set_scene(Ok(demo()), None);
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Motion tracking test"))
                .unwrap();
        panel.open = true;
        let hinge = PositionDrive {
            target: 0.5,
            stiffness: 120.,
            damping: 8.,
            max_effort: 0.001,
        };
        let slide = PositionDrive {
            target: 0.1,
            stiffness: 200.,
            damping: 20.,
            max_effort: 30.,
        };
        panel.position_draft = vec![None, Some(hinge), Some(slide)];
        panel.apply_position_draft();
        assert_eq!(
            panel.scene.as_ref().unwrap().trace.tracking.joints[1].count,
            0
        );
        for _ in 0..120 {
            panel.step();
        }
        panel.position_draft[1] = None;
        panel.apply_position_draft();
        for _ in 0..120 {
            panel.step();
        }
        let scene = panel.scene.as_ref().unwrap();
        let review = scene.trace.tracking.clone();
        assert_eq!(review.joints[0].count, 0);
        assert_eq!(review.joints[1].count, 120);
        assert_eq!(review.joints[2].count, 240);
        assert!(review.joints[1].near_effort_cap > 0);
        assert!(review.joints[1].rms() > 0.1);
        verify_tracking_csv(scene, 1);
        verify_tracking_csv(scene, 2);
        println!(
            "Low-effort hinge: RMS {:.3} deg, near cap {}/{}; slider {:.3} mm RMS",
            review.joints[1].rms().to_degrees(),
            review.joints[1].near_effort_cap,
            review.joints[1].count,
            review.joints[2].rms() * 1000.
        );
        let before = scene.world.frame();
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, None)
        });
        assert!(!output.shapes.is_empty());
        output.textures_delta.clear();
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        assert_eq!(panel.scene.as_ref().unwrap().trace.tracking, review);
        panel.reset_scene(&session, None);
        assert!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .trace
                .tracking
                .joints
                .iter()
                .all(|s| s.count == 0)
        );
    }

    #[test]
    #[ignore = "requires generated coupled CAD and load benchmark"]
    fn motion_tracking_saved_cad_timeline_replays_exact_review() {
        let fixture = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_FIXTURE").expect("Set fixture directory"),
        );
        let root = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_BATCH_ROOT")
                .expect("Set benchmark directory"),
        );
        let project = fixture.join("assembly.json");
        let (doc, _) = mecha_project::load_project_with_fingerprint(&project).unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let source = (session.document().project_id, session.revision());
        let settings = AssemblySettings::load(&root.join("settings-middle.json")).unwrap();
        let snapshot = settings
            .apply_to(&read_saved(&project, Some(session.document()), 0.1).unwrap())
            .unwrap();
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel
            .install_scene(snapshot, Some(source), settings.floor, settings.friction)
            .unwrap();
        panel.open = true;
        panel.timeline = Some(
            PositionTimeline::load(
                &panel.scene.as_ref().unwrap().inputs,
                &root.join("test-weave.json"),
            )
            .unwrap(),
        );
        panel.start_timeline(Instant::now());
        for _ in 0..480 {
            panel.step();
        }
        let scene = panel.scene.as_ref().unwrap();
        let review = scene.trace.tracking.clone();
        let before = scene.world.frame();
        let csv = scene.trace.csv.clone();
        let driven = review
            .joints
            .iter()
            .enumerate()
            .filter(|(_, s)| s.count > 0)
            .collect::<Vec<_>>();
        assert_eq!(driven.len(), 2);
        for (i, s) in driven {
            assert_eq!(s.count, 480);
            verify_tracking_csv(scene, i);
            println!(
                "Saved CAD joint {}: RMS {:.3} deg, peak {:.3} deg, near effort cap {}/{}",
                i + 1,
                s.rms().to_degrees(),
                s.peak_abs.to_degrees(),
                s.near_effort_cap,
                s.count
            );
        }
        assert!(panel.last.is_none());
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, Some(&project))
        });
        assert!(!output.shapes.is_empty());
        output.textures_delta.clear();
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        panel.start_timeline(Instant::now());
        assert!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .trace
                .tracking
                .joints
                .iter()
                .all(|s| s.count == 0)
        );
        for _ in 0..480 {
            panel.step();
        }
        assert_eq!(panel.scene.as_ref().unwrap().trace.tracking, review);
        assert_eq!(panel.scene.as_ref().unwrap().trace.csv, csv);
    }

    #[test]
    #[ignore = "requires generated coupled CAD and load benchmark"]
    fn motion_comparison_same_cad_mass_change_and_mismatch_guards() {
        let fixture = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_FIXTURE").expect("Set fixture directory"),
        );
        let root = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_BATCH_ROOT")
                .expect("Set benchmark directory"),
        );
        let project = fixture.join("assembly.json");
        let (doc, _) = mecha_project::load_project_with_fingerprint(&project).unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let source = (session.document().project_id, session.revision());
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open = true;
        let snapshot = read_saved(&project, Some(session.document()), 0.1).unwrap();
        let run = |p: &mut AssemblyPhysicsWorkbench, settings: &str, timeline: &str, steps: u32| {
            let settings = AssemblySettings::load(&root.join(settings)).unwrap();
            p.install_scene(
                settings.apply_to(&snapshot).unwrap(),
                Some(source),
                settings.floor,
                settings.friction,
            )
            .unwrap();
            p.timeline = Some(
                PositionTimeline::load(&p.scene.as_ref().unwrap().inputs, &root.join(timeline))
                    .unwrap(),
            );
            p.start_timeline(Instant::now());
            for _ in 0..steps {
                p.step();
            }
            p.pause();
        };
        run(&mut panel, "settings-light.json", "test-weave.json", 480);
        let scene = panel.scene.as_ref().unwrap();
        verify_tracking_csv(scene, 0);
        verify_tracking_csv(scene, 1);
        let baseline = TrackingBaseline::capture(
            &scene.trace.tracking,
            &scene.inputs,
            scene.floor,
            scene.friction,
        )
        .unwrap();
        panel.tracking_baseline = Some(baseline);
        run(&mut panel, "settings-heavy.json", "test-weave.json", 480);
        let scene = panel.scene.as_ref().unwrap();
        verify_tracking_csv(scene, 0);
        verify_tracking_csv(scene, 1);
        let comparison = panel
            .tracking_baseline
            .as_ref()
            .unwrap()
            .compare(&scene.trace.tracking, &scene.inputs)
            .unwrap();
        assert_eq!(comparison.len(), 2);
        assert!(
            comparison
                .iter()
                .any(|d| (d.rms_after - d.rms_before).abs() > 1e-4)
        );
        for d in &comparison {
            println!(
                "Saved CAD joint {} mass change: RMS {:.3} → {:.3} deg, peak {:.3} → {:.3} deg",
                d.index + 1,
                d.rms_before.to_degrees(),
                d.rms_after.to_degrees(),
                d.peak_before.to_degrees(),
                d.peak_after.to_degrees()
            );
        }
        let before = scene.world.frame();
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, Some(&project))
        });
        assert!(!output.shapes.is_empty());
        output.textures_delta.clear();
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), before);
        run(&mut panel, "settings-heavy.json", "test-weave.json", 240);
        let scene = panel.scene.as_ref().unwrap();
        assert!(
            panel
                .tracking_baseline
                .as_ref()
                .unwrap()
                .compare(&scene.trace.tracking, &scene.inputs)
                .is_err()
        );
        run(&mut panel, "settings-heavy.json", "test-dwell.json", 480);
        let scene = panel.scene.as_ref().unwrap();
        assert!(
            panel
                .tracking_baseline
                .as_ref()
                .unwrap()
                .compare(&scene.trace.tracking, &scene.inputs)
                .unwrap_err()
                .contains("target sequence")
        );
        run(&mut panel, "settings-light.json", "test-weave.json", 480);
        let scene = panel.scene.as_ref().unwrap();
        let identical = panel
            .tracking_baseline
            .as_ref()
            .unwrap()
            .compare(&scene.trace.tracking, &scene.inputs)
            .unwrap();
        for d in identical {
            assert_eq!(d.rms_before, d.rms_after);
            assert_eq!(d.peak_before, d.peak_after);
        }
    }

    #[test]
    fn desktop_position_control_applies_atomically_exports_and_clears_on_reset() {
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.set_scene(Ok(demo()), None);
        panel.open = true;
        let hinge = PositionDrive {
            target: 0.5,
            stiffness: 120.0,
            damping: 8.0,
            max_effort: 15.0,
        };
        let slider = PositionDrive {
            target: 0.1,
            stiffness: 200.0,
            damping: 20.0,
            max_effort: 30.0,
        };
        panel.position_draft = vec![None, Some(hinge), Some(slider)];
        assert!(panel.position_draft_changed());
        assert!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .world
                .position_drives()
                .iter()
                .all(Option::is_none)
        );
        panel.apply_position_draft();
        assert!(!panel.position_draft_changed());
        for _ in 0..480 {
            panel.step();
        }
        let scene = panel.scene.as_ref().unwrap();
        let frame = scene.world.frame();
        let mut lines = scene.trace.csv.lines();
        let header: Vec<_> = lines.next().unwrap().split(',').collect();
        let row: Vec<_> = lines.last().unwrap().split(',').collect();
        let value = |name| row[header.iter().position(|&column| column == name).unwrap()];
        assert_eq!(row.len(), header.len());
        assert_eq!(value("position_joint_02_target_rad"), "0.500000000000");
        assert_eq!(value("position_joint_03_target_m"), "0.100000000000");
        assert_eq!(value("position_joint_03_effort_limit_n"), "30.000000000000");
        assert!(
            (value("position_joint_02_last_impulse_abs_nms")
                .parse::<f64>()
                .unwrap()
                - frame.position_drives[1].unwrap().last_solver_impulse_abs)
                .abs()
                < 1e-11
        );
        panel.position_draft[2].as_mut().unwrap().target = 0.3;
        panel.apply_position_draft();
        assert!(panel.position_draft_changed());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame(), frame);
        assert!(panel.error.is_none());
        panel.discard_position_draft();
        assert!(!panel.position_draft_changed());
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Position test"))
                .unwrap();
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, None)
        });
        output.textures_delta.clear();
        panel.reset_scene(&session, None);
        assert!(panel.position_draft.iter().all(Option::is_none));
        assert!(
            panel
                .scene
                .as_ref()
                .unwrap()
                .world
                .position_drives()
                .iter()
                .all(Option::is_none)
        );
        assert_eq!(panel.scene.as_ref().unwrap().trace.samples, 1);
    }

    #[test]
    fn mass_edits_reset_simulation_without_changing_ground_or_other_bodies() {
        let mut panel = AssemblyPhysicsWorkbench::default();
        panel.open();
        let session =
            DocumentSession::new_clean(mecha_domain::ProjectDocument::new("Mass test")).unwrap();
        let source = (session.document().project_id, session.revision());
        panel.scene.as_mut().unwrap().source = Some(source);
        let original = panel.pending_masses.clone();
        let moving = original.iter().position(Option::is_some).unwrap();
        panel.step();
        panel.pending_masses[moving] = Some(2.5);
        assert!(panel.mass_draft_changed());
        panel.apply_mass_draft((source.0, source.1 + 1));
        assert!(panel.error.is_some());
        assert_eq!(panel.scene.as_ref().unwrap().world.frame().ticks, 1);
        panel.apply_mass_draft(source);
        assert!(panel.error.is_none());
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.world.frame().ticks, 0);
        assert_eq!(scene.source, Some(source));
        for (i, body) in scene.inputs.bodies.iter().enumerate() {
            assert_eq!(
                body.input.mass_kg,
                if i == moving { Some(2.5) } else { original[i] }
            );
        }
        assert!(!panel.mass_draft_changed());
        let trace_rows: Vec<_> = scene.trace.csv.lines().collect();
        assert_eq!(trace_rows.len(), 2);
        assert!(
            trace_rows[1]
                .split(',')
                .any(|column| column == "2.500000000000")
        );
        panel.pending_masses[moving] = Some(3.0);
        panel.discard_mass_draft();
        assert_eq!(panel.pending_masses[moving], Some(2.5));
        assert!(!panel.mass_draft_changed());
        panel.step();
        panel.reset_scene(&session, None);
        let scene = panel.scene.as_ref().unwrap();
        assert_eq!(scene.world.frame().ticks, 0);
        assert_eq!(scene.inputs.bodies[moving].input.mass_kg, Some(2.5));
        assert_eq!(scene.trace.samples, 1);

        // Exercise headless rendering through the same window entry point.
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            panel.draw(ui.ctx(), &session, None)
        });
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty());
    }

    #[test]
    fn loads_and_drives_the_four_bar_from_the_workbench() {
        let mut workbench = AssemblyPhysicsWorkbench::default();
        workbench.open();
        workbench.load_four_bar_demo();
        assert_eq!(workbench.drive_joint, Some(0));
        for _ in 0..120 {
            workbench.step();
        }
        assert!(workbench.error.is_none(), "{:?}", workbench.error);
        let scene = workbench.scene.as_ref().unwrap();
        let frame = scene.world.frame();
        assert_eq!(frame.ticks, 120);
        assert!(frame.joint_coordinate[0] > 0.035);
        assert!(frame.closed_loop.unwrap().anchor_gap_m < 0.0007);
        let rows: Vec<Vec<&str>> = scene
            .trace
            .csv
            .lines()
            .map(|line| line.split(',').collect())
            .collect();
        assert_eq!(scene.trace.samples, 121);
        assert!(rows.iter().all(|row| row.len() == 98));
        assert_eq!(
            &rows[0][14..20],
            &[
                "floor_enabled",
                "friction",
                "body_01_mass_kg",
                "body_02_mass_kg",
                "body_03_mass_kg",
                "body_04_mass_kg"
            ]
        );
        assert_eq!(rows[121][14], "true");
        assert_eq!(rows[121][15], "0.600000000000");
        assert_eq!(rows[121][16], "");
        assert_eq!(rows[121][17], "0.500000000000");
        assert_eq!(rows[0][20], "source_sha256");
        assert_eq!(rows[121][20], "");
        assert_eq!(rows[0][77], "collision_model");
        assert_eq!(rows[121][77], "box_proxies");
        assert_eq!(rows[0][21], "body_01_uuid");
        assert_eq!(rows[0][25], "body_01_origin_x_m");
        // Ground body has exactly zero velocities at every point.
        assert!(
            rows.iter()
                .skip(1)
                .all(|row| row[32..38].iter().all(|v| v.parse::<f64>().unwrap() == 0.0))
        );
        // Compare every emitted body state component with the actual solver frame.
        for (index, (pose, velocity)) in frame.bodies.iter().zip(&frame.body_velocity).enumerate() {
            let offset = 25 + index * 13;
            for (value, column) in pose
                .position_m
                .into_iter()
                .chain(pose.rotation_xyzw)
                .chain(velocity.linear_com_m_s)
                .chain(velocity.angular_rad_s)
                .zip(&rows[121][offset..offset + 13])
            {
                assert!((value - column.parse::<f64>().unwrap()).abs() < 5.1e-10);
            }
        }
        assert_eq!(rows[0][10], "joint_01_rad");
        assert_eq!(rows[1][0], "0");
        assert_eq!(rows[1][3], "");
        assert_eq!(rows[121][0], "120");
        assert_eq!(rows[121][1], "0.500000000000");
        assert_eq!(rows[121][3], "1");
        assert_eq!(rows[121][4], "2.000000000000");
        assert!(rows[121][8].parse::<f64>().unwrap() < 0.0007);
        let path = std::env::temp_dir().join(format!("mechalab-trace-{}.csv", Uuid::new_v4()));
        scene.trace.save(&path).unwrap();
        assert_eq!(
            scene.trace.save(&path).unwrap_err().kind(),
            std::io::ErrorKind::AlreadyExists
        );
        assert_eq!(std::fs::read_to_string(&path).unwrap(), scene.trace.csv);
        std::fs::remove_file(&path).unwrap();
        workbench.load_four_bar_demo();
        assert_eq!(workbench.scene.as_ref().unwrap().trace.samples, 1);
    }

    #[test]
    fn bundled_assembly_steps_and_draws_mechanism() {
        let mut workbench = AssemblyPhysicsWorkbench::default();
        workbench.open();
        workbench.step();
        let scene = workbench.scene.as_ref().unwrap();
        let frame = scene.world.frame();
        assert_eq!(frame.ticks, 1);
        assert_eq!(frame.bodies.len(), 4);
        let ctx = egui::Context::default();
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(720.0, 320.0));
        let mut frame_output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |root| paint(root.painter(), rect, &scene.inputs, &frame, 0.5, 1.0, false),
        );
        let primitives = ctx.tessellate(
            std::mem::take(&mut frame_output.shapes),
            frame_output.pixels_per_point,
        );
        frame_output.textures_delta.clear();
        assert!(!primitives.is_empty());
    }
}
