//! Small CPU residual forecast for delayed, quantized sensor observations.
//! Generated schema-3 episodes only, independently authored family splits.
use super::*;
use crate::{
    assembly_physics_workbench::simulate_measured_training_episode,
    encoder_measurement::EncoderErrorProfile, imu_noise::NoiseProfile, training_dataset::Table,
};

const WIDTH: usize = 17;
const AXES: [&str; 6] = [
    "specific_force_sensor_x_m_s2",
    "specific_force_sensor_y_m_s2",
    "specific_force_sensor_z_m_s2",
    "gyro_sensor_x_rad_s",
    "gyro_sensor_y_rad_s",
    "gyro_sensor_z_rad_s",
];
const FEATURES: [&str; WIDTH] = [
    "measured_position_or_sin",
    "cos_rotary_or_zero",
    "command_error_si",
    "distinct_acquisition_velocity_si",
    "measurement_age_s",
    "fresh",
    "velocity_valid",
    "stiffness_si",
    "damping_si",
    "effort_limit_si",
    "measured_imu_ax",
    "measured_imu_ay",
    "measured_imu_az",
    "measured_imu_wx",
    "measured_imu_wy",
    "measured_imu_wz",
    "age_compensated_extrapolation_si",
];
struct Row {
    sample: Option<Sample>,
    fresh: bool,
    velocity_valid: bool,
}
struct AgeEpisode {
    id: String,
    family: String,
    split: String,
    input: serde_json::Value,
    rows: Vec<Row>,
}
fn parse_bit(x: &str) -> Result<bool, String> {
    match x {
        "0" => Ok(false),
        "1" => Ok(true),
        _ => Err("Invalid measured availability flag".into()),
    }
}
/// Inputs are freshly generated from the validated replay, not arbitrary
/// uploaded tables. An explicit allowlist separates all features and labels.
fn read_rows(csv: &str, joint: usize, coordinate: Coordinate) -> Result<Vec<Row>, String> {
    let table = Table::parse(csv, 7199)?;
    let version = table.col("schema_version")?;
    let tick = table.col("tick")?;
    let endpoint = table.col("label_tick")?;
    let tag = format!("obs_measured_encoder_{joint:02}");
    let col = |suffix: &str| table.col(&format!("{tag}_{suffix}"));
    let available = col("available")?;
    let fresh = col("fresh")?;
    let age = col("age_ticks")?;
    let ac = col("acquisition_tick")?;
    let position = col("position")?;
    let velocity_valid = col("velocity_valid")?;
    let velocity = col("velocity_si")?;
    let status = col("status")?;
    let target = table.col(&format!("action_articulated_joint_{joint:02}_target_si"))?;
    let k = table.col(&format!("action_articulated_joint_{joint:02}_stiffness_si"))?;
    let d = table.col(&format!("action_articulated_joint_{joint:02}_damping_si"))?;
    let cap = table.col(&format!(
        "action_articulated_joint_{joint:02}_effort_limit_si"
    ))?;
    let imu = AXES
        .map(|a| table.col(&format!("obs_measured_imu_{a}")))
        .into_iter()
        .collect::<Result<Vec<_>, _>>()?;
    let label = table.col(&format!("label_ideal_encoder_{joint:02}_position"))?;
    let mut rows = Vec::new();
    for (i, r) in table.rows.iter().enumerate() {
        let t = i + 1;
        if r[version] != "3"
            || r[tick].parse::<usize>().ok() != Some(t)
            || r[endpoint].parse::<usize>().ok() != Some(t + 1)
        {
            return Err("Invalid age-aware transition identity".into());
        }
        let a = parse_bit(r[available])?;
        let f = parse_bit(r[fresh])?;
        let v = parse_bit(r[velocity_valid])?;
        if !a {
            if f || v
                || r[status] != "unavailable"
                || [age, ac, position, velocity]
                    .iter()
                    .any(|&i| !r[i].is_empty())
            {
                return Err("Unavailable measurement contains fabricated history".into());
            }
            rows.push(Row {
                sample: None,
                fresh: false,
                velocity_valid: false,
            });
            continue;
        }
        if r[status] != if f { "fresh" } else { "held" } {
            return Err("Invalid encoder status".into());
        }
        let age_ticks = r[age].parse::<usize>().map_err(|_| "Invalid encoder age")?;
        let capture = r[ac]
            .parse::<usize>()
            .map_err(|_| "Invalid acquisition tick")?;
        if capture.checked_add(age_ticks) != Some(t) || age_ticks > 479 {
            return Err("Noncausal encoder acquisition".into());
        }
        let q = number(r[position])?;
        let vel = if v {
            number(r[velocity])?
        } else {
            if !r[velocity].is_empty() {
                return Err("Invalid missing velocity".into());
            }
            0.
        };
        let command = number(r[target])?;
        let gain = [number(r[k])?, number(r[d])?, number(r[cap])?];
        if gain[0] <= 0. || gain[1] < 0. || gain[2] <= 0. {
            return Err("Invalid next authored motor action".into());
        }
        let projection = vel * (age_ticks + 1) as f64 / 240.;
        let features = [
            if coordinate == Coordinate::Rotary {
                q.sin()
            } else {
                q
            },
            if coordinate == Coordinate::Rotary {
                q.cos()
            } else {
                0.
            },
            coordinate.diff(command, q),
            vel,
            age_ticks as f64 / 240.,
            usize::from(f) as f64,
            usize::from(v) as f64,
            gain[0],
            gain[1],
            gain[2],
            number(r[imu[0]])?,
            number(r[imu[1]])?,
            number(r[imu[2]])?,
            number(r[imu[3]])?,
            number(r[imu[4]])?,
            number(r[imu[5]])?,
            projection,
        ];
        let mut x = [0.; N];
        x.copy_from_slice(&features[..N]);
        let mut companion = [0.; 7];
        companion[..WIDTH - N].copy_from_slice(&features[N..]);
        // Absolute ideal endpoint is solely a training/test target; the
        // displacement origin is the last delivered noisy acquisition.
        let endpoint = number(r[label])?;
        let delta = coordinate.diff(endpoint, q);
        let sample = Sample {
            x,
            companion,
            intermediate_motion: false,
            position: q,
            next_position: endpoint,
            delta,
            previous_delta: coordinate.diff(projection, 0.),
        };
        rows.push(Row {
            sample: Some(sample),
            fresh: f,
            velocity_valid: v,
        });
    }
    Ok(rows)
}

fn fitted(episodes: &[AgeEpisode], coordinate: Coordinate) -> Result<Model, String> {
    fit_width(
        episodes
            .iter()
            .filter(|e| e.split == "train")
            .flat_map(|e| e.rows.iter().filter_map(|r| r.sample.clone()))
            .map(move |mut s| {
                // Learn residual relative to delay-compensated constant velocity.
                s.delta = coordinate.diff(s.delta, s.previous_delta);
                s
            }),
        WIDTH,
    )
}

#[derive(Default)]
struct Score {
    total: usize,
    abstained: usize,
    all: Errors,
    fresh: Errors,
    held: Errors,
    no_velocity: Errors,
}
impl Score {
    fn add(&mut self, row: &Row, model: &Model, c: Coordinate) -> Result<(), String> {
        self.total += 1;
        let Some(s) = &row.sample else {
            self.abstained += 1;
            return Ok(());
        };
        let prediction = c.diff(model.predict(s) + s.previous_delta, 0.);
        if !prediction.is_finite() {
            return Err("Nonfinite age-aware prediction".into());
        }
        let (guarded, fallback) = model.guarded(s, prediction);
        self.all.observe(s, prediction, guarded, fallback, c);
        if row.fresh {
            self.fresh.observe(s, prediction, guarded, fallback, c);
        } else {
            self.held.observe(s, prediction, guarded, fallback, c);
        }
        if !row.velocity_valid {
            self.no_velocity
                .observe(s, prediction, guarded, fallback, c);
        }
        Ok(())
    }
    fn json(&self, c: Coordinate) -> serde_json::Value {
        json!({"origins":self.total,"abstained_unavailable":self.abstained,"all":self.all.json(c),
            "fresh":self.fresh.json(c),"held":self.held.json(c),"no_distinct_velocity":self.no_velocity.json(c)})
    }
}
fn derived_seed(seed: u64, domain: &str, case: &ArticulatedCase) -> u64 {
    let mut h = Sha256::new();
    h.update(b"mechalab-age-model-seed-v1\0");
    h.update(seed.to_le_bytes());
    for x in [domain, &case.split, &case.id] {
        h.update((x.len() as u64).to_le_bytes());
        h.update(x.as_bytes());
    }
    u64::from_le_bytes(h.finalize()[..8].try_into().unwrap())
}

pub fn train_age_aware(
    project: &Path,
    settings: &Path,
    sensors: &Path,
    plan: &Path,
    imu_profile: &Path,
    encoder_profile: &Path,
    joint: usize,
    output: &Path,
) -> Result<serde_json::Value, String> {
    if output.exists() {
        return Err("Choose a new age-aware study report".into());
    }
    let noise = NoiseProfile::load(imu_profile)?;
    let enc = EncoderErrorProfile::load(encoder_profile)?;
    let paths = ArticulatedInputs {
        project: project.into(),
        settings: settings.into(),
        sensors: sensors.into(),
    };
    let setup = load_setup(&paths)?;
    let coordinate = setup
        .info
        .choices
        .iter()
        .find(|c| c.index == joint)
        .ok_or("Select an encoder-equipped joint")?
        .coordinate;
    let idx = joint.checked_sub(1).ok_or("Joint index starts at one")?;
    let (cases, plan_sha) = load_articulated_plan(plan)?;
    let control = TrainingControl::default();
    let (prepared, families) = prepare_cases(&setup.input, cases, idx, &control)?;
    let mut seen_imu = BTreeSet::new();
    let mut seen_enc = BTreeSet::new();
    let mut episodes = Vec::new();
    for (case, timeline, recipe, authored) in prepared {
        let mut np = noise.clone();
        np.seed = derived_seed(noise.seed, "imu", &case);
        let mut ep = enc.clone();
        ep.seed = derived_seed(enc.seed, "encoder", &case);
        if !seen_imu.insert(np.seed) || !seen_enc.insert(ep.seed) {
            return Err("Repeated measurement seed".into());
        }
        let data = simulate_measured_training_episode(
            &setup.input,
            setup.floor,
            setup.friction,
            setup.profile,
            &timeline,
            setup.mount,
            setup.mounts.clone(),
            np.clone(),
            ep.clone(),
            &|| false,
        )?;
        let rows = read_rows(data.csv(), joint, coordinate)?;
        if rows.len() != data.transitions {
            return Err("Age-aware recording incomplete".into());
        }
        episodes.push(AgeEpisode{id:case.id,family:case.family,split:case.split,
            input:json!({"recipe_sha256":recipe,"authored_sha256":authored,"dataset_sha256":hash(data.csv().as_bytes()),"imu_seed":np.seed,"encoder_seed":ep.seed,"transitions":data.transitions}),rows});
    }
    let model = fitted(&episodes, coordinate)?;
    let mut splits = BTreeMap::<String, Score>::new();
    let mut per_episode = Vec::new();
    for e in &episodes {
        let mut score = Score::default();
        let split = splits.entry(e.split.clone()).or_default();
        for row in &e.rows {
            score.add(row, &model, coordinate)?;
            split.add(row, &model, coordinate)?;
        }
        per_episode.push(json!({"id":e.id,"family":e.family,"split":e.split,"input":e.input,"metrics":score.json(coordinate)}));
    }
    if splits["test"].all.n == 0 || splits["validation"].all.n == 0 {
        return Err("Held-out episodes have no delivered encoder observations".into());
    }
    let mut coefficients = serde_json::to_value(&model).map_err(|e| e.to_string())?;
    if coordinate == Coordinate::Rotary {
        let map = coefficients.as_object_mut().ok_or("Invalid model object")?;
        let intercept = map.remove("intercept_m").ok_or("Missing intercept")?;
        map.insert("intercept_rad".into(), intercept);
    }
    let scores = splits
        .iter()
        .map(|(k, v)| (k.clone(), v.json(coordinate)))
        .collect::<BTreeMap<_, _>>();
    let report = json!({"format":"mechalab_age_aware_forecast_study_v1","schema_version":3,
        "source_sha256":setup.info.source,"engine":setup.info.engine,"effective_solver_settings_sha256":setup.info.settings_sha,"sensor_setup_sha256":setup.info.sensor_sha,
        "plan_sha256":plan_sha,"joint_index":joint,"position_unit":coordinate.unit(),"sample_rate_hz":240,"horizon_ticks":1,
        "families":families,"imu_profile":noise,"encoder_profile":enc,"features":FEATURES,"ridge":RIDGE,
        "model":{"kind":"linear_ridge_residual_of_age_compensated_velocity","coefficients":coefficients},
        "scores":scores,"episodes":per_episode,
        "qualification":"Offline simulated absolute endpoint estimation, not true-position input or hardware control. Constant velocity projects from last delivered acquisition through its age plus one tick; missing velocity holds last. Unavailable readings abstain. Train-only normalization, guard and residual fit; no held-out tuning."});
    save_output(
        output,
        &serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?,
    )?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::native_assembly::{AssemblySettings, SolverProfile};
    use mecha_simulation::{
        assembly_3d::PositionDrive,
        virtual_encoder::{EncoderMount, Resolution},
        virtual_imu::ImuMount,
    };

    #[test]
    fn heldout_labels_do_not_affect_fit_and_unavailable_rows_abstain() {
        let make = |split: &str| AgeEpisode {
            id: split.into(),
            family: split.into(),
            split: split.into(),
            input: json!(null),
            rows: std::iter::once(Row {
                sample: None,
                fresh: false,
                velocity_valid: false,
            })
            .chain((0..64).map(|i| {
                let mut x = [0.; N];
                x[0] = i as f64 / 1000.;
                Row {
                    fresh: i % 4 == 0,
                    velocity_valid: true,
                    sample: Some(Sample {
                        x,
                        companion: [0.; 7],
                        intermediate_motion: false,
                        position: 0.,
                        next_position: 0.0005,
                        delta: 0.0005,
                        previous_delta: 0.0002,
                    }),
                }
            }))
            .collect(),
        };
        let mut episodes = vec![make("train"), make("validation"), make("test")];
        let m = fitted(&episodes, Coordinate::Linear).unwrap();
        let before = serde_json::to_value(&m).unwrap();
        for ep in episodes.iter_mut().filter(|e| e.split != "train") {
            for r in &mut ep.rows {
                if let Some(s) = &mut r.sample {
                    s.delta = 10.;
                    s.x[0] = 9.;
                }
            }
        }
        assert_eq!(
            before,
            serde_json::to_value(fitted(&episodes, Coordinate::Linear).unwrap()).unwrap()
        );
        let mut score = Score::default();
        for r in &episodes[2].rows {
            score.add(r, &m, Coordinate::Linear).unwrap();
        }
        assert_eq!(score.total, 65);
        assert_eq!(score.abstained, 1);
        assert_eq!(score.all.n, 64);
        assert_eq!(score.fresh.n + score.held.n, 64);
        assert_eq!(score.all.fallback_samples, 64);
    }

    #[test]
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_age_aware_training() {
        let folder = std::path::PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap(),
        );
        let project = folder.join("assembly.json");
        let base = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = base
            .apply_to(&read_saved(&project, None, 1.).unwrap())
            .unwrap();
        let temp = std::env::temp_dir().join(format!("age-aware-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let settings = temp.join("settings.json");
        SolverSettings::from_snapshot(
            &input,
            true,
            base.friction,
            SolverProfile::ArticulatedFloorMotors,
        )
        .unwrap()
        .save_new(&settings)
        .unwrap();
        let sensors = temp.join("sensors.json");
        let mount = ImuMount::from_euler_degrees(2, [0.01, 0.002, 0.003], [10., 20., 30.]).unwrap();
        EpisodeSensors::new(
            &input,
            mount,
            &[EncoderMount {
                joint_index: 1,
                resolution: Resolution::Linear {
                    metres_per_count: 0.00001,
                },
            }],
        )
        .unwrap()
        .save_new(&sensors)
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
        for (id, split, targets) in [
            ("train_a", "train", [0.24, -0.18, 0.07]),
            ("train_b", "train", [-0.22, 0.25, -0.12]),
            ("train_c", "train", [0.12, 0.21, -0.19]),
            ("validation", "validation", [0.18, -0.14, 0.09]),
            ("test_a", "test", [0.20, 0.03, -0.16]),
            ("test_b", "test", [-0.19, 0.15, -0.09]),
        ] {
            let mut t = PositionTimeline::new(&input, &commands(0.)).unwrap();
            t.append(&input, 60, &commands(0.)).unwrap();
            for (tick, target) in [120, 180, 240].into_iter().zip(targets) {
                t.append(&input, tick, &commands(target)).unwrap();
            }
            let file = format!("{id}.json");
            t.save_new(&input, &temp.join(&file)).unwrap();
            cases.push(json!({"id":id,"family":id,"split":split,"timeline":file}));
        }
        let plan = temp.join("plan.json");
        std::fs::write(
            &plan,
            serde_json::to_vec(&json!({"version":1,"episodes":cases})).unwrap(),
        )
        .unwrap();
        let imu = temp.join("imu.json");
        std::fs::write(&imu,serde_json::to_vec(&json!({"version":1,"seed":42,"accel_bias_m_s2":[0.1,-0.05,0.02],"accel_uniform_half_width_m_s2":[0.03,0.03,0.03],"gyro_bias_rad_s":[0.002,-0.003,0.001],"gyro_uniform_half_width_rad_s":[0.01,0.01,0.01]})).unwrap()).unwrap();
        let encoder = temp.join("encoder.json");
        std::fs::write(&encoder,serde_json::to_vec(&json!({"version":1,"seed":23,"sample_period_ticks":4,"delay_ticks":3,"bias_counts":-2,"noise_half_width_counts":3})).unwrap()).unwrap();
        let output = temp.join("age-study.json");
        let repeat = temp.join("age-repeat.json");
        let before = std::fs::read(&project).unwrap();
        let result = train_age_aware(
            &project, &settings, &sensors, &plan, &imu, &encoder, 2, &output,
        )
        .unwrap();
        assert_eq!(result["format"], "mechalab_age_aware_forecast_study_v1");
        assert_eq!(
            result["model"]["coefficients"]["weights"]
                .as_array()
                .unwrap()
                .len(),
            WIDTH
        );
        let test = &result["scores"]["test"];
        assert_eq!(test["origins"], 478);
        assert_eq!(test["abstained_unavailable"], 4);
        assert_eq!(test["all"]["samples"], 474);
        assert_eq!(
            test["fresh"]["samples"].as_u64().unwrap() + test["held"]["samples"].as_u64().unwrap(),
            474
        );
        assert_eq!(result["scores"]["train"]["origins"], 717);
        let mut imu_seeds = BTreeSet::new();
        let mut encoder_seeds = BTreeSet::new();
        for e in result["episodes"].as_array().unwrap() {
            assert!(imu_seeds.insert(e["input"]["imu_seed"].as_u64().unwrap()));
            assert!(encoder_seeds.insert(e["input"]["encoder_seed"].as_u64().unwrap()));
        }
        assert_eq!(
            result,
            train_age_aware(
                &project, &settings, &sensors, &plan, &imu, &encoder, 2, &repeat
            )
            .unwrap()
        );
        assert_eq!(
            std::fs::read(&output).unwrap(),
            std::fs::read(&repeat).unwrap()
        );
        assert!(
            train_age_aware(
                &project, &settings, &sensors, &plan, &imu, &encoder, 2, &output
            )
            .is_err()
        );
        assert!(SavedArticulatedForecast::load(&output).is_err());
        assert_eq!(std::fs::read(&project).unwrap(), before);
        println!("AGE_AWARE_TEST {test}");
        println!("AGE_AWARE_VALIDATION {}", result["scores"]["validation"]);
        std::fs::remove_dir_all(temp).unwrap();
    }
}
