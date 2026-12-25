//! One-step CPU ridge forecasting from independently authored V2 episodes.
//! The training plan generates fresh, checked simulation datasets; no V1
//! relabelling, future metadata features, or hardware control.
use super::*;
use crate::{
    assembly_physics_workbench::simulate_articulated_training_episode,
    episode_sensors::EpisodeSensors,
};
use mecha_application::{
    native_assembly::{AssemblySnapshot, SolverSettings, read_saved},
    position_timeline::PositionTimeline,
};
use mecha_simulation::assembly_3d::JointKind;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Plan {
    version: u32,
    episodes: Vec<Case>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Case {
    id: String,
    family: String,
    split: String,
    timeline: String,
}

fn valid_name(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 64
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

// Ignore timing, gain/effort changes and repeated identical target poses.
// Retimed or retuned copies remain related even if renamed.
fn recipe_family(input: &AssemblySnapshot, timeline: &PositionTimeline) -> Result<String, String> {
    let data: serde_json::Value =
        serde_json::from_str(&timeline.binding_json(input)?).map_err(|e| e.to_string())?;
    let frames = data["frames"].as_array().ok_or("Missing timeline frames")?;
    let mut targets = Vec::new();
    for f in frames {
        let channels = f
            .get("targets")
            .and_then(|v| v.as_array())
            .ok_or("Missing timeline targets")?;
        let v = channels
            .iter()
            .map(|d| {
                if d.is_null() {
                    Ok(serde_json::Value::Null)
                } else {
                    d.get("target").cloned().ok_or("Missing target coordinate")
                }
            })
            .collect::<Result<Vec<_>, _>>()?;
        if targets.last() != Some(&v) {
            targets.push(v);
        }
    }
    Ok(hash(
        &serde_json::to_vec(&targets).map_err(|e| e.to_string())?,
    ))
}

fn read_v2(
    csv: &str,
    source: &str,
    profile: &str,
    settings: &str,
    timeline: &str,
    joint: usize,
    coordinate: Coordinate,
    expected: usize,
    sensor_contract: &mut Option<Vec<(String, String)>>,
) -> Result<Vec<Sample>, String> {
    let mut lines = csv.lines();
    let header: Vec<_> = lines
        .next()
        .ok_or("Missing V2 header")?
        .split(',')
        .collect();
    if header.len() > 1024
        || header
            .iter()
            .enumerate()
            .any(|(i, c)| c.is_empty() || header[..i].contains(c))
    {
        return Err("Invalid V2 columns".into());
    }
    let col = |n: &str| {
        header
            .iter()
            .position(|x| *x == n)
            .ok_or_else(|| format!("Missing V2 column {n}"))
    };
    let v = col("schema_version")?;
    let tick = col("tick")?;
    let ntick = col("next_tick")?;
    let time = col("time_s")?;
    let nexttime = col("next_time_s")?;
    let src = col("meta_source_sha256")?;
    let engine = col("meta_articulated_solver_profile")?;
    let config = col("meta_effective_solver_settings_sha256")?;
    let recipe = col("meta_replay_timeline_sha256")?;
    let obs_hash = col("meta_observation_sample_sha256")?;
    let next_hash = col("meta_next_sample_sha256")?;
    let tag = format!("{joint:02}");
    let qcol = col(&format!("obs_encoder_{tag}_position"))?;
    let ncol = col(&format!("next_obs_encoder_{tag}_position"))?;
    let unit = col(&format!("meta_encoder_{tag}_position_unit"))?;
    let mode = col(&format!("meta_encoder_{tag}_encoder_mode"))?;
    let action_unit = col(&format!("meta_action_joint_{tag}_position_unit"))?;
    let target = col(&format!("action_articulated_joint_{tag}_target_si"))?;
    let k = col(&format!("action_articulated_joint_{tag}_stiffness_si"))?;
    let d = col(&format!("action_articulated_joint_{tag}_damping_si"))?;
    let cap = col(&format!("action_articulated_joint_{tag}_effort_limit_si"))?;
    // Explicit allowlist. Provenance (especially future hash) is never used
    // in these features, nor are any next_obs_* values except the label.
    let imu = [
        "specific_force_sensor_x_m_s2",
        "specific_force_sensor_y_m_s2",
        "specific_force_sensor_z_m_s2",
        "gyro_sensor_x_rad_s",
        "gyro_sensor_y_rad_s",
        "gyro_sensor_z_rad_s",
    ]
    .map(|n| col(&format!("obs_imu_{n}")))
    .into_iter()
    .collect::<Result<Vec<_>, _>>()?;
    let sensor_cols = header
        .iter()
        .enumerate()
        .filter_map(|(i, h)| {
            (h.starts_with("meta_encoder_") || h.starts_with("meta_imu_")).then_some(i)
        })
        .collect::<Vec<_>>();
    let valid_sha = |s: &str| s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit());
    let mut prior: Option<(f64, f64, f64, String)> = None;
    let mut result = Vec::new();
    let mut rows = 0;
    for line in lines {
        rows += 1;
        let r: Vec<_> = line.split(',').collect();
        if rows > MAX_ROWS
            || r.len() != header.len()
            || r[v] != "2"
            || r[src] != source
            || r[engine] != profile
            || r[config] != settings
            || r[recipe] != timeline
            || r[unit] != coordinate.unit()
            || r[action_unit] != coordinate.unit()
            || r[mode] != coordinate.mode()
            || r[tick].parse::<usize>().ok() != Some(rows)
            || r[ntick].parse::<usize>().ok() != Some(rows + 1)
            || (number(r[time])? - rows as f64 / 240.).abs() > 1e-10
            || (number(r[nexttime])? - (rows + 1) as f64 / 240.).abs() > 1e-10
            || !valid_sha(r[obs_hash])
            || !valid_sha(r[next_hash])
        {
            return Err("V2 dataset identity, units, or tick contract mismatch".into());
        }
        let metadata = sensor_cols
            .iter()
            .map(|&i| (header[i].to_owned(), r[i].to_owned()))
            .collect::<Vec<_>>();
        if sensor_contract.as_ref().is_some_and(|p| *p != metadata) {
            return Err("Sensor channels changed across episodes".into());
        }
        if sensor_contract.is_none() {
            *sensor_contract = Some(metadata);
        }
        let q = number(r[qcol])?;
        let qn = number(r[ncol])?;
        let command = number(r[target])?;
        let gains = [number(r[k])?, number(r[d])?, number(r[cap])?];
        if gains[0] <= 0. || gains[1] < 0. || gains[2] <= 0. {
            return Err("Invalid motor command".into());
        }
        if let Some((prev_q, prev_next, prev_command, prev_hash)) = &prior {
            if (*prev_next - q).abs() > 1e-10 || prev_hash != r[obs_hash] {
                return Err("V2 sensor/recording continuity mismatch".into());
            }
            let velocity = coordinate.diff(q, *prev_q);
            let mut x = [0.; N];
            x[..7].copy_from_slice(&[
                if coordinate == Coordinate::Rotary {
                    q.sin()
                } else {
                    q
                },
                velocity,
                coordinate.diff(command, q),
                if coordinate == Coordinate::Rotary {
                    q.cos()
                } else {
                    command - *prev_command
                },
                gains[0],
                gains[1],
                gains[2],
            ]);
            for (i, &c) in imu.iter().enumerate() {
                x[7 + i] = number(r[c])?;
            }
            result.push(Sample {
                x,
                companion: [0.; 7],
                intermediate_motion: false,
                position: q,
                next_position: qn,
                delta: coordinate.diff(qn, q),
                previous_delta: velocity,
            });
        }
        prior = Some((q, qn, command, r[next_hash].into()));
    }
    if rows != expected || result.is_empty() {
        return Err("V2 episode length mismatch".into());
    }
    Ok(result)
}

pub fn train_articulated(
    project: &Path,
    settings_path: &Path,
    sensor_path: &Path,
    plan_path: &Path,
    joint: usize,
    output: &Path,
) -> Result<serde_json::Value, String> {
    if output.exists() {
        return Err("Choose a new model output directory".into());
    }
    let settings = SolverSettings::load(settings_path)?;
    let profile = settings.profile();
    if profile.is_legacy() || !profile.motors() {
        return Err("Select one articulated motor solver".into());
    }
    let (floor, friction) = (
        settings.assumptions().floor,
        settings.assumptions().friction,
    );
    let input = settings.apply_to(&read_saved(project, None, 1.)?)?;
    let source = input.saved_sha256.as_deref().ok_or("Saved CAD required")?;
    let settings_sha = hash(
        SolverSettings::from_snapshot(&input, floor, friction, profile)?
            .binding_json()?
            .as_bytes(),
    );
    let sensor_config = EpisodeSensors::load(&input, sensor_path)?;
    let (mount, mounts) = sensor_config.mounts(&input)?;
    let idx = joint.checked_sub(1).ok_or("Joint indices start at one")?;
    let coordinate = match input.joints.get(idx).ok_or("Unknown joint")?.1.kind {
        JointKind::Prismatic { .. } => Coordinate::Linear,
        JointKind::Revolute { .. } => Coordinate::Rotary,
        JointKind::Fixed => return Err("Choose a movable joint".into()),
    };
    if !mounts.iter().any(|m| m.joint_index == idx) {
        return Err("Selected joint needs an encoder".into());
    }
    let plan_bytes = read_bounded(plan_path, 256 * 1024)?;
    let plan: Plan = serde_json::from_slice(&plan_bytes).map_err(|e| e.to_string())?;
    if plan.version != 1 || !(3..=32).contains(&plan.episodes.len()) {
        return Err("Training plan needs 3 to 32 episodes".into());
    }
    let parent = plan_path.parent().unwrap_or(Path::new("."));
    let mut ids = BTreeSet::new();
    let mut recipes = BTreeSet::new();
    let mut families = BTreeMap::new();
    let mut shapes = BTreeMap::new();
    let mut shape_families = BTreeMap::new();
    let mut prepared = Vec::new();
    for c in plan.episodes {
        if !valid_name(&c.id)
            || !valid_name(&c.family)
            || !ids.insert(c.id.clone())
            || !["train", "validation", "test"].contains(&c.split.as_str())
            || !c.timeline.strip_suffix(".json").is_some_and(valid_name)
        {
            return Err("Invalid plan case or relative timeline filename".into());
        }
        let timeline = PositionTimeline::load(&input, &parent.join(&c.timeline))?;
        if timeline.last_tick() < 34 || timeline.sample_at(&input, 0)?[idx].is_none() {
            return Err("Each episode must drive the selected joint for at least 34 ticks".into());
        }
        let recipe = hash(timeline.binding_json(&input)?.as_bytes());
        same_group(&mut families, &c.family, &c.split)?;
        let shape = recipe_family(&input, &timeline)?;
        same_group(&mut shapes, &shape, &c.split)?;
        if shape_families
            .insert(shape, c.family.clone())
            .is_some_and(|f| f != c.family)
        {
            return Err("Related target recipes must share one family name.".into());
        }
        if !recipes.insert(recipe.clone()) {
            return Err("Duplicate exact timeline is not independent training data".into());
        }
        prepared.push((c, timeline, recipe));
    }
    for split in ["train", "validation", "test"] {
        if !prepared.iter().any(|(c, _, _)| c.split == split) {
            return Err("Require separate train, validation and test families".into());
        }
    }
    let mut sensor_contract = None;
    let mut episodes = Vec::new();
    let mut per_input = BTreeMap::new();
    for (case, timeline, recipe) in prepared {
        let data = simulate_articulated_training_episode(
            &input,
            floor,
            friction,
            profile,
            &timeline,
            mount,
            mounts.clone(),
        )?;
        let samples = read_v2(
            data.csv(),
            source,
            profile.engine(),
            &settings_sha,
            &recipe,
            joint,
            coordinate,
            data.transitions,
            &mut sensor_contract,
        )?;
        per_input.insert(case.id.clone(),json!({"timeline_sha256":recipe,"dataset_sha256":hash(data.csv().as_bytes()),"transitions":data.transitions}));
        episodes.push(Episode {
            id: case.id,
            family: case.family,
            split: case.split,
            samples,
        });
    }
    let model = fit(
        episodes
            .iter()
            .filter(|e| e.split == "train")
            .flat_map(|e| e.samples.iter().cloned()),
        false,
    )?;
    let mut split_scores = BTreeMap::<String, Metrics>::new();
    let mut family_scores = BTreeMap::<String, (String, Metrics)>::new();
    let mut episode_reports = Vec::new();
    for e in &episodes {
        let mut metrics = Metrics::default();
        let split = split_scores.entry(e.split.clone()).or_default();
        let family = family_scores
            .entry(e.family.clone())
            .or_insert_with(|| (e.split.clone(), Metrics::default()));
        for s in &e.samples {
            let raw = model.predict(s);
            if !raw.is_finite() {
                return Err("Nonfinite forecast".into());
            }
            let (guarded, fallback) = model.guarded(s, raw);
            for m in [&mut metrics, &mut *split, &mut family.1] {
                m.observe(s, raw, guarded, fallback, coordinate);
            }
        }
        episode_reports.push(json!({"id":e.id,"family":e.family,"split":e.split,"metrics":metrics.json(coordinate),"input":per_input[&e.id]}));
    }
    let test = &split_scores["test"];
    if test.moving.n == 0 {
        return Err("Held-out families must contain movement".into());
    }
    let split_reports = split_scores
        .iter()
        .map(|(s, m)| (s.clone(), m.json(coordinate)))
        .collect::<BTreeMap<_, _>>();
    let family_reports = family_scores
        .iter()
        .map(|(f, (s, m))| json!({"family":f,"split":s,"metrics":m.json(coordinate)}))
        .collect::<Vec<_>>();
    let family_counts = ["train", "validation", "test"]
        .map(|s| (s, families.values().filter(|v| v.as_str() == s).count()))
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let worst=family_scores.iter().filter(|(_, (s,m))|s=="test" && m.moving.n>0).max_by(|a,b|
        (a.1.1.moving.guarded_sq/a.1.1.moving.n as f64).total_cmp(&(b.1.1.moving.guarded_sq/b.1.1.moving.n as f64))
    ).map(|(f,(_,m))|json!({"family":f,"guarded_moving_rmse":(m.moving.guarded_sq/m.moving.n as f64).sqrt()}));
    let contract = sensor_contract.ok_or("Missing sensor contract")?;
    let mut coefficients = serde_json::to_value(model).map_err(|e| e.to_string())?;
    if coordinate == Coordinate::Rotary {
        let map = coefficients.as_object_mut().ok_or("Invalid model object")?;
        let intercept = map.remove("intercept_m").ok_or("Missing intercept")?;
        map.insert("intercept_rad".into(), intercept);
    }
    let model_record = json!({
        "format":"mechalab_articulated_forecast_v2","schema_version":2,"sample_rate_hz":240,
        "engine":profile.engine(),"source_sha256":source,"effective_solver_settings_sha256":settings_sha,
        "sensor_contract":contract,"joint_index":joint,"coordinate_unit":coordinate.unit(),"horizon_ticks":1,
        "features":coordinate.features(),"ridge":RIDGE,"guard":"train envelope +/- 5 percent plus 1e-8; previous delta fallback",
        "model":coefficients,
    });
    let report = json!({
        "format":"mechalab_articulated_training_report_v2","engine":profile.engine(),"source_sha256":source,
        "effective_solver_settings_sha256":settings_sha,"plan_sha256":hash(&plan_bytes),"joint_index":joint,
        "position_unit":coordinate.unit(),"horizon_ticks":1,"families":family_counts,"scores":split_reports,
        "per_family":family_reports,"per_episode":episode_reports,"worst_test_family":worst,
        "qualification":"One-step simulated encoder forecast only. Features use current observations, previous delta and origin command; no future labels or provenance. No hardware or closed-loop qualification."
    });
    std::fs::create_dir(output).map_err(|e| e.to_string())?;
    let files = [
        ("model.json", model_record),
        ("report.json", report.clone()),
    ];
    for (name, value) in files {
        let result = (|| -> Result<(), String> {
            let bytes = serde_json::to_vec_pretty(&value).map_err(|e| e.to_string())?;
            let mut f = std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(output.join(name))
                .map_err(|e| e.to_string())?;
            f.write_all(&bytes).map_err(|e| e.to_string())
        })();
        if let Err(e) = result {
            let _ = std::fs::remove_file(output.join("model.json"));
            let _ = std::fs::remove_file(output.join("report.json"));
            let _ = std::fs::remove_dir(output);
            return Err(e);
        }
    }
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
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_train_independent_motion_families() {
        let folder = std::path::PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap(),
        );
        let project = folder.join("assembly.json");
        let input = read_saved(&project, None, 1.).unwrap();
        let assumptions = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = assumptions.apply_to(&input).unwrap();
        let profile = SolverProfile::ArticulatedFloorMotors;
        let friction = assumptions.friction;
        let temp = std::env::temp_dir().join(format!("mecha-art-learn-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let settings = temp.join("settings.json");
        SolverSettings::from_snapshot(&input, true, friction, profile)
            .unwrap()
            .save_new(&settings)
            .unwrap();
        let sensors = temp.join("sensors.json");
        let mount = ImuMount::from_euler_degrees(2, [0.; 3], [0.; 3]).unwrap();
        let encoders = vec![EncoderMount {
            joint_index: 1,
            resolution: Resolution::Linear {
                metres_per_count: 0.00001,
            },
        }];
        EpisodeSensors::new(&input, mount, &encoders)
            .unwrap()
            .save_new(&sensors)
            .unwrap();
        let commands = |q: f64| {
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
        let schedules = [
            ("train_a", "train", [0.22, -0.12, 0.08, 0.0]),
            ("train_b", "train", [-0.25, 0.17, -0.04, 0.1]),
            ("train_c", "train", [0.12, 0.28, -0.2, -0.1]),
            ("train_d", "train", [-0.15, -0.3, 0.25, 0.12]),
            ("val_a", "validation", [0.19, -0.16, 0.11, -0.03]),
            ("val_b", "validation", [-0.22, 0.15, 0.22, -0.09]),
            ("test_a", "test", [0.24, 0.08, -0.18, 0.03]),
            ("test_b", "test", [-0.18, 0.27, -0.07, -0.13]),
        ];
        let mut cases = Vec::new();
        for (id, split, targets) in schedules {
            let mut timeline = PositionTimeline::new(&input, &commands(0.)).unwrap();
            timeline.append(&input, 100, &commands(0.)).unwrap();
            for (tick, target) in [180, 300, 420, 540].into_iter().zip(targets) {
                timeline.append(&input, tick, &commands(target)).unwrap();
            }
            let name = format!("{id}.json");
            timeline.save_new(&input, &temp.join(&name)).unwrap();
            cases.push(json!({"id":id,"family":id,"split":split,"timeline":name}));
        }
        let plan = temp.join("plan.json");
        std::fs::write(
            &plan,
            serde_json::to_vec(&json!({"version":1,"episodes":cases})).unwrap(),
        )
        .unwrap();
        let output = temp.join("trained");
        let report = train_articulated(&project, &settings, &sensors, &plan, 2, &output).unwrap();
        assert_eq!(
            report["families"],
            json!({"train":4,"validation":2,"test":2})
        );
        assert_eq!(report["scores"]["test"]["all"]["samples"], 1076);
        let moving = report["scores"]["test"]["moving"]["samples"]
            .as_u64()
            .unwrap();
        assert!(moving > 100);
        let scores = &report["scores"]["test"]["moving"];
        assert!(
            scores["guarded_rmse_m"].as_f64().unwrap()
                < scores["constant_velocity_rmse_m"].as_f64().unwrap()
        );
        println!("ARTICULATED_LEARN_TEST {}", report["scores"]["test"]);
        println!("ARTICULATED_LEARN_WORST {}", report["worst_test_family"]);
        let record: serde_json::Value =
            serde_json::from_slice(&std::fs::read(output.join("model.json")).unwrap()).unwrap();
        assert_eq!(record["format"], "mechalab_articulated_forecast_v2");
        assert_eq!(record["engine"], profile.engine());
        assert_eq!(record["schema_version"], 2);
        assert_eq!(record["model"]["weights"].as_array().unwrap().len(), N);
        assert!(
            record["model"]["weights"]
                .as_array()
                .unwrap()
                .iter()
                .any(|v| v.as_f64().unwrap().abs() > 1e-12)
        );
        assert!(SavedForecast::load(&output.join("model.json")).is_err());
        assert!(train_articulated(&project, &settings, &sensors, &plan, 2, &output).is_err());
        // A renamed retimed train episode cannot leak into test.
        let mut leak = cases.clone();
        let t = PositionTimeline::load(&input, &temp.join("train_a.json")).unwrap();
        let mut initial = t.sample_at(&input, 0).unwrap();
        initial[1].as_mut().unwrap().stiffness = 90.;
        let mut retuned = PositionTimeline::new(&input, &initial).unwrap();
        for tick in t.ticks().skip(1) {
            let mut commands = t.sample_at(&input, tick).unwrap();
            commands[1].as_mut().unwrap().stiffness = 90.;
            retuned.append(&input, tick, &commands).unwrap();
        }
        assert_eq!(
            recipe_family(&input, &t).unwrap(),
            recipe_family(&input, &retuned).unwrap()
        );
        assert_ne!(
            t.binding_json(&input).unwrap(),
            retuned.binding_json(&input).unwrap()
        );
        t.retimed(&input, 125)
            .unwrap()
            .save_new(&input, &temp.join("tempo.json"))
            .unwrap();
        leak.push(
            json!({"id":"renamed","family":"fake_test","split":"test","timeline":"tempo.json"}),
        );
        let bad = temp.join("leak.json");
        std::fs::write(
            &bad,
            serde_json::to_vec(&json!({"version":1,"episodes":leak})).unwrap(),
        )
        .unwrap();
        let rejected = temp.join("rejected");
        assert!(
            train_articulated(&project, &settings, &sensors, &bad, 2, &rejected)
                .err()
                .unwrap()
                .contains("across splits")
        );
        assert!(!rejected.exists());
        // A changed final supervised label is not a feature, even when
        // provenance strings are present in the input table.
        let data = simulate_articulated_training_episode(
            &input, true, friction, profile, &t, mount, encoders,
        )
        .unwrap();
        let settings_sha = hash(
            SolverSettings::from_snapshot(&input, true, friction, profile)
                .unwrap()
                .binding_json()
                .unwrap()
                .as_bytes(),
        );
        let timeline_sha = hash(t.binding_json(&input).unwrap().as_bytes());
        let source = input.saved_sha256.as_deref().unwrap();
        let parse = |csv: &str| {
            read_v2(
                csv,
                source,
                profile.engine(),
                &settings_sha,
                &timeline_sha,
                2,
                Coordinate::Linear,
                data.transitions,
                &mut None,
            )
        };
        let original = parse(data.csv()).unwrap();
        let mut lines: Vec<String> = data.csv().lines().map(str::to_owned).collect();
        let column = lines[0]
            .split(',')
            .position(|v| v == "next_obs_encoder_02_position")
            .unwrap();
        let last = lines.len() - 1;
        let mut row: Vec<&str> = lines[last].split(',').collect();
        let changed = format!("{:.12}", row[column].parse::<f64>().unwrap() + 0.001);
        row[column] = &changed;
        lines[last] = row.join(",");
        let mutated = parse(&lines.join("\n")).unwrap();
        assert_eq!(original.last().unwrap().x, mutated.last().unwrap().x);
        assert_ne!(
            original.last().unwrap().delta,
            mutated.last().unwrap().delta
        );
        assert!(
            read_v2(
                data.csv(),
                source,
                "rapier3d-f64-articulated-motors-v1",
                &settings_sha,
                &timeline_sha,
                2,
                Coordinate::Linear,
                data.transitions,
                &mut None
            )
            .is_err()
        );
        std::fs::remove_dir_all(temp).unwrap();
    }
}
