//! Explicit research study: fit on clean + noisy TRAIN origins only, then
//! compare with the identical clean-only fit on independent validation/test
//! motion families and independently keyed sensor errors.
use super::super::imu_robustness::NoiseProfile;
use super::*;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(in crate::training_baseline::articulated) struct AugmentationSpec {
    version: u32,
    seed: u64,
    pub(in crate::training_baseline::articulated) train_copies: usize,
    evaluation_copies: usize,
    accel_bias_half_width_m_s2: [f64; 3],
    accel_noise_half_width_m_s2: [f64; 3],
    gyro_bias_half_width_rad_s: [f64; 3],
    gyro_noise_half_width_rad_s: [f64; 3],
}

impl AugmentationSpec {
    pub(in crate::training_baseline::articulated) fn validate(&self) -> Result<(), String> {
        if self.version != 1
            || !(1..=8).contains(&self.train_copies)
            || !(1..=8).contains(&self.evaluation_copies)
        {
            return Err("Require version 1 and 1–8 training/evaluation copies".into());
        }
        if self
            .accel_bias_half_width_m_s2
            .iter()
            .chain(&self.gyro_bias_half_width_rad_s)
            .any(|x| !x.is_finite() || *x < 0.)
        {
            return Err("Bias half-widths must be nonnegative and finite".into());
        }
        NoiseProfile {
            version: 1,
            seed: 0,
            accel_bias_m_s2: self.accel_bias_half_width_m_s2,
            accel_uniform_half_width_m_s2: self.accel_noise_half_width_m_s2,
            gyro_bias_rad_s: self.gyro_bias_half_width_rad_s,
            gyro_uniform_half_width_rad_s: self.gyro_noise_half_width_rad_s,
        }
        .validate()?;
        if self
            .accel_bias_half_width_m_s2
            .iter()
            .chain(&self.accel_noise_half_width_m_s2)
            .chain(&self.gyro_bias_half_width_rad_s)
            .chain(&self.gyro_noise_half_width_rad_s)
            .all(|x| *x == 0.)
        {
            return Err("Specify at least one nonzero IMU error range".into());
        }
        Ok(())
    }
    pub(in crate::training_baseline::articulated) fn permits(
        &self,
        profile: &NoiseProfile,
    ) -> Result<(), String> {
        profile.validate()?;
        for (bias, width, allowed_bias, allowed_width) in [
            (
                &profile.accel_bias_m_s2,
                &profile.accel_uniform_half_width_m_s2,
                &self.accel_bias_half_width_m_s2,
                &self.accel_noise_half_width_m_s2,
            ),
            (
                &profile.gyro_bias_rad_s,
                &profile.gyro_uniform_half_width_rad_s,
                &self.gyro_bias_half_width_rad_s,
                &self.gyro_noise_half_width_rad_s,
            ),
        ] {
            for i in 0..3 {
                if bias[i].abs() > allowed_bias[i] || width[i] > allowed_width[i] {
                    return Err(
                        "Synthetic IMU profile exceeds the trained augmentation range".into(),
                    );
                }
            }
        }
        Ok(())
    }
    pub(super) fn validate_training_size(&self, prepared: &[PreparedCase]) -> Result<(), String> {
        self.validate()?;
        // Conservative bound before creating any simulations, including
        // all four cells and independent validation/test trials.
        let rows = prepared
            .iter()
            .map(|(case, t, _, _)| {
                t.last_tick() as u64
                    * if case.split == "train" {
                        self.train_copies as u64 + 1
                    } else {
                        self.evaluation_copies as u64 + 1
                    }
            })
            .sum::<u64>()
            * 4;
        if rows > 1_000_000 {
            return Err(
                "IMU study exceeds one million expanded origins; reduce copies or timeline lengths"
                    .into(),
            );
        }
        Ok(())
    }
    fn profile(&self, cell: &str, episode: &Episode, copy: usize) -> NoiseProfile {
        // Distinct domain per split, context, motion episode and trial.
        // These identifiers are not predictor inputs. Tick zero draws the
        // persistent episode bias; scored tick >=2 draws white error.
        let mut h = Sha256::new();
        h.update(b"mechalab-imu-augmentation-v1\0");
        h.update(self.seed.to_le_bytes());
        for id in [cell, &episode.split, &episode.id] {
            h.update((id.len() as u64).to_le_bytes());
            h.update(id.as_bytes());
        }
        h.update((copy as u64).to_le_bytes());
        let seed = u64::from_le_bytes(h.finalize()[..8].try_into().unwrap());
        let mut p = NoiseProfile {
            version: 1,
            seed,
            accel_bias_m_s2: [0.; 3],
            accel_uniform_half_width_m_s2: self.accel_noise_half_width_m_s2,
            gyro_bias_rad_s: [0.; 3],
            gyro_uniform_half_width_rad_s: self.gyro_noise_half_width_rad_s,
        };
        for i in 0..3 {
            p.accel_bias_m_s2[i] = self.accel_bias_half_width_m_s2[i] * p.unit(0, i);
            p.gyro_bias_rad_s[i] = self.gyro_bias_half_width_rad_s[i] * p.unit(0, i + 3);
        }
        p
    }
}

fn training_rows<'a>(
    cells: &'a [Cell],
    spec: &'a AugmentationSpec,
) -> impl Iterator<Item = Sample> + Clone + 'a {
    cells.iter().flat_map(move |cell| {
        cell.episodes
            .iter()
            .filter(|e| e.split == "train")
            .flat_map(move |e| {
                (0..=spec.train_copies).flat_map(move |copy| {
                    let profile = (copy > 0).then(|| spec.profile(cell.id, e, copy - 1));
                    e.samples.iter().enumerate().map(move |(i, s)| {
                        profile
                            .as_ref()
                            .map_or_else(|| s.clone(), |p| p.perturb(s, i + 2))
                    })
                })
            })
    })
}

fn observe(
    metrics: &mut Metrics,
    m: &Model,
    input: &Sample,
    label: &Sample,
    c: Coordinate,
) -> Result<(), String> {
    let raw = m.predict(input);
    let (g, f) = m.guarded(input, raw);
    if !raw.is_finite() || !g.is_finite() {
        return Err("Nonfinite IMU augmented forecast".into());
    }
    metrics.observe(label, raw, g, f, c);
    Ok(())
}

fn score(
    cell: &Cell,
    split: &str,
    clean: &Model,
    augmented: &Model,
    spec: &AugmentationSpec,
    c: Coordinate,
) -> Result<serde_json::Value, String> {
    let mut clean_base = Metrics::default();
    let mut clean_aug = Metrics::default();
    let mut noisy_base = Metrics::default();
    let mut noisy_aug = Metrics::default();
    let mut trials = Vec::new();
    for e in cell.episodes.iter().filter(|e| e.split == split) {
        for s in &e.samples {
            observe(&mut clean_base, clean, s, s, c)?;
            observe(&mut clean_aug, augmented, s, s, c)?;
        }
        for copy in 0..spec.evaluation_copies {
            let p = spec.profile(cell.id, e, copy);
            let mut b = Metrics::default();
            let mut a = Metrics::default();
            let mut digest = Sha256::new();
            for (i, s) in e.samples.iter().enumerate() {
                let noisy = p.perturb(s, i + 2);
                for v in &noisy.x[7..] {
                    digest.update(v.to_bits().to_le_bytes());
                }
                // Only the causal features in noisy are used for prediction.
                // Score with the original ideal encoder endpoint.
                observe(&mut b, clean, &noisy, s, c)?;
                observe(&mut a, augmented, &noisy, s, c)?;
                observe(&mut noisy_base, clean, &noisy, s, c)?;
                observe(&mut noisy_aug, augmented, &noisy, s, c)?;
            }
            trials.push(json!({"id":e.id,"family":e.family,"copy":copy,"profile":p,
                "perturbed_imu_sha256":format!("{:x}",digest.finalize()),"clean_fit":b.json(c),"augmented_fit":a.json(c)}));
        }
    }
    if clean_base.all.n == 0 || noisy_base.all.n != clean_base.all.n * spec.evaluation_copies {
        return Err("Missing or incomplete held-out IMU evaluation".into());
    }
    Ok(
        json!({"clean_observations":{"clean_fit":clean_base.json(c),"augmented_fit":clean_aug.json(c)},
        "noisy_observations":{"clean_fit":noisy_base.json(c),"augmented_fit":noisy_aug.json(c)},"noisy_trials":trials}),
    )
}

pub(super) fn study(
    cells: &[Cell],
    c: Coordinate,
    spec: &AugmentationSpec,
    control: &TrainingControl,
) -> Result<serde_json::Value, String> {
    spec.validate()?;
    // Audit collisions explicitly; the hash-derived seed is 64-bit.
    let mut seen = BTreeSet::new();
    let mut provenance = Vec::new();
    for cell in cells {
        for e in &cell.episodes {
            let copies = if e.split == "train" {
                spec.train_copies
            } else {
                spec.evaluation_copies
            };
            for copy in 0..copies {
                let p = spec.profile(cell.id, e, copy);
                if !seen.insert(p.seed) {
                    return Err("Repeated augmentation/evaluation seed".into());
                }
                if e.split == "train" {
                    provenance.push(json!({"context":cell.id,"id":e.id,"family":e.family,"copy":copy,"profile":p}));
                }
            }
        }
    }
    control.check()?;
    control.begin(2, 2);
    let clean = fit_width(samples(cells, false), N + 2)?;
    control.advance();
    control.check()?;
    let augmented = fit_width(training_rows(cells, spec), N + 2)?;
    control.advance();
    control.check()?;
    let clean_rows = samples(cells, false).count();
    let expanded_rows = training_rows(cells, spec).count();
    if expanded_rows != clean_rows * (spec.train_copies + 1) {
        return Err("Incomplete training-only augmentation".into());
    }
    control.begin(3, cells.len());
    let mut results = Vec::new();
    for cell in cells {
        control.check()?;
        results.push(json!({"id":cell.id,"mass_kg":cell.mass,"friction":cell.friction,"settings_sha256":cell.settings_sha,
            "effective_settings":cell.settings,"sensor_contract":cell.sensors,"episodes":cell.inputs,
            "validation":score(cell,"validation",&clean,&augmented,spec,c)?,
            "test":score(cell,"test",&clean,&augmented,spec,c)?}));
        control.advance();
    }
    Ok(
        json!({"clean_training_origins":clean_rows,"augmented_training_origins":expanded_rows,
        "training_noise_trials":provenance,"clean_fit":coefficients(&clean,c,true)?,
        "augmented_fit":coefficients(&augmented,c,true)?,"contexts":results,
        "selection":"both fits fixed ridge and train-fitted envelope; no validation/test fitting, seed reuse or hyperparameter selection"}),
    )
}

pub fn train_imu_augmentation_study(
    project: &Path,
    settings: &Path,
    sensors: &Path,
    plan: &Path,
    grid: &Path,
    augmentation: &Path,
    joint: usize,
    output: &Path,
) -> Result<serde_json::Value, String> {
    if output.exists() {
        return Err("Choose a new IMU augmentation report file".into());
    }
    let spec: AugmentationSpec =
        serde_json::from_slice(&read_bounded(augmentation, 8192)?).map_err(|e| e.to_string())?;
    spec.validate()?;
    let paths = ArticulatedInputs {
        project: project.into(),
        settings: settings.into(),
        sensors: sensors.into(),
    };
    let (cases, plan_sha) = load_articulated_plan(plan)?;
    let grid = SharedStudyGrid::load(grid)?;
    let result = run_shared_study_inner(
        &paths,
        cases,
        Some(plan_sha),
        &grid,
        joint,
        None,
        &TrainingControl::default(),
        Some(&spec),
    )?;
    result.save_report(output)?;
    Ok(result.report)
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

    fn spec() -> AugmentationSpec {
        AugmentationSpec {
            version: 1,
            seed: 42,
            train_copies: 8,
            evaluation_copies: 3,
            accel_bias_half_width_m_s2: [0.1; 3],
            accel_noise_half_width_m_s2: [0.03; 3],
            gyro_bias_half_width_rad_s: [0.003; 3],
            gyro_noise_half_width_rad_s: [0.01; 3],
        }
    }

    fn synthetic_cells() -> Vec<Cell> {
        ["nominal", "heavy", "smooth", "heavy_smooth"]
            .into_iter()
            .map(|id| {
                let episodes = ["train", "validation", "test"]
                    .into_iter()
                    .map(|split| Episode {
                        id: split.into(),
                        family: split.into(),
                        split: split.into(),
                        samples: (0..64)
                            .map(|i| {
                                let q = i as f64 * 0.0001;
                                let mut x = [0.; N];
                                x[0] = q;
                                x[1] = 0.0001;
                                x[7] = q * 10.;
                                Sample {
                                    x,
                                    companion: [0.; 7],
                                    intermediate_motion: false,
                                    position: q,
                                    next_position: q + 0.0001,
                                    delta: 0.0001,
                                    previous_delta: 0.0001,
                                }
                            })
                            .collect(),
                    })
                    .collect();
                Cell {
                    id,
                    mass: 0.2,
                    friction: 0.4,
                    settings_sha: "fixture".into(),
                    settings: json!(null),
                    sensors: vec![],
                    episodes,
                    inputs: vec![],
                }
            })
            .collect()
    }

    #[test]
    fn augmentation_is_train_only_repeatable_and_seed_separated() {
        let mut cells = synthetic_cells();
        let p = spec();
        let a = study(&cells, Coordinate::Linear, &p, &TrainingControl::default()).unwrap();
        assert_eq!(
            a,
            study(&cells, Coordinate::Linear, &p, &TrainingControl::default()).unwrap()
        );
        assert_eq!(a["clean_training_origins"], 256);
        assert_eq!(a["augmented_training_origins"], 2304);
        let mut seeds = BTreeSet::new();
        for trial in a["training_noise_trials"].as_array().unwrap() {
            assert!(seeds.insert(trial["profile"]["seed"].as_u64().unwrap()));
        }
        for c in a["contexts"].as_array().unwrap() {
            for split in ["validation", "test"] {
                for trial in c[split]["noisy_trials"].as_array().unwrap() {
                    assert!(seeds.insert(trial["profile"]["seed"].as_u64().unwrap()));
                }
                let noisy = &c[split]["noisy_observations"];
                assert_eq!(
                    noisy["clean_fit"]["all"]["constant_velocity_rmse_m"],
                    noisy["augmented_fit"]["all"]["constant_velocity_rmse_m"]
                );
            }
        }
        for cell in &mut cells {
            for e in &mut cell.episodes {
                if e.split != "train" {
                    for s in &mut e.samples {
                        s.delta = 1.;
                        s.x[0] = 2.;
                    }
                }
            }
        }
        let b = study(&cells, Coordinate::Linear, &p, &TrainingControl::default()).unwrap();
        assert_eq!(a["clean_fit"], b["clean_fit"]);
        assert_eq!(a["augmented_fit"], b["augmented_fit"]);
        assert_ne!(a["contexts"], b["contexts"]);
        let mut p2 = p.clone();
        p2.seed += 1;
        let different =
            study(&cells, Coordinate::Linear, &p2, &TrainingControl::default()).unwrap();
        assert_ne!(b["augmented_fit"], different["augmented_fit"]);
        assert_eq!(b["clean_fit"], different["clean_fit"]);
        p2.train_copies = 9;
        assert!(p2.validate().is_err());
        p2 = p.clone();
        p2.gyro_bias_half_width_rad_s[0] = -1.;
        assert!(p2.validate().is_err());
    }

    #[test]
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_imu_augmentation_study() {
        let fixture = std::path::PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap(),
        );
        let project = fixture.join("assembly.json");
        let input = read_saved(&project, None, 1.).unwrap();
        let base = AssemblySettings::load(&fixture.join("settings.json")).unwrap();
        let input = base.apply_to(&input).unwrap();
        let temp = std::env::temp_dir().join(format!("imu-augmentation-{}", uuid::Uuid::new_v4()));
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
            ("val_a", "validation", [0.18, -0.14, 0.09]),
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
        let grid = temp.join("grid.json");
        std::fs::write(&grid,serde_json::to_vec(&json!({"version":1,"mass_body_uuid":input.bodies[2].id.unwrap(),"heavy_percent":125,"lower_friction":0.2})).unwrap()).unwrap();
        let augmentation = temp.join("augmentation.json");
        std::fs::write(&augmentation, serde_json::to_vec(&spec()).unwrap()).unwrap();
        let output = temp.join("study.json");
        let before = std::fs::read(&project).unwrap();
        let r = train_imu_augmentation_study(
            &project,
            &settings,
            &sensors,
            &plan,
            &grid,
            &augmentation,
            2,
            &output,
        )
        .unwrap();
        assert_eq!(
            r["format"],
            "mechalab_articulated_imu_augmentation_study_v1"
        );
        assert_eq!(r["results"]["clean_training_origins"], 1904);
        assert_eq!(r["results"]["augmented_training_origins"], 17136);
        assert!(SavedSharedForecast::load(&output).is_err());
        assert!(export_shared_forecast(&output, &temp.join("refused-model.json")).is_err());
        assert!(!temp.join("refused-model.json").exists());
        let model_path = temp.join("noise-trained.json");
        let mut desktop = crate::prediction_review::PredictionPanel::default();
        desktop.export_imu_from_study(&output, &model_path).unwrap();
        let model = SavedImuForecast::load(&model_path).unwrap();
        assert!(SavedSharedForecast::load(&model_path).is_err());
        assert!(SavedArticulatedForecast::load(&model_path).is_err());
        assert!(export_imu_model(&output, &model_path).is_err());
        let model_bytes = std::fs::read(&model_path).unwrap();
        let artifact: serde_json::Value = serde_json::from_slice(&model_bytes).unwrap();
        assert_eq!(
            artifact["shared"]["model"],
            r["results"]["augmented_fit"]["model"]
        );
        let invalid = temp.join("invalid-model.json");
        let mut broken = artifact.clone();
        broken["shared"]["contexts"][0]["settings_sha256"] = json!("0".repeat(64));
        std::fs::write(&invalid, serde_json::to_vec(&broken).unwrap()).unwrap();
        assert!(SavedImuForecast::load(&invalid).is_err());
        let mut scored = 0;
        let mut measured_scored = 0;
        let mut total_clean_fallback = 0;
        let mut total_aug_fallback = 0;
        for cell in r["results"]["contexts"].as_array().unwrap() {
            let tests = &cell["test"];
            let clean = &tests["clean_observations"];
            let noisy = &tests["noisy_observations"];
            assert_eq!(clean["clean_fit"]["all"]["samples"], 476);
            assert_eq!(noisy["clean_fit"]["all"]["samples"], 1428);
            assert_eq!(
                noisy["clean_fit"]["all"]["constant_velocity_rmse_m"],
                noisy["augmented_fit"]["all"]["constant_velocity_rmse_m"]
            );
            total_clean_fallback += noisy["clean_fit"]["all"]["fallback_samples"]
                .as_u64()
                .unwrap();
            total_aug_fallback += noisy["augmented_fit"]["all"]["fallback_samples"]
                .as_u64()
                .unwrap();
            let effective = SolverSettings::from_json(
                &serde_json::to_vec(&cell["effective_settings"]).unwrap(),
            )
            .unwrap();
            let scene = effective.apply_to(&input).unwrap();
            for case in ["test_a", "test_b"] {
                let timeline =
                    PositionTimeline::load(&scene, &temp.join(format!("{case}.json"))).unwrap();
                let trace = simulate_articulated_training_episode(
                    &scene,
                    true,
                    effective.assumptions().friction,
                    SolverProfile::ArticulatedFloorMotors,
                    &timeline,
                    mount,
                    vec![EncoderMount {
                        joint_index: 1,
                        resolution: Resolution::Linear {
                            metres_per_count: 0.00001,
                        },
                    }],
                )
                .unwrap();
                let data = trace.csv();
                let mutate = |name: &str, value: &str| {
                    let mut lines = data.lines();
                    let head = lines.next().unwrap();
                    let index = head.split(',').position(|x| x == name).unwrap();
                    let mut changed = format!("{head}\n");
                    for line in lines {
                        let mut fields = line.split(',').collect::<Vec<_>>();
                        fields[index] = value;
                        changed.push_str(&fields.join(","));
                        changed.push('\n');
                    }
                    changed
                };
                assert!(
                    model
                        .review(
                            &mutate("meta_effective_solver_settings_sha256", &"0".repeat(64)),
                            None
                        )
                        .is_err()
                );
                assert!(
                    model
                        .review(
                            &mutate("meta_encoder_02_metres_per_count", "0.000020000000"),
                            None
                        )
                        .is_err()
                );
                let ideal = model.review(data, None).unwrap();
                assert_eq!(ideal.scored, 238);
                let (origin, _) = articulated_origin_csv(data).unwrap();
                let origin_path = temp.join("origin.csv");
                std::fs::write(&origin_path, origin).unwrap();
                let data_path = temp.join("labeled.csv");
                std::fs::write(&data_path, data).unwrap();
                for trial in tests["noisy_trials"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .filter(|t| t["id"] == case)
                {
                    let profile_path = temp.join("profile.json");
                    std::fs::write(
                        &profile_path,
                        serde_json::to_vec(&trial["profile"]).unwrap(),
                    )
                    .unwrap();
                    let profile = ImuReviewProfile::load(&profile_path).unwrap();
                    let review = model.review(data, Some(&profile)).unwrap();
                    let expected = &trial["augmented_fit"];
                    assert_eq!(review.scored, 238);
                    assert_eq!(review.fallback_count, expected["all"]["fallback_samples"]);
                    assert!(
                        (review.moving_rmse.unwrap()
                            - expected["moving"]["guarded_rmse_m"].as_f64().unwrap())
                        .abs()
                            < 1e-12
                    );
                    desktop.load_imu_profile(&profile_path).unwrap();
                    desktop.evaluate(Ok(data)).unwrap();
                    assert_eq!(
                        desktop.review.as_ref().unwrap().moving_rmse,
                        review.moving_rmse
                    );
                    let pred_path = temp.join(format!(
                        "prediction-{}-{case}-{}.csv",
                        cell["id"].as_str().unwrap(),
                        trial["copy"]
                    ));
                    assert_eq!(
                        predict_imu_model(&model_path, &origin_path, &profile_path, &pred_path)
                            .unwrap(),
                        238
                    );
                    let csv = std::fs::read_to_string(&pred_path).unwrap();
                    assert!(
                        csv.starts_with("prediction_mode,model_sha256,synthetic_profile_sha256,")
                    );
                    assert_eq!(csv.lines().count(), 239);
                    for (line, point) in csv.lines().skip(1).zip(&review.points) {
                        let fields = line.split(',').collect::<Vec<_>>();
                        assert_eq!(fields[3].parse::<usize>().unwrap(), point.origin_tick);
                        assert!(
                            (fields[7].parse::<f64>().unwrap() - point.raw_delta).abs() <= 5.1e-10
                        );
                        assert!(
                            (fields[8].parse::<f64>().unwrap() - point.guarded_delta).abs()
                                <= 5.1e-10
                        );
                        assert_eq!(fields[10] != "none", point.fallback);
                    }
                    assert!(
                        csv.lines()
                            .skip(1)
                            .all(|row| row.starts_with("synthetic_imu,"))
                    );
                    assert!(
                        predict_imu_model(&model_path, &origin_path, &profile_path, &pred_path)
                            .is_err()
                    );
                    let refused = temp.join("refused-prediction.csv");
                    assert!(
                        predict_imu_model(&model_path, &data_path, &profile_path, &refused)
                            .is_err()
                    );
                    assert!(!refused.exists());
                    if trial["copy"] == 0 {
                        let stem = format!("{}-{case}", cell["id"].as_str().unwrap());
                        let effective_path = temp.join(format!("{stem}-settings.json"));
                        effective.save_new(&effective_path).unwrap();
                        let directory = temp.join(format!("{stem}-measured"));
                        assert_eq!(
                            crate::assembly_physics_workbench::export_articulated_imu_measurements(
                                &project,
                                &effective_path,
                                &temp.join(format!("{case}.json")),
                                &sensors,
                                &profile_path,
                                &directory
                            )
                            .unwrap(),
                            241
                        );
                        let measured_path = directory.join("imu-measured.csv");
                        let measured = std::fs::read_to_string(&measured_path).unwrap();
                        let (direct, label) = model.review_measured(data, &measured).unwrap();
                        assert!(label.contains("Recorded measured IMU"));
                        assert_eq!(direct.scored, 238);
                        assert_eq!(direct.fallback_count, review.fallback_count);
                        for (m, s) in direct.points.iter().zip(&review.points) {
                            assert_eq!(m.origin_tick, s.origin_tick);
                            assert!((m.raw_delta - s.raw_delta).abs() < 1e-8);
                            assert!((m.guarded_delta - s.guarded_delta).abs() < 1e-8);
                        }
                        // A selected synthetic preview profile must not be
                        // applied a second time to this separate mode.
                        desktop.evaluate_measured(Ok((data, &measured))).unwrap();
                        assert_eq!(
                            desktop.review.as_ref().unwrap().moving_rmse,
                            direct.moving_rmse
                        );
                        let pred = temp.join(format!("{stem}-measured-pred.csv"));
                        assert_eq!(
                            predict_measured_imu(&model_path, &origin_path, &measured_path, &pred)
                                .unwrap(),
                            238
                        );
                        let csv = std::fs::read_to_string(&pred).unwrap();
                        for (line, point) in csv.lines().skip(1).zip(&direct.points) {
                            let fields = line.split(',').collect::<Vec<_>>();
                            assert_eq!(fields[0], "recorded_measured_imu");
                            assert_eq!(fields[4].parse::<usize>().unwrap(), point.origin_tick);
                            assert!(
                                (fields[8].parse::<f64>().unwrap() - point.raw_delta).abs()
                                    <= 5.1e-10
                            );
                            assert!(
                                (fields[9].parse::<f64>().unwrap() - point.guarded_delta).abs()
                                    <= 5.1e-10
                            );
                            assert_eq!(fields[11] != "none", point.fallback);
                        }
                        assert!(
                            predict_measured_imu(
                                &model_path,
                                &data_path,
                                &measured_path,
                                &temp.join("refused-labels.csv")
                            )
                            .is_err()
                        );
                        assert!(!temp.join("refused-labels.csv").exists());
                        let mutate = |name: &str, value: &str, row: usize| {
                            let mut lines = measured.lines();
                            let header = lines.next().unwrap();
                            let col = header.split(',').position(|x| x == name).unwrap();
                            let mut out = format!("{header}\n");
                            for (i, line) in lines.enumerate() {
                                let mut fields = line.split(',').collect::<Vec<_>>();
                                if i == row {
                                    fields[col] = value;
                                }
                                out.push_str(&fields.join(","));
                                out.push('\n');
                            }
                            out
                        };
                        for (key, value) in [
                            ("measured_gyro_sensor_x_rad_s", "999"),
                            (
                                "simulation_sample_sha256",
                                "0000000000000000000000000000000000000000000000000000000000000000",
                            ),
                            ("imu_profile_sha256", "bad"),
                            ("body_uuid", "bad"),
                            ("tick", "77"),
                        ] {
                            let corrupted = mutate(key, value, 2);
                            assert!(model.review_measured(data, &corrupted).is_err());
                            let badfile = temp.join("corrupted-measured.csv");
                            std::fs::write(&badfile, &corrupted).unwrap();
                            let refused = temp.join("refused-measured.csv");
                            assert!(
                                predict_measured_imu(&model_path, &origin_path, &badfile, &refused)
                                    .is_err()
                            );
                            assert!(!refused.exists());
                        }
                        let truncated = measured.lines().take(200).collect::<Vec<_>>().join("\n");
                        assert!(model.review_measured(data, &truncated).is_err());
                        // Terminal hash is only checked against the label
                        // after the causal predictions are complete.
                        assert!(
                            model
                                .review_measured(
                                    data,
                                    &mutate("simulation_sample_sha256", &"0".repeat(64), 240)
                                )
                                .is_err()
                        );
                        assert_eq!(std::fs::read_to_string(&measured_path).unwrap(), measured);
                        measured_scored += direct.scored;
                    }
                    scored += review.scored;
                }
                let bad = temp.join("bad-profile.json");
                let mut bad_profile = tests["noisy_trials"][0]["profile"].clone();
                bad_profile["gyro_bias_rad_s"] = json!([0.1, 0., 0.]);
                std::fs::write(&bad, serde_json::to_vec(&bad_profile).unwrap()).unwrap();
                let prior = desktop.review.as_ref().unwrap().moving_rmse;
                assert!(desktop.load_imu_profile(&bad).is_err());
                assert_eq!(desktop.review.as_ref().unwrap().moving_rmse, prior);
                let refused = temp.join("refused-prediction.csv");
                assert!(predict_imu_model(&model_path, &origin_path, &bad, &refused).is_err());
                assert!(!refused.exists());
            }
            println!(
                "IMU_AUGMENTATION {} clean={} noisy={}",
                cell["id"], clean, noisy
            );
        }
        assert_eq!(scored, 5712);
        assert_eq!(measured_scored, 1904);
        println!("RECORDED_MEASURED_IMU_FORECAST {measured_scored} matched predictions");
        assert_eq!(std::fs::read(&model_path).unwrap(), model_bytes);
        assert!(desktop.shared_context(3).is_some());
        let ctx = eframe::egui::Context::default();
        let mut out = ctx.run_ui(eframe::egui::RawInput::default(), |ui| {
            let _ = desktop.draw(
                ui,
                true,
                Some(model.source()),
                Some(model.engine()),
                true,
                true,
                true,
            );
        });
        out.textures_delta.clear();
        assert!(total_aug_fallback < total_clean_fallback);
        assert_eq!(std::fs::read(&project).unwrap(), before);
        assert!(
            train_imu_augmentation_study(
                &project,
                &settings,
                &sensors,
                &plan,
                &grid,
                &augmentation,
                2,
                &output
            )
            .is_err()
        );
        std::fs::remove_dir_all(temp).unwrap();
    }
}
