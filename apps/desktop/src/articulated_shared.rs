//! Experimental offline qualification across a controlled 2x2 physical grid.
//! Deliberately separate from exact-context V2 inference.
use super::*;

#[path = "articulated_imu_augmentation.rs"]
mod imu_augmentation;
pub use imu_augmentation::train_imu_augmentation_study;
pub(super) use imu_augmentation::AugmentationSpec;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct SharedStudyGrid {
    pub version: u32,
    pub mass_body_uuid: uuid::Uuid,
    pub heavy_percent: u32,
    pub lower_friction: f64,
}
impl SharedStudyGrid {
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        serde_json::from_slice(&read_bounded(path, 64 * 1024)?).map_err(|e| e.to_string())
    }
    pub(crate) fn save(&self, path: &Path) -> Result<(), String> {
        save_output(
            path,
            &serde_json::to_vec_pretty(self).map_err(|e| e.to_string())?,
        )
    }
    pub(crate) fn valid_for(&self, info: &ArticulatedSetupInfo, cases: usize) -> bool {
        self.version == 1
            && (3..=24).contains(&cases)
            && info.floor
            && (101..=200).contains(&self.heavy_percent)
            && (0.0..info.friction).contains(&self.lower_friction)
            && info
                .moving_bodies
                .iter()
                .any(|b| b.0 == self.mass_body_uuid)
    }
}

pub(crate) struct SharedStudyResult {
    pub report: serde_json::Value,
}
impl SharedStudyResult {
    pub(crate) fn save_report(&self, path: &Path) -> Result<(), String> {
        save_output(
            path,
            &serde_json::to_vec_pretty(&self.report).map_err(|e| e.to_string())?,
        )
    }
    pub(crate) fn save_model(&self, path: &Path) -> Result<(), String> {
        save_output(path, &shared_forecast::shared_model_bytes(&self.report)?)
    }
}

struct Cell {
    id: &'static str,
    mass: f64,
    friction: f64,
    settings_sha: String,
    settings: serde_json::Value,
    sensors: Vec<(String, String)>,
    episodes: Vec<Episode>,
    inputs: Vec<serde_json::Value>,
}

pub(super) fn compare_sensor_mount(
    expected: &mut Option<Vec<(String, String)>>,
    metadata: &[(String, String)],
    mass_body: uuid::Uuid,
    mass: f64,
) -> Result<(), String> {
    let mounted = metadata
        .iter()
        .find(|(k, _)| k == "meta_imu_body_uuid")
        .and_then(|(_, v)| uuid::Uuid::parse_str(v).ok())
        .ok_or("Missing IMU body identity")?;
    let mut normalized = metadata.to_vec();
    if mounted == mass_body {
        let (_, value) = normalized
            .iter_mut()
            .find(|(k, _)| k == "meta_imu_body_mass_kg")
            .ok_or("Missing IMU mass metadata")?;
        if (number(value)? - mass).abs() > 1e-10 {
            return Err("IMU mass disagrees with effective settings".into());
        }
        // Only this known physical variable may differ across cells.
        *value = "context_mass_kg".into();
    }
    if expected
        .as_ref()
        .is_some_and(|previous| *previous != normalized)
    {
        return Err("Sensor mount or resolution changed across physical contexts".into());
    }
    if expected.is_none() {
        *expected = Some(normalized);
    }
    Ok(())
}

fn samples<'a>(cells: &'a [Cell], skip_corner: bool) -> impl Iterator<Item = Sample> + Clone + 'a {
    cells
        .iter()
        .filter(move |c| !skip_corner || c.id != "heavy_smooth")
        .flat_map(|c| c.episodes.iter().filter(|e| e.split == "train"))
        .flat_map(|e| e.samples.iter().cloned())
}

fn evaluate(
    cell: &Cell,
    model: &Model,
    coordinate: Coordinate,
    split: &str,
) -> Result<serde_json::Value, String> {
    let mut total = Metrics::default();
    let mut families = BTreeMap::<String, Metrics>::new();
    for e in cell.episodes.iter().filter(|e| e.split == split) {
        let family = families.entry(e.family.clone()).or_default();
        for s in &e.samples {
            let raw = model.predict(s);
            if !raw.is_finite() {
                return Err("Nonfinite shared forecast".into());
            }
            let (guarded, fallback) = model.guarded(s, raw);
            total.observe(s, raw, guarded, fallback, coordinate);
            family.observe(s, raw, guarded, fallback, coordinate);
        }
    }
    let family_reports = families
        .iter()
        .map(|(f, m)| json!({"family":f,"metrics":m.json(coordinate)}))
        .collect::<Vec<_>>();
    let moving = families
        .values()
        .filter(|m| m.moving.n > 0)
        .collect::<Vec<_>>();
    if split == "test" && moving.is_empty() {
        return Err("No held-out movement in context".into());
    }
    let family_mean = |f: fn(&Errors) -> f64| {
        (!moving.is_empty()).then(|| {
            (moving
                .iter()
                .map(|m| f(&m.moving) / m.moving.n as f64)
                .sum::<f64>()
                / moving.len() as f64)
                .sqrt()
        })
    };
    Ok(
        json!({"metrics":total.json(coordinate),"families":family_reports,
        "equal_family_moving_rmse":{"guarded":family_mean(|e|e.guarded_sq),"constant_velocity":family_mean(|e|e.velocity_sq),"carry_last":family_mean(|e|e.persist_sq)},
        "position_unit":coordinate.unit()}),
    )
}

fn coefficients(
    model: &Model,
    coordinate: Coordinate,
    context: bool,
) -> Result<serde_json::Value, String> {
    let mut names = coordinate.features().to_vec();
    if context {
        names.extend(["effective_body_mass_kg", "effective_floor_friction"]);
    }
    let mut record = serde_json::to_value(model).map_err(|e| e.to_string())?;
    if coordinate == Coordinate::Rotary {
        let map = record.as_object_mut().ok_or("Invalid coefficients")?;
        let intercept = map.remove("intercept_m").ok_or("Missing intercept")?;
        map.insert("intercept_rad".into(), intercept);
    }
    Ok(json!({"features":names,"model":record}))
}

/// Fit two independent experiments: all four training contexts for known-cell
/// generalization, and three training contexts for an entirely unseen pair.
/// Both use the same globally frozen motion-family split.
pub fn train_shared_context_study(
    project: &Path,
    settings: &Path,
    sensors: &Path,
    plan: &Path,
    grid: &Path,
    joint: usize,
    output: &Path,
) -> Result<serde_json::Value, String> {
    if output.exists() {
        return Err("Choose a new report file.".into());
    }
    let paths = ArticulatedInputs {
        project: project.into(),
        settings: settings.into(),
        sensors: sensors.into(),
    };
    let (cases, plan_sha) = load_articulated_plan(plan)?;
    let spec = SharedStudyGrid::load(grid)?;
    let result = run_shared_context_study(
        &paths,
        cases,
        Some(plan_sha),
        &spec,
        joint,
        None,
        &TrainingControl::default(),
    )?;
    result.save_report(output)?;
    Ok(result.report)
}

/// The desktop and CLI share this in-memory implementation. Snapshot the
/// validated setup and recipes before simulating; only the caller saves.
pub(crate) fn run_shared_context_study(
    paths: &ArticulatedInputs,
    cases: Vec<ArticulatedCase>,
    plan_sha: Option<String>,
    spec: &SharedStudyGrid,
    joint: usize,
    expected: Option<&ArticulatedSetupInfo>,
    control: &TrainingControl,
) -> Result<SharedStudyResult, String> {
    run_shared_study_inner(paths, cases, plan_sha, spec, joint, expected, control, None)
}

fn run_shared_study_inner(
    paths: &ArticulatedInputs,
    cases: Vec<ArticulatedCase>,
    plan_sha: Option<String>,
    spec: &SharedStudyGrid,
    joint: usize,
    expected: Option<&ArticulatedSetupInfo>,
    control: &TrainingControl,
    augmentation: Option<&imu_augmentation::AugmentationSpec>,
) -> Result<SharedStudyResult, String> {
    control.check()?;
    let base = load_setup(paths)?;
    if expected.is_some_and(|s| {
        s.source != base.info.source
            || s.engine != base.info.engine
            || s.settings_sha != base.info.settings_sha
            || s.sensor_sha != base.info.sensor_sha
    }) {
        return Err("CAD, solver or sensor setup changed after review".into());
    }
    if !spec.valid_for(&base.info, cases.len()) {
        return Err("Require floor motor settings, a moving body, heavier mass 101–200%, lower friction, and 3–24 authored cases.".into());
    }
    let idx = joint.checked_sub(1).ok_or("Joint indices start at one")?;
    let coordinate = base
        .info
        .choices
        .iter()
        .find(|j| j.index == joint)
        .ok_or("Select an encoder-equipped joint")?
        .coordinate;
    control.begin(1, cases.len());
    let (prepared, families) = prepare_cases(&base.input, cases, idx, control)?;
    let plan_sha = plan_sha.unwrap_or_else(|| prepared_plan_hash(&prepared));
    if let Some(a) = augmentation {
        a.validate_training_size(&prepared)?;
    }
    control.check()?;
    control.begin(5, 4 * prepared.len());
    let mut seen_settings = BTreeSet::new();
    let mut common_mount = None;
    let mut cells = Vec::new();
    for (id, percent, friction) in [
        ("nominal", 100, base.friction),
        ("heavy", spec.heavy_percent, base.friction),
        ("smooth", 100, spec.lower_friction),
        ("heavy_smooth", spec.heavy_percent, spec.lower_friction),
    ] {
        control.check()?;
        let mut setup = base.clone();
        let effective = apply_context(
            &mut setup,
            &ArticulatedContextVariant {
                mass_body_uuid: Some(spec.mass_body_uuid),
                mass_percent: percent,
                friction: Some(friction),
            },
        )?;
        let mass = setup
            .input
            .bodies
            .iter()
            .find(|b| b.id == Some(spec.mass_body_uuid))
            .and_then(|b| b.input.mass_kg)
            .ok_or("Select one moving mass body")?;
        if !seen_settings.insert(setup.info.settings_sha.clone()) {
            return Err("Duplicate effective settings".into());
        }
        let mut contract = None;
        let mut episodes = Vec::new();
        let mut inputs = Vec::new();
        for (case, timeline, recipe, authored) in &prepared {
            control.check()?;
            if hash(timeline.binding_json(&setup.input)?.as_bytes()) != *recipe {
                return Err("Frozen motion recipe changed across contexts".into());
            }
            let data = simulate_articulated_training_episode_controlled(
                &setup.input,
                setup.floor,
                setup.friction,
                setup.profile,
                timeline,
                setup.mount,
                setup.mounts.clone(),
                &|| control.is_cancelled(),
            )?;
            control.check()?;
            let mut rows = read_v2(
                data.csv(),
                &setup.info.source,
                setup.profile.engine(),
                &setup.info.settings_sha,
                recipe,
                joint,
                coordinate,
                data.transitions,
                &mut contract,
            )?;
            for row in &mut rows {
                // Reuse extra feature storage, but not the legacy coupled-joint contract.
                row.companion[..2].copy_from_slice(&[mass, setup.friction]);
            }
            episodes.push(Episode {
                id: case.id.clone(),
                family: case.family.clone(),
                split: case.split.clone(),
                samples: rows,
            });
            inputs.push(json!({"id":case.id,"family":case.family,"split":case.split,"recipe_sha256":recipe,
                "authored_sha256":authored,"dataset_sha256":hash(data.csv().as_bytes()),"transitions":data.transitions}));
            control.advance();
        }
        let sensors = contract.ok_or("Missing sensor channels")?;
        compare_sensor_mount(&mut common_mount, &sensors, spec.mass_body_uuid, mass)?;
        cells.push(Cell {
            id,
            mass,
            friction: setup.friction,
            settings_sha: setup.info.settings_sha,
            settings: serde_json::from_str(&effective.binding_json()?)
                .map_err(|e| e.to_string())?,
            sensors,
            episodes,
            inputs,
        });
    }
    control.check()?;
    if let Some(a) = augmentation {
        let result = imu_augmentation::study(&cells, coordinate, a, control)?;
        let mut report = json!({"format":"mechalab_articulated_imu_augmentation_study_v1",
            "source_sha256":base.info.source,"engine":base.info.engine,
            "base_settings_sha256":base.info.settings_sha,"sensor_setup_sha256":base.info.sensor_sha,
            "mass_body_uuid":spec.mass_body_uuid,"joint_index":joint,"position_unit":coordinate.unit(),
            "horizon_ticks":1,"sample_rate_hz":240,"plan_sha256":plan_sha,"families":families,
            "sensor_mount_contract":common_mount,"ridge":RIDGE,"augmentation":a,
            "qualification":"Research-only: training-only synthetic IMU augmentation, clean and independent-seed noisy held-out comparisons. Not a deployed model or hardware qualification."});
        report["results"] = result;
        return Ok(SharedStudyResult { report });
    }
    control.begin(2, 4);
    let known = fit_width(samples(&cells, false), N + 2)?;
    control.advance();
    control.check()?;
    let known_blind = fit(samples(&cells, false), false)?;
    control.advance();
    control.check()?;
    let transfer = fit_width(samples(&cells, true), N + 2)?;
    control.advance();
    control.check()?;
    let transfer_blind = fit(samples(&cells, true), false)?;
    control.advance();
    control.check()?;
    control.begin(3, cells.len());
    let mut results = Vec::new();
    for c in &cells {
        control.check()?;
        let exact = fit(
            c.episodes
                .iter()
                .filter(|e| e.split == "train")
                .flat_map(|e| e.samples.iter().cloned()),
            false,
        )?;
        control.check()?;
        results.push(json!({"id":c.id,"mass_kg":c.mass,"friction":c.friction,"settings_sha256":c.settings_sha,
            "effective_settings":c.settings,"sensor_contract":c.sensors,"episodes":c.inputs,
            "known_context_test":{"aware":evaluate(c,&known,coordinate,"test")?,
                "blind":evaluate(c,&known_blind,coordinate,"test")?,"exact":evaluate(c,&exact,coordinate,"test")?},
            "known_context_validation":{"aware":evaluate(c,&known,coordinate,"validation")?,
                "blind":evaluate(c,&known_blind,coordinate,"validation")?},
            "excluded_corner_test":if c.id=="heavy_smooth" {json!({
                "aware":evaluate(c,&transfer,coordinate,"test")?,"blind":evaluate(c,&transfer_blind,coordinate,"test")?
            })} else {serde_json::Value::Null}
        }));
        control.advance();
    }
    control.check()?;
    control.begin(4, 1);
    let report = json!({"format":"mechalab_articulated_shared_study_v1","source_sha256":base.info.source,
        "engine":base.info.engine,"base_settings_sha256":base.info.settings_sha,"sensor_setup_sha256":base.info.sensor_sha,
        "mass_body_uuid":spec.mass_body_uuid,"joint_index":joint,"position_unit":coordinate.unit(),"horizon_ticks":1,"sample_rate_hz":240,
        "plan_sha256":plan_sha,"families":families,"sensor_mount_contract":common_mount,
        "contexts":results,"ridge":RIDGE,
        "known_context_model":coefficients(&known,coordinate,true)?,"known_context_ablation":coefficients(&known_blind,coordinate,false)?,
        "excluded_corner_model":coefficients(&transfer,coordinate,true)?,"excluded_corner_ablation":coefficients(&transfer_blind,coordinate,false)?,
        "known_training_contexts":["nominal","heavy","smooth","heavy_smooth"],"transfer_training_contexts":["nominal","heavy","smooth"],
        "guard":"Training-feature marginal envelope and previous-delta fallback, not joint context coverage.",
        "qualification":"Experimental one-step offline simulated encoder forecast. Not accepted by the exact-settings V2 loader. Unseen corner is inside marginal ranges; no arbitrary-context or hardware qualification. No hyperparameters selected from held-out samples."});
    control.check()?;
    control.advance();
    Ok(SharedStudyResult { report })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(delta: f64, mass: f64, friction: f64) -> Sample {
        let mut row = Sample {
            x: [0.; N],
            companion: [0.; 7],
            intermediate_motion: false,
            position: 0.,
            next_position: delta,
            delta,
            previous_delta: 0.,
        };
        row.companion[..2].copy_from_slice(&[mass, friction]);
        row
    }

    #[test]
    fn excluded_context_and_nontraining_labels_do_not_affect_fit() {
        let mut cells = Vec::new();
        for (id, mass, friction) in [
            ("nominal", 0.2, 0.4),
            ("heavy", 0.25, 0.4),
            ("smooth", 0.2, 0.2),
            ("heavy_smooth", 0.25, 0.2),
        ] {
            let episodes = ["train", "validation", "test"]
                .into_iter()
                .map(|split| Episode {
                    id: split.into(),
                    family: split.into(),
                    split: split.into(),
                    samples: vec![sample(mass * friction, mass, friction); 40],
                })
                .collect();
            cells.push(Cell {
                id,
                mass,
                friction,
                settings_sha: String::new(),
                settings: json!(null),
                sensors: vec![],
                episodes,
                inputs: vec![],
            });
        }
        let before =
            serde_json::to_value(fit_width(samples(&cells, true), N + 2).unwrap()).unwrap();
        assert_eq!(samples(&cells, true).count(), 120);
        assert_eq!(samples(&cells, false).count(), 160);
        for cell in &mut cells {
            for e in &mut cell.episodes {
                if cell.id == "heavy_smooth" || e.split != "train" {
                    for row in &mut e.samples {
                        row.delta = 10000.;
                        row.x[0] = 10000.;
                    }
                }
            }
        }
        let after = serde_json::to_value(fit_width(samples(&cells, true), N + 2).unwrap()).unwrap();
        assert_eq!(before, after);
        assert_ne!(
            before,
            serde_json::to_value(fit_width(samples(&cells, false), N + 2).unwrap()).unwrap()
        );
    }

    #[test]
    fn only_the_selected_mass_metadata_may_change() {
        let id = uuid::Uuid::new_v4();
        let mut shared = None;
        let mut meta = vec![
            ("meta_imu_body_uuid".into(), id.to_string()),
            ("meta_imu_body_mass_kg".into(), "0.2".into()),
            ("meta_encoder_02_metres_per_count".into(), "0.00001".into()),
        ];
        compare_sensor_mount(&mut shared, &meta, id, 0.2).unwrap();
        meta[1].1 = "0.25".into();
        compare_sensor_mount(&mut shared, &meta, id, 0.25).unwrap();
        assert!(compare_sensor_mount(&mut shared, &meta, id, 0.2).is_err());
        meta[2].1 = "0.001".into();
        assert!(compare_sensor_mount(&mut shared, &meta, id, 0.25).is_err());
    }
}
