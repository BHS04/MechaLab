//! One-step CPU ridge forecasting from independently authored V2 episodes.
//! The training plan generates fresh, checked simulation datasets; no V1
//! relabelling, future metadata features, or hardware control.
use super::*;
#[cfg(test)]
use crate::assembly_physics_workbench::simulate_articulated_training_episode;
use crate::{
    assembly_physics_workbench::simulate_articulated_training_episode_controlled,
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
    #[serde(default = "nominal_percent")]
    tempo_percent: u32,
}
fn nominal_percent() -> u32 {
    100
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
    read_v2_samples(
        csv,
        source,
        profile,
        settings,
        timeline,
        joint,
        coordinate,
        Some(expected),
        sensor_contract,
    )
}

fn read_v2_samples(
    csv: &str,
    source: &str,
    profile: &str,
    settings: &str,
    timeline: &str,
    joint: usize,
    coordinate: Coordinate,
    expected: Option<usize>,
    sensor_contract: &mut Option<Vec<(String, String)>>,
) -> Result<Vec<Sample>, String> {
    let labeled = expected.is_some();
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
    if !labeled
        && header
            .iter()
            .any(|h| h.starts_with("next_") || h.starts_with("meta_next_"))
    {
        return Err("Articulated inference requires a label-free origin trace.".into());
    }
    let v = col("schema_version")?;
    let tick = col("tick")?;
    let ntick = labeled.then(|| col("next_tick")).transpose()?;
    let time = col("time_s")?;
    let nexttime = labeled.then(|| col("next_time_s")).transpose()?;
    let src = col("meta_source_sha256")?;
    let engine = col("meta_articulated_solver_profile")?;
    let config = col("meta_effective_solver_settings_sha256")?;
    let recipe = col("meta_replay_timeline_sha256")?;
    let obs_hash = col("meta_observation_sample_sha256")?;
    let next_hash = labeled
        .then(|| col("meta_next_sample_sha256"))
        .transpose()?;
    let tag = format!("{joint:02}");
    let qcol = col(&format!("obs_encoder_{tag}_position"))?;
    let qcount = col(&format!("obs_encoder_{tag}_count"))?;
    let resolution = col(&format!(
        "meta_encoder_{tag}_{}",
        if coordinate == Coordinate::Rotary {
            "counts_per_turn"
        } else {
            "metres_per_count"
        }
    ))?;
    let ncol = labeled
        .then(|| col(&format!("next_obs_encoder_{tag}_position")))
        .transpose()?;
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
    let mut prior: Option<(f64, Option<f64>, f64, Option<String>)> = None;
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
            || ntick.is_some_and(|i| r[i].parse::<usize>().ok() != Some(rows + 1))
            || (number(r[time])? - rows as f64 / 240.).abs() > 1e-10
            || nexttime
                .map(|i| number(r[i]))
                .transpose()?
                .is_some_and(|t| (t - (rows + 1) as f64 / 240.).abs() > 1e-10)
            || !valid_sha(r[obs_hash])
            || next_hash.is_some_and(|i| !valid_sha(r[i]))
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
        let count = r[qcount]
            .parse::<i64>()
            .map_err(|_| "Invalid origin encoder count")?;
        let step = if coordinate == Coordinate::Rotary {
            let counts = r[resolution]
                .parse::<i64>()
                .map_err(|_| "Invalid counts per turn")?;
            if !(2..=1_048_576).contains(&counts)
                || !(0..counts).contains(&count)
                || !(0.0..std::f64::consts::TAU).contains(&q)
            {
                return Err("Invalid rotary origin count/position".into());
            }
            std::f64::consts::TAU / counts as f64
        } else {
            let step = number(r[resolution])?;
            if !(0.000001..=0.1).contains(&step) {
                return Err("Invalid linear origin resolution".into());
            }
            step
        };
        if (q - count as f64 * step).abs() > 1e-9 {
            return Err("Origin encoder count and position disagree".into());
        }
        let qn = ncol.map(|i| number(r[i])).transpose()?;
        let command = number(r[target])?;
        let gains = [number(r[k])?, number(r[d])?, number(r[cap])?];
        if gains[0] <= 0. || gains[1] < 0. || gains[2] <= 0. {
            return Err("Invalid motor command".into());
        }
        if let Some((prev_q, prev_next, prev_command, prev_hash)) = &prior {
            if prev_next.is_some_and(|v| (v - q).abs() > 1e-10)
                || prev_hash.as_deref().is_some_and(|h| h != r[obs_hash])
            {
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
                next_position: qn.unwrap_or(q),
                delta: qn.map_or(0., |v| coordinate.diff(v, q)),
                previous_delta: velocity,
            });
        }
        prior = Some((q, qn, command, next_hash.map(|i| r[i].to_owned())));
    }
    if expected.is_some_and(|n| rows != n) || result.is_empty() {
        return Err("V2 episode length mismatch".into());
    }
    Ok(result)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ArticulatedCoefficients {
    feature_mean: Vec<f64>,
    feature_scale: Vec<f64>,
    feature_min: Vec<f64>,
    feature_max: Vec<f64>,
    weights: Vec<f64>,
    intercept_m: Option<f64>,
    intercept_rad: Option<f64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ArticulatedRecord {
    format: String,
    schema_version: u32,
    sample_rate_hz: u32,
    engine: String,
    source_sha256: String,
    effective_solver_settings_sha256: String,
    sensor_contract: Vec<(String, String)>,
    joint_index: usize,
    coordinate_unit: String,
    horizon_ticks: usize,
    features: Vec<String>,
    ridge: f64,
    guard: String,
    model: ArticulatedCoefficients,
}

const ART_GUARD: &str = "train envelope +/- 5 percent plus 1e-8; previous delta fallback";
fn valid_hash(s: &str) -> bool {
    s.len() == 64
        && s.bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

fn checked_coefficients(
    c: &ArticulatedCoefficients,
    coordinate: Coordinate,
    width: usize,
) -> Result<Model, String> {
    let intercept = match (coordinate, c.intercept_m, c.intercept_rad) {
        (Coordinate::Linear, Some(v), None) | (Coordinate::Rotary, None, Some(v)) => v,
        _ => return Err("Intercept unit mismatch".into()),
    };
    let bounded = |v: f64| v.is_finite() && v.abs() <= 1e9;
    if !bounded(intercept)
        || [
            &c.feature_mean,
            &c.feature_scale,
            &c.feature_min,
            &c.feature_max,
            &c.weights,
        ]
        .iter()
        .any(|v| v.len() != width || !v.iter().copied().all(bounded))
    {
        return Err("Invalid articulated coefficients".into());
    }
    for i in 0..width {
        let tol = c.feature_min[i].abs().max(c.feature_max[i].abs()) * 1e-9 + 1e-9;
        if c.feature_scale[i] < 1e-9
            || c.feature_min[i] > c.feature_max[i]
            || c.feature_mean[i] < c.feature_min[i] - tol
            || c.feature_mean[i] > c.feature_max[i] + tol
        {
            return Err("Invalid articulated model feature ranges".into());
        }
    }
    Ok(Model {
        feature_mean: c.feature_mean.clone(),
        feature_scale: c.feature_scale.clone(),
        feature_min: c.feature_min.clone(),
        feature_max: c.feature_max.clone(),
        weights: c.weights.clone(),
        intercept_m: intercept,
    })
}

pub(crate) struct SavedArticulatedForecast {
    record: ArticulatedRecord,
    coordinate: Coordinate,
    model: Model,
}

impl SavedArticulatedForecast {
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        Self::parse(&read_bounded(path, 128 * 1024)?)
    }

    fn parse(bytes: &[u8]) -> Result<Self, String> {
        let record: ArticulatedRecord =
            serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
        let coordinate = match record.coordinate_unit.as_str() {
            "m" => Coordinate::Linear,
            "rad" => Coordinate::Rotary,
            _ => return Err("Unknown articulated forecast unit".into()),
        };
        use mecha_application::native_assembly::SolverProfile;
        if record.format != "mechalab_articulated_forecast_v2"
            || record.schema_version != 2
            || record.sample_rate_hz != 240
            || record.horizon_ticks != 1
            || ![
                SolverProfile::ArticulatedMotors.engine(),
                SolverProfile::ArticulatedFloorMotors.engine(),
            ]
            .contains(&record.engine.as_str())
            || !valid_hash(&record.source_sha256)
            || !valid_hash(&record.effective_solver_settings_sha256)
            || !(1..=mecha_simulation::assembly_3d::MAX_JOINTS).contains(&record.joint_index)
            || record
                .features
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>()
                != coordinate.features().as_slice()
            || record.ridge != RIDGE
            || record.guard != ART_GUARD
            || record.sensor_contract.is_empty()
            || record.sensor_contract.len() > 128
        {
            return Err("Invalid articulated model contract".into());
        }
        let mut names = BTreeSet::new();
        if record.sensor_contract.iter().any(|(k, v)| {
            !(k.starts_with("meta_encoder_") || k.starts_with("meta_imu_"))
                || k.len() > 128
                || v.len() > 128
                || !names.insert(k)
        }) {
            return Err("Invalid articulated sensor metadata".into());
        }
        let key = |name: &str| {
            record
                .sensor_contract
                .iter()
                .find(|(k, _)| k == name)
                .map(|(_, v)| v.as_str())
        };
        let tag = format!("{:02}", record.joint_index);
        if key(&format!("meta_encoder_{tag}_position_unit")) != Some(coordinate.unit())
            || key(&format!("meta_encoder_{tag}_encoder_mode")) != Some(coordinate.mode())
            || key("meta_imu_body_uuid").is_none()
        {
            return Err("Model lacks its target encoder or IMU binding".into());
        }
        let model = checked_coefficients(&record.model, coordinate, N)?;
        Ok(Self {
            record,
            coordinate,
            model,
        })
    }
    pub(crate) fn source(&self) -> &str {
        &self.record.source_sha256
    }
    pub(crate) fn engine(&self) -> &str {
        &self.record.engine
    }
    pub(crate) fn describe(&self) -> String {
        format!(
            "Articulated joint {} • 4.2 ms • {} • {}",
            self.record.joint_index, self.record.coordinate_unit, self.record.engine
        )
    }
    fn timeline(csv: &str) -> Result<&str, String> {
        let mut lines = csv.lines();
        let header = lines
            .next()
            .ok_or("Missing articulated input header")?
            .split(',')
            .collect::<Vec<_>>();
        let col = header
            .iter()
            .position(|v| *v == "meta_replay_timeline_sha256")
            .ok_or("Missing replay identity")?;
        let hash = lines
            .next()
            .and_then(|r| r.split(',').nth(col))
            .ok_or("Missing replay identity row")?;
        if !valid_hash(hash) {
            return Err("Invalid replay identity".into());
        }
        Ok(hash)
    }
    fn samples(&self, csv: &str, labeled: Option<usize>) -> Result<Vec<Sample>, String> {
        let mut sensors = Some(self.record.sensor_contract.clone());
        read_v2_samples(
            csv,
            self.source(),
            self.engine(),
            &self.record.effective_solver_settings_sha256,
            Self::timeline(csv)?,
            self.record.joint_index,
            self.coordinate,
            labeled,
            &mut sensors,
        )
    }
    fn compute(&self, csv: &str) -> Result<Vec<(Sample, f64, f64, bool)>, String> {
        self.samples(csv, None)?
            .into_iter()
            .map(|s| {
                let raw = self.model.predict(&s);
                if !raw.is_finite() {
                    return Err("Nonfinite articulated prediction".into());
                }
                let (guarded, fallback) = self.model.guarded(&s, raw);
                Ok((s, raw, guarded, fallback))
            })
            .collect()
    }
    pub(crate) fn review(&self, labeled: &str) -> Result<ForecastReview, String> {
        // Strip all future columns before computing any predictions. Join
        // labels only after the origin-only path has completed.
        let (origins, n) = articulated_origin_csv(labeled)?;
        let points = self.compute(&origins)?;
        let labels = self.samples(labeled, Some(n))?;
        join_articulated_review(points, labels, self.coordinate, self.record.joint_index)
    }
}

fn join_articulated_review(
    points: Vec<(Sample, f64, f64, bool)>,
    labels: Vec<Sample>,
    c: Coordinate,
    joint: usize,
) -> Result<ForecastReview, String> {
    if points.len() != labels.len() {
        return Err("Articulated prediction/label counts differ".into());
    }
    let mut moving = 0;
    let mut sq = 0.;
    let mut fallback_count = 0;
    let points = points
        .into_iter()
        .zip(labels)
        .enumerate()
        .map(|(i, ((s, raw, guarded, fallback), label))| {
            let error = c.diff(guarded, label.delta);
            if label.delta.abs() > 1e-12 {
                moving += 1;
                sq += error * error;
            }
            fallback_count += usize::from(fallback);
            frozen::ForecastPoint {
                origin_tick: i + 2,
                endpoint_tick: i + 3,
                origin: s.position,
                raw_delta: c.diff(raw, 0.),
                guarded_delta: c.diff(guarded, 0.),
                actual_delta: Some(label.delta),
                error: Some(error),
                fallback,
            }
        })
        .collect::<Vec<_>>();
    Ok(ForecastReview {
        scored: points.len(),
        points,
        position_unit: c.unit(),
        horizon_ticks: 1,
        target_joint: joint,
        companion_joint: None,
        moving_scored: moving,
        moving_rmse: (moving > 0).then(|| (sq / moving as f64).sqrt()),
        fallback_count,
    })
}

fn articulated_origin_csv(text: &str) -> Result<(String, usize), String> {
    let mut lines = text.lines();
    let header = lines
        .next()
        .ok_or("Missing dataset header")?
        .split(',')
        .collect::<Vec<_>>();
    if header.len() > 1024
        || header
            .iter()
            .enumerate()
            .any(|(i, c)| c.is_empty() || header[..i].contains(c))
        || !header.contains(&"next_tick")
        || !header.contains(&"meta_next_sample_sha256")
    {
        return Err("Expected a labeled V2 episode".into());
    }
    let version = header
        .iter()
        .position(|c| *c == "schema_version")
        .ok_or("Missing schema version")?;
    let keep = header
        .iter()
        .enumerate()
        .filter_map(|(i, c)| (!c.starts_with("next_") && !c.starts_with("meta_next_")).then_some(i))
        .collect::<Vec<_>>();
    let mut csv = keep
        .iter()
        .map(|&i| header[i])
        .collect::<Vec<_>>()
        .join(",");
    csv.push('\n');
    let mut n = 0;
    for line in lines {
        n += 1;
        let row = line.split(',').collect::<Vec<_>>();
        if n > MAX_ROWS || row.len() != header.len() || row[version] != "2" {
            return Err("Malformed or wrong-version articulated episode".into());
        }
        csv.push_str(&keep.iter().map(|&i| row[i]).collect::<Vec<_>>().join(","));
        csv.push('\n');
    }
    if n < 2 {
        return Err("Need origin observations and history".into());
    }
    Ok((csv, n))
}

fn save_output(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|e| e.to_string())?;
    file.write_all(bytes)
        .and_then(|_| file.sync_all())
        .map_err(|e| e.to_string())
}

pub fn origin_articulated(input: &Path, output: &Path) -> Result<usize, String> {
    let bytes = read_bounded(input, 64 * 1024 * 1024)?;
    let (csv, n) =
        articulated_origin_csv(std::str::from_utf8(&bytes).map_err(|_| "Dataset is not UTF-8")?)?;
    save_output(output, csv.as_bytes())?;
    Ok(n)
}

pub fn predict_articulated(
    model_path: &Path,
    input: &Path,
    output: &Path,
) -> Result<usize, String> {
    let model = SavedArticulatedForecast::load(model_path)?;
    let bytes = read_bounded(input, 64 * 1024 * 1024)?;
    let points = model.compute(std::str::from_utf8(&bytes).map_err(|_| "Trace is not UTF-8")?)?;
    let mut csv = String::from(
        "origin_tick,endpoint_tick,position_unit,origin_position,raw_delta,guarded_delta,guarded_endpoint,fallback_reason\n",
    );
    for (i, (s, raw, guarded, fallback)) in points.iter().enumerate() {
        csv.push_str(&frozen::prediction_row(
            i + 2,
            1,
            model.coordinate,
            s,
            *raw,
            *guarded,
            *fallback,
        ));
    }
    save_output(output, csv.as_bytes())?;
    Ok(points.len())
}

#[derive(Clone)]
pub(crate) struct ArticulatedInputs {
    pub project: std::path::PathBuf,
    pub settings: std::path::PathBuf,
    pub sensors: std::path::PathBuf,
}

#[derive(Clone)]
pub(crate) struct ArticulatedCase {
    pub id: String,
    pub family: String,
    pub split: String,
    pub timeline: std::path::PathBuf,
    pub tempo_percent: u32,
}

#[derive(Clone)]
pub(crate) struct ArticulatedSetupInfo {
    pub source: String,
    pub engine: String,
    pub settings_sha: String,
    pub sensor_sha: String,
    pub choices: Vec<JointChoice>,
    pub moving_bodies: Vec<(uuid::Uuid, String, f64)>,
    pub floor: bool,
    pub friction: f64,
}

#[derive(Clone)]
struct ArticulatedSetup {
    info: ArticulatedSetupInfo,
    input: AssemblySnapshot,
    profile: mecha_application::native_assembly::SolverProfile,
    floor: bool,
    friction: f64,
    mount: mecha_simulation::virtual_imu::ImuMount,
    mounts: Vec<mecha_simulation::virtual_encoder::EncoderMount>,
}

fn load_setup(paths: &ArticulatedInputs) -> Result<ArticulatedSetup, String> {
    let settings = SolverSettings::load(&paths.settings)?;
    let profile = settings.profile();
    if profile.is_legacy() || !profile.motors() {
        return Err("Select one articulated motor solver".into());
    }
    let (floor, friction) = (
        settings.assumptions().floor,
        settings.assumptions().friction,
    );
    let input = settings.apply_to(&read_saved(&paths.project, None, 1.)?)?;
    let source = input.saved_sha256.clone().ok_or("Saved CAD required")?;
    let settings_sha = hash(
        SolverSettings::from_snapshot(&input, floor, friction, profile)?
            .binding_json()?
            .as_bytes(),
    );
    let sensors = EpisodeSensors::load(&input, &paths.sensors)?;
    let sensor_sha = hash(&serde_json::to_vec(&sensors).map_err(|e| e.to_string())?);
    let (mount, mounts) = sensors.mounts(&input)?;
    let mut choices = Vec::new();
    for m in &mounts {
        let (name, j) = input
            .joints
            .get(m.joint_index)
            .ok_or("Missing encoder joint")?;
        let coordinate = match j.kind {
            JointKind::Prismatic { .. } => Coordinate::Linear,
            JointKind::Revolute { .. } => Coordinate::Rotary,
            JointKind::Fixed => return Err("Fixed joint cannot have an encoder".into()),
        };
        choices.push(JointChoice {
            index: m.joint_index + 1,
            name: name.clone(),
            coordinate,
        });
    }
    choices.sort_by_key(|c| c.index);
    if choices.is_empty() {
        return Err("Attach an encoder before training.".into());
    }
    let moving_bodies = input
        .bodies
        .iter()
        .filter_map(|b| Some((b.id?, b.name.clone(), b.input.mass_kg?)))
        .collect();
    let info = ArticulatedSetupInfo {
        source,
        engine: profile.engine().into(),
        settings_sha,
        sensor_sha,
        choices,
        moving_bodies,
        floor,
        friction,
    };
    Ok(ArticulatedSetup {
        info,
        input,
        profile,
        floor,
        friction,
        mount,
        mounts,
    })
}

pub(crate) fn inspect_articulated_setup(
    paths: &ArticulatedInputs,
) -> Result<ArticulatedSetupInfo, String> {
    Ok(load_setup(paths)?.info)
}

pub(crate) fn load_articulated_plan(path: &Path) -> Result<(Vec<ArticulatedCase>, String), String> {
    let bytes = read_bounded(path, 256 * 1024)?;
    let plan: Plan = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    if plan.version != 1 || !(3..=32).contains(&plan.episodes.len()) {
        return Err("Training plan needs 3 to 32 episodes".into());
    }
    let parent = path.parent().unwrap_or(Path::new("."));
    let cases = plan
        .episodes
        .into_iter()
        .map(|c| {
            if !c.timeline.strip_suffix(".json").is_some_and(valid_name) {
                return Err("Invalid relative timeline filename".into());
            }
            Ok(ArticulatedCase {
                id: c.id,
                family: c.family,
                split: c.split,
                timeline: parent.join(c.timeline),
                tempo_percent: c.tempo_percent,
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    Ok((cases, hash(&bytes)))
}

pub(crate) struct ArticulatedTrainingResult {
    pub report: serde_json::Value,
    model: serde_json::Value,
    pub(crate) effective_settings: SolverSettings,
}
impl ArticulatedTrainingResult {
    pub(crate) fn save_report(&self, path: &Path) -> Result<(), String> {
        save_output(
            path,
            &serde_json::to_vec_pretty(&self.report).map_err(|e| e.to_string())?,
        )
    }
    pub(crate) fn save_model(&self, path: &Path) -> Result<(), String> {
        save_output(
            path,
            &serde_json::to_vec_pretty(&self.model).map_err(|e| e.to_string())?,
        )
    }
    pub(crate) fn save_settings(&self, path: &Path) -> Result<(), String> {
        self.effective_settings.save_new(path)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ArticulatedContextVariant {
    #[serde(default)]
    pub mass_body_uuid: Option<uuid::Uuid>,
    #[serde(default = "nominal_percent")]
    pub mass_percent: u32,
    #[serde(default)]
    pub friction: Option<f64>,
}
impl Default for ArticulatedContextVariant {
    fn default() -> Self {
        Self {
            mass_body_uuid: None,
            mass_percent: 100,
            friction: None,
        }
    }
}

fn apply_context(
    setup: &mut ArticulatedSetup,
    variant: &ArticulatedContextVariant,
) -> Result<SolverSettings, String> {
    if !(50..=200).contains(&variant.mass_percent)
        || (variant.mass_body_uuid.is_none() && variant.mass_percent != 100)
    {
        return Err("Select a moving body and a mass scale from 50–200%.".into());
    }
    if let Some(id) = variant.mass_body_uuid {
        let base = SolverSettings::from_snapshot(
            &setup.input,
            setup.floor,
            setup.friction,
            setup.profile,
        )?;
        let changed = base
            .assumptions()
            .with_mass_scale(&setup.input, id, variant.mass_percent)?;
        setup.input = changed.apply_to(&setup.input)?;
    }
    if let Some(friction) = variant.friction {
        if !setup.floor || !(0.0..=2.0).contains(&friction) {
            return Err(
                "Friction variants require a floor motor profile and coefficient 0–2.".into(),
            );
        }
        setup.friction = friction;
    }
    let effective =
        SolverSettings::from_snapshot(&setup.input, setup.floor, setup.friction, setup.profile)?;
    setup.info.settings_sha = hash(effective.binding_json()?.as_bytes());
    Ok(effective)
}

type PreparedCase = (ArticulatedCase, PositionTimeline, String, String);

fn prepare_cases(
    input: &AssemblySnapshot,
    cases: Vec<ArticulatedCase>,
    idx: usize,
    control: &TrainingControl,
) -> Result<(Vec<PreparedCase>, BTreeMap<String, String>), String> {
    let mut ids = BTreeSet::new();
    let mut recipes = BTreeSet::new();
    let mut families = BTreeMap::new();
    let mut shapes = BTreeMap::new();
    let mut shape_families = BTreeMap::new();
    let mut prepared = Vec::new();
    for c in cases {
        control.check()?;
        if !valid_name(&c.id)
            || !valid_name(&c.family)
            || !ids.insert(c.id.clone())
            || !["train", "validation", "test"].contains(&c.split.as_str())
            || c.timeline.extension().and_then(|x| x.to_str()) != Some("json")
        {
            return Err("Invalid plan case or timeline filename".into());
        }
        let authored = PositionTimeline::load(input, &c.timeline)?;
        let authored_sha = hash(authored.binding_json(input)?.as_bytes());
        let shape = recipe_family(input, &authored)?;
        let timeline = if c.tempo_percent == 100 {
            authored
        } else {
            authored.retimed(input, c.tempo_percent)?
        };
        if timeline.last_tick() < 34 || timeline.sample_at(input, 0)?[idx].is_none() {
            return Err("Each episode must drive the selected joint for at least 34 ticks".into());
        }
        let recipe = hash(timeline.binding_json(input)?.as_bytes());
        same_group(&mut families, &c.family, &c.split)?;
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
        prepared.push((c, timeline, recipe, authored_sha));
        control.advance();
    }
    for split in ["train", "validation", "test"] {
        if !prepared.iter().any(|(c, _, _, _)| c.split == split) {
            return Err("Require separate train, validation and test families".into());
        }
    }
    Ok((prepared, families))
}

fn prepared_plan_hash(prepared: &[PreparedCase]) -> String {
        let identity=prepared.iter().map(|(c,_,recipe,authored)|json!({"id":c.id,"family":c.family,"split":c.split,"timeline_sha256":recipe,"authored_sha256":authored,"tempo_percent":c.tempo_percent})).collect::<Vec<_>>();
        hash(identity.as_slice().iter().map(|v|v.to_string()).collect::<Vec<_>>().join("\n").as_bytes())
}

#[path = "articulated_age_learning.rs"]
mod age_learning;
pub use age_learning::train_age_aware;

#[path = "articulated_imu_model.rs"]
mod imu_model;
pub use imu_model::{export_imu_model, predict_imu_model, predict_measured_imu};
pub(crate) use imu_model::{SavedImuForecast, ImuReviewProfile};

#[path = "articulated_imu_robustness.rs"]
mod imu_robustness;
pub use imu_robustness::run_imu_robustness;

#[path = "articulated_shared_forecast.rs"]
mod shared_forecast;
pub(crate) use shared_forecast::{SavedSharedForecast,SharedReplayContext};
pub use shared_forecast::{export_shared_forecast, predict_shared_forecast};

#[path = "articulated_shared.rs"]
mod shared;
pub use shared::{train_shared_context_study, train_imu_augmentation_study};
pub(crate) use shared::{SharedStudyGrid, SharedStudyResult, run_shared_context_study};

pub(crate) fn train_articulated_cases(
    paths: &ArticulatedInputs,
    cases: Vec<ArticulatedCase>,
    joint: usize,
    expected_setup: Option<&ArticulatedSetupInfo>,
    plan_sha: Option<String>,
    control: &TrainingControl,
) -> Result<ArticulatedTrainingResult, String> {
    train_articulated_cases_variant(
        paths,
        cases,
        joint,
        expected_setup,
        plan_sha,
        &ArticulatedContextVariant::default(),
        control,
    )
}

pub(crate) fn train_articulated_cases_variant(
    paths: &ArticulatedInputs,
    cases: Vec<ArticulatedCase>,
    joint: usize,
    expected_setup: Option<&ArticulatedSetupInfo>,
    plan_sha: Option<String>,
    variant: &ArticulatedContextVariant,
    control: &TrainingControl,
) -> Result<ArticulatedTrainingResult, String> {
    control.check()?;
    if !(3..=32).contains(&cases.len()) {
        return Err("Training plan needs 3 to 32 episodes".into());
    }
    let mut setup = load_setup(paths)?;
    if expected_setup.is_some_and(|s| {
        s.source != setup.info.source
            || s.engine != setup.info.engine
            || s.settings_sha != setup.info.settings_sha
            || s.sensor_sha != setup.info.sensor_sha
    }) {
        return Err(
            "CAD, solver settings or sensor setup changed after review. Inspect the setup again."
                .into(),
        );
    }
    let base_settings_sha = setup.info.settings_sha.clone();
    let effective_settings = apply_context(&mut setup, variant)?;
    let ArticulatedSetup {
        info,
        input,
        profile,
        floor,
        friction,
        mount,
        mounts,
    } = setup;
    let source = &info.source;
    let settings_sha = info.settings_sha;
    let idx = joint.checked_sub(1).ok_or("Joint indices start at one")?;
    let coordinate = info
        .choices
        .iter()
        .find(|c| c.index == joint)
        .ok_or("Select an encoder-equipped movable joint")?
        .coordinate;
    control.begin(1, cases.len() * 2);
    let (prepared, families) = prepare_cases(&input, cases, idx, control)?;
    let plan_sha = plan_sha.unwrap_or_else(|| prepared_plan_hash(&prepared));
    let mut sensor_contract = None;
    let mut episodes = Vec::new();
    let mut per_input = BTreeMap::new();
    for (case, timeline, recipe, authored_sha) in prepared {
        control.check()?;
        let data = simulate_articulated_training_episode_controlled(
            &input,
            floor,
            friction,
            profile,
            &timeline,
            mount,
            mounts.clone(),
            &|| control.is_cancelled(),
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
        per_input.insert(case.id.clone(),json!({"timeline_sha256":recipe,"authored_timeline_sha256":authored_sha,"tempo_percent":case.tempo_percent,"dataset_sha256":hash(data.csv().as_bytes()),"transitions":data.transitions}));
        episodes.push(Episode {
            id: case.id,
            family: case.family,
            split: case.split,
            samples,
        });
        control.advance();
    }
    control.check()?;
    control.begin(2, 1);
    let model = fit(
        episodes
            .iter()
            .filter(|e| e.split == "train")
            .flat_map(|e| e.samples.iter().cloned()),
        false,
    )?;
    control.check()?;
    control.advance();
    control.begin(3, episodes.len());
    let mut split_scores = BTreeMap::<String, Metrics>::new();
    let mut family_scores = BTreeMap::<String, (String, Metrics)>::new();
    let mut episode_reports = Vec::new();
    for e in &episodes {
        control.check()?;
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
        control.advance();
    }
    control.check()?;
    control.begin(4, 1);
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
        "effective_solver_settings_sha256":settings_sha,"base_settings_sha256":base_settings_sha,"context_variant":variant,"effective_friction":friction,"plan_sha256":plan_sha,"joint_index":joint,
        "position_unit":coordinate.unit(),"horizon_ticks":1,"families":family_counts,"scores":split_reports,
        "per_family":family_reports,"per_episode":episode_reports,"worst_test_family":worst,
        "qualification":"One-step simulated encoder forecast only. Features use current observations, previous delta and origin command; no future labels or provenance. No hardware or closed-loop qualification."
    });
    control.check()?;
    control.advance();
    Ok(ArticulatedTrainingResult {
        report,
        model: model_record,
        effective_settings,
    })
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
    let paths = ArticulatedInputs {
        project: project.into(),
        settings: settings_path.into(),
        sensors: sensor_path.into(),
    };
    let (cases, sha) = load_articulated_plan(plan_path)?;
    let result = train_articulated_cases(
        &paths,
        cases,
        joint,
        None,
        Some(sha),
        &TrainingControl::default(),
    )?;
    std::fs::create_dir(output).map_err(|e| e.to_string())?;
    if let Err(e) = result
        .save_model(&output.join("model.json"))
        .and_then(|_| result.save_report(&output.join("report.json")))
        .and_then(|_| result.save_settings(&output.join("settings.json")))
    {
        let _ = std::fs::remove_file(output.join("model.json"));
        let _ = std::fs::remove_file(output.join("report.json"));
        let _ = std::fs::remove_file(output.join("settings.json"));
        let _ = std::fs::remove_dir(output);
        return Err(e);
    }
    Ok(result.report)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ContextStudy {
    version: u32,
    contexts: Vec<StudyContext>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StudyContext {
    id: String,
    variant: ArticulatedContextVariant,
}

/// Fit separate, exact-settings models across controlled physical contexts.
/// The identical authored family split is reused; no mixed settings or
/// cross-context inference is silently accepted.
pub fn train_articulated_study(
    project: &Path,
    settings: &Path,
    sensors: &Path,
    plan: &Path,
    study: &Path,
    joint: usize,
    output: &Path,
) -> Result<serde_json::Value, String> {
    if output.exists() {
        return Err("Choose a new study output directory.".into());
    }
    let paths = ArticulatedInputs {
        project: project.into(),
        settings: settings.into(),
        sensors: sensors.into(),
    };
    let (cases, plan_sha) = load_articulated_plan(plan)?;
    let bytes = read_bounded(study, 64 * 1024)?;
    let study: ContextStudy = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    if study.version != 1
        || !(2..=8).contains(&study.contexts.len())
        || study.contexts.len() * cases.len() > 96
    {
        return Err("Study requires 2–8 contexts and at most 96 total episode simulations.".into());
    }
    let base = inspect_articulated_setup(&paths)?;
    let mut ids = BTreeSet::new();
    let mut settings_ids = BTreeSet::new();
    for c in &study.contexts {
        if !valid_name(&c.id) || !ids.insert(c.id.clone()) {
            return Err("Invalid or duplicate study context ID".into());
        }
        let mut setup = load_setup(&paths)?;
        if setup.info.source != base.source
            || setup.info.settings_sha != base.settings_sha
            || setup.info.sensor_sha != base.sensor_sha
        {
            return Err("Base setup changed during context review".into());
        }
        let effective = apply_context(&mut setup, &c.variant)?;
        if !settings_ids.insert(hash(effective.binding_json()?.as_bytes())) {
            return Err("Duplicate effective physical context".into());
        }
    }
    let mut results = Vec::new();
    for c in study.contexts {
        let result = train_articulated_cases_variant(
            &paths,
            cases.clone(),
            joint,
            Some(&base),
            Some(plan_sha.clone()),
            &c.variant,
            &TrainingControl::default(),
        )?;
        results.push((c.id, result));
    }
    let contexts=results.iter().map(|(id,r)|json!({
        "id":id,"context_variant":r.report["context_variant"],"effective_settings_sha256":r.report["effective_solver_settings_sha256"],
        "effective_friction":r.report["effective_friction"],"families":r.report["families"],"scores":r.report["scores"],
        "model":format!("{id}/model.json"),"settings":format!("{id}/settings.json"),"report":format!("{id}/report.json")
    })).collect::<Vec<_>>();
    let summary = json!({"format":"mechalab_articulated_context_study_v1","source_sha256":base.source,"engine":base.engine,"plan_sha256":plan_sha,"joint_index":joint,"contexts":contexts,
        "qualification":"Each physical context trains its own model on the same train families and scores the same independent held-out families within that context. This is not cross-context or unseen-mass transfer. Each model requires its exact effective settings."});
    std::fs::create_dir(output).map_err(|e| e.to_string())?;
    let mut created = Vec::new();
    let result = (|| -> Result<(), String> {
        for (id, r) in &results {
            let dir = output.join(id);
            std::fs::create_dir(&dir).map_err(|e| e.to_string())?;
            created.push(dir.clone());
            r.save_model(&dir.join("model.json"))?;
            r.save_report(&dir.join("report.json"))?;
            r.save_settings(&dir.join("settings.json"))?;
        }
        save_output(
            &output.join("study.json"),
            &serde_json::to_vec_pretty(&summary).map_err(|e| e.to_string())?,
        )
    })();
    if let Err(error) = result {
        let _ = std::fs::remove_file(output.join("study.json"));
        for dir in created {
            for name in ["model.json", "report.json", "settings.json"] {
                let _ = std::fs::remove_file(dir.join(name));
            }
            let _ = std::fs::remove_dir(dir);
        }
        let _ = std::fs::remove_dir(output);
        return Err(error);
    }
    Ok(summary)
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
    fn desktop_articulated_context_study_and_tempo_variants() {
        let folder = std::path::PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap(),
        );
        let project = folder.join("assembly.json");
        let input = read_saved(&project, None, 1.).unwrap();
        let settings = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = settings.apply_to(&input).unwrap();
        let profile = SolverProfile::ArticulatedFloorMotors;
        let temp =
            std::env::temp_dir().join(format!("mecha-context-study-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let settings_path = temp.join("settings.json");
        SolverSettings::from_snapshot(&input, true, settings.friction, profile)
            .unwrap()
            .save_new(&settings_path)
            .unwrap();
        let sensors_path = temp.join("sensors.json");
        let mount = ImuMount::from_euler_degrees(2, [0.; 3], [0.; 3]).unwrap();
        let mounts = vec![EncoderMount {
            joint_index: 1,
            resolution: Resolution::Linear {
                metres_per_count: 0.00001,
            },
        }];
        EpisodeSensors::new(&input, mount, &mounts)
            .unwrap()
            .save_new(&sensors_path)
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
            ("train_a", "train", [0.21, -0.13, 0.05]),
            ("train_b", "train", [-0.19, 0.24, -0.08]),
            ("val_a", "validation", [0.16, -0.1, 0.12]),
            ("test_a", "test", [0.25, 0.03, -0.16]),
            ("test_b", "test", [-0.23, 0.15, -0.09]),
        ];
        let mut cases = Vec::new();
        for (id, split, targets) in schedules {
            let mut t = PositionTimeline::new(&input, &commands(0.)).unwrap();
            t.append(&input, 80, &commands(0.)).unwrap();
            for (tick, target) in [160, 240, 320].into_iter().zip(targets) {
                t.append(&input, tick, &commands(target)).unwrap();
            }
            let filename = format!("{id}.json");
            t.save_new(&input, &temp.join(&filename)).unwrap();
            cases.push(json!({"id":id,"family":id,"split":split,"timeline":filename}));
        }
        cases.push(json!({"id":"train_a_fast","family":"train_a","split":"train","timeline":"train_a.json","tempo_percent":125}));
        let plan = temp.join("plan.json");
        std::fs::write(
            &plan,
            serde_json::to_vec(&json!({"version":1,"episodes":cases})).unwrap(),
        )
        .unwrap();
        let body = input.bodies[2].id.unwrap();
        let study = temp.join("study.json");
        let contexts = json!([
            {"id":"nominal","variant":{}},
            {"id":"heavier","variant":{"mass_body_uuid":body,"mass_percent":125}},
            {"id":"smooth","variant":{"friction":0.2}}
        ]);
        std::fs::write(
            &study,
            serde_json::to_vec(&json!({"version":1,"contexts":contexts})).unwrap(),
        )
        .unwrap();
        let out = temp.join("output");
        let report = train_articulated_study(
            &project,
            &settings_path,
            &sensors_path,
            &plan,
            &study,
            2,
            &out,
        )
        .unwrap();
        let reports = report["contexts"].as_array().unwrap();
        assert_eq!(reports.len(), 3);
        crate::articulated_training_panel::check_desktop_articulated_context(
            &ArticulatedInputs {
                project: project.clone(),
                settings: settings_path.clone(),
                sensors: sensors_path.clone(),
            },
            &plan,
            ArticulatedContextVariant {
                mass_body_uuid: Some(body),
                mass_percent: 125,
                friction: None,
            },
            &out.join("heavier"),
            &temp,
        );
        let hashes = reports
            .iter()
            .map(|r| r["effective_settings_sha256"].as_str().unwrap())
            .collect::<BTreeSet<_>>();
        assert_eq!(hashes.len(), 3);
        for id in ["nominal", "heavier", "smooth"] {
            let dir = out.join(id);
            let r: serde_json::Value =
                serde_json::from_slice(&std::fs::read(dir.join("report.json")).unwrap()).unwrap();
            assert_eq!(r["families"], json!({"train":2,"validation":1,"test":2}));
            let cases = r["per_episode"].as_array().unwrap();
            let normal = cases.iter().find(|v| v["id"] == "train_a").unwrap();
            let fast = cases.iter().find(|v| v["id"] == "train_a_fast").unwrap();
            assert_eq!(normal["family"], fast["family"]);
            assert_eq!(
                normal["input"]["authored_timeline_sha256"],
                fast["input"]["authored_timeline_sha256"]
            );
            assert_ne!(
                normal["input"]["timeline_sha256"],
                fast["input"]["timeline_sha256"]
            );
            assert_eq!(normal["input"]["transitions"], 319);
            assert_eq!(fast["input"]["transitions"], 255);
            let saved = SolverSettings::load(&dir.join("settings.json")).unwrap();
            let effective = saved.apply_to(&input).unwrap();
            let mass = effective.bodies[2].input.mass_kg.unwrap();
            let expected_mass =
                input.bodies[2].input.mass_kg.unwrap() * if id == "heavier" { 1.25 } else { 1. };
            assert!((mass - expected_mass).abs() < 1e-12);
            assert!(
                (saved.assumptions().friction
                    - if id == "smooth" {
                        0.2
                    } else {
                        settings.friction
                    })
                .abs()
                    < 1e-12
            );
            let model = SavedArticulatedForecast::load(&dir.join("model.json")).unwrap();
            let t = PositionTimeline::load(&effective, &temp.join("test_a.json")).unwrap();
            let data = simulate_articulated_training_episode(
                &effective,
                true,
                saved.assumptions().friction,
                profile,
                &t,
                mount,
                mounts.clone(),
            )
            .unwrap();
            let review = model.review(data.csv()).unwrap();
            assert_eq!(review.points.len(), 318);
            if id != "nominal" {
                let nominal =
                    SavedArticulatedForecast::load(&out.join("nominal/model.json")).unwrap();
                assert!(nominal.review(data.csv()).is_err());
            }
            println!("ARTICULATED_CONTEXT {id} {}", r["scores"]["test"]);
        }
        // Splitting a retimed case away from its authored family fails even
        // if its own effective recipe hash differs.
        let mut leak = cases.clone();
        leak.last_mut().unwrap()["split"] = json!("test");
        leak.last_mut().unwrap()["family"] = json!("pretend_independent");
        let bad = temp.join("bad-plan.json");
        std::fs::write(
            &bad,
            serde_json::to_vec(&json!({"version":1,"episodes":leak})).unwrap(),
        )
        .unwrap();
        let rejected = temp.join("rejected");
        assert!(
            train_articulated(&project, &settings_path, &sensors_path, &bad, 2, &rejected).is_err()
        );
        assert!(!rejected.exists());
        let duplicate = temp.join("duplicate-contexts.json");
        std::fs::write(&duplicate,serde_json::to_vec(&json!({"version":1,"contexts":[{"id":"base","variant":{}},{"id":"same","variant":{"mass_body_uuid":body,"mass_percent":100}}]})).unwrap()).unwrap();
        assert!(
            train_articulated_study(
                &project,
                &settings_path,
                &sensors_path,
                &plan,
                &duplicate,
                2,
                &rejected
            )
            .err()
            .unwrap()
            .contains("Duplicate effective")
        );
        assert!(!rejected.exists());
        std::fs::remove_dir_all(temp).unwrap();
    }

    #[test]
    #[ignore = "Requires generated saved articulated friction CAD fixture"]
    fn desktop_articulated_shared_context_study() {
        let folder = std::path::PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap(),
        );
        let project = folder.join("assembly.json");
        let input = read_saved(&project, None, 1.).unwrap();
        let settings = AssemblySettings::load(&folder.join("settings.json")).unwrap();
        let input = settings.apply_to(&input).unwrap();
        let profile = SolverProfile::ArticulatedFloorMotors;
        let temp =
            std::env::temp_dir().join(format!("mecha-shared-study-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let settings_path = temp.join("settings.json");
        SolverSettings::from_snapshot(&input, true, settings.friction, profile)
            .unwrap()
            .save_new(&settings_path)
            .unwrap();
        let sensors_path = temp.join("sensors.json");
        let mount = ImuMount::from_euler_degrees(2, [0.; 3], [0.; 3]).unwrap();
        let mounts = vec![EncoderMount {
            joint_index: 1,
            resolution: Resolution::Linear {
                metres_per_count: 0.00001,
            },
        }];
        EpisodeSensors::new(&input, mount, &mounts)
            .unwrap()
            .save_new(&sensors_path)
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
            ("train_a", "train", [0.21, -0.13, 0.05]),
            ("train_b", "train", [-0.19, 0.24, -0.08]),
            ("val_a", "validation", [0.16, -0.1, 0.12]),
            ("test_a", "test", [0.25, 0.03, -0.16]),
            ("test_b", "test", [-0.23, 0.15, -0.09]),
        ];
        let mut cases = Vec::new();
        for (id, split, targets) in schedules {
            let mut t = PositionTimeline::new(&input, &commands(0.)).unwrap();
            t.append(&input, 80, &commands(0.)).unwrap();
            for (tick, target) in [160, 240, 320].into_iter().zip(targets) {
                t.append(&input, tick, &commands(target)).unwrap();
            }
            let filename = format!("{id}.json");
            t.save_new(&input, &temp.join(&filename)).unwrap();
            cases.push(json!({"id":id,"family":id,"split":split,"timeline":filename}));
        }
        cases.push(json!({"id":"train_a_fast","family":"train_a","split":"train","timeline":"train_a.json","tempo_percent":125}));
        let plan = temp.join("plan.json");
        std::fs::write(
            &plan,
            serde_json::to_vec(&json!({"version":1,"episodes":cases})).unwrap(),
        )
        .unwrap();
        let body = input.bodies[2].id.unwrap();
        let grid = temp.join("grid.json");
        std::fs::write(&grid,serde_json::to_vec(&json!({"version":1,"mass_body_uuid":body,"heavy_percent":125,"lower_friction":0.2})).unwrap()).unwrap();
        let report_file = temp.join("shared.json");
        let report = train_shared_context_study(
            &project,
            &settings_path,
            &sensors_path,
            &plan,
            &grid,
            2,
            &report_file,
        )
        .unwrap();
        crate::articulated_training_panel::check_desktop_shared_study(
            &ArticulatedInputs { project:project.clone(),settings:settings_path.clone(),sensors:sensors_path.clone() },
            &plan,&grid,&report_file,&temp,
        );
        let cells = report["contexts"].as_array().unwrap();
        assert_eq!(cells.len(), 4);
        assert_eq!(
            report["known_context_model"]["features"]
                .as_array()
                .unwrap()
                .len(),
            N + 2
        );
        assert_eq!(
            report["known_context_ablation"]["features"]
                .as_array()
                .unwrap()
                .len(),
            N
        );
        assert_eq!(
            report["transfer_training_contexts"],
            json!(["nominal", "heavy", "smooth"])
        );
        assert_eq!(cells[3]["id"], "heavy_smooth");
        assert_eq!(cells[3]["mass_kg"], cells[1]["mass_kg"]);
        assert_eq!(cells[3]["friction"], cells[2]["friction"]);
        let corner = &cells[3]["excluded_corner_test"];
        assert!(corner.is_object());
        assert!(
            cells[..3]
                .iter()
                .all(|c| c["excluded_corner_test"].is_null())
        );
        for c in cells {
            let test = &c["known_context_test"];
            for split in ["all", "moving", "stationary"] {
                let a = &test["aware"]["metrics"][split];
                for name in ["blind", "exact"] {
                    let b = &test[name]["metrics"][split];
                    assert_eq!(a["samples"], b["samples"]);
                    assert_eq!(a["constant_velocity_rmse_m"], b["constant_velocity_rmse_m"]);
                }
            }
            println!("SHARED_CONTEXT {} {}", c["id"], test);
        }
        println!("EXCLUDED_CORNER {}", corner);
        assert_eq!(
            corner["aware"]["metrics"]["all"]["samples"],
            cells[3]["known_context_test"]["aware"]["metrics"]["all"]["samples"]
        );
        assert_eq!(
            corner["aware"]["metrics"]["moving"]["constant_velocity_rmse_m"],
            corner["blind"]["metrics"]["moving"]["constant_velocity_rmse_m"]
        );
        assert!(SavedArticulatedForecast::load(&report_file).is_err());
        let model_file = temp.join("shared-model.json");
        export_shared_forecast(&report_file, &model_file).unwrap();
        let frozen = SavedSharedForecast::load(&model_file).unwrap();
        assert!(SavedArticulatedForecast::load(&model_file).is_err());
        assert!(export_shared_forecast(&report_file, &model_file).is_err());
        let mut panel = crate::prediction_review::PredictionPanel::default();
        let desktop_model=temp.join("desktop-shared-model.json");
        panel.export_shared_from_study(&report_file,&desktop_model).unwrap();
        assert_eq!(std::fs::read(&model_file).unwrap(),std::fs::read(&desktop_model).unwrap());
        let mut nominal_trace = None;
        for cell in cells {
            let effective = SolverSettings::from_json(
                &serde_json::to_vec(&cell["effective_settings"]).unwrap(),
            )
            .unwrap();
            let scene = effective.apply_to(&input).unwrap();
            let mut sq = 0.;
            let mut moving = 0;
            let mut fallbacks = 0;
            for case in ["test_a", "test_b"] {
                let timeline =
                    PositionTimeline::load(&scene, &temp.join(format!("{case}.json"))).unwrap();
                let data = simulate_articulated_training_episode(
                    &scene,
                    true,
                    effective.assumptions().friction,
                    profile,
                    &timeline,
                    mount,
                    mounts.clone(),
                )
                .unwrap();
                let review = frozen.review(data.csv()).unwrap();
                panel.evaluate(Ok(data.csv())).unwrap();
                assert_eq!(
                    panel.review.as_ref().unwrap().moving_rmse,
                    review.moving_rmse
                );
                assert_eq!(
                    panel.review.as_ref().unwrap().fallback_count,
                    review.fallback_count
                );
                assert!(
                    frozen
                        .context_description(data.csv())
                        .unwrap()
                        .contains(cell["id"].as_str().unwrap())
                );
                moving += review.moving_scored;
                sq += review.moving_rmse.unwrap().powi(2) * review.moving_scored as f64;
                fallbacks += review.fallback_count;
                if cell["id"] == "nominal" && case == "test_a" {
                    nominal_trace = Some(data.csv().to_owned());
                }
            }
            let known = &cell["known_context_test"]["aware"]["metrics"];
            assert_eq!(
                moving,
                known["moving"]["samples"].as_u64().unwrap() as usize
            );
            assert_eq!(
                fallbacks,
                known["all"]["fallback_samples"].as_u64().unwrap() as usize
            );
            assert!(
                ((sq / moving as f64).sqrt() - known["moving"]["guarded_rmse_m"].as_f64().unwrap())
                    .abs()
                    < 1e-12
            );
        }
        let nominal = nominal_trace.unwrap();
        let (origins, _) = articulated_origin_csv(&nominal).unwrap();
        let origin_file = temp.join("origins.csv");
        std::fs::write(&origin_file, &origins).unwrap();
        assert_eq!(
            predict_shared_forecast(&model_file, &origin_file, &temp.join("prediction.csv"))
                .unwrap(),
            318
        );
        let labeled_file = temp.join("labeled.csv");
        std::fs::write(&labeled_file, &nominal).unwrap();
        assert!(
            predict_shared_forecast(&model_file, &labeled_file, &temp.join("refused.csv")).is_err()
        );
        assert!(!temp.join("refused.csv").exists());
        let mutate_cell = |csv: &str, column: &str, value: &str| {
            let mut lines = csv.lines();
            let header = lines.next().unwrap();
            let index = header.split(',').position(|v| v == column).unwrap();
            let mut new = header.to_owned();
            new.push('\n');
            for (n, line) in lines.enumerate() {
                let mut fields = line.split(',').collect::<Vec<_>>();
                if n == 7 {
                    fields[index] = value;
                }
                new.push_str(&fields.join(","));
                new.push('\n');
            }
            new
        };
        assert!(
            panel
                .evaluate(Ok(&mutate_cell(&nominal, "meta_body_03_mass_kg", "0.22")))
                .is_err()
        );
        assert!(panel.review.is_none());
        assert!(
            frozen
                .review(&mutate_cell(&nominal, "meta_friction", "0.300000000000"))
                .is_err()
        );
        assert!(
            frozen
                .review(&mutate_cell(
                    &nominal,
                    "meta_encoder_02_metres_per_count",
                    "0.000020000000"
                ))
                .is_err()
        );
        let mut setup = load_setup(&ArticulatedInputs {
            project: project.clone(),
            settings: settings_path.clone(),
            sensors: sensors_path.clone(),
        })
        .unwrap();
        apply_context(
            &mut setup,
            &ArticulatedContextVariant {
                mass_body_uuid: Some(body),
                mass_percent: 110,
                friction: Some(0.3),
            },
        )
        .unwrap();
        let t = PositionTimeline::load(&setup.input, &temp.join("test_a.json")).unwrap();
        let unknown = simulate_articulated_training_episode(
            &setup.input,
            true,
            setup.friction,
            profile,
            &t,
            mount,
            mounts.clone(),
        )
        .unwrap();
        assert!(
            frozen
                .review(unknown.csv())
                .err()
                .unwrap()
                .contains("not among")
        );
        panel.evaluate(Ok(&nominal)).unwrap();
        let ctx = eframe::egui::Context::default();
        let mut output = ctx.run_ui(eframe::egui::RawInput::default(), |ui| {
            panel.draw_review(ui);
        });
        output.textures_delta.clear();
        assert!(panel.review.is_some());
        let mut corrupt: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&model_file).unwrap()).unwrap();
        corrupt["contexts"][1]["settings_binding"] =
            corrupt["contexts"][0]["settings_binding"].clone();
        let invalid = temp.join("invalid-model.json");
        std::fs::write(&invalid, serde_json::to_vec(&corrupt).unwrap()).unwrap();
        assert!(SavedSharedForecast::load(&invalid).is_err());
        let mut corrupt: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&model_file).unwrap()).unwrap();
        corrupt["model"]["weights"] = json!([0.]);
        std::fs::write(&invalid, serde_json::to_vec(&corrupt).unwrap()).unwrap();
        assert!(SavedSharedForecast::load(&invalid).is_err());
        println!(
            "SHARED_RELOAD verified all four held-out scores and rejected unknown/tampered settings"
        );
        let mut leak = cases.clone();
        leak.last_mut().unwrap()["split"] = json!("test");
        leak.last_mut().unwrap()["family"] = json!("renamed");
        let bad = temp.join("bad-plan.json");
        std::fs::write(
            &bad,
            serde_json::to_vec(&json!({"version":1,"episodes":leak})).unwrap(),
        )
        .unwrap();
        let rejected = temp.join("rejected.json");
        assert!(
            train_shared_context_study(
                &project,
                &settings_path,
                &sensors_path,
                &bad,
                &grid,
                2,
                &rejected
            )
            .is_err()
        );
        assert!(!rejected.exists());
        assert!(
            train_shared_context_study(
                &project,
                &settings_path,
                &sensors_path,
                &plan,
                &grid,
                2,
                &report_file
            )
            .is_err()
        );
        std::fs::remove_dir_all(temp).unwrap();
    }

    #[test]
    #[ignore = "Requires generated saved articulated rotary CAD fixture"]
    fn desktop_articulated_rotary_train_and_reload() {
        let folder = std::path::PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_ARTICULATED_ROTARY_FIXTURE").unwrap(),
        );
        let project = folder.join("assembly.json");
        let input = read_saved(&project, None, 1.).unwrap();
        let (friction, profile) = (0.4, SolverProfile::ArticulatedMotors);
        let temp = std::env::temp_dir().join(format!("mecha-art-rotary-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&temp).unwrap();
        let settings = temp.join("settings.json");
        SolverSettings::from_snapshot(&input, false, friction, profile)
            .unwrap()
            .save_new(&settings)
            .unwrap();
        let sensors = temp.join("sensors.json");
        let mount = ImuMount::from_euler_degrees(1, [0.01, 0., 0.], [0.; 3]).unwrap();
        let encoders = vec![EncoderMount {
            joint_index: 0,
            resolution: Resolution::Rotary {
                counts_per_turn: 65536,
            },
        }];
        EpisodeSensors::new(&input, mount, &encoders)
            .unwrap()
            .save_new(&sensors)
            .unwrap();
        let commands = |q: f64| {
            vec![Some(PositionDrive {
                target: q,
                stiffness: 1.0,
                damping: 0.025,
                max_effort: 0.08,
            })]
        };
        let schedules = [
            ("train_a", "train", [0.6, -0.35, 0.2, 0.0]),
            ("train_b", "train", [-0.7, 0.45, -0.1, 0.3]),
            ("train_c", "train", [0.35, 0.9, -0.5, -0.3]),
            ("train_d", "train", [-0.45, -0.8, 0.7, 0.25]),
            ("val_a", "validation", [0.55, -0.4, 0.35, -0.1]),
            ("val_b", "validation", [-0.62, 0.4, 0.68, -0.22]),
            ("test_a", "test", [0.68, 0.22, -0.45, 0.12]),
            ("test_b", "test", [-0.51, 0.79, -0.2, -0.38]),
        ];
        let mut cases = Vec::new();
        for (id, split, targets) in schedules {
            let mut t = PositionTimeline::new(&input, &commands(0.)).unwrap();
            for (tick, target) in [120, 240, 360, 480].into_iter().zip(targets) {
                t.append(&input, tick, &commands(target)).unwrap();
            }
            let name = format!("{id}.json");
            t.save_new(&input, &temp.join(&name)).unwrap();
            cases.push(json!({"id":id,"family":id,"split":split,"timeline":name}));
        }
        let plan = temp.join("plan.json");
        std::fs::write(
            &plan,
            serde_json::to_vec(&json!({"version":1,"episodes":cases})).unwrap(),
        )
        .unwrap();
        let output = temp.join("trained");
        let report = train_articulated(&project, &settings, &sensors, &plan, 1, &output).unwrap();
        println!("ARTICULATED_ROTARY_TEST {}", report["scores"]["test"]);
        assert_eq!(
            report["families"],
            json!({"train":4,"validation":2,"test":2})
        );
        let model = SavedArticulatedForecast::load(&output.join("model.json")).unwrap();
        let t = PositionTimeline::load(&input, &temp.join("test_b.json")).unwrap();
        let data = simulate_articulated_training_episode(
            &input, false, friction, profile, &t, mount, encoders,
        )
        .unwrap();
        let review = model.review(data.csv()).unwrap();
        assert_eq!(review.position_unit, "rad");
        assert_eq!(review.points.len(), 478);
        let expected = report["per_episode"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["id"] == "test_b")
            .unwrap()["metrics"]["moving"]["guarded_rmse_rad"]
            .as_f64()
            .unwrap();
        assert!((review.moving_rmse.unwrap() - expected).abs() < 1e-12);
        assert!(
            review
                .points
                .iter()
                .all(|p| p.guarded_delta.abs() <= std::f64::consts::PI)
        );
        assert!(review.points.iter().any(|p| p.origin > 6.0));
        assert!(review.points.iter().any(|p| p.origin < 0.1));
        std::fs::remove_dir_all(temp).unwrap();
    }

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
        crate::articulated_training_panel::check_articulated_desktop_training(
            &project, &settings, &sensors, &plan, 2, &output, &temp,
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
        let model_path = output.join("model.json");
        let loaded = SavedArticulatedForecast::load(&model_path).unwrap();
        // Independent held-out trace: reload without fitting, strip the true
        // labels, then compare with the original evaluation report.
        let test_timeline = PositionTimeline::load(&input, &temp.join("test_a.json")).unwrap();
        let calls = std::cell::Cell::new(0);
        let cancelled = || {
            calls.set(calls.get() + 1);
            calls.get() > 3
        };
        assert!(
            simulate_articulated_training_episode_controlled(
                &input,
                true,
                friction,
                profile,
                &test_timeline,
                mount,
                encoders.clone(),
                &cancelled
            )
            .err()
            .unwrap()
            .contains("cancelled during simulation")
        );
        assert_eq!(calls.get(), 4);
        let test_data = simulate_articulated_training_episode(
            &input,
            true,
            friction,
            profile,
            &test_timeline,
            mount,
            encoders.clone(),
        )
        .unwrap();
        let review = loaded.review(test_data.csv()).unwrap();
        assert_eq!(review.points.len(), 538);
        let expected = report["per_episode"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["id"] == "test_a")
            .unwrap()["metrics"]["moving"]["guarded_rmse_m"]
            .as_f64()
            .unwrap();
        assert!((review.moving_rmse.unwrap() - expected).abs() < 1e-12);
        let data_file = temp.join("heldout.csv");
        let origins = temp.join("heldout-origins.csv");
        let predictions = temp.join("predictions.csv");
        test_data.save_new(&data_file).unwrap();
        let noise = temp.join("imu-noise.json");
        std::fs::write(
            &noise,
            serde_json::to_vec(&json!({
                "version":1,"seed":1,
                "accel_bias_m_s2":[0.,0.,0.],"accel_uniform_half_width_m_s2":[0.,0.,0.],
                "gyro_bias_rad_s":[0.,0.,0.],"gyro_uniform_half_width_rad_s":[0.,0.,0.]
            }))
            .unwrap(),
        )
        .unwrap();
        let stress = temp.join("imu-stress.json");
        assert_eq!(
            run_imu_robustness(&model_path, &data_file, &noise, &stress).unwrap(),
            538
        );
        let stress_report: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&stress).unwrap()).unwrap();
        assert_eq!(stress_report["clean"], stress_report["noisy_imu"]);
        assert_eq!(stress_report["identical_prediction_rows"], 538);
        assert!(
            (stress_report["clean"]["moving"]["guarded_rmse_m"]
                .as_f64()
                .unwrap()
                - expected)
                .abs()
                < 1e-12
        );
        assert_eq!(origin_articulated(&data_file, &origins).unwrap(), 539);
        assert_eq!(
            predict_articulated(&model_path, &origins, &predictions).unwrap(),
            538
        );
        let origins_text = std::fs::read_to_string(&origins).unwrap();
        assert!(
            !origins_text
                .lines()
                .next()
                .unwrap()
                .split(',')
                .any(|h| h.starts_with("next_") || h.starts_with("meta_next_"))
        );
        let predicted = std::fs::read_to_string(&predictions).unwrap();
        for (row, point) in predicted.lines().skip(1).zip(&review.points) {
            let r = row.split(',').collect::<Vec<_>>();
            assert_eq!(r[0].parse::<usize>().unwrap(), point.origin_tick);
            assert_eq!(r[1].parse::<usize>().unwrap(), point.endpoint_tick);
            assert!((r[5].parse::<f64>().unwrap() - point.guarded_delta).abs() < 1e-9);
        }
        assert!(loaded.compute(test_data.csv()).is_err());
        assert!(predict_articulated(&model_path, &origins, &predictions).is_err());
        for (old, new) in [
            (
                loaded.engine().to_owned(),
                "rapier3d-f64-articulated-motors-v1".to_owned(),
            ),
            (
                loaded.record.effective_solver_settings_sha256.clone(),
                "0".repeat(64),
            ),
            (loaded.source().to_owned(), "1".repeat(64)),
        ] {
            assert!(loaded.compute(&origins_text.replace(&old, &new)).is_err());
        }
        let wrong_sensor = origins_text.replace(",0.000010000000,", ",0.000020000000,");
        assert_ne!(wrong_sensor, origins_text);
        assert!(loaded.compute(&wrong_sensor).is_err());
        let mut wrong_rows: Vec<String> = origins_text.lines().map(str::to_owned).collect();
        let count_col = wrong_rows[0]
            .split(',')
            .position(|v| v == "obs_encoder_02_count")
            .unwrap();
        let mut wrong_row = wrong_rows[1].split(',').collect::<Vec<_>>();
        wrong_row[count_col] = "99999";
        wrong_rows[1] = wrong_row.join(",");
        assert!(loaded.compute(&wrong_rows.join("\n")).is_err());
        let invalid_model = temp.join("invalid-model.json");
        let mut bad = record.clone();
        bad["model"]["weights"].as_array_mut().unwrap().pop();
        std::fs::write(&invalid_model, serde_json::to_vec(&bad).unwrap()).unwrap();
        assert!(SavedArticulatedForecast::load(&invalid_model).is_err());
        let mut panel = crate::prediction_review::PredictionPanel::default();
        panel.load(&model_path).unwrap();
        panel.evaluate(Ok(test_data.csv())).unwrap();
        assert_eq!(panel.review.as_ref().unwrap().scored, 538);
        let ctx = eframe::egui::Context::default();
        let mut draw = ctx.run_ui(eframe::egui::RawInput::default(), |ui| {
            eframe::egui::CentralPanel::default().show(ui, |ui| panel.draw_review(ui));
        });
        draw.textures_delta.clear();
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
