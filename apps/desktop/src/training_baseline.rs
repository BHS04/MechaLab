//! CPU-only direct linear and rotary encoder forecasting, with measured history at forecast origin.
//! Trains only on manifest train episodes, not on validation/test.
use serde::{Deserialize, Serialize};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Read, Write},
    path::Path,
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
};

const FEATURES: [&str; N] = [
    "position_m",
    "previous_delta_m",
    "applied_target_error_m",
    "target_change_m",
    "stiffness_n_m",
    "damping_ns_m",
    "effort_limit_n",
    "imu_ax",
    "imu_ay",
    "imu_az",
    "imu_wx",
    "imu_wy",
    "imu_wz",
];
const ROTARY_FEATURES: [&str; N] = [
    "sin_position",
    "previous_shortest_delta_rad",
    "applied_target_error_rad",
    "cos_position",
    "stiffness_nm_rad",
    "damping_nms_rad",
    "effort_limit_nm",
    "imu_ax",
    "imu_ay",
    "imu_az",
    "imu_wx",
    "imu_wy",
    "imu_wz",
];
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Coordinate {
    Linear,
    Rotary,
}
impl Coordinate {
    pub(crate) fn unit(self) -> &'static str {
        match self {
            Self::Linear => "m",
            Self::Rotary => "rad",
        }
    }
    fn kind(self) -> &'static str {
        match self {
            Self::Linear => "prismatic",
            Self::Rotary => "revolute",
        }
    }
    fn mode(self) -> &'static str {
        match self {
            Self::Linear => "linear",
            Self::Rotary => "rotary",
        }
    }
    fn diff(self, to: f64, from: f64) -> f64 {
        let d = to - from;
        match self {
            Self::Linear => d,
            Self::Rotary => {
                (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
            }
        }
    }
    fn features(self) -> &'static [&'static str; N] {
        match self {
            Self::Linear => &FEATURES,
            Self::Rotary => &ROTARY_FEATURES,
        }
    }
}
const N: usize = 13;
const RIDGE: f64 = 0.001;
const MAX_ROWS: usize = 7200;
#[path = "articulated_learning.rs"]
mod articulated;
pub use articulated::{train_age_aware,export_imu_model,predict_imu_model,predict_measured_imu,train_imu_augmentation_study,run_imu_robustness,train_articulated,origin_articulated,predict_articulated,train_articulated_study,train_shared_context_study,export_shared_forecast,predict_shared_forecast};
pub(crate) use articulated::{SavedImuForecast,ImuReviewProfile,SavedArticulatedForecast,SavedSharedForecast,SharedReplayContext,ArticulatedInputs,ArticulatedCase,ArticulatedSetupInfo,ArticulatedTrainingResult,inspect_articulated_setup,load_articulated_plan,train_articulated_cases,train_articulated_cases_variant,ArticulatedContextVariant,SharedStudyGrid,SharedStudyResult,run_shared_context_study};
#[path = "training_frozen.rs"]
mod frozen;
pub(crate) use frozen::{ForecastReview, SavedForecast};
pub use frozen::{freeze, origin_trace, predict_trace};

#[derive(Deserialize)]
struct Manifest {
    version: u32,
    schema_version: u32,
    sample_rate_hz: u32,
    status: String,
    source_sha256: String,
    sensor_sha256: String,
    unique_dataset_count: usize,
    joint_contract: Vec<Contract>,
    #[serde(default)]
    sensor_config: Option<serde_json::Value>,
    episodes: Vec<Entry>,
}
#[derive(Deserialize)]
struct Contract {
    joint_index: usize,
    kind: String,
    coordinate_unit: String,
    #[serde(default)]
    name: String,
}
#[derive(Deserialize)]
struct Entry {
    id: String,
    family: String,
    split: String,
    outcome: String,
    output: String,
    dataset_sha256: String,
    source_sha256: String,
    sensor_sha256: String,
    input_identity_sha256: String,
    expected_transitions: usize,
    actual_transitions: usize,
}
#[derive(Clone)]
struct Sample {
    x: [f64; N],
    companion: [f64; 7],
    intermediate_motion: bool,
    position: f64,
    next_position: f64,
    delta: f64,
    previous_delta: f64,
}
struct Episode {
    id: String,
    family: String,
    split: String,
    samples: Vec<Sample>,
}
#[derive(Serialize)]
struct Model {
    feature_mean: Vec<f64>,
    feature_scale: Vec<f64>,
    feature_min: Vec<f64>,
    feature_max: Vec<f64>,
    weights: Vec<f64>,
    intercept_m: f64,
}
#[derive(Default, Clone, Copy)]
struct Errors {
    n: usize,
    model_sq: f64,
    guarded_sq: f64,
    fallback_samples: usize,
    persist_sq: f64,
    velocity_sq: f64,
}
#[derive(Default)]
struct Metrics {
    all: Errors,
    moving: Errors,
    stationary: Errors,
    returned: usize,
}
fn hash(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn read_bounded(path: &Path, max: u64) -> Result<Vec<u8>, String> {
    let mut bytes = Vec::new();
    std::fs::File::open(path)
        .map_err(|e| e.to_string())?
        .take(max + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > max {
        return Err("Input exceeds bounded file size.".into());
    }
    Ok(bytes)
}
fn same_group(groups: &mut BTreeMap<String, String>, key: &str, split: &str) -> Result<(), String> {
    if groups
        .insert(key.into(), split.into())
        .is_some_and(|s| s != split)
    {
        return Err("Manifest leaks an episode or family across splits.".into());
    }
    Ok(())
}
fn filename(s: &str) -> bool {
    s.strip_suffix(".csv").is_some_and(|p| {
        !p.is_empty()
            && p.len() <= 64
            && p.bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
    })
}
fn number(s: &str) -> Result<f64, String> {
    let v = s
        .parse::<f64>()
        .map_err(|_| "Missing numeric observation or action")?;
    if !v.is_finite() || v.abs() > 1e9 {
        return Err("Nonfinite or unbounded numeric field".into());
    }
    Ok(v)
}
fn read_episode(
    bytes: &[u8],
    source: &str,
    joint: usize,
    expected: usize,
    coordinate: Coordinate,
    header_contract: &mut Option<String>,
    sensor_contract: &mut Option<Vec<(String, String)>>,
) -> Result<Vec<Sample>, String> {
    read_samples(
        bytes,
        source,
        joint,
        Some(expected),
        coordinate,
        header_contract,
        sensor_contract,
    )
}

// A labeled training trace has next-observation fields. An inference trace
// must omit every next_* field; both paths build identical origin features.
fn read_samples(
    bytes: &[u8],
    source: &str,
    joint: usize,
    expected: Option<usize>,
    coordinate: Coordinate,
    header_contract: &mut Option<String>,
    sensor_contract: &mut Option<Vec<(String, String)>>,
) -> Result<Vec<Sample>, String> {
    let labeled = expected.is_some();
    let text = std::str::from_utf8(bytes).map_err(|_| "Dataset is not UTF-8")?;
    let mut lines = text.lines();
    let h = lines.next().ok_or("Missing CSV header")?;
    if header_contract.as_deref().is_some_and(|prev| prev != h) {
        return Err("Dataset headers differ within the homogeneous batch.".into());
    }
    *header_contract = Some(h.into());
    let header = h.split(',').collect::<Vec<_>>();
    if !labeled && header.iter().any(|s| s.starts_with("next_")) {
        return Err("Prediction input must omit all next_* columns.".into());
    }
    if header.len() > 1024
        || header
            .iter()
            .enumerate()
            .any(|(i, c)| header[..i].contains(c))
    {
        return Err("Invalid CSV header".into());
    }
    let col = |name: &str| {
        header
            .iter()
            .position(|c| *c == name)
            .ok_or_else(|| format!("Missing column {name}"))
    };
    let tag = format!("{joint:02}");
    let tick = col("tick")?;
    let time = col("time_s")?;
    let ntick = labeled.then(|| col("next_tick")).transpose()?;
    let version = col("schema_version")?;
    let source_col = col("meta_source_sha256")?;
    let pos = col(&format!("obs_encoder_{tag}_position"))?;
    let next = labeled
        .then(|| col(&format!("next_obs_encoder_{tag}_position")))
        .transpose()?;
    let (target_name, k_name, d_name, effort_name, resolution_name) = match coordinate {
        Coordinate::Linear => (
            "target_m",
            "stiffness_n_m",
            "damping_ns_m",
            "effort_limit_n",
            "metres_per_count",
        ),
        Coordinate::Rotary => (
            "target_rad",
            "stiffness_nm_rad",
            "damping_nms_rad",
            "effort_limit_nm",
            "counts_per_turn",
        ),
    };
    let target = col(&format!("action_position_joint_{tag}_{target_name}"))?;
    let k = col(&format!("action_position_joint_{tag}_{k_name}"))?;
    let d = col(&format!("action_position_joint_{tag}_{d_name}"))?;
    let effort = col(&format!("action_position_joint_{tag}_{effort_name}"))?;
    let mode = col(&format!("meta_encoder_{tag}_encoder_mode"))?;
    let unit = col(&format!("meta_encoder_{tag}_position_unit"))?;
    let resolution = col(&format!("meta_encoder_{tag}_{resolution_name}"))?;
    let count = col(&format!("obs_encoder_{tag}_count"))?;
    let next_count = labeled
        .then(|| col(&format!("next_obs_encoder_{tag}_count")))
        .transpose()?;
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
            (h.starts_with("meta_encoder_")
                || (h.starts_with("meta_imu_") && !h.ends_with("body_mass_kg")))
            .then_some(i)
        })
        .collect::<Vec<_>>();
    let mut samples = Vec::new();
    let mut prev: Option<(f64, Option<f64>, f64)> = None;
    let mut rows = 0;
    for line in lines {
        rows += 1;
        if rows > MAX_ROWS {
            return Err("Episode sample bound exceeded".into());
        }
        let r = line.split(',').collect::<Vec<_>>();
        if r.len() != header.len()
            || r[version] != "1"
            || r[source_col] != source
            || r[mode] != coordinate.mode()
            || r[unit] != coordinate.unit()
            || r[tick].parse::<usize>().ok() != Some(rows)
            || (number(r[time])? - rows as f64 / 240.).abs() > 1e-10
            || ntick.is_some_and(|i| r[i].parse::<usize>().ok() != Some(rows + 1))
        {
            return Err("Episode timing, source or encoder contract is invalid.".into());
        }
        let meta = sensor_cols
            .iter()
            .map(|&i| (header[i].to_owned(), r[i].to_owned()))
            .collect::<Vec<_>>();
        if sensor_contract
            .as_ref()
            .is_some_and(|previous| *previous != meta)
        {
            return Err("Sensor channel metadata changed within batch".into());
        }
        if sensor_contract.is_none() {
            *sensor_contract = Some(meta);
        }
        let q = number(r[pos])?;
        let qn = next.map(|i| number(r[i])).transpose()?;
        match coordinate {
            Coordinate::Linear if !(0.000001..=0.1).contains(&number(r[resolution])?) => {
                return Err("Invalid linear encoder resolution".into());
            }
            Coordinate::Rotary => {
                let n = r[resolution]
                    .parse::<u32>()
                    .map_err(|_| "Invalid rotary resolution")?;
                if !(2..=1_048_576).contains(&n) {
                    return Err("Invalid rotary encoder resolution".into());
                }
                let mut observations = vec![(q, r[count])];
                if let (Some(qn), Some(i)) = (qn, next_count) {
                    observations.push((qn, r[i]));
                }
                for (v, c) in observations {
                    let c = c.parse::<u32>().map_err(|_| "Invalid rotary count")?;
                    if c >= n
                        || !(0.0..std::f64::consts::TAU).contains(&v)
                        || (v - c as f64 * std::f64::consts::TAU / n as f64).abs() > 1e-10
                    {
                        return Err("Rotary count and position disagree".into());
                    }
                }
            }
            Coordinate::Linear => {}
        }
        let command = number(r[target])?;
        // All inputs at t or the commanded action t→t+1. No next observations
        // enter features; the first row is dropped to get history within episode.
        if let Some((prior_q, prior_next, prior_target)) = prev {
            if prior_next.is_some_and(|v| (v - q).abs() > 1e-10) {
                return Err("Discontinuous encoder observations".into());
            }
            let v = coordinate.diff(q, prior_q);
            let mut x = [0.; N];
            x[..7].copy_from_slice(&[
                if coordinate == Coordinate::Rotary {
                    q.sin()
                } else {
                    q
                },
                v,
                coordinate.diff(command, q),
                if coordinate == Coordinate::Rotary {
                    q.cos()
                } else {
                    command - prior_target
                },
                number(r[k])?,
                number(r[d])?,
                number(r[effort])?,
            ]);
            for (i, &c) in imu.iter().enumerate() {
                x[7 + i] = number(r[c])?;
            }
            samples.push(Sample {
                x,
                companion: [0.; 7],
                intermediate_motion: false,
                position: q,
                next_position: qn.unwrap_or(q),
                delta: qn.map_or(0., |qn| coordinate.diff(qn, q)),
                previous_delta: v,
            });
        }
        prev = Some((q, qn, command));
    }
    if expected.is_some_and(|n| n != rows) || samples.is_empty() {
        return Err("Episode length does not match manifest or has no history.".into());
    }
    Ok(samples)
}

// Build direct endpoint labels within one episode. Only the origin sample
// contributes input features; future measured position appears exclusively in
// the supervised label. Constant velocity is frozen at the origin.
fn direct_horizon(
    samples: Vec<Sample>,
    ticks: usize,
    coordinate: Coordinate,
) -> Result<Vec<Sample>, String> {
    if ![1, 6, 24].contains(&ticks) {
        return Err("Forecast horizon must be 1, 6 or 24 ticks.".into());
    }
    if samples.len() < ticks {
        return Err("Episode is too short for forecast horizon.".into());
    }
    if ticks == 1 {
        return Ok(samples);
    }
    Ok(samples
        .windows(ticks)
        .map(|window| {
            let mut s = window[0].clone();
            let end = &window[ticks - 1];
            s.delta = if coordinate == Coordinate::Linear {
                end.position + end.delta - s.position
            } else {
                coordinate.diff(end.next_position, s.position)
            };
            s.intermediate_motion = window.iter().any(|step| step.delta.abs() > 1e-12);
            s.previous_delta *= ticks as f64;
            s
        })
        .collect())
}

impl Sample {
    fn features(&self, width: usize) -> impl Iterator<Item = f64> + '_ {
        self.x
            .iter()
            .chain(self.companion.iter())
            .copied()
            .take(width)
    }
    fn feature(&self, i: usize) -> f64 {
        if i < N {
            self.x[i]
        } else {
            self.companion[i - N]
        }
    }
}

fn fit(samples: impl Iterator<Item = Sample> + Clone, coupled: bool) -> Result<Model, String> {
    fit_width(samples, if coupled { N + 7 } else { N })
}

fn fit_width(samples: impl Iterator<Item = Sample> + Clone, width: usize) -> Result<Model, String> {
    if !(N..=N + 7).contains(&width) {
        return Err("Invalid regression feature width".into());
    }
    let n = samples.clone().count();
    if n < 32 {
        return Err("Need at least 32 training transitions with history.".into());
    }
    let n = n as f64;
    let mut mean = vec![0.; width];
    let mut scale = vec![0.; width];
    let mut intercept = 0.;
    let mut min = vec![f64::INFINITY; width];
    let mut max = vec![f64::NEG_INFINITY; width];
    for s in samples.clone() {
        for (i, v) in s.features(width).enumerate() {
            mean[i] += v / n;
            min[i] = min[i].min(v);
            max[i] = max[i].max(v);
        }
        intercept += s.delta / n;
    }
    for s in samples.clone() {
        for (i, v) in s.features(width).enumerate() {
            scale[i] += (v - mean[i]).powi(2) / n;
        }
    }
    for v in &mut scale {
        *v = v.sqrt().max(1e-9);
    }
    let mut a = vec![vec![0.; width + 1]; width];
    for s in samples {
        let z: Vec<_> = (0..width)
            .map(|i| (s.feature(i) - mean[i]) / scale[i])
            .collect();
        for i in 0..width {
            for j in 0..width {
                a[i][j] += z[i] * z[j] / n;
            }
            a[i][width] += z[i] * (s.delta - intercept) / n;
        }
    }
    for (i, row) in a.iter_mut().enumerate() {
        row[i] += RIDGE;
    }
    // Pivoted Gaussian elimination on a small regularized normal equation.
    for i in 0..width {
        let p = (i..width)
            .max_by(|&a_idx, &b_idx| a[a_idx][i].abs().total_cmp(&a[b_idx][i].abs()))
            .unwrap();
        a.swap(i, p);
        let pivot = a[i][i];
        if !pivot.is_finite() || pivot.abs() < 1e-15 {
            return Err("Regression became singular.".into());
        }
        for j in i..=width {
            a[i][j] /= pivot;
        }
        for r in 0..width {
            if r != i {
                let f = a[r][i];
                for j in i..=width {
                    a[r][j] -= f * a[i][j];
                }
            }
        }
    }
    let weights: Vec<_> = (0..width).map(|i| a[i][width]).collect();
    if weights.iter().any(|x| !x.is_finite()) {
        return Err("Nonfinite fitted coefficients.".into());
    }
    Ok(Model {
        feature_mean: mean,
        feature_scale: scale,
        feature_min: min,
        feature_max: max,
        weights,
        intercept_m: intercept,
    })
}
impl Model {
    fn predict(&self, s: &Sample) -> f64 {
        self.intercept_m
            + (0..self.weights.len())
                .map(|i| {
                    self.weights[i] * (s.feature(i) - self.feature_mean[i]) / self.feature_scale[i]
                })
                .sum::<f64>()
    }
}
impl Model {
    fn guarded(&self, s: &Sample, raw: f64) -> (f64, bool) {
        // Deliberately do not extrapolate beyond the training envelope.
        // Previous measured delta is a causal, model-free fallback.
        let outside = (0..self.weights.len()).any(|i| {
            let margin = (self.feature_max[i] - self.feature_min[i]) * 0.05 + 1e-8;
            s.feature(i) < self.feature_min[i] - margin
                || s.feature(i) > self.feature_max[i] + margin
        });
        if outside {
            (s.previous_delta, true)
        } else {
            (raw, false)
        }
    }
}
impl Errors {
    fn observe(
        &mut self,
        s: &Sample,
        p: f64,
        guarded: f64,
        fallback: bool,
        coordinate: Coordinate,
    ) {
        self.n += 1;
        self.model_sq += coordinate.diff(p, s.delta).powi(2);
        self.guarded_sq += coordinate.diff(guarded, s.delta).powi(2);
        self.fallback_samples += usize::from(fallback);
        self.persist_sq += s.delta.powi(2);
        self.velocity_sq += coordinate.diff(s.previous_delta, s.delta).powi(2);
    }
    fn json(self, coordinate: Coordinate) -> serde_json::Value {
        let rmse = |v: f64| (self.n != 0).then(|| (v / self.n as f64).sqrt());
        let mut m = serde_json::Map::new();
        m.insert("samples".into(), json!(self.n));
        m.insert("fallback_samples".into(), json!(self.fallback_samples));
        for (name, error) in [
            ("model", self.model_sq),
            ("guarded", self.guarded_sq),
            ("carry_last", self.persist_sq),
            ("constant_velocity", self.velocity_sq),
        ] {
            m.insert(
                format!("{name}_rmse_{}", coordinate.unit()),
                json!(rmse(error)),
            );
        }
        json!(m)
    }
}
impl Metrics {
    fn observe(
        &mut self,
        s: &Sample,
        p: f64,
        guarded: f64,
        fallback: bool,
        coordinate: Coordinate,
    ) {
        self.all.observe(s, p, guarded, fallback, coordinate);
        if s.delta.abs() > 1e-12 {
            self.moving.observe(s, p, guarded, fallback, coordinate);
        } else {
            self.stationary.observe(s, p, guarded, fallback, coordinate);
            self.returned += usize::from(s.intermediate_motion);
        }
    }
    fn json(&self, coordinate: Coordinate) -> serde_json::Value {
        json!({"all":self.all.json(coordinate),"moving":self.moving.json(coordinate),"stationary":self.stationary.json(coordinate),"returned_to_origin_windows":self.returned})
    }
}

pub fn run(dir: &Path, joint: usize, output: &Path) -> Result<(f64, f64, f64, usize), String> {
    run_at_horizon(dir, joint, 1, output)
}

pub fn run_at_horizon(
    dir: &Path,
    joint: usize,
    horizon_ticks: usize,
    output: &Path,
) -> Result<(f64, f64, f64, usize), String> {
    run_coordinate(dir, joint, horizon_ticks, output, Coordinate::Linear, None)
}
pub fn run_rotary(
    dir: &Path,
    joint: usize,
    horizon_ticks: usize,
    output: &Path,
) -> Result<(f64, f64, f64, usize), String> {
    run_coordinate(dir, joint, horizon_ticks, output, Coordinate::Rotary, None)
}
/// Compare a rotary joint against the other active rotary joint's origin state.
pub fn run_coupled(
    dir: &Path,
    joint: usize,
    companion: usize,
    horizon_ticks: usize,
    output: &Path,
) -> Result<(f64, f64, f64, usize), String> {
    if joint == companion || joint == 0 || companion == 0 {
        return Err("Select two distinct one-based rotary joint indices.".into());
    }
    run_coordinate(
        dir,
        joint,
        horizon_ticks,
        output,
        Coordinate::Rotary,
        Some(companion),
    )
}

fn join_companion(samples: &mut [Sample], companion: &[Sample]) -> Result<(), String> {
    if samples.len() != companion.len() {
        return Err("Companion observations are not aligned.".into());
    }
    for (target, other) in samples.iter_mut().zip(companion) {
        // Only t features; neither companion endpoint nor future command enters.
        target.companion.copy_from_slice(&other.x[..7]);
    }
    Ok(())
}

fn run_coordinate(
    dir: &Path,
    joint: usize,
    horizon_ticks: usize,
    output: &Path,
    coordinate: Coordinate,
    companion: Option<usize>,
) -> Result<(f64, f64, f64, usize), String> {
    if output.exists() {
        return Err("Report output must be a new file.".into());
    }
    let result = train(
        dir,
        TrainingSpec {
            joint,
            coordinate,
            companion,
            horizon_ticks,
        },
        None,
        &TrainingControl::default(),
    )?;
    result.save_report(output)?;
    Ok(result.scores)
}

/// Desktop-visible read-only inspection. Full dataset hashes and split
/// isolation are still checked by the worker when fitting is requested.
#[derive(Clone)]
pub(crate) struct JointChoice {
    pub index: usize,
    pub name: String,
    pub coordinate: Coordinate,
}
#[derive(Clone)]
pub(crate) struct BatchInfo {
    pub source: String,
    pub manifest_sha256: String,
    pub choices: Vec<JointChoice>,
    pub split_counts: [usize; 3],
}
pub(crate) fn inspect_batch(dir: &Path) -> Result<BatchInfo, String> {
    let bytes = read_bounded(&dir.join("manifest.json"), 512 * 1024)?;
    let m: Manifest = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    if m.version != 1
        || m.schema_version != 1
        || m.sample_rate_hz != 240
        || m.status != "complete"
        || !(1..=32).contains(&m.episodes.len())
    {
        return Err("Select a completed 240 Hz training batch.".into());
    }
    let mut counts = [0; 3];
    for e in &m.episodes {
        if e.outcome != "complete" {
            if !["duplicate_input", "duplicate_output"].contains(&e.outcome.as_str()) {
                return Err("Dataset contains an incomplete episode.".into());
            }
            continue;
        }
        let i = match e.split.as_str() {
            "train" => 0,
            "validation" => 1,
            "test" => 2,
            _ => return Err("Invalid split in batch.".into()),
        };
        counts[i] += 1;
    }
    if counts[0] == 0 || counts[2] == 0 || counts.iter().sum::<usize>() != m.unique_dataset_count {
        return Err("Batch needs distinct training and held-out test episodes.".into());
    }
    let sensors = m
        .sensor_config
        .as_ref()
        .and_then(|s| s["encoders"].as_array())
        .ok_or("Batch has no declared encoder setup.")?;
    let mut choices = Vec::new();
    for c in &m.joint_contract {
        let coordinate = match (c.kind.as_str(), c.coordinate_unit.as_str()) {
            ("prismatic", "m") => Coordinate::Linear,
            ("revolute", "rad") => Coordinate::Rotary,
            _ => continue,
        };
        if sensors.iter().any(|s| {
            s["joint_index"].as_u64() == Some(c.joint_index as u64)
                && s["kind"].as_str() == Some(coordinate.mode())
        }) && (1..=mecha_simulation::assembly_3d::MAX_JOINTS).contains(&c.joint_index)
        {
            choices.push(JointChoice {
                index: c.joint_index,
                name: c.name.clone(),
                coordinate,
            });
        }
    }
    choices.sort_by_key(|c| c.index);
    if choices.is_empty() || choices.windows(2).any(|w| w[0].index == w[1].index) {
        return Err("No distinct compatible encoder joint choices.".into());
    }
    Ok(BatchInfo {
        source: m.source_sha256,
        manifest_sha256: hash(&bytes),
        choices,
        split_counts: counts,
    })
}

#[derive(Default)]
pub(crate) struct TrainingControl {
    cancelled: AtomicBool,
    stage: AtomicUsize,
    completed: AtomicUsize,
    total: AtomicUsize,
}
impl TrainingControl {
    pub(crate) fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }
    pub(crate) fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Relaxed)
    }
    fn check(&self) -> Result<(), String> {
        if self.is_cancelled() {
            Err("Training cancelled; no result saved.".into())
        } else {
            Ok(())
        }
    }
    fn begin(&self, stage: usize, total: usize) {
        self.completed.store(0, Ordering::Relaxed);
        self.total.store(total, Ordering::Relaxed);
        self.stage.store(stage, Ordering::Relaxed);
    }
    fn advance(&self) {
        self.completed.fetch_add(1, Ordering::Relaxed);
    }
    pub(crate) fn progress(&self) -> (&'static str, usize, usize) {
        let label = match self.stage.load(Ordering::Relaxed) {
            1 => "Validating and reading episodes",
            2 => "Fitting CPU model",
            3 => "Scoring held-out and training windows",
            4 => "Preparing report",
            5 => "Simulating four physical contexts",
            _ => "Starting",
        };
        (
            label,
            self.completed.load(Ordering::Relaxed),
            self.total.load(Ordering::Relaxed),
        )
    }
}

#[derive(Clone, Copy)]
pub(crate) struct TrainingSpec {
    pub joint: usize,
    pub coordinate: Coordinate,
    pub companion: Option<usize>,
    pub horizon_ticks: usize,
}

pub(crate) struct TrainingResult {
    pub report: serde_json::Value,
    pub scores: (f64, f64, f64, usize),
}
impl TrainingResult {
    pub(crate) fn save_report(&self, output: &Path) -> Result<(), String> {
        let bytes = serde_json::to_vec_pretty(&self.report).map_err(|e| e.to_string())?;
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(output)
            .map_err(|e| e.to_string())?;
        file.write_all(&bytes)
            .and_then(|_| file.sync_all())
            .map_err(|e| e.to_string())
    }
    pub(crate) fn save_model(&self, output: &Path) -> Result<(), String> {
        frozen::freeze_report(&self.report, output)
    }
}
pub(crate) fn train(
    dir: &Path,
    spec: TrainingSpec,
    expected_manifest: Option<&str>,
    control: &TrainingControl,
) -> Result<TrainingResult, String> {
    let TrainingSpec {
        joint,
        coordinate,
        companion,
        horizon_ticks,
    } = spec;
    if ![1, 6, 24].contains(&horizon_ticks) {
        return Err("Forecast horizon must be 1, 6 or 24 ticks.".into());
    }
    if companion.is_some_and(|j| coordinate != Coordinate::Rotary || j == joint || j == 0) {
        return Err("Select two distinct rotary joints.".into());
    }
    control.check()?;
    let manifest_bytes = read_bounded(&dir.join("manifest.json"), 512 * 1024)?;
    if expected_manifest.is_some_and(|sha| sha != hash(&manifest_bytes)) {
        return Err("Batch manifest changed after selection; select it again.".into());
    }
    let m: Manifest = serde_json::from_slice(&manifest_bytes).map_err(|e| e.to_string())?;
    if m.version != 1
        || m.schema_version != 1
        || m.sample_rate_hz != 240
        || m.status != "complete"
        || !(1..=32).contains(&m.episodes.len())
        || !m.joint_contract.iter().any(|c| {
            c.joint_index == joint
                && c.kind == coordinate.kind()
                && c.coordinate_unit == coordinate.unit()
        })
    {
        return Err("Need a complete homogeneous batch and a compatible joint index.".into());
    }
    if companion.is_some_and(|joint| {
        !m.joint_contract
            .iter()
            .any(|c| c.joint_index == joint && c.kind == "revolute" && c.coordinate_unit == "rad")
    }) {
        return Err("Companion must be a compatible rotary joint.".into());
    }
    let mut families = BTreeMap::new();
    let mut inputs = BTreeMap::new();
    let mut hashes = BTreeMap::new();
    let mut files = BTreeSet::new();
    let mut unique_hashes = BTreeSet::new();
    let mut unique_inputs = BTreeSet::new();
    let mut header = None;
    let mut sensors = None;
    let mut episodes = Vec::new();
    control.begin(1, m.episodes.len());
    for e in &m.episodes {
        control.check()?;
        if !["train", "validation", "test"].contains(&e.split.as_str())
            || e.source_sha256 != m.source_sha256
            || e.sensor_sha256 != m.sensor_sha256
            || e.expected_transitions != e.actual_transitions
            || !filename(&e.output)
        {
            return Err("Invalid batch entry or inconsistent source/sensors.".into());
        }
        same_group(&mut families, &e.family, &e.split)?;
        same_group(&mut inputs, &e.input_identity_sha256, &e.split)?;
        same_group(&mut hashes, &e.dataset_sha256, &e.split)?;
        if e.outcome != "complete" {
            if !["duplicate_input", "duplicate_output"].contains(&e.outcome.as_str()) {
                return Err("Incomplete batch entry".into());
            }
            control.advance();
            continue;
        }
        if !files.insert(e.output.clone())
            || !unique_hashes.insert(e.dataset_sha256.clone())
            || !unique_inputs.insert(e.input_identity_sha256.clone())
        {
            return Err("Duplicate supposedly independent output.".into());
        }
        let data = read_bounded(&dir.join(&e.output), 64 * 1024 * 1024)?;
        if hash(&data) != e.dataset_sha256 {
            return Err(format!("Dataset hash mismatch: {}", e.id));
        }
        let mut samples = read_episode(
            &data,
            &m.source_sha256,
            joint,
            e.actual_transitions,
            coordinate,
            &mut header,
            &mut sensors,
        )?;
        if let Some(other) = companion {
            let observations = read_episode(
                &data,
                &m.source_sha256,
                other,
                e.actual_transitions,
                Coordinate::Rotary,
                &mut header,
                &mut sensors,
            )?;
            join_companion(&mut samples, &observations)?;
        }
        episodes.push(Episode {
            id: e.id.clone(),
            family: e.family.clone(),
            split: e.split.clone(),
            samples: direct_horizon(samples, horizon_ticks, coordinate)?,
        });
        control.advance();
    }
    if episodes.len() != m.unique_dataset_count || !episodes.iter().any(|e| e.split == "test") {
        return Err("Need distinct held-out test episodes.".into());
    }
    let train = episodes
        .iter()
        .filter(|e| e.split == "train")
        .flat_map(|e| e.samples.iter().cloned());
    control.check()?;
    control.begin(2, 1);
    let model = fit(train, companion.is_some())?;
    control.check()?;
    control.advance();
    control.begin(3, episodes.len());
    let mut per_episode = Vec::new();
    let mut per_family = BTreeMap::<String, (String, Metrics)>::new();
    let mut test = Metrics::default();
    let mut training = Metrics::default();
    let mut validation = Metrics::default();
    for e in &episodes {
        control.check()?;
        let mut metrics = Metrics::default();
        let group = match e.split.as_str() {
            "train" => &mut training,
            "validation" => &mut validation,
            _ => &mut test,
        };
        let family = per_family
            .entry(e.family.clone())
            .or_insert_with(|| (e.split.clone(), Metrics::default()));
        let mut predictions = Sha256::new();
        for (i, s) in e.samples.iter().enumerate() {
            let pred = model.predict(s);
            if !pred.is_finite() {
                return Err("Nonfinite model prediction.".into());
            }
            let (guarded, fallback) = model.guarded(s, pred);
            predictions.update(
                frozen::prediction_row(
                    i + 2,
                    horizon_ticks,
                    coordinate,
                    s,
                    pred,
                    guarded,
                    fallback,
                )
                .as_bytes(),
            );
            group.observe(s, pred, guarded, fallback, coordinate);
            metrics.observe(s, pred, guarded, fallback, coordinate);
            family.1.observe(s, pred, guarded, fallback, coordinate);
        }
        control.advance();
        per_episode.push(
            json!({"id":e.id,"family":e.family,"split":e.split,"metrics":metrics.json(coordinate),"prediction_rows_sha256":format!("{:x}",predictions.finalize())}),
        );
    }
    if test.moving.n == 0 {
        return Err("Held-out episodes contain no measured encoder movement.".into());
    }

    control.check()?;
    control.begin(4, 1);
    let family_reports = per_family.into_iter().map(|(family, (split, metrics))| json!({"family":family,"split":split,"metrics":metrics.json(coordinate)})).collect::<Vec<_>>();
    let record = frozen::make_record(
        &model,
        coordinate,
        joint,
        companion,
        horizon_ticks,
        &m.source_sha256,
        &m.sensor_sha256,
        &hash(&manifest_bytes),
        sensors.ok_or("Missing sensor contract")?,
    )?;
    let mut model_json = serde_json::to_value(model).map_err(|e| e.to_string())?;
    if coordinate == Coordinate::Rotary {
        let map = model_json.as_object_mut().ok_or("Model is not an object")?;
        let intercept = map.remove("intercept_m").ok_or("Missing intercept")?;
        map.insert("intercept_rad".into(), intercept);
    }
    let mut report = json!({"version":1,"method":"standardized_ridge_delta_regression","sample_rate_hz":240,"joint_index":joint,"position_unit":coordinate.unit(),"coordinate_kind":coordinate.kind(),"target_definition":if coordinate == Coordinate::Rotary {"Shortest signed angular endpoint displacement; errors circular; not cumulative rotation."} else {"Signed linear endpoint displacement."},"manifest_sha256":hash(&manifest_bytes),"source_sha256":m.source_sha256,"sensor_sha256":m.sensor_sha256,
        "horizon_ticks":horizon_ticks,"horizon_seconds":horizon_ticks as f64 / 240.0,"features":coordinate.features(),"ridge":RIDGE,"model":model_json,"training":training.json(coordinate),"validation":validation.json(coordinate),"test":test.json(coordinate),"per_episode":per_episode,"per_family":family_reports,
        "evaluation":"Direct endpoint displacement forecast from measured observations and applied action at the origin only. First row omitted for previous measured delta; no future sensor readings or commands as features. Different future commands can change the outcome. No recursive rollout, closed-loop or hardware qualification.",
        "moving_definition":"Measured endpoint encoder position differs from the origin. No inferred contact labels.",
        "guarded_prediction":"Use raw model only within train feature min/max expanded by 5% of train range plus 1e-8. Otherwise use previous measured per-tick delta multiplied by the horizon. Report raw and guarded scores separately."});
    if let Some(other) = companion {
        report["companion_joint_index"] = json!(other);
        let features = coordinate
            .features()
            .iter()
            .map(|s| s.to_string())
            .chain(
                ROTARY_FEATURES[..7]
                    .iter()
                    .map(|s| format!("companion_{s}")),
            )
            .collect::<Vec<_>>();
        report["features"] = json!(features);
        report["method"] = json!("cross_joint_standardized_ridge_delta_regression");
        report["comparison"] = json!(
            "Compare with --training-rotary-forecast on this same target, batch and horizon. Identical target observations and IMU; seven companion origin features are added."
        );
    }
    report["frozen_model"] = serde_json::to_value(record).map_err(|e| e.to_string())?;
    control.check()?;
    control.advance();
    let rmse = |v: f64| (v / test.moving.n as f64).sqrt();
    Ok(TrainingResult {
        report,
        scores: (
            rmse(test.moving.guarded_sq),
            rmse(test.moving.persist_sq),
            rmse(test.moving.velocity_sq),
            test.moving.n,
        ),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn learns_known_linear_delta_on_distinct_held_out_values() {
        let make = |i: i32| {
            let v = i as f64 * 0.001;
            let mut x = [0.; N];
            x[1] = v;
            Sample {
                x,
                companion: [0.; 7],
                intermediate_motion: false,
                position: 0.,
                next_position: 2. * v,
                delta: 2. * v,
                previous_delta: v,
            }
        };
        let model = fit((-50..50).map(make), false).unwrap();
        let mut metrics = Metrics::default();
        for i in 60..100 {
            let s = make(i);
            let p = model.predict(&s);
            let (g, f) = model.guarded(&s, p);
            metrics.observe(&s, p, g, f, Coordinate::Linear);
            assert!(f);
            assert_eq!(g, s.previous_delta);
        }
        assert!(metrics.moving.model_sq < metrics.moving.velocity_sq * 0.001);
        assert!(metrics.moving.model_sq < metrics.moving.persist_sq * 0.001);
    }
    #[test]
    fn direct_horizon_uses_only_origin_features_and_frozen_velocity() {
        let samples = (0..30)
            .map(|i| {
                let mut x = [0.; N];
                x[0] = i as f64 * 0.001;
                x[1] = 0.001;
                x[2] = 0.02;
                x[7] = i as f64;
                Sample {
                    x,
                    companion: [0.; 7],
                    intermediate_motion: false,
                    position: x[0],
                    next_position: x[0] + 0.001,
                    delta: 0.001,
                    previous_delta: 0.001,
                }
            })
            .collect::<Vec<_>>();
        for h in [6, 24] {
            let a = direct_horizon(samples.clone(), h, Coordinate::Linear).unwrap();
            let mut changed = samples.clone();
            for s in &mut changed[1..] {
                s.x[0] += 0.1;
                s.position += 0.1;
                s.next_position += 0.1;
                s.x[7] += 15.;
                s.x[2] += 2.;
                s.delta += 0.02;
                s.previous_delta += 0.01;
            }
            let b = direct_horizon(changed, h, Coordinate::Linear).unwrap();
            assert_eq!(a.len(), 31 - h);
            assert_eq!(a[0].x, b[0].x);
            assert_eq!(a[0].previous_delta, b[0].previous_delta);
            assert!((a[0].delta - h as f64 * 0.001).abs() < 1e-12);
            assert!((a[0].previous_delta - h as f64 * 0.001).abs() < 1e-12);
            assert_ne!(a[0].delta, b[0].delta);
        }
        assert!(direct_horizon(samples[..5].to_vec(), 6, Coordinate::Linear).is_err());
        assert!(direct_horizon(samples, 2, Coordinate::Linear).is_err());
    }

    #[test]
    fn rotary_crossing_zero_is_small_in_both_directions_and_errors_wrap() {
        use std::f64::consts::TAU;
        let c = Coordinate::Rotary;
        assert!((c.diff(0.01, TAU - 0.01) - 0.02).abs() < 1e-12);
        assert!((c.diff(TAU - 0.01, 0.01) + 0.02).abs() < 1e-12);
        let samples = (0..30)
            .map(|i| {
                let q = (-0.03 + i as f64 * 0.01).rem_euclid(TAU);
                let qn = (q + 0.01).rem_euclid(TAU);
                let mut x = [0.; N];
                x[0] = q.sin();
                x[1] = 0.01;
                x[3] = q.cos();
                Sample {
                    x,
                    companion: [0.; 7],
                    intermediate_motion: false,
                    position: q,
                    next_position: qn,
                    delta: c.diff(qn, q),
                    previous_delta: 0.01,
                }
            })
            .collect::<Vec<_>>();
        let h = direct_horizon(samples, 6, c).unwrap();
        assert!((h[0].delta - 0.06).abs() < 1e-12);
        assert!((h[0].previous_delta - 0.06).abs() < 1e-12);
        let mut metrics = Metrics::default();
        metrics.observe(&h[0], h[0].delta + TAU, h[0].delta, false, c);
        assert!(metrics.moving.model_sq < 1e-20);
        let report = metrics.json(c);
        assert!(report["moving"]["model_rmse_rad"].is_number());
        assert!(report["moving"].get("model_rmse_m").is_none());
    }
    #[test]
    fn coupled_features_are_causal_and_can_explain_cross_axis_motion() {
        let sample = |v: f64| Sample {
            x: [0.; N],
            companion: [0.; 7],
            intermediate_motion: false,
            position: 0.,
            next_position: v,
            delta: v,
            previous_delta: 0.,
        };
        let mut target: Vec<_> = (0..50).map(|i| sample((i as f64 - 25.) * 0.002)).collect();
        let other: Vec<_> = target
            .iter()
            .map(|s| {
                let mut o = sample(0.);
                o.x[2] = s.delta * 2.;
                o
            })
            .collect();
        join_companion(&mut target, &other).unwrap();
        assert!(join_companion(&mut target, &other[..49]).is_err());
        let independent = fit(target.iter().cloned(), false).unwrap();
        let coupled = fit(target.iter().cloned(), true).unwrap();
        assert!((coupled.predict(&target[10]) - target[10].delta).abs() < 0.0001);
        assert!((independent.predict(&target[10]) - target[10].delta).abs() > 0.01);
        let a = direct_horizon(target.clone(), 6, Coordinate::Rotary).unwrap();
        let mut changed = other;
        changed[1..].iter_mut().for_each(|s| {
            s.x[2] += 10.;
            s.next_position += 1.;
        });
        join_companion(&mut target, &changed).unwrap();
        let b = direct_horizon(target, 6, Coordinate::Rotary).unwrap();
        assert_eq!(a[0].companion, b[0].companion);
        assert_ne!(a[1].companion, b[1].companion);
    }
    #[test]
    fn intermediate_motion_can_return_to_origin() {
        let samples = (0..6)
            .map(|i| {
                let q = if i < 3 {
                    i as f64 * 0.1
                } else {
                    (6 - i) as f64 * 0.1
                };
                let qn = if i < 3 {
                    (i + 1) as f64 * 0.1
                } else {
                    (5 - i) as f64 * 0.1
                };
                Sample {
                    x: [0.; N],
                    companion: [0.; 7],
                    intermediate_motion: false,
                    position: q,
                    next_position: qn,
                    delta: qn - q,
                    previous_delta: 0.,
                }
            })
            .collect();
        let h = direct_horizon(samples, 6, Coordinate::Rotary).unwrap();
        assert!(h[0].intermediate_motion);
        assert!(h[0].delta.abs() < 1e-12);
        let mut m = Metrics::default();
        m.observe(&h[0], 0., 0., false, Coordinate::Rotary);
        assert_eq!(m.returned, 1);
        assert_eq!(m.moving.n, 0);
    }

    #[test]
    fn split_guard_and_numeric_validation() {
        let mut map = BTreeMap::new();
        same_group(&mut map, "same", "train").unwrap();
        assert!(same_group(&mut map, "same", "test").is_err());
        assert!(!filename("../test.csv"));
        assert!(number("nan").is_err());
    }
}
