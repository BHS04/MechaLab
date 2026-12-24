//! CPU-only direct linear encoder forecasting, with measured history at forecast origin.
//! Trains only on manifest train episodes, not on validation/test.
use serde::{Deserialize, Serialize};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Read, Write},
    path::Path,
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
const N: usize = 13;
const RIDGE: f64 = 0.001;
const MAX_ROWS: usize = 7200;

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
    episodes: Vec<Entry>,
}
#[derive(Deserialize)]
struct Contract {
    joint_index: usize,
    kind: String,
    coordinate_unit: String,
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
    feature_mean: [f64; N],
    feature_scale: [f64; N],
    feature_min: [f64; N],
    feature_max: [f64; N],
    weights: [f64; N],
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
    header_contract: &mut Option<String>,
    sensor_contract: &mut Option<Vec<String>>,
) -> Result<Vec<Sample>, String> {
    let text = std::str::from_utf8(bytes).map_err(|_| "Dataset is not UTF-8")?;
    let mut lines = text.lines();
    let h = lines.next().ok_or("Missing CSV header")?;
    if header_contract.as_deref().is_some_and(|prev| prev != h) {
        return Err("Dataset headers differ within the homogeneous batch.".into());
    }
    *header_contract = Some(h.into());
    let header = h.split(',').collect::<Vec<_>>();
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
    let ntick = col("next_tick")?;
    let version = col("schema_version")?;
    let source_col = col("meta_source_sha256")?;
    let pos = col(&format!("obs_encoder_{tag}_position"))?;
    let next = col(&format!("next_obs_encoder_{tag}_position"))?;
    let target = col(&format!("action_position_joint_{tag}_target_m"))?;
    let k = col(&format!("action_position_joint_{tag}_stiffness_n_m"))?;
    let d = col(&format!("action_position_joint_{tag}_damping_ns_m"))?;
    let effort = col(&format!("action_position_joint_{tag}_effort_limit_n"))?;
    let mode = col(&format!("meta_encoder_{tag}_encoder_mode"))?;
    let unit = col(&format!("meta_encoder_{tag}_position_unit"))?;
    let resolution = col(&format!("meta_encoder_{tag}_metres_per_count"))?;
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
    let mut prev: Option<(f64, f64, f64)> = None;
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
            || r[mode] != "linear"
            || r[unit] != "m"
            || r[tick].parse::<usize>().ok() != Some(rows)
            || r[ntick].parse::<usize>().ok() != Some(rows + 1)
            || !(0.000001..=0.1).contains(&number(r[resolution])?)
        {
            return Err("Episode timing, source or linear encoder contract is invalid.".into());
        }
        let meta = sensor_cols
            .iter()
            .map(|&i| r[i].to_owned())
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
        let qn = number(r[next])?;
        let command = number(r[target])?;
        // All inputs at t or the commanded action t→t+1. No next observations
        // enter features; the first row is dropped to get history within episode.
        if let Some((prior_q, prior_next, prior_target)) = prev {
            if (prior_next - q).abs() > 1e-10 {
                return Err("Discontinuous encoder observations".into());
            }
            let v = q - prior_q;
            let mut x = [0.; N];
            x[..7].copy_from_slice(&[
                q,
                v,
                command - q,
                command - prior_target,
                number(r[k])?,
                number(r[d])?,
                number(r[effort])?,
            ]);
            for (i, &c) in imu.iter().enumerate() {
                x[7 + i] = number(r[c])?;
            }
            samples.push(Sample {
                x,
                delta: qn - q,
                previous_delta: v,
            });
        }
        prev = Some((q, qn, command));
    }
    if rows != expected || samples.is_empty() {
        return Err("Episode length does not match manifest or has no history.".into());
    }
    Ok(samples)
}

// Build direct endpoint labels within one episode. Only the origin sample
// contributes input features; future measured position appears exclusively in
// the supervised label. Constant velocity is frozen at the origin.
fn direct_horizon(samples: Vec<Sample>, ticks: usize) -> Result<Vec<Sample>, String> {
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
            s.delta = end.x[0] + end.delta - s.x[0];
            s.previous_delta *= ticks as f64;
            s
        })
        .collect())
}

fn fit(samples: impl Iterator<Item = Sample> + Clone) -> Result<Model, String> {
    let n = samples.clone().count();
    if n < 32 {
        return Err("Need at least 32 training transitions with history.".into());
    }
    let n = n as f64;
    let mut mean = [0.; N];
    let mut scale = [0.; N];
    let mut intercept = 0.;
    let mut min = [f64::INFINITY; N];
    let mut max = [f64::NEG_INFINITY; N];
    for s in samples.clone() {
        for (i, v) in s.x.iter().enumerate() {
            mean[i] += v / n;
            min[i] = min[i].min(*v);
            max[i] = max[i].max(*v);
        }
        intercept += s.delta / n;
    }
    for s in samples.clone() {
        for (i, v) in s.x.iter().enumerate() {
            scale[i] += (v - mean[i]).powi(2) / n;
        }
    }
    for v in &mut scale {
        *v = v.sqrt().max(1e-9);
    }
    let mut a = [[0.; N + 1]; N];
    for s in samples {
        let z = std::array::from_fn::<_, N, _>(|i| (s.x[i] - mean[i]) / scale[i]);
        for i in 0..N {
            for j in 0..N {
                a[i][j] += z[i] * z[j] / n;
            }
            a[i][N] += z[i] * (s.delta - intercept) / n;
        }
    }
    for (i, row) in a.iter_mut().enumerate() {
        row[i] += RIDGE;
    }
    // Pivoted Gaussian elimination on a small regularized normal equation.
    for i in 0..N {
        let p = (i..N)
            .max_by(|&a_idx, &b_idx| a[a_idx][i].abs().total_cmp(&a[b_idx][i].abs()))
            .unwrap();
        a.swap(i, p);
        let pivot = a[i][i];
        if !pivot.is_finite() || pivot.abs() < 1e-15 {
            return Err("Regression became singular.".into());
        }
        for j in i..=N {
            a[i][j] /= pivot;
        }
        for r in 0..N {
            if r != i {
                let f = a[r][i];
                for j in i..=N {
                    a[r][j] -= f * a[i][j];
                }
            }
        }
    }
    let weights = std::array::from_fn(|i| a[i][N]);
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
            + (0..N)
                .map(|i| self.weights[i] * (s.x[i] - self.feature_mean[i]) / self.feature_scale[i])
                .sum::<f64>()
    }
}
impl Model {
    fn guarded(&self, s: &Sample, raw: f64) -> (f64, bool) {
        // Deliberately do not extrapolate beyond the training envelope.
        // Previous measured delta is a causal, model-free fallback.
        let outside = (0..N).any(|i| {
            let margin = (self.feature_max[i] - self.feature_min[i]) * 0.05 + 1e-8;
            s.x[i] < self.feature_min[i] - margin || s.x[i] > self.feature_max[i] + margin
        });
        if outside {
            (s.previous_delta, true)
        } else {
            (raw, false)
        }
    }
}
impl Errors {
    fn observe(&mut self, s: &Sample, p: f64, guarded: f64, fallback: bool) {
        self.n += 1;
        self.model_sq += (p - s.delta).powi(2);
        self.guarded_sq += (guarded - s.delta).powi(2);
        self.fallback_samples += usize::from(fallback);
        self.persist_sq += s.delta.powi(2);
        self.velocity_sq += (s.previous_delta - s.delta).powi(2);
    }
    fn json(self) -> serde_json::Value {
        if self.n == 0 {
            return json!({"samples":0,"model_rmse_m":null,"guarded_rmse_m":null,"fallback_samples":0,"carry_last_rmse_m":null,"constant_velocity_rmse_m":null});
        }
        let rmse = |v: f64| (v / self.n as f64).sqrt();
        json!({"samples":self.n,"model_rmse_m":rmse(self.model_sq),"guarded_rmse_m":rmse(self.guarded_sq),"fallback_samples":self.fallback_samples,"carry_last_rmse_m":rmse(self.persist_sq),"constant_velocity_rmse_m":rmse(self.velocity_sq)})
    }
}
impl Metrics {
    fn observe(&mut self, s: &Sample, p: f64, guarded: f64, fallback: bool) {
        self.all.observe(s, p, guarded, fallback);
        if s.delta.abs() > 1e-12 {
            self.moving.observe(s, p, guarded, fallback);
        } else {
            self.stationary.observe(s, p, guarded, fallback);
        }
    }
    fn json(&self) -> serde_json::Value {
        json!({"all":self.all.json(),"moving":self.moving.json(),"stationary":self.stationary.json()})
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
    if ![1, 6, 24].contains(&horizon_ticks) {
        return Err("Forecast horizon must be 1, 6 or 24 ticks.".into());
    }
    if output.exists() {
        return Err("Report output must be a new file.".into());
    }
    let manifest_bytes = read_bounded(&dir.join("manifest.json"), 512 * 1024)?;
    let m: Manifest = serde_json::from_slice(&manifest_bytes).map_err(|e| e.to_string())?;
    if m.version != 1
        || m.schema_version != 1
        || m.sample_rate_hz != 240
        || m.status != "complete"
        || !(1..=32).contains(&m.episodes.len())
        || !m
            .joint_contract
            .iter()
            .any(|c| c.joint_index == joint && c.kind == "prismatic" && c.coordinate_unit == "m")
    {
        return Err("Need a complete homogeneous batch and a prismatic joint index.".into());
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
    for e in &m.episodes {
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
        let samples = read_episode(
            &data,
            &m.source_sha256,
            joint,
            e.actual_transitions,
            &mut header,
            &mut sensors,
        )?;
        episodes.push(Episode {
            id: e.id.clone(),
            family: e.family.clone(),
            split: e.split.clone(),
            samples: direct_horizon(samples, horizon_ticks)?,
        });
    }
    if episodes.len() != m.unique_dataset_count || !episodes.iter().any(|e| e.split == "test") {
        return Err("Need distinct held-out test episodes.".into());
    }
    let train = episodes
        .iter()
        .filter(|e| e.split == "train")
        .flat_map(|e| e.samples.iter().cloned());
    let model = fit(train)?;
    let mut per_episode = Vec::new();
    let mut per_family = BTreeMap::<String, (String, Metrics)>::new();
    let mut test = Metrics::default();
    let mut training = Metrics::default();
    let mut validation = Metrics::default();
    for e in &episodes {
        let mut metrics = Metrics::default();
        let group = match e.split.as_str() {
            "train" => &mut training,
            "validation" => &mut validation,
            _ => &mut test,
        };
        let family = per_family
            .entry(e.family.clone())
            .or_insert_with(|| (e.split.clone(), Metrics::default()));
        for s in &e.samples {
            let pred = model.predict(s);
            if !pred.is_finite() {
                return Err("Nonfinite model prediction.".into());
            }
            let (guarded, fallback) = model.guarded(s, pred);
            group.observe(s, pred, guarded, fallback);
            metrics.observe(s, pred, guarded, fallback);
            family.1.observe(s, pred, guarded, fallback);
        }
        per_episode
            .push(json!({"id":e.id,"family":e.family,"split":e.split,"metrics":metrics.json()}));
    }
    if test.moving.n == 0 {
        return Err("Held-out episodes contain no measured encoder movement.".into());
    }

    let family_reports = per_family.into_iter().map(|(family, (split, metrics))| json!({"family":family,"split":split,"metrics":metrics.json()})).collect::<Vec<_>>();
    let report = json!({"version":1,"method":"standardized_ridge_delta_regression","sample_rate_hz":240,"joint_index":joint,"position_unit":"m","manifest_sha256":hash(&manifest_bytes),"source_sha256":m.source_sha256,"sensor_sha256":m.sensor_sha256,
        "horizon_ticks":horizon_ticks,"horizon_seconds":horizon_ticks as f64 / 240.0,"features":FEATURES,"ridge":RIDGE,"model":model,"training":training.json(),"validation":validation.json(),"test":test.json(),"per_episode":per_episode,"per_family":family_reports,
        "evaluation":"Direct endpoint displacement forecast from measured observations and applied action at the origin only. First row omitted for previous measured delta; no future sensor readings or commands as features. Different future commands can change the outcome. No recursive rollout, closed-loop or hardware qualification.",
        "moving_definition":"Measured endpoint encoder position differs from the origin. No inferred contact labels.",
        "guarded_prediction":"Use raw model only within train feature min/max expanded by 5% of train range plus 1e-8. Otherwise use previous measured per-tick delta multiplied by the horizon. Report raw and guarded scores separately."});
    let bytes = serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?;
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(output)
        .map_err(|e| e.to_string())?;
    file.write_all(&bytes)
        .and_then(|_| file.sync_all())
        .map_err(|e| e.to_string())?;
    let rmse = |v: f64| (v / test.moving.n as f64).sqrt();
    Ok((
        rmse(test.moving.guarded_sq),
        rmse(test.moving.persist_sq),
        rmse(test.moving.velocity_sq),
        test.moving.n,
    ))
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
                delta: 2. * v,
                previous_delta: v,
            }
        };
        let model = fit((-50..50).map(make)).unwrap();
        let mut metrics = Metrics::default();
        for i in 60..100 {
            let s = make(i);
            let p = model.predict(&s);
            let (g, f) = model.guarded(&s, p);
            metrics.observe(&s, p, g, f);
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
                    delta: 0.001,
                    previous_delta: 0.001,
                }
            })
            .collect::<Vec<_>>();
        for h in [6, 24] {
            let a = direct_horizon(samples.clone(), h).unwrap();
            let mut changed = samples.clone();
            for s in &mut changed[1..] {
                s.x[0] += 0.1;
                s.x[7] += 15.;
                s.x[2] += 2.;
                s.delta += 0.02;
                s.previous_delta += 0.01;
            }
            let b = direct_horizon(changed, h).unwrap();
            assert_eq!(a.len(), 31 - h);
            assert_eq!(a[0].x, b[0].x);
            assert_eq!(a[0].previous_delta, b[0].previous_delta);
            assert!((a[0].delta - h as f64 * 0.001).abs() < 1e-12);
            assert!((a[0].previous_delta - h as f64 * 0.001).abs() < 1e-12);
            assert_ne!(a[0].delta, b[0].delta);
        }
        assert!(direct_horizon(samples[..5].to_vec(), 6).is_err());
        assert!(direct_horizon(samples, 2).is_err());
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
