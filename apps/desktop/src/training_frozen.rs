//! Versioned CPU model replay. Observation-only input; no fitting or motor output.
use super::*;

const MAX_MODEL: u64 = 128 * 1024;
const MAX_REPORT: u64 = 4 * 1024 * 1024;
const CSV_HEADER: &str = "origin_tick,endpoint_tick,position_unit,origin_position,raw_delta,guarded_delta,guarded_endpoint,fallback_reason\n";

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Envelope {
    version: u32,
    payload_sha256: String,
    // Preserve exact coefficient bytes instead of hashing re-parsed floats.
    payload_json: String,
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Record {
    feature_version: u32,
    guard_version: u32,
    sample_rate_hz: u32,
    coordinate_kind: String,
    position_unit: String,
    target_joint_index: usize,
    companion_joint_index: Option<usize>,
    horizon_ticks: usize,
    source_sha256: String,
    sensor_sha256: String,
    training_manifest_sha256: String,
    sensor_metadata: Vec<(String, String)>,
    features: Vec<String>,
    feature_mean: Vec<f64>,
    feature_scale: Vec<f64>,
    feature_min: Vec<f64>,
    feature_max: Vec<f64>,
    weights: Vec<f64>,
    intercept_delta: f64,
}

fn feature_names(coordinate: Coordinate, companion: Option<usize>) -> Vec<String> {
    let mut names = coordinate
        .features()
        .iter()
        .map(|s| s.to_string())
        .collect::<Vec<_>>();
    if companion.is_some() {
        names.extend(
            ROTARY_FEATURES[..7]
                .iter()
                .map(|s| format!("companion_{s}")),
        );
    }
    names
}

fn valid_hash(s: &str) -> bool {
    s.len() == 64
        && s.bytes()
            .all(|v| v.is_ascii_digit() || (b'a'..=b'f').contains(&v))
}
impl Record {
    fn coordinate(&self) -> Result<Coordinate, String> {
        match (self.coordinate_kind.as_str(), self.position_unit.as_str()) {
            ("prismatic", "m") => Ok(Coordinate::Linear),
            ("revolute", "rad") => Ok(Coordinate::Rotary),
            _ => Err("Unsupported model coordinate or unit.".into()),
        }
    }
    fn validate(&self) -> Result<Coordinate, String> {
        let c = self.coordinate()?;
        if self.feature_version != 1
            || self.guard_version != 1
            || self.sample_rate_hz != 240
            || ![1, 6, 24].contains(&self.horizon_ticks)
            || !(1..=mecha_simulation::assembly_3d::MAX_JOINTS).contains(&self.target_joint_index)
            || self.companion_joint_index.is_some_and(|j| {
                c != Coordinate::Rotary
                    || !(1..=mecha_simulation::assembly_3d::MAX_JOINTS).contains(&j)
                    || j == self.target_joint_index
            })
            || ![
                &self.source_sha256,
                &self.sensor_sha256,
                &self.training_manifest_sha256,
            ]
            .iter()
            .all(|s| valid_hash(s))
            || self.features != feature_names(c, self.companion_joint_index)
            || self.sensor_metadata.is_empty()
            || self.sensor_metadata.len() > 128
        {
            return Err("Unsupported or inconsistent frozen model contract.".into());
        }
        let mut keys = BTreeSet::new();
        if self.sensor_metadata.iter().any(|(k, v)| {
            !(k.starts_with("meta_encoder_")
                || (k.starts_with("meta_imu_") && !k.ends_with("body_mass_kg")))
                || k.len() > 128
                || v.len() > 128
                || !keys.insert(k)
        }) {
            return Err("Invalid frozen sensor metadata.".into());
        }
        let bounded = |v: f64| v.is_finite() && v.abs() <= 1e9;
        if !bounded(self.intercept_delta) {
            return Err("Invalid frozen intercept.".into());
        }
        let n = self.features.len();
        for values in [
            &self.feature_mean,
            &self.feature_scale,
            &self.feature_min,
            &self.feature_max,
            &self.weights,
        ] {
            if values.len() != n || !values.iter().copied().all(bounded) {
                return Err("Invalid frozen coefficient dimensions or values.".into());
            }
        }
        for i in 0..n {
            // Mean accumulation rounding can move a constant mean a few ulps.
            let tol = self.feature_min[i].abs().max(self.feature_max[i].abs()) * 1e-9 + 1e-9;
            if self.feature_scale[i] < 1e-9
                || self.feature_min[i] > self.feature_max[i]
                || self.feature_mean[i] < self.feature_min[i] - tol
                || self.feature_mean[i] > self.feature_max[i] + tol
            {
                return Err("Invalid frozen feature scaling or ranges.".into());
            }
        }
        Ok(c)
    }
    fn model(&self) -> Model {
        Model {
            feature_mean: self.feature_mean.clone(),
            feature_scale: self.feature_scale.clone(),
            feature_min: self.feature_min.clone(),
            feature_max: self.feature_max.clone(),
            weights: self.weights.clone(),
            intercept_m: self.intercept_delta,
        }
    }
}
impl Envelope {
    fn load(&self) -> Result<(Record, Coordinate), String> {
        if self.version != 1
            || self.payload_json.len() > MAX_MODEL as usize
            || hash(self.payload_json.as_bytes()) != self.payload_sha256
        {
            return Err("Invalid frozen model version or checksum.".into());
        }
        let record: Record = serde_json::from_str(&self.payload_json).map_err(|e| e.to_string())?;
        let c = record.validate()?;
        Ok((record, c))
    }
}

pub(super) fn make_record(
    model: &Model,
    c: Coordinate,
    joint: usize,
    companion: Option<usize>,
    h: usize,
    source: &str,
    sensors: &str,
    manifest: &str,
    metadata: Vec<(String, String)>,
) -> Result<Envelope, String> {
    let record = Record {
        feature_version: 1,
        guard_version: 1,
        sample_rate_hz: 240,
        coordinate_kind: c.kind().into(),
        position_unit: c.unit().into(),
        target_joint_index: joint,
        companion_joint_index: companion,
        horizon_ticks: h,
        source_sha256: source.into(),
        sensor_sha256: sensors.into(),
        training_manifest_sha256: manifest.into(),
        sensor_metadata: metadata,
        features: feature_names(c, companion),
        feature_mean: model.feature_mean.clone(),
        feature_scale: model.feature_scale.clone(),
        feature_min: model.feature_min.clone(),
        feature_max: model.feature_max.clone(),
        weights: model.weights.clone(),
        intercept_delta: model.intercept_m,
    };
    record.validate()?;
    let payload_json = serde_json::to_string(&record).map_err(|e| e.to_string())?;
    Ok(Envelope {
        version: 1,
        payload_sha256: hash(payload_json.as_bytes()),
        payload_json,
    })
}

fn save_new(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|e| e.to_string())?;
    file.write_all(bytes)
        .and_then(|_| file.sync_all())
        .map_err(|e| e.to_string())
}

pub fn freeze(report: &Path, output: &Path) -> Result<(), String> {
    let bytes = read_bounded(report, MAX_REPORT)?;
    let report: serde_json::Value = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    freeze_report(&report, output)
}

pub(super) fn freeze_report(report: &serde_json::Value, output: &Path) -> Result<(), String> {
    let envelope: Envelope = serde_json::from_value(
        report
            .get("frozen_model")
            .ok_or("Report has no frozen-model record; generate a new forecast report.")?
            .clone(),
    )
    .map_err(|e| e.to_string())?;
    let (record, coordinate) = envelope.load()?;
    let mut expected_model = serde_json::to_value(record.model()).map_err(|e| e.to_string())?;
    if coordinate == Coordinate::Rotary {
        let map = expected_model
            .as_object_mut()
            .ok_or("Invalid frozen model")?;
        let intercept = map.remove("intercept_m").ok_or("Missing intercept")?;
        map.insert("intercept_rad".into(), intercept);
    }
    // Decimal parsing may differ by an ulp; compare numerics with a bounded
    // tolerance rather than treating equivalent re-serialized JSON as corrupt.
    fn numeric_match(a: &serde_json::Value, b: &serde_json::Value) -> bool {
        match (a, b) {
            (serde_json::Value::Object(x), serde_json::Value::Object(y)) => {
                x.len() == y.len()
                    && x.iter()
                        .all(|(k, v)| y.get(k).is_some_and(|w| numeric_match(v, w)))
            }
            (serde_json::Value::Array(x), serde_json::Value::Array(y)) => {
                x.len() == y.len() && x.iter().zip(y).all(|(v, w)| numeric_match(v, w))
            }
            (serde_json::Value::Number(x), serde_json::Value::Number(y)) => x
                .as_f64()
                .zip(y.as_f64())
                .is_some_and(|(v, w)| (v - w).abs() <= 1e-12 * v.abs().max(w.abs()).max(1.)),
            _ => false,
        }
    }
    if !numeric_match(&expected_model, &report["model"])
        || report["manifest_sha256"] != record.training_manifest_sha256
        || report["source_sha256"] != record.source_sha256
        || report["sensor_sha256"] != record.sensor_sha256
        || report["joint_index"].as_u64() != Some(record.target_joint_index as u64)
        || report["companion_joint_index"].as_u64()
            != record.companion_joint_index.map(|i| i as u64)
        || report["horizon_ticks"].as_u64() != Some(record.horizon_ticks as u64)
        || report["position_unit"] != record.position_unit
        || report["coordinate_kind"] != record.coordinate_kind
        || report["features"] != json!(record.features)
    {
        return Err("Training report and frozen contract disagree.".into());
    }
    save_new(
        output,
        &serde_json::to_vec_pretty(&envelope).map_err(|e| e.to_string())?,
    )
}

pub(super) fn prediction_row(
    tick: usize,
    h: usize,
    c: Coordinate,
    s: &Sample,
    raw: f64,
    guarded: f64,
    fallback: bool,
) -> String {
    let raw = c.diff(raw, 0.);
    let guarded = c.diff(guarded, 0.);
    let endpoint = match c {
        Coordinate::Linear => s.position + guarded,
        Coordinate::Rotary => (s.position + guarded).rem_euclid(std::f64::consts::TAU),
    };
    format!(
        "{tick},{},{},{:.9},{raw:.9},{guarded:.9},{endpoint:.9},{}\n",
        tick + h,
        c.unit(),
        s.position,
        if fallback {
            "outside_training_range"
        } else {
            "none"
        }
    )
}
/// Produce a label-free origin trace from an existing synchronized episode.
pub fn origin_trace(input: &Path, output: &Path) -> Result<usize, String> {
    if output.exists() {
        return Err("Observation output must be a new file.".into());
    }
    let bytes = read_bounded(input, 64 * 1024 * 1024)?;
    let text = std::str::from_utf8(&bytes).map_err(|_| "Dataset is not UTF-8")?;
    let (csv, n) = origin_csv(text)?;
    save_new(output, csv.as_bytes())?;
    Ok(n)
}

fn origin_csv(text: &str) -> Result<(String, usize), String> {
    let mut lines = text.lines();
    let columns = lines
        .next()
        .ok_or("Missing episode header")?
        .split(',')
        .collect::<Vec<_>>();
    if columns.len() > 1024
        || columns
            .iter()
            .enumerate()
            .any(|(i, c)| columns[..i].contains(c))
        || !columns.contains(&"next_tick")
        || !columns.contains(&"tick")
    {
        return Err("Expected a synchronized labeled episode header.".into());
    }
    let keep = columns
        .iter()
        .enumerate()
        .filter_map(|(i, c)| (!c.starts_with("next_")).then_some(i))
        .collect::<Vec<_>>();
    let mut csv = keep
        .iter()
        .map(|&i| columns[i])
        .collect::<Vec<_>>()
        .join(",");
    csv.push('\n');
    let mut n = 0;
    for line in lines {
        n += 1;
        let values = line.split(',').collect::<Vec<_>>();
        if n > MAX_ROWS || values.len() != columns.len() {
            return Err("Malformed or oversized episode.".into());
        }
        csv.push_str(
            &keep
                .iter()
                .map(|&i| values[i])
                .collect::<Vec<_>>()
                .join(","),
        );
        csv.push('\n');
    }
    if n < 2 {
        return Err("Need observations and one history row.".into());
    }
    Ok((csv, n))
}

#[derive(Clone, Debug)]
pub(crate) struct ForecastPoint {
    pub origin_tick: usize,
    pub endpoint_tick: usize,
    pub origin: f64,
    pub raw_delta: f64,
    pub guarded_delta: f64,
    pub actual_delta: Option<f64>,
    pub error: Option<f64>,
    pub fallback: bool,
}

pub(crate) struct ForecastReview {
    pub points: Vec<ForecastPoint>,
    pub position_unit: &'static str,
    pub horizon_ticks: usize,
    pub target_joint: usize,
    pub companion_joint: Option<usize>,
    pub scored: usize,
    pub moving_scored: usize,
    pub moving_rmse: Option<f64>,
    pub fallback_count: usize,
}

struct Computed {
    sample: Sample,
    raw: f64,
    guarded: f64,
    fallback: bool,
}

/// A parsed, validated frozen model reusable across multiple recorded traces.
pub(crate) struct SavedForecast {
    record: Record,
    coordinate: Coordinate,
    model: Model,
}

impl SavedForecast {
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        let bytes = read_bounded(path, MAX_MODEL)?;
        let envelope: Envelope = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
        let (record, coordinate) = envelope.load()?;
        let model = record.model();
        Ok(Self {
            record,
            coordinate,
            model,
        })
    }
    pub(crate) fn source(&self) -> &str {
        &self.record.source_sha256
    }
    pub(crate) fn describe(&self) -> String {
        let other = self
            .record
            .companion_joint_index
            .map_or(String::new(), |j| format!(" + joint {j} context"));
        format!(
            "Joint {}{} • {:.1} ms • {}",
            self.record.target_joint_index,
            other,
            self.record.horizon_ticks as f64 * 1000. / 240.,
            self.record.position_unit
        )
    }
    fn compute_origins(&self, bytes: &[u8]) -> Result<Vec<Computed>, String> {
        let record = &self.record;
        let mut header = None;
        let mut sensors = Some(record.sensor_metadata.clone());
        let mut samples = read_samples(
            bytes,
            &record.source_sha256,
            record.target_joint_index,
            None,
            self.coordinate,
            &mut header,
            &mut sensors,
        )?;
        if let Some(other) = record.companion_joint_index {
            let context = read_samples(
                bytes,
                &record.source_sha256,
                other,
                None,
                Coordinate::Rotary,
                &mut header,
                &mut sensors,
            )?;
            join_companion(&mut samples, &context)?;
        }
        samples
            .into_iter()
            .map(|mut sample| {
                sample.previous_delta *= record.horizon_ticks as f64;
                let raw = self.model.predict(&sample);
                if !raw.is_finite() {
                    return Err("Nonfinite frozen model prediction.".into());
                }
                let (guarded, fallback) = self.model.guarded(&sample, raw);
                Ok(Computed {
                    sample,
                    raw,
                    guarded,
                    fallback,
                })
            })
            .collect()
    }
    /// Predict from stripped origin data first; join measured labels only for
    /// retrospective review. No simulator mutation or motor-drive command.
    pub(crate) fn review(&self, labeled: &str) -> Result<ForecastReview, String> {
        let (origins, rows) = origin_csv(labeled)?;
        let computed = self.compute_origins(origins.as_bytes())?;
        let mut header = None;
        let mut sensors = Some(self.record.sensor_metadata.clone());
        let labels = read_episode(
            labeled.as_bytes(),
            &self.record.source_sha256,
            self.record.target_joint_index,
            rows,
            self.coordinate,
            &mut header,
            &mut sensors,
        )?;
        // Labels need not exist for the trailing origins. Even a short trace
        // can show pending predictions, without inventing a measured error.
        let h = self.record.horizon_ticks;
        let labels = if labels.len() >= h {
            direct_horizon(labels, h, self.coordinate)?
        } else {
            Vec::new()
        };
        let c = self.coordinate;
        let mut sq = 0.;
        let mut moving = 0;
        let mut fallback_count = 0;
        let points = computed
            .into_iter()
            .enumerate()
            .map(|(i, point)| {
                let actual = labels.get(i).map(|s| s.delta);
                let error = actual.map(|d| c.diff(point.guarded, d));
                if actual.is_some_and(|d| d.abs() > 1e-12) {
                    moving += 1;
                    sq += error.unwrap().powi(2);
                }
                fallback_count += usize::from(point.fallback);
                ForecastPoint {
                    origin_tick: i + 2,
                    endpoint_tick: i + 2 + h,
                    origin: point.sample.position,
                    raw_delta: c.diff(point.raw, 0.),
                    guarded_delta: c.diff(point.guarded, 0.),
                    actual_delta: actual,
                    error,
                    fallback: point.fallback,
                }
            })
            .collect();
        Ok(ForecastReview {
            points,
            position_unit: c.unit(),
            horizon_ticks: h,
            target_joint: self.record.target_joint_index,
            companion_joint: self.record.companion_joint_index,
            scored: labels.len(),
            moving_scored: moving,
            moving_rmse: (moving > 0).then(|| (sq / moving as f64).sqrt()),
            fallback_count,
        })
    }
    #[cfg(test)]
    pub(crate) fn test_save_from_trace(
        trace: &str,
        source: &str,
        joint: usize,
        h: usize,
        output: &Path,
    ) -> Result<(), String> {
        let mut header = None;
        let mut sensors = None;
        let rows = trace.lines().count() - 1;
        let samples = read_episode(
            trace.as_bytes(),
            source,
            joint,
            rows,
            Coordinate::Rotary,
            &mut header,
            &mut sensors,
        )?;
        let samples = direct_horizon(samples, h, Coordinate::Rotary)?;
        let model = fit(samples.iter().cloned(), false)?;
        let record = make_record(
            &model,
            Coordinate::Rotary,
            joint,
            None,
            h,
            source,
            &"b".repeat(64),
            &"c".repeat(64),
            sensors.unwrap(),
        )?;
        save_new(
            output,
            &serde_json::to_vec_pretty(&record).map_err(|e| e.to_string())?,
        )
    }
}

pub fn predict_trace(model_path: &Path, input: &Path, output: &Path) -> Result<usize, String> {
    if output.exists() {
        return Err("Prediction output must be a new file.".into());
    }
    let model = SavedForecast::load(model_path)?;
    let bytes = read_bounded(input, 64 * 1024 * 1024)?;
    let points = model.compute_origins(&bytes)?;
    let mut csv = String::from(CSV_HEADER);
    for (i, p) in points.iter().enumerate() {
        csv.push_str(&prediction_row(
            i + 2,
            model.record.horizon_ticks,
            model.coordinate,
            &p.sample,
            p.raw,
            p.guarded,
            p.fallback,
        ));
    }
    save_new(output, csv.as_bytes())?;
    Ok(points.len())
}
