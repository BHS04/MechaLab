//! Separately identified noise-trained model; reuses the exact validated
//! shared context contract, never masquerades as a clean V1 artifact.
use super::imu_robustness::NoiseProfile;
use super::shared::AugmentationSpec;
use super::*;

#[path = "measured_imu_input.rs"]
mod measured_input;

const FORMAT: &str = "mechalab_articulated_imu_augmented_forecast_v1";

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Record {
    format: String,
    study_sha256: String,
    augmentation: AugmentationSpec,
    shared: serde_json::Value,
}

pub(crate) struct ImuReviewProfile {
    noise: NoiseProfile,
    sha: String,
}
impl ImuReviewProfile {
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        let bytes = read_bounded(path, 8192)?;
        let noise: NoiseProfile = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
        noise.validate()?;
        Ok(Self {
            noise,
            sha: hash(&bytes),
        })
    }
    pub(crate) fn label(&self) -> String {
        format!(
            "Synthetic IMU errors • seed {} • profile {}",
            self.noise.seed,
            &self.sha[..12]
        )
    }
}

pub(crate) struct SavedImuForecast {
    shared: SavedSharedForecast,
    augmentation: AugmentationSpec,
}
impl SavedImuForecast {
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        Self::parse(&read_bounded(path, 512 * 1024)?)
    }
    fn parse(bytes: &[u8]) -> Result<Self, String> {
        let r: Record = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
        if r.format != FORMAT || !valid_hash(&r.study_sha256) {
            return Err("Invalid augmented forecast contract".into());
        }
        r.augmentation.validate()?;
        let shared =
            SavedSharedForecast::parse(&serde_json::to_vec(&r.shared).map_err(|e| e.to_string())?)?;
        Ok(Self {
            shared,
            augmentation: r.augmentation,
        })
    }
    pub(crate) fn source(&self) -> &str {
        self.shared.source()
    }
    pub(crate) fn engine(&self) -> &str {
        self.shared.engine()
    }
    pub(crate) fn describe(&self) -> String {
        format!("Noise-trained • {}", self.shared.describe())
    }
    pub(crate) fn context_description(&self, csv: &str) -> Result<String, String> {
        self.shared.context_description(csv)
    }
    pub(crate) fn replay_context(&self, i: usize) -> Option<SharedReplayContext> {
        self.shared.replay_context(i)
    }
    pub(crate) fn validate_profile(&self, p: &ImuReviewProfile) -> Result<(), String> {
        self.augmentation.permits(&p.noise)
    }
    fn compute(
        &self,
        origins: &str,
        profile: Option<&ImuReviewProfile>,
    ) -> Result<Vec<(Sample, f64, f64, bool)>, String> {
        if let Some(p) = profile {
            self.validate_profile(p)?;
        }
        self.shared
            .samples(origins, None)?
            .into_iter()
            .enumerate()
            .map(|(i, s)| {
                let measurement = profile.map_or_else(|| s.clone(), |p| p.noise.perturb(&s, i + 2));
                let raw = self.shared.model.predict(&measurement);
                let (g, f) = self.shared.model.guarded(&measurement, raw);
                if !raw.is_finite() || !g.is_finite() {
                    return Err("Nonfinite augmented prediction".into());
                }
                Ok((s, raw, g, f))
            })
            .collect()
    }
    fn compute_measured(
        &self,
        origins: &str,
        measured: &str,
    ) -> Result<
        (
            Vec<(Sample, f64, f64, bool)>,
            measured_input::MeasuredOrigins,
        ),
        String,
    > {
        // Validate all existing CAD, physics and sensor bindings before
        // accepting the separate measured stream.
        let samples = self.shared.samples(origins, None)?;
        let joined = measured_input::join(origins, measured)?;
        self.augmentation.permits(&joined.profile)?;
        if samples.len() != joined.values.len() {
            return Err("Measured forecast row count mismatch".into());
        }
        let points = samples
            .into_iter()
            .zip(&joined.values)
            .map(|(s, axes)| {
                let mut m = s.clone();
                m.x[7..].copy_from_slice(axes);
                let raw = self.shared.model.predict(&m);
                let (g, f) = self.shared.model.guarded(&m, raw);
                if !raw.is_finite() || !g.is_finite() {
                    return Err("Nonfinite measured forecast".into());
                }
                Ok((s, raw, g, f))
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok((points, joined))
    }
    pub(crate) fn review_measured(
        &self,
        labeled: &str,
        measured: &str,
    ) -> Result<(ForecastReview, String), String> {
        let (origins, n) = articulated_origin_csv(labeled)?;
        let (points, joined) = self.compute_measured(&origins, measured)?;
        let labels = self.shared.samples(labeled, Some(n))?;
        // Validate terminal identity only after all predictions are complete.
        let col = labeled
            .lines()
            .next()
            .unwrap_or_default()
            .split(',')
            .position(|x| x == "meta_next_sample_sha256")
            .ok_or("Missing terminal sample identity")?;
        if labeled.lines().last().and_then(|x| x.split(',').nth(col))
            != Some(joined.terminal_sample_sha.as_str())
        {
            return Err("Measured terminal identity differs from labeled replay".into());
        }
        let review =
            join_articulated_review(points, labels, self.shared.coordinate, self.shared.joint)?;
        Ok((
            review,
            format!(
                "Recorded measured IMU (synthetic) • seed {} • profile {}",
                joined.profile.seed,
                &joined.profile_sha[..12]
            ),
        ))
    }

    pub(crate) fn review(
        &self,
        labeled: &str,
        profile: Option<&ImuReviewProfile>,
    ) -> Result<ForecastReview, String> {
        let (origins, n) = articulated_origin_csv(labeled)?;
        let points = self.compute(&origins, profile)?;
        let labels = self.shared.samples(labeled, Some(n))?;
        join_articulated_review(points, labels, self.shared.coordinate, self.shared.joint)
    }
}

pub fn export_imu_model(study: &Path, output: &Path) -> Result<(), String> {
    if output.exists() {
        return Err("Choose a new augmented model file".into());
    }
    // Expanded study can include per-trial metrics: bounded independently
    // of the much smaller deployed artifact.
    let bytes = read_bounded(study, 32 * 1024 * 1024)?;
    let v: serde_json::Value = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    if v["format"] != "mechalab_articulated_imu_augmentation_study_v1" {
        return Err("Expected a training-only IMU augmentation study".into());
    }
    let spec: AugmentationSpec =
        serde_json::from_value(v["augmentation"].clone()).map_err(|e| e.to_string())?;
    spec.validate()?;
    let result = &v["results"];
    let rows = result["clean_training_origins"]
        .as_u64()
        .ok_or("Missing clean training count")?;
    let expanded = result["augmented_training_origins"]
        .as_u64()
        .ok_or("Missing augmented training count")?;
    if rows < 32
        || rows.checked_mul(spec.train_copies as u64 + 1) != Some(expanded)
        || expanded > 1_000_000
    {
        return Err("Invalid augmentation training counts".into());
    }
    let shared =
        shared_forecast::shared_record_bytes(&v, &result["contexts"], &result["augmented_fit"])?;
    let shared: serde_json::Value = serde_json::from_slice(&shared).map_err(|e| e.to_string())?;
    let record =
        json!({"format":FORMAT,"study_sha256":hash(&bytes),"augmentation":spec,"shared":shared});
    let model = serde_json::to_vec_pretty(&record).map_err(|e| e.to_string())?;
    SavedImuForecast::parse(&model)?;
    save_output(output, &model)
}

pub fn predict_imu_model(
    model: &Path,
    origins: &Path,
    profile: &Path,
    output: &Path,
) -> Result<usize, String> {
    let bytes = read_bounded(model, 512 * 1024)?;
    let m = SavedImuForecast::parse(&bytes)?;
    let p = ImuReviewProfile::load(profile)?;
    let input = read_bounded(origins, 64 * 1024 * 1024)?;
    let rows = m.compute(
        std::str::from_utf8(&input).map_err(|_| "Trace is not UTF-8")?,
        Some(&p),
    )?;
    let mut csv = String::from(
        "prediction_mode,model_sha256,synthetic_profile_sha256,origin_tick,endpoint_tick,position_unit,origin_position,raw_delta,guarded_delta,guarded_endpoint,fallback_reason\n",
    );
    let prefix = format!("synthetic_imu,{},{}", hash(&bytes), p.sha);
    for (i, (s, raw, g, f)) in rows.iter().enumerate() {
        csv.push_str(&prefix);
        csv.push(',');
        csv.push_str(&frozen::prediction_row(
            i + 2,
            1,
            m.shared.coordinate,
            s,
            *raw,
            *g,
            *f,
        ));
    }
    save_output(output, csv.as_bytes())?;
    Ok(rows.len())
}

/// Read-only predictions from recorded measured observations; no profile
/// parameter or second error injection is accepted by this command.
pub fn predict_measured_imu(
    model: &Path,
    origins: &Path,
    measurement: &Path,
    output: &Path,
) -> Result<usize, String> {
    let bytes = read_bounded(model, 512 * 1024)?;
    let m = SavedImuForecast::parse(&bytes)?;
    let origins = read_bounded(origins, 64 * 1024 * 1024)?;
    let measurement = read_bounded(measurement, 16 * 1024 * 1024)?;
    let (rows, joined) = m.compute_measured(
        std::str::from_utf8(&origins).map_err(|_| "Origin trace is not UTF-8")?,
        std::str::from_utf8(&measurement).map_err(|_| "Measured trace is not UTF-8")?,
    )?;
    let mut csv = String::from(
        "prediction_mode,model_sha256,measured_profile_sha256,measured_trace_sha256,origin_tick,endpoint_tick,position_unit,origin_position,raw_delta,guarded_delta,guarded_endpoint,fallback_reason\n",
    );
    let prefix = format!(
        "recorded_measured_imu,{},{},{}",
        hash(&bytes),
        joined.profile_sha,
        hash(&measurement)
    );
    for (i, (s, raw, g, f)) in rows.iter().enumerate() {
        csv.push_str(&prefix);
        csv.push(',');
        csv.push_str(&frozen::prediction_row(
            i + 2,
            1,
            m.shared.coordinate,
            s,
            *raw,
            *g,
            *f,
        ));
    }
    save_output(output, csv.as_bytes())?;
    Ok(rows.len())
}
