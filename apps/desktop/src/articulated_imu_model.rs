//! Separately identified noise-trained model; reuses the exact validated
//! shared context contract, never masquerades as a clean V1 artifact.
use super::imu_robustness::NoiseProfile;
use super::shared::AugmentationSpec;
use super::*;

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
