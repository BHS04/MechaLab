//! Read-only stress test of frozen models using synthetic IMU measurement errors.
//! Never rewrite or relabel the authoritative V2 trace; only corrupt causal
//! origin features in memory. Labels and encoder baselines remain ideal.
use super::*;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct NoiseProfile {
    pub(super) version: u32,
    pub(super) seed: u64,
    pub(super) accel_bias_m_s2: [f64; 3],
    pub(super) accel_uniform_half_width_m_s2: [f64; 3],
    pub(super) gyro_bias_rad_s: [f64; 3],
    pub(super) gyro_uniform_half_width_rad_s: [f64; 3],
}

impl NoiseProfile {
    pub(super) fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("Unsupported IMU robustness profile version".into());
        }
        for (bias, width, bound) in [
            (
                &self.accel_bias_m_s2,
                &self.accel_uniform_half_width_m_s2,
                100.,
            ),
            (
                &self.gyro_bias_rad_s,
                &self.gyro_uniform_half_width_rad_s,
                20.,
            ),
        ] {
            for (&b, &w) in bias.iter().zip(width) {
                if !b.is_finite() || !w.is_finite() || w < 0. || b.abs() + w > bound {
                    return Err(
                        "Invalid IMU bias/noise; combined bounds are 100 m/s² and 20 rad/s".into(),
                    );
                }
            }
        }
        Ok(())
    }
    // Stateless SplitMix64 finalizer; fixed unique channel/tick counter for a
    // given seed. Top 53 bits map to [0,1), then to [-1,1). No global RNG.
    pub(super) fn unit(&self, tick: usize, channel: usize) -> f64 {
        let counter = (tick as u64) * 6 + channel as u64 + 1;
        let mut z = self
            .seed
            .wrapping_add(counter.wrapping_mul(0x9e3779b97f4a7c15));
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^= z >> 31;
        2. * ((z >> 11) as f64 / 9007199254740992.) - 1.
    }
    pub(super) fn perturb(&self, s: &Sample, tick: usize) -> Sample {
        let mut noisy = s.clone();
        for i in 0..6 {
            let (b, w) = if i < 3 {
                (
                    self.accel_bias_m_s2[i],
                    self.accel_uniform_half_width_m_s2[i],
                )
            } else {
                (
                    self.gyro_bias_rad_s[i - 3],
                    self.gyro_uniform_half_width_rad_s[i - 3],
                )
            };
            // Preserve exact values (including signed zero) for zero-error axes.
            if b != 0. || w != 0. {
                noisy.x[7 + i] += b + w * self.unit(tick, i);
            }
        }
        noisy
    }
}

fn predictions(model: &Model, sample: &Sample) -> Result<(f64, f64, bool), String> {
    let raw = model.predict(sample);
    let (guarded, fallback) = model.guarded(sample, raw);
    if !raw.is_finite() || !guarded.is_finite() {
        return Err("Nonfinite robustness prediction".into());
    }
    Ok((raw, guarded, fallback))
}

fn evaluate(
    model: &Model,
    coordinate: Coordinate,
    origins: &[Sample],
    labels: impl FnOnce() -> Result<Vec<Sample>, String>,
    profile: &NoiseProfile,
) -> Result<serde_json::Value, String> {
    profile.validate()?;
    if origins.is_empty() {
        return Err("No scored origins".into());
    }
    let mut digest = Sha256::new();
    let mut sum = [0.; 6];
    let mut squared = [0.; 6];
    // Finish both prediction paths before reading any endpoints.
    let rows = origins
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let noisy = profile.perturb(s, i + 2);
            for j in 0..6 {
                let value = noisy.x[7 + j];
                if !value.is_finite() {
                    return Err("Nonfinite perturbed IMU observation".into());
                }
                digest.update(value.to_bits().to_le_bytes());
                let error = value - s.x[7 + j];
                sum[j] += error;
                squared[j] += error * error;
            }
            Ok((predictions(model, s)?, predictions(model, &noisy)?))
        })
        .collect::<Result<Vec<_>, String>>()?;
    let labels = labels()?;
    if rows.len() != labels.len() {
        return Err("Robustness prediction/label counts differ".into());
    }
    let mut clean = Metrics::default();
    let mut noisy = Metrics::default();
    let mut entered = 0;
    let mut left = 0;
    let mut identical = 0;
    for ((a, b), label) in rows.iter().zip(&labels) {
        clean.observe(label, a.0, a.1, a.2, coordinate);
        noisy.observe(label, b.0, b.1, b.2, coordinate);
        entered += usize::from(!a.2 && b.2);
        left += usize::from(a.2 && !b.2);
        identical += usize::from(
            a.0.to_bits() == b.0.to_bits() && a.1.to_bits() == b.1.to_bits() && a.2 == b.2,
        );
    }
    let n = rows.len() as f64;
    Ok(json!({
        "scored_origins": rows.len(),
        "position_unit": coordinate.unit(),
        "clean": clean.json(coordinate),
        "noisy_imu": noisy.json(coordinate),
        "new_guard_fallbacks": entered,
        "removed_guard_fallbacks": left,
        "identical_prediction_rows": identical,
        "perturbed_imu_sha256": format!("{:x}", digest.finalize()),
        "imu_channel_order": ["ax_m_s2","ay_m_s2","az_m_s2","wx_rad_s","wy_rad_s","wz_rad_s"],
        "realized_error_mean": sum.map(|s| s / n),
        "realized_error_rms": squared.map(|s| (s / n).sqrt())
    }))
}

pub fn run_imu_robustness(
    model: &Path,
    dataset: &Path,
    profile: &Path,
    output: &Path,
) -> Result<usize, String> {
    let profile: NoiseProfile =
        serde_json::from_slice(&read_bounded(profile, 8192)?).map_err(|e| e.to_string())?;
    profile.validate()?;
    let model_bytes = read_bounded(model, 512 * 1024)?;
    let data = read_bounded(dataset, 64 * 1024 * 1024)?;
    let labeled = std::str::from_utf8(&data).map_err(|_| "Dataset is not UTF-8")?;
    let (origins, n) = articulated_origin_csv(labeled)?;
    let format: serde_json::Value =
        serde_json::from_slice(&model_bytes).map_err(|e| e.to_string())?;
    let format = format["format"].as_str().ok_or("Missing model format")?;
    let (mut report, joint) = match format {
        "mechalab_articulated_forecast_v2" => {
            if model_bytes.len() > 128 * 1024 {
                return Err("Exact-context model exceeds size limit".into());
            }
            let m = SavedArticulatedForecast::parse(&model_bytes)?;
            let points = m.samples(&origins, None)?;
            (
                evaluate(
                    &m.model,
                    m.coordinate,
                    &points,
                    || m.samples(labeled, Some(n)),
                    &profile,
                )?,
                m.record.joint_index,
            )
        }
        "mechalab_articulated_shared_forecast_v1" => {
            let m = SavedSharedForecast::parse(&model_bytes)?;
            let points = m.samples(&origins, None)?;
            (
                evaluate(
                    &m.model,
                    m.coordinate,
                    &points,
                    || m.samples(labeled, Some(n)),
                    &profile,
                )?,
                m.joint,
            )
        }
        _ => return Err("Unsupported IMU robustness model format".into()),
    };
    report["format"] = json!("mechalab_articulated_imu_robustness_v1");
    report["model_format"] = json!(format);
    report["model_sha256"] = json!(hash(&model_bytes));
    report["dataset_sha256"] = json!(hash(&data));
    report["profile"] = json!(profile);
    report["joint_index"] = json!(joint);
    report["sample_rate_hz"] = json!(240);
    report["horizon_ticks"] = json!(1);
    report["scope"] = json!(
        "Offline synthetic IMU sensitivity only; ideal encoder labels, actions and physical context unchanged. Not a hardware qualification or new simulation recording."
    );
    let count = report["scored_origins"]
        .as_u64()
        .ok_or("Missing scored origins")? as usize;
    save_output(
        output,
        &serde_json::to_vec_pretty(&report).map_err(|e| e.to_string())?,
    )?;
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn profile() -> NoiseProfile {
        NoiseProfile {
            version: 1,
            seed: 42,
            accel_bias_m_s2: [0.1, -0.05, 0.],
            accel_uniform_half_width_m_s2: [0.03; 3],
            gyro_bias_rad_s: [0.002, -0.003, 0.],
            gyro_uniform_half_width_rad_s: [0.01; 3],
        }
    }
    fn sample() -> Sample {
        Sample {
            x: [1.; N],
            companion: [2.; 7],
            intermediate_motion: false,
            position: 1.,
            next_position: 1.1,
            delta: 0.1,
            previous_delta: 0.02,
        }
    }
    #[test]
    fn seeded_noise_is_bounded_causal_and_axis_local() {
        let p = profile();
        p.validate().unwrap();
        let s = sample();
        let n = p.perturb(&s, 2);
        assert_eq!(n.x[..7], s.x[..7]);
        assert_eq!(n.companion, s.companion);
        assert_eq!(n.delta, s.delta);
        let mut different_labels = s.clone();
        different_labels.next_position = 15.;
        different_labels.delta = -10.;
        assert_eq!(p.perturb(&different_labels, 2).x, n.x);
        assert_eq!(p.perturb(&s, 2).x, n.x);
        assert_ne!(p.perturb(&s, 3).x, n.x);
        for tick in 2..500 {
            let n = p.perturb(&s, tick);
            for i in 0..3 {
                assert!(
                    (n.x[7 + i] - s.x[7 + i] - p.accel_bias_m_s2[i]).abs()
                        <= p.accel_uniform_half_width_m_s2[i] + 1e-14
                );
                assert!(
                    (n.x[10 + i] - s.x[10 + i] - p.gyro_bias_rad_s[i]).abs()
                        <= p.gyro_uniform_half_width_rad_s[i] + 1e-14
                );
            }
        }
        let mut q = p.clone();
        q.seed += 1;
        assert_ne!(q.perturb(&s, 2).x, n.x);
        q.accel_uniform_half_width_m_s2[0] = -1.;
        assert!(q.validate().is_err());
        q = p.clone();
        q.gyro_bias_rad_s[0] = f64::NAN;
        assert!(q.validate().is_err());
        q = p.clone();
        q.accel_bias_m_s2[0] = 100.;
        assert!(q.validate().is_err());
        q = p.clone();
        q.version = 2;
        assert!(q.validate().is_err());
    }

    #[test]
    fn zero_noise_and_guarded_scoring_preserve_baselines() {
        let s = sample();
        let model = Model {
            feature_mean: vec![1.; N],
            feature_scale: vec![1.; N],
            feature_min: vec![0.99; N],
            feature_max: vec![1.01; N],
            weights: vec![0.01; N],
            intercept_m: 0.1,
        };
        let mut p = profile();
        p.accel_bias_m_s2 = [0.; 3];
        p.accel_uniform_half_width_m_s2 = [0.; 3];
        p.gyro_bias_rad_s = [0.; 3];
        p.gyro_uniform_half_width_rad_s = [0.; 3];
        let rows = vec![s.clone(); 8];
        let report = evaluate(&model, Coordinate::Linear, &rows, || Ok(rows.clone()), &p).unwrap();
        assert_eq!(report["clean"], report["noisy_imu"]);
        assert_eq!(report["identical_prediction_rows"], 8);
        let q = profile();
        let report2 = evaluate(&model, Coordinate::Linear, &rows, || Ok(rows.clone()), &q).unwrap();
        assert_eq!(report2["new_guard_fallbacks"], 8);
        assert_eq!(
            report2["clean"]["all"]["constant_velocity_rmse_m"],
            report2["noisy_imu"]["all"]["constant_velocity_rmse_m"]
        );
        let mut other_labels = rows.clone();
        other_labels[0].delta = 0.2;
        let report3 = evaluate(&model, Coordinate::Linear, &rows, || Ok(other_labels), &q).unwrap();
        assert_eq!(
            report2["perturbed_imu_sha256"],
            report3["perturbed_imu_sha256"]
        );
        assert_eq!(
            report2["new_guard_fallbacks"],
            report3["new_guard_fallbacks"]
        );
        assert_ne!(report2["clean"], report3["clean"]);
    }
}
