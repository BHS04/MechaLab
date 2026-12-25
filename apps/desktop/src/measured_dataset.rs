//! Schema 3: causal measured sensor observations and ideal endpoint labels.
//! Never substitute into V2 data. Validate the complete ideal replay first,
//! then independently check measurement values and acquisition identities.
use crate::{
    encoder_measurement::{EncoderErrorProfile, MEASURED_ENCODER_HEADER},
    imu_noise::NoiseProfile,
    imu_recording::MEASURED_IMU_HEADER,
    training_dataset::{ArticulatedContract, Table, TrainingDataset},
};
use mecha_simulation::virtual_encoder::{EncoderMount, EncoderSample, Resolution};
use sha2::{Digest, Sha256};
use std::{fmt::Write as _, io::Write as _, path::Path};

const AXES: [&str; 6] = [
    "specific_force_sensor_x_m_s2",
    "specific_force_sensor_y_m_s2",
    "specific_force_sensor_z_m_s2",
    "gyro_sensor_x_rad_s",
    "gyro_sensor_y_rad_s",
    "gyro_sensor_z_rad_s",
];
const IMU_ID: [&str; 10] = [
    "body_index",
    "body_uuid",
    "body_mass_kg",
    "com_offset_body_x_m",
    "com_offset_body_y_m",
    "com_offset_body_z_m",
    "sensor_to_body_qx",
    "sensor_to_body_qy",
    "sensor_to_body_qz",
    "sensor_to_body_qw",
];
const ENC_ID: [&str; 8] = [
    "joint_index",
    "body_a_uuid",
    "body_b_uuid",
    "body_masses_kg_semicolon",
    "encoder_mode",
    "counts_per_turn",
    "metres_per_count",
    "position_unit",
];
const COMMON: [&str; 9] = [
    "tick",
    "time_s",
    "source_sha256",
    "collision_model",
    "floor_enabled",
    "friction",
    "articulated_solver_profile",
    "effective_solver_settings_sha256",
    "simulation_sample_sha256",
];
fn hash(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn num(s: &str) -> Result<f64, String> {
    let x = s.parse::<f64>().map_err(|_| "Invalid sensor value")?;
    if !x.is_finite() || x.abs() > 1e9 {
        Err("Unbounded sensor value".into())
    } else {
        Ok(x)
    }
}
fn int(s: &str) -> Result<i64, String> {
    s.parse().map_err(|_| "Invalid recorded count".into())
}
fn eq_fields(a: &[&str], b: &[&str], pairs: &[(usize, usize)]) -> bool {
    pairs.iter().all(|&(i, j)| a[i] == b[j])
}
fn pairs(
    a: &Table,
    b: &Table,
    names: impl IntoIterator<Item = &'static str>,
) -> Result<Vec<(usize, usize)>, String> {
    names
        .into_iter()
        .map(|k| Ok((a.col(k)?, b.col(k)?)))
        .collect()
}

pub(crate) struct MeasuredDataset {
    csv: String,
    pub transitions: usize,
    pub available_rows: usize,
}
impl MeasuredDataset {
    pub(crate) fn csv(&self) -> &str {
        &self.csv
    }
    pub(crate) fn save_new(&self, path: &Path) -> std::io::Result<()> {
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(self.csv.as_bytes())
    }
}

/// Verify both raw overlays against their unchanged ideal streams. Because
/// the ideal builder validates actual frames and complete authored commands,
/// the measured join cannot certify an incomplete or mixed replay.
pub(crate) fn build(
    run: &str,
    ideal_imu: &str,
    ideal_enc: &str,
    measured_imu: &str,
    measured_enc: &str,
    mounts: &[EncoderMount],
    noise: &NoiseProfile,
    errors: &EncoderErrorProfile,
    contract: ArticulatedContract<'_>,
) -> Result<MeasuredDataset, String> {
    let ideal =
        TrainingDataset::build_articulated(run, ideal_imu, ideal_enc, mounts.len(), contract)?;
    let ticks = ideal.transitions + 2;
    let i = Table::parse(ideal_imu, 7201)?;
    let e = Table::parse(ideal_enc, 7201 * 8)?;
    let mi = Table::parse(measured_imu, 7201)?;
    let me = Table::parse(measured_enc, 7201 * 8)?;
    if measured_imu.lines().next() != Some(MEASURED_IMU_HEADER.trim_end())
        || measured_enc.lines().next() != Some(MEASURED_ENCODER_HEADER.trim_end())
        || mi.rows.len() != ticks
        || me.rows.len() != ticks * mounts.len()
        || mounts
            .windows(2)
            .any(|m| m[0].joint_index >= m[1].joint_index)
    {
        return Err("Measured dataset requires complete ordered schema-1 streams.".into());
    }
    let imu_sha = hash(&noise.canonical_bytes()?);
    let enc_sha = hash(&errors.canonical_bytes()?);
    let imap = pairs(&i, &mi, COMMON.into_iter().chain(IMU_ID))?;
    let emap = pairs(&e, &me, COMMON.into_iter().chain(ENC_ID))?;
    let ia = i.cols(&AXES)?;
    let ma = AXES
        .iter()
        .map(|x| mi.col(&format!("measured_{x}")))
        .collect::<Result<Vec<_>, _>>()?;
    let profile_values = noise
        .accel_bias_m_s2
        .into_iter()
        .chain(noise.accel_uniform_half_width_m_s2)
        .chain(noise.gyro_bias_rad_s)
        .chain(noise.gyro_uniform_half_width_rad_s)
        .collect::<Vec<_>>();
    for t in 0..ticks {
        let a = &i.rows[t];
        let b = &mi.rows[t];
        if !eq_fields(a, b, &imap)
            || b[0] != "1"
            || b[1] != imu_sha
            || b[2].parse::<u64>().ok() != Some(noise.seed)
            || b[3..15]
                .iter()
                .zip(&profile_values)
                .any(|(v, x)| num(v).map_or(true, |n| n.to_bits() != x.to_bits()))
        {
            return Err(format!(
                "IMU measurement identity/profile mismatch at tick {t}"
            ));
        }
        for axis in 0..6 {
            if a[ia[axis]].is_empty() {
                if !b[ma[axis]].is_empty() {
                    return Err("Unknown ideal IMU value was fabricated".into());
                }
            } else {
                let expected = noise.perturb_axis(num(a[ia[axis]])?, t, axis);
                let actual = num(b[ma[axis]])?;
                if (actual - expected).abs()
                    > 1e-9 + 4. * f64::EPSILON * actual.abs().max(expected.abs())
                {
                    return Err(format!("IMU measurement value mismatch at tick {t}"));
                }
            }
        }
    }
    let eprof = [
        errors.seed.to_string(),
        errors.sample_period_ticks.to_string(),
        errors.delay_ticks.to_string(),
        errors.bias_counts.to_string(),
        errors.noise_half_width_counts.to_string(),
    ];
    let fields = me.cols(&[
        "measurement_status",
        "acquisition_tick",
        "acquisition_time_s",
        "age_ticks",
        "measured_count",
        "measured_position",
        "acquisition_sample_sha256",
    ])?;
    let ec = e.col("count")?;
    let ep = e.col("position")?;
    let et = e.col("time_s")?;
    let ej = e.col("joint_index")?;
    let eh = e.col("simulation_sample_sha256")?;
    let mode = e.col("encoder_mode")?;
    let counts = e.col("counts_per_turn")?;
    let resolution = e.col("metres_per_count")?;
    let mcount = mounts.len();
    for t in 0..ticks {
        let acquisition = (t as u32)
            .checked_sub(errors.delay_ticks)
            .map(|v| v / errors.sample_period_ticks * errors.sample_period_ticks);
        let status = match acquisition {
            None => "unavailable",
            Some(a) if a + errors.delay_ticks == t as u32 => "fresh",
            _ => "held",
        };
        for (j, mount) in mounts.iter().enumerate() {
            let idx = t * mcount + j;
            let a = &e.rows[idx];
            let b = &me.rows[idx];
            let mode_ok = match mount.resolution {
                Resolution::Rotary { counts_per_turn } => {
                    a[mode] == "rotary" && a[counts].parse::<u32>().ok() == Some(counts_per_turn)
                }
                Resolution::Linear { metres_per_count } => {
                    a[mode] == "linear" && (num(a[resolution])? - metres_per_count).abs() <= 5.1e-13
                }
            };
            if !eq_fields(a, b, &emap)
                || a[ej].parse::<usize>().ok() != Some(mount.joint_index + 1)
                || !mode_ok
                || b[0] != "1"
                || b[1] != enc_sha
                || b[2..7].iter().zip(&eprof).any(|(x, y)| *x != y.as_str())
                || b[fields[0]] != status
            {
                return Err(format!(
                    "Encoder identity, profile or delivery status mismatch at tick {t}"
                ));
            }
            if let Some(ac) = acquisition {
                let capture = &e.rows[ac as usize * mcount + j];
                let expected = errors.capture(
                    *mount,
                    EncoderSample {
                        tick: ac,
                        count: int(capture[ec])?,
                        position: num(capture[ep])?,
                    },
                )?;
                if b[fields[1]].parse::<u32>().ok() != Some(ac)
                    || b[fields[2]] != capture[et]
                    || b[fields[3]].parse::<usize>().ok() != Some(t - ac as usize)
                    || int(b[fields[4]])? != expected.count
                    || (num(b[fields[5]])? - expected.position).abs() > 1e-10
                    || b[fields[6]] != capture[eh]
                {
                    return Err(format!("Encoder acquisition/value mismatch at tick {t}"));
                }
            } else if fields[1..].iter().any(|&f| !b[f].is_empty()) {
                return Err("Unavailable encoder measurement must be blank".into());
            }
        }
    }

    let v2 = Table::parse(ideal.csv(), 7199)?;
    let mut kept = Vec::new();
    let mut names = vec!["schema_version".to_owned(), "tick".into(), "time_s".into()];
    // Keep metadata, authored upcoming action only, and explicitly named
    // ideal *endpoint* targets. Do not export current ideal sensor values.
    for (col, key) in v2.header.iter().enumerate() {
        if *key == "meta_next_sample_sha256" {
            kept.push(col);
            names.push("label_sample_sha256".into());
        } else if key.starts_with("meta_") || key.starts_with("action_") {
            kept.push(col);
            names.push((*key).into());
        } else if key.starts_with("next_obs_encoder_") {
            kept.push(col);
            names.push(key.replacen("next_obs_", "label_ideal_", 1));
        }
    }
    names.extend(
        [
            "label_tick",
            "label_time_s",
            "meta_imu_error_profile_sha256",
            "meta_encoder_error_profile_sha256",
            "meta_measured_imu_sha256",
            "meta_measured_encoder_sha256",
        ]
        .map(str::to_owned),
    );
    names.extend(AXES.iter().map(|a| format!("obs_measured_imu_{a}")));
    for m in mounts {
        let tag = format!("obs_measured_encoder_{:02}", m.joint_index + 1);
        for suffix in [
            "status",
            "available",
            "fresh",
            "acquisition_tick",
            "age_ticks",
            "count",
            "position",
            "previous_acquisition_tick",
            "previous_count",
            "previous_position",
            "velocity_valid",
            "velocity_si",
        ] {
            names.push(format!("{tag}_{suffix}"));
        }
    }
    let imu_trace_sha = hash(measured_imu.as_bytes());
    let enc_trace_sha = hash(measured_enc.as_bytes());
    let mut csv = names.join(",");
    csv.push('\n');
    let mut available_rows = 0;
    let mut previous = vec![None::<(u32, i64, f64)>; mcount];
    let mut delivered = previous.clone();
    let label_tick = v2.col("next_tick")?;
    let label_time = v2.col("next_time_s")?;
    let time = v2.col("time_s")?;
    // Process tick zero for causal packet history, but do not emit a
    // transition because its acceleration is unknown.
    for t in 0..ticks - 1 {
        let mut feature = String::new();
        let mut all_available = true;
        for (j, mount) in mounts.iter().enumerate() {
            let row = &me.rows[t * mcount + j];
            let state = row[fields[0]];
            if state == "unavailable" {
                all_available = false;
                feature.push_str(",unavailable,0,0,,,,,,,,0,");
                continue;
            }
            let ac = row[fields[1]]
                .parse::<u32>()
                .map_err(|_| "Invalid acquisition")?;
            let count = int(row[fields[4]])?;
            let q = num(row[fields[5]])?;
            if state == "fresh" {
                previous[j] = delivered[j];
                delivered[j] = Some((ac, count, q));
            }
            let _ = write!(
                feature,
                ",{state},1,{},{ac},{},{count},{q}",
                usize::from(state == "fresh"),
                row[fields[3]]
            );
            if let Some((old_tick, old_count, old_q)) = previous[j] {
                let delta = match mount.resolution {
                    Resolution::Linear { .. } => q - old_q,
                    Resolution::Rotary { .. } => {
                        (q - old_q + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                            - std::f64::consts::PI
                    }
                };
                let velocity = delta * 240. / f64::from(ac - old_tick);
                let _ = write!(feature, ",{old_tick},{old_count},{old_q},1,{velocity}");
            } else {
                feature.push_str(",,,,0,");
            }
        }
        if t == 0 {
            continue;
        }
        available_rows += usize::from(all_available);
        let row = &v2.rows[t - 1];
        let _ = write!(csv, "3,{t},{}", row[time]);
        for &col in &kept {
            let _ = write!(csv, ",{}", row[col]);
        }
        let _ = write!(
            csv,
            ",{},{},{imu_sha},{enc_sha},{imu_trace_sha},{enc_trace_sha}",
            row[label_tick], row[label_time]
        );
        for &col in &ma {
            let _ = write!(csv, ",{}", mi.rows[t][col]);
        }
        csv.push_str(&feature);
        csv.push('\n');
    }
    // Refuse accidental schema/row-length drift before saving anything.
    let check = Table::parse(&csv, 7199)?;
    if check.rows.len() != ideal.transitions {
        return Err("Measured dataset transition count mismatch".into());
    }
    Ok(MeasuredDataset {
        csv,
        transitions: ideal.transitions,
        available_rows,
    })
}
