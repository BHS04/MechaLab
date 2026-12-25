//! Join a separate versioned measured IMU stream to verified causal V2
//! origins. Validate recorded error against the embedded profile, but use
//! only the recorded measurement as a model feature; never reapply it.
use super::*;
use crate::{imu_noise::NoiseProfile, imu_recording::MEASURED_IMU_HEADER};

pub(super) struct MeasuredOrigins {
    pub profile: NoiseProfile,
    pub profile_sha: String,
    pub values: Vec<[f64; 6]>,
    pub terminal_sample_sha: String,
}
const AXES: [&str; 6] = [
    "specific_force_sensor_x_m_s2",
    "specific_force_sensor_y_m_s2",
    "specific_force_sensor_z_m_s2",
    "gyro_sensor_x_rad_s",
    "gyro_sensor_y_rad_s",
    "gyro_sensor_z_rad_s",
];
const MOUNT: [&str; 10] = [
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

fn column(h: &[&str], name: &str) -> Result<usize, String> {
    h.iter()
        .position(|v| *v == name)
        .ok_or_else(|| format!("Missing measured-input column {name}"))
}

pub(super) fn join(origins: &str, measured: &str) -> Result<MeasuredOrigins, String> {
    let mut ml = measured.lines();
    let mh = ml.next().ok_or("Missing measured IMU header")?;
    if mh != MEASURED_IMU_HEADER.trim_end() {
        return Err("Expected exact measured IMU schema 1".into());
    }
    let mh = mh.split(',').collect::<Vec<_>>();
    let mc = |name: &str| column(&mh, name);
    let first = ml
        .next()
        .ok_or("Missing reset measurement")?
        .split(',')
        .collect::<Vec<_>>();
    if first.len() != mh.len() || first[0] != "1" {
        return Err("Invalid measured IMU reset row".into());
    }
    let triple = |i: usize| -> Result<[f64; 3], String> {
        Ok([
            number(first[i])?,
            number(first[i + 1])?,
            number(first[i + 2])?,
        ])
    };
    let profile = NoiseProfile {
        version: 1,
        seed: first[2].parse().map_err(|_| "Invalid measurement seed")?,
        accel_bias_m_s2: triple(3)?,
        accel_uniform_half_width_m_s2: triple(6)?,
        gyro_bias_rad_s: triple(9)?,
        gyro_uniform_half_width_rad_s: triple(12)?,
    };
    let profile_sha = hash(&profile.canonical_bytes()?);
    if first[1] != profile_sha {
        return Err("Measured profile digest mismatch".into());
    }
    let tick = mc("tick")?;
    let time = mc("time_s")?;
    let sample_hash = mc("simulation_sample_sha256")?;
    let axis_cols = AXES
        .map(|a| mc(&format!("measured_{a}")))
        .into_iter()
        .collect::<Result<Vec<_>, _>>()?;
    let mut ol = origins.lines();
    let oh = ol
        .next()
        .ok_or("Missing origins header")?
        .split(',')
        .collect::<Vec<_>>();
    let oc = |name: &str| column(&oh, name);
    let it = oc("tick")?;
    let ot = oc("time_s")?;
    let os = oc("meta_observation_sample_sha256")?;
    let ideal_cols = AXES
        .map(|a| oc(&format!("obs_imu_{a}")))
        .into_iter()
        .collect::<Result<Vec<_>, _>>()?;
    let mut mapping = vec![];
    for key in [
        "source_sha256",
        "collision_model",
        "floor_enabled",
        "friction",
        "articulated_solver_profile",
        "effective_solver_settings_sha256",
    ] {
        mapping.push((mc(key)?, oc(&format!("meta_{key}"))?));
    }
    for name in MOUNT {
        mapping.push((mc(name)?, oc(&format!("meta_imu_{name}"))?));
    }
    let validate_row = |row: &[&str], n: usize| -> Result<(), String> {
        if row.len() != mh.len()
            || row[..15] != first[..15]
            || row[tick].parse::<usize>().ok() != Some(n)
            || (number(row[time])? - n as f64 / 240.).abs() > 1e-10
            || !valid_hash(row[sample_hash])
            || mapping.iter().any(|(m, _)| row[*m] != first[*m])
        {
            return Err(format!(
                "Measured IMU identity, profile or tick mismatch at {n}"
            ));
        }
        Ok(())
    };
    validate_row(&first, 0)?;
    if axis_cols[..3].iter().any(|&i| !first[i].is_empty()) {
        return Err("Reset measured acceleration must be unknown".into());
    }
    for &i in &axis_cols[3..] {
        number(first[i])?;
    }
    let mut values = Vec::new();
    let mut count = 0;
    for line in ol {
        count += 1;
        if count > 7199 {
            return Err("Measured replay exceeds 30-second limit".into());
        }
        let origin = line.split(',').collect::<Vec<_>>();
        let row = ml
            .next()
            .ok_or("Missing measured origin tick")?
            .split(',')
            .collect::<Vec<_>>();
        validate_row(&row, count)?;
        if origin.len() != oh.len()
            || origin[it].parse::<usize>().ok() != Some(count)
            || row[time] != origin[ot]
            || row[sample_hash] != origin[os]
            || mapping.iter().any(|(m, o)| row[*m] != origin[*o])
        {
            return Err(format!(
                "Measured IMU does not match validated origin at tick {count}"
            ));
        }
        let mut actual = [0.; 6];
        for i in 0..6 {
            actual[i] = number(row[axis_cols[i]])?;
            let ideal = number(origin[ideal_cols[i]])?;
            let expected = profile.perturb_axis(ideal, count, i);
            // Ideal CSV uses 9 decimals and measured CSV 12; compare to
            // the deterministic profile within the serialization error.
            let tol = 1e-9 + 4. * f64::EPSILON * expected.abs().max(actual[i].abs());
            if (actual[i] - expected).abs() > tol {
                return Err(format!(
                    "Recorded IMU value contradicts its profile at tick {count}, axis {i}"
                ));
            }
        }
        if count >= 2 {
            values.push(actual);
        }
    }
    if count < 2 {
        return Err("Need consecutive measured origins".into());
    }
    // Full measurement replay has reset and terminal rows outside the
    // causal origin interval. Do not use terminal sensor values for inference.
    let terminal = ml
        .next()
        .ok_or("Missing terminal measurement tick")?
        .split(',')
        .collect::<Vec<_>>();
    validate_row(&terminal, count + 1)?;
    if ml.next().is_some() {
        return Err("Unexpected extra measurement ticks".into());
    }
    Ok(MeasuredOrigins {
        profile,
        profile_sha,
        values,
        terminal_sample_sha: terminal[sample_hash].into(),
    })
}
