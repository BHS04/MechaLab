//! Export tick-aligned observation/action/next-observation transitions.
//! Generated recordings only. Articulated exports bind the exact replay recipe.
use mecha_application::{
    native_assembly::{AssemblySnapshot, SolverProfile, SolverSettings},
    position_timeline::PositionTimeline,
};
use mecha_simulation::{
    assembly_3d::JointKind,
    native_3d::{EPISODE_STEPS, STEP_S},
};
use sha2::{Digest, Sha256};
use std::{fmt::Write as _, io::Write as _, path::Path};

pub(crate) struct Table<'a> {
    pub(crate) header: Vec<&'a str>,
    pub(crate) rows: Vec<Vec<&'a str>>,
}
impl<'a> Table<'a> {
    pub(crate) fn parse(csv: &'a str, max_rows: usize) -> Result<Self, String> {
        let mut lines = csv.lines();
        let header = lines
            .next()
            .ok_or("Missing trace header")?
            .split(',')
            .collect::<Vec<_>>();
        // All these internal traces contain only unquoted scalar/identifier fields.
        if header
            .iter()
            .enumerate()
            .any(|(i, h)| h.is_empty() || header[..i].contains(h))
        {
            return Err("Missing or duplicate trace column".into());
        }
        let mut rows = Vec::new();
        for line in lines {
            if rows.len() >= max_rows {
                return Err("Trace exceeds episode bound".into());
            }
            let row = line.split(',').collect::<Vec<_>>();
            if row.len() != header.len() {
                return Err("Inconsistent trace columns".into());
            }
            rows.push(row);
        }
        Ok(Self { header, rows })
    }
    pub(crate) fn col(&self, name: &str) -> Result<usize, String> {
        self.header
            .iter()
            .position(|h| *h == name)
            .ok_or_else(|| format!("Missing trace column {name}"))
    }
    pub(crate) fn cols(&self, names: &[&str]) -> Result<Vec<usize>, String> {
        names.iter().map(|n| self.col(n)).collect()
    }
}

pub struct TrainingDataset {
    pub transitions: usize,
    csv: String,
}
const IMU_VALUES: [&str; 6] = [
    "specific_force_sensor_x_m_s2",
    "specific_force_sensor_y_m_s2",
    "specific_force_sensor_z_m_s2",
    "gyro_sensor_x_rad_s",
    "gyro_sensor_y_rad_s",
    "gyro_sensor_z_rad_s",
];
const COMMON: [&str; 4] = [
    "source_sha256",
    "collision_model",
    "floor_enabled",
    "friction",
];
fn finite(s: &str) -> bool {
    s.parse::<f64>().is_ok_and(f64::is_finite)
}
fn add_fields(out: &mut String, row: &[&str], cols: &[usize]) {
    for &c in cols {
        out.push(',');
        out.push_str(row[c]);
    }
}

/// An explicit full replay contract; a stopped or edited timeline cannot
/// be mistaken for an entire episode, even if its prefix has valid hashes.
pub(crate) struct ArticulatedContract<'a> {
    pub input: &'a AssemblySnapshot,
    pub floor: bool,
    pub friction: f64,
    pub profile: SolverProfile,
    pub timeline: &'a PositionTimeline,
}

impl ArticulatedContract<'_> {
    fn validate(
        &self,
        run: &Table,
        imu: &Table,
        enc: &Table,
        sensor_count: usize,
    ) -> Result<Vec<usize>, String> {
        if self.profile.is_legacy()
            || !self.profile.motors()
            || !self.timeline.can_play()
            || self.timeline.last_tick() < 2
            || run.rows.len() != self.timeline.last_tick() as usize + 1
        {
            return Err(
                "Articulated training requires a completed motor timeline from tick zero.".into(),
            );
        }
        self.timeline.validate_for(self.input)?;
        let settings =
            SolverSettings::from_snapshot(self.input, self.floor, self.friction, self.profile)?;
        let settings_sha = format!("{:x}", Sha256::digest(settings.binding_json()?.as_bytes()));
        let timeline_sha = format!(
            "{:x}",
            Sha256::digest(self.timeline.binding_json(self.input)?.as_bytes())
        );
        let cols = [
            "recording_schema",
            "articulated_solver_profile",
            "effective_solver_settings_sha256",
            "simulation_sample_sha256",
        ];
        let rc = run.cols(&cols)?;
        let ic = imu.cols(&cols)?;
        let ec = enc.cols(&cols)?;
        if rc[0] + 2 != rc[3] || rc[2] + 1 != rc[3] || rc[3] + 1 != run.header.len() {
            return Err("Articulated run does not have the expected recording suffix.".into());
        }
        let replay = run.cols(&[
            "replay_settings_sha256",
            "replay_timeline_sha256",
            "timeline_sample_applied",
            "motor_effort_measurement",
        ])?;
        let source = run.col("source_sha256")?;
        let floor = run.col("floor_enabled")?;
        let friction = run.col("friction")?;
        let mode = run.col("collision_model")?;
        let mut body_cols = Vec::new();
        for (i, body) in self.input.bodies.iter().enumerate() {
            body_cols.push((
                run.col(&format!("body_{:02}_uuid", i + 1))?,
                run.col(&format!("body_{:02}_mass_kg", i + 1))?,
                body.id.ok_or("Missing saved body UUID")?.to_string(),
                body.input
                    .mass_kg
                    .map(|v| format!("{v:.12}"))
                    .unwrap_or_default(),
            ));
        }
        let mut action = Vec::new();
        let mut joint_cols = Vec::new();
        for (i, (_, j)) in self.input.joints.iter().enumerate() {
            if j.kind == JointKind::Fixed {
                continue;
            }
            let group = ["target_si", "stiffness_si", "damping_si", "effort_limit_si"]
                .map(|field| run.col(&format!("articulated_joint_{:02}_{field}", i + 1)))
                .into_iter()
                .collect::<Result<Vec<_>, _>>()?;
            action.extend(&group);
            joint_cols.push((i, group));
        }
        // The legacy fields remain present in a run but must never be
        // populated in an articulated replay. Actual motor effort unavailable.
        let forbidden: Vec<_> = run
            .header
            .iter()
            .enumerate()
            .filter_map(|(i, h)| {
                (h.starts_with("position_joint_")
                    || [
                        "drive_joint",
                        "drive_voltage_v",
                        "current_a",
                        "back_emf_v",
                        "torque_nm",
                    ]
                    .contains(h))
                .then_some(i)
            })
            .collect();
        let mut seed = Sha256::new();
        seed.update(b"mechalab-articulated-recording-v2\0");
        seed.update(settings_sha.as_bytes());
        let mut previous = format!("{:x}", seed.finalize());
        for (t, row) in run.rows.iter().enumerate() {
            if row[rc[0]] != "2"
                || row[rc[1]] != self.profile.engine()
                || row[rc[2]] != settings_sha
                || row[replay[0]] != settings_sha
                || row[replay[1]] != timeline_sha
                || row[replay[2]] != "true"
                || row[replay[3]] != "unavailable"
                || row[source] != self.input.saved_sha256.as_deref().unwrap_or("")
                || row[floor] != self.floor.to_string()
                || row[friction] != format!("{:.12}", self.friction)
                || row[mode] != self.input.collision_mode().csv_name()
                || body_cols
                    .iter()
                    .any(|(uuid, mass, expected_id, expected_mass)| {
                        row[*uuid] != expected_id || row[*mass] != expected_mass
                    })
                || forbidden.iter().any(|&i| !row[i].is_empty())
            {
                return Err(format!(
                    "Articulated replay assumptions or action channel mismatch at tick {t}"
                ));
            }
            // Recompute the published rolling digest, not merely compare
            // strings copied into the three exports.
            let mut digest = Sha256::new();
            digest.update(previous.as_bytes());
            digest.update(b"\0");
            digest.update(row[..rc[0]].join(",").as_bytes());
            previous = format!("{:x}", digest.finalize());
            if row[rc[3]] != previous {
                return Err(format!("Articulated run hash mismatch at tick {t}"));
            }
            if rc.iter().zip(&ic).any(|(&a, &b)| row[a] != imu.rows[t][b])
                || (0..sensor_count).any(|j| {
                    rc.iter()
                        .zip(&ec)
                        .any(|(&a, &b)| row[a] != enc.rows[t * sensor_count + j][b])
                })
            {
                return Err(format!(
                    "Sensor stream is from another recorded sample at tick {t}"
                ));
            }
            let commands = self.timeline.sample_at(self.input, t as u32)?;
            for (joint, group) in &joint_cols {
                let expected = commands[*joint].map(|d| {
                    [d.target, d.stiffness, d.damping, d.max_effort].map(|v| format!("{v:.12}"))
                });
                for (field, &index) in group.iter().enumerate() {
                    if row[index] != expected.as_ref().map_or("", |v| v[field].as_str()) {
                        return Err(format!(
                            "Articulated command differs from saved recipe at tick {t}, joint {}",
                            joint + 1
                        ));
                    }
                }
            }
        }
        Ok(action)
    }
}

impl TrainingDataset {
    pub fn build(
        run_csv: &str,
        imu_csv: &str,
        encoder_csv: &str,
        sensor_count: usize,
        nudged: bool,
    ) -> Result<Self, String> {
        Self::build_impl(run_csv, imu_csv, encoder_csv, sensor_count, nudged, None)
    }

    pub(crate) fn build_articulated(
        run_csv: &str,
        imu_csv: &str,
        encoder_csv: &str,
        sensor_count: usize,
        contract: ArticulatedContract<'_>,
    ) -> Result<Self, String> {
        Self::build_impl(
            run_csv,
            imu_csv,
            encoder_csv,
            sensor_count,
            false,
            Some(contract),
        )
    }

    fn build_impl(
        run_csv: &str,
        imu_csv: &str,
        encoder_csv: &str,
        sensor_count: usize,
        nudged: bool,
        articulated: Option<ArticulatedContract<'_>>,
    ) -> Result<Self, String> {
        if nudged {
            return Err(
                "Nudges are not recorded as training actions. Reset/replay without nudging.".into(),
            );
        }
        if !(1..=8).contains(&sensor_count) {
            return Err("Attach one to eight joint encoders.".into());
        }
        let bound = EPISODE_STEPS as usize + 1;
        let run = Table::parse(run_csv, bound)?;
        if articulated.is_none() && run.header.contains(&"articulated_solver_profile") {
            return Err("Articulated runs are not qualified for legacy training exports.".into());
        }
        let imu = Table::parse(imu_csv, bound)?;
        let enc = Table::parse(encoder_csv, bound * sensor_count)?;
        if articulated.is_none()
            && (imu.header.contains(&"articulated_solver_profile")
                || enc.header.contains(&"articulated_solver_profile"))
        {
            return Err(
                "Articulated sensor streams are not qualified for legacy training exports.".into(),
            );
        }
        let n = run.rows.len();
        if n < 3 || imu.rows.len() != n || enc.rows.len() != n * sensor_count {
            return Err("Replay from tick zero with both sensor types attached, then run at least two ticks.".into());
        }
        let rc = run.cols(&COMMON)?;
        let ic = imu.cols(&COMMON)?;
        let ec = enc.cols(&COMMON)?;
        let tick_and_time = |t: &Table| t.cols(&["tick", "time_s"]);
        let rt = tick_and_time(&run)?;
        let it = tick_and_time(&imu)?;
        let et = tick_and_time(&enc)?;
        let iv = imu.cols(&IMU_VALUES)?;
        let ev = enc.cols(&["count", "position"])?;
        let ej = enc.col("joint_index")?;
        let mass = run
            .header
            .iter()
            .enumerate()
            .filter_map(|(i, h)| (h.starts_with("body_") && h.ends_with("_mass_kg")).then_some(i))
            .collect::<Vec<_>>();
        let imeta = imu.cols(&[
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
        ])?;
        let imu_body = imu.rows[0][imeta[0]]
            .parse::<usize>()
            .map_err(|_| "Invalid IMU body index")?;
        if imu_body == 0 || imu_body > mass.len() {
            return Err("IMU body is outside the assembly".into());
        }
        let imu_uuid = run.col(&format!("body_{imu_body:02}_uuid"))?;
        let imu_mass = run.col(&format!("body_{imu_body:02}_mass_kg"))?;
        let enc_mass = enc.col("body_masses_kg_semicolon")?;
        let mass_context = mass
            .iter()
            .map(|&i| run.rows[0][i])
            .collect::<Vec<_>>()
            .join(";");
        let emeta = enc.cols(&[
            "joint_index",
            "body_a_uuid",
            "body_b_uuid",
            "encoder_mode",
            "counts_per_turn",
            "metres_per_count",
            "position_unit",
        ])?;
        let action = if let Some(contract) = &articulated {
            contract.validate(&run, &imu, &enc, sensor_count)?
        } else {
            let mut action = run.cols(&["drive_joint", "drive_voltage_v"])?;
            action.extend(run.header.iter().enumerate().filter_map(|(i, h)| {
                (h.starts_with("position_joint_") && !h.contains("last_impulse")).then_some(i)
            }));
            action
        };
        let joint_ids = enc.rows[..sensor_count]
            .iter()
            .map(|row| {
                row[ej]
                    .parse::<usize>()
                    .map_err(|_| "Invalid encoder joint index")
            })
            .collect::<Result<Vec<_>, _>>()?;
        if joint_ids.iter().any(|&j| j == 0) || joint_ids.windows(2).any(|w| w[0] >= w[1]) {
            return Err("Encoder joints must be distinct and ordered".into());
        }
        for (i, id) in joint_ids.iter().enumerate() {
            let row = &enc.rows[i];
            let valid = match row[emeta[3]] {
                "rotary" => {
                    run.col(&format!("joint_{id:02}_rad")).is_ok()
                        && row[emeta[4]]
                            .parse::<u32>()
                            .is_ok_and(|n| (2..=1_048_576).contains(&n))
                        && row[emeta[5]].is_empty()
                        && row[emeta[6]] == "rad"
                }
                "linear" => {
                    run.col(&format!("joint_{id:02}_m")).is_ok()
                        && row[emeta[4]].is_empty()
                        && row[emeta[5]]
                            .parse::<f64>()
                            .is_ok_and(|r| (0.000001..=0.1).contains(&r))
                        && row[emeta[6]] == "m"
                }
                _ => false,
            };
            if !valid {
                return Err("Invalid encoder resolution or joint type".into());
            }
            if let Some(contract) = &articulated {
                let (_, joint) = contract
                    .input
                    .joints
                    .get(*id - 1)
                    .ok_or("Encoder joint missing from replay CAD")?;
                for (index, endpoint) in joint.endpoints.iter().enumerate() {
                    let uuid = contract.input.bodies[*endpoint]
                        .id
                        .ok_or("Encoder body lacks UUID")?;
                    if row[emeta[index + 1]] != uuid.to_string() {
                        return Err("Encoder endpoint UUID does not match replay CAD".into());
                    }
                }
            }
        }
        for t in 0..n {
            let rr = &run.rows[t];
            let ir = &imu.rows[t];
            if rr[rt[0]].parse::<usize>().ok() != Some(t)
                || rr[rt[0]] != ir[it[0]]
                || rr[rt[1]] != ir[it[1]]
                || rr[rt[1]] != format!("{:.12}", t as f64 * STEP_S)
            {
                return Err("Missing or misaligned run/IMU tick".into());
            }
            if rc.iter().zip(&ic).any(|(&a, &b)| rr[a] != ir[b])
                || rc.iter().chain(&mass).any(|&a| rr[a] != run.rows[0][a])
                || imeta.iter().any(|&i| ir[i] != imu.rows[0][i])
                || ir[imeta[1]] != rr[imu_uuid]
                || ir[imeta[2]] != rr[imu_mass]
            {
                return Err("Run assumptions or IMU mounting changed".into());
            }
            if t > 0 && iv.iter().any(|&i| !finite(ir[i])) {
                return Err("Incomplete IMU observation; replay from reset.".into());
            }
            if action.iter().any(|&i| !rr[i].is_empty() && !finite(rr[i])) {
                return Err("Nonfinite simulation command".into());
            }
            for j in 0..sensor_count {
                let er = &enc.rows[t * sensor_count + j];
                if rr[rt[0]] != er[et[0]]
                    || rr[rt[1]] != er[et[1]]
                    || rc.iter().zip(&ec).any(|(&a, &b)| rr[a] != er[b])
                    || emeta.iter().any(|&i| er[i] != enc.rows[j][i])
                    || er[enc_mass] != mass_context
                    || er[ev[0]].parse::<i64>().is_err()
                    || !finite(er[ev[1]])
                {
                    return Err("Missing, invalid or changed encoder observation".into());
                }
                if articulated.is_some() {
                    let id = joint_ids[j];
                    let count = er[ev[0]].parse::<i64>().unwrap();
                    let position = er[ev[1]].parse::<f64>().unwrap();
                    let (resolution, actual, error) = if er[emeta[3]] == "rotary" {
                        let turns = er[emeta[4]].parse::<i64>().unwrap();
                        let step = std::f64::consts::TAU / turns as f64;
                        let actual = rr[run.col(&format!("joint_{id:02}_rad"))?]
                            .parse::<f64>()
                            .map_err(|_| "Invalid recorded joint coordinate")?;
                        if !(0..turns).contains(&count) {
                            return Err("Rotary encoder count outside turn".into());
                        }
                        let error = (position - actual + std::f64::consts::PI)
                            .rem_euclid(std::f64::consts::TAU)
                            - std::f64::consts::PI;
                        (step, actual, error.abs())
                    } else {
                        let step = er[emeta[5]].parse::<f64>().unwrap();
                        let actual = rr[run.col(&format!("joint_{id:02}_m"))?]
                            .parse::<f64>()
                            .map_err(|_| "Invalid recorded joint coordinate")?;
                        (step, actual, (position - actual).abs())
                    };
                    if !actual.is_finite()
                        || (position - count as f64 * resolution).abs() > 1e-9
                        || error > resolution / 2. + 1e-9
                    {
                        return Err(format!(
                            "Encoder count/position disagrees with recorded motion at tick {t}"
                        ));
                    }
                }
            }
        }
        if articulated.is_some()
            && (iv[..3].iter().any(|&i| !imu.rows[0][i].is_empty())
                || iv[3..].iter().any(|&i| !finite(imu.rows[0][i])))
        {
            return Err(
                "Initial articulated acceleration must be unknown, not a fabricated zero.".into(),
            );
        }

        let mut csv = String::from("schema_version,tick,time_s,next_tick,next_time_s");
        for &i in rc.iter().chain(&mass) {
            let _ = write!(csv, ",meta_{}", run.header[i]);
        }
        let provenance = if articulated.is_some() {
            csv.push_str(",meta_articulated_solver_profile,meta_effective_solver_settings_sha256,meta_replay_timeline_sha256,meta_observation_sample_sha256,meta_next_sample_sha256");
            Some(run.cols(&[
                "articulated_solver_profile",
                "effective_solver_settings_sha256",
                "replay_timeline_sha256",
                "simulation_sample_sha256",
            ])?)
        } else {
            None
        };
        let action_units = articulated.as_ref().map(|contract| {
            contract
                .input
                .joints
                .iter()
                .enumerate()
                .filter_map(|(i, (_, joint))| {
                    let unit = match joint.kind {
                        JointKind::Fixed => return None,
                        JointKind::Revolute { .. } => "rad",
                        JointKind::Prismatic { .. } => "m",
                    };
                    let _ = write!(csv, ",meta_action_joint_{:02}_position_unit", i + 1);
                    Some(unit)
                })
                .collect::<Vec<_>>()
        });
        for &i in &imeta {
            let _ = write!(csv, ",meta_imu_{}", imu.header[i]);
        }
        for id in &joint_ids {
            for &i in &emeta {
                let _ = write!(csv, ",meta_encoder_{id:02}_{}", enc.header[i]);
            }
        }
        for prefix in ["obs", "next_obs"] {
            for name in IMU_VALUES {
                let _ = write!(csv, ",{prefix}_imu_{name}");
            }
            for id in &joint_ids {
                let _ = write!(
                    csv,
                    ",{prefix}_encoder_{id:02}_count,{prefix}_encoder_{id:02}_position"
                );
            }
        }
        for &i in &action {
            let _ = write!(csv, ",action_{}", run.header[i]);
        }
        csv.push('\n');
        // The initial IMU specific force is unknown. Drop tick 0, rather than
        // inventing a zero reading. The action at tick t+1 was applied during
        // the interval from the post-step state t to the post-step state t+1.
        for t in 1..n - 1 {
            let rr = &run.rows[t];
            let nr = &run.rows[t + 1];
            let _ = write!(
                csv,
                "{},{},{},{},{}",
                if articulated.is_some() { 2 } else { 1 },
                rr[rt[0]],
                rr[rt[1]],
                nr[rt[0]],
                nr[rt[1]]
            );
            add_fields(&mut csv, rr, &rc);
            add_fields(&mut csv, rr, &mass);
            if let Some(p) = &provenance {
                add_fields(&mut csv, rr, p);
                add_fields(&mut csv, nr, &p[3..]);
            }
            if let Some(units) = &action_units {
                for unit in units {
                    let _ = write!(csv, ",{unit}");
                }
            }
            add_fields(&mut csv, &imu.rows[t], &imeta);
            for j in 0..sensor_count {
                add_fields(&mut csv, &enc.rows[t * sensor_count + j], &emeta);
            }
            for k in [t, t + 1] {
                add_fields(&mut csv, &imu.rows[k], &iv);
                for j in 0..sensor_count {
                    add_fields(&mut csv, &enc.rows[k * sensor_count + j], &ev);
                }
            }
            add_fields(&mut csv, nr, &action);
            csv.push('\n');
        }
        Ok(Self {
            transitions: n - 2,
            csv,
        })
    }
    pub fn save_new(&self, path: &Path) -> std::io::Result<()> {
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(self.csv.as_bytes())
    }
    pub fn csv(&self) -> &str {
        &self.csv
    }
}
