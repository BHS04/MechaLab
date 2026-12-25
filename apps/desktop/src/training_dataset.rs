//! Export tick-aligned observation/action/next-observation transitions.
//! Only generated in-process CSVs are accepted; no file import or network I/O.
use mecha_simulation::native_3d::{EPISODE_STEPS, STEP_S};
use std::{fmt::Write as _, io::Write as _, path::Path};

struct Table<'a> {
    header: Vec<&'a str>,
    rows: Vec<Vec<&'a str>>,
}
impl<'a> Table<'a> {
    fn parse(csv: &'a str, max_rows: usize) -> Result<Self, String> {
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
    fn col(&self, name: &str) -> Result<usize, String> {
        self.header
            .iter()
            .position(|h| *h == name)
            .ok_or_else(|| format!("Missing trace column {name}"))
    }
    fn cols(&self, names: &[&str]) -> Result<Vec<usize>, String> {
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

impl TrainingDataset {
    pub fn build(
        run_csv: &str,
        imu_csv: &str,
        encoder_csv: &str,
        sensor_count: usize,
        nudged: bool,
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
        if run.header.contains(&"articulated_solver_profile") { return Err("Articulated runs are not qualified for legacy training exports.".into()); }
        let imu = Table::parse(imu_csv, bound)?;
        let enc = Table::parse(encoder_csv, bound * sensor_count)?;
        if imu.header.contains(&"articulated_solver_profile") || enc.header.contains(&"articulated_solver_profile") {
            return Err("Articulated sensor streams are not qualified for legacy training exports.".into());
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
        let mut action = run.cols(&["drive_joint", "drive_voltage_v"])?;
        action.extend(run.header.iter().enumerate().filter_map(|(i, h)| {
            (h.starts_with("position_joint_") && !h.contains("last_impulse")).then_some(i)
        }));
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
            }
        }

        let mut csv = String::from("schema_version,tick,time_s,next_tick,next_time_s");
        for &i in rc.iter().chain(&mass) {
            let _ = write!(csv, ",meta_{}", run.header[i]);
        }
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
                "1,{},{},{},{}",
                rr[rt[0]], rr[rt[1]], nr[rt[0]], nr[rt[1]]
            );
            add_fields(&mut csv, rr, &rc);
            add_fields(&mut csv, rr, &mass);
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
