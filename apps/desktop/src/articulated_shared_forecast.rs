//! Frozen shared-context inference. Only four explicitly fitted settings
//! bindings are eligible; an experimental transfer model is never loaded.
use super::*;
use mecha_application::native_assembly::{CollisionMode, SolverProfile};

const FORMAT: &str = "mechalab_articulated_shared_forecast_v1";
const GUARD: &str = "exact trained settings membership; train envelope +/- 5 percent plus 1e-8; previous delta fallback";
const IDS: [&str; 4] = ["nominal", "heavy", "smooth", "heavy_smooth"];

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SharedRecord {
    format: String,
    source_sha256: String,
    engine: String,
    joint_index: usize,
    coordinate_unit: String,
    sample_rate_hz: u32,
    horizon_ticks: usize,
    mass_body_uuid: uuid::Uuid,
    ridge: f64,
    guard: String,
    features: Vec<String>,
    model: ArticulatedCoefficients,
    contexts: Vec<ContextRecord>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ContextRecord {
    id: String,
    settings_sha256: String,
    settings_binding: String,
    sensor_contract: Vec<(String, String)>,
}

struct Context {
    id: String,
    sha: String,
    settings: SolverSettings,
    bodies: Vec<(uuid::Uuid, Option<f64>)>,
    mass: f64,
    friction: f64,
    sensors: Vec<(String, String)>,
}

/// Values taken only from the strictly validated frozen model roster, not
/// editable UI drafts. The original full-precision sensor setup is separate.
#[derive(Clone)]
pub(crate) struct SharedReplayContext {
    pub id: String,
    pub sha: String,
    pub settings: SolverSettings,
    pub mass: f64,
    pub friction: f64,
    sensors: Vec<(String, String)>,
}
impl SharedReplayContext {
    pub(crate) fn label(&self) -> String {
        format!(
            "{} • {:.3} kg • friction {:.3}",
            self.id, self.mass, self.friction
        )
    }
    pub(crate) fn apply_to(&self, input: &AssemblySnapshot) -> Result<AssemblySnapshot, String> {
        let revised = self.settings.apply_to(input)?;
        let normalized = SolverSettings::from_snapshot(
            &revised,
            self.settings.assumptions().floor,
            self.settings.assumptions().friction,
            self.settings.profile(),
        )?;
        if hash(normalized.binding_json()?.as_bytes()) != self.sha {
            return Err("The saved CAD cannot reproduce the selected model context".into());
        }
        Ok(revised)
    }
    /// Check exactly the tick-zero metadata that V2 datasets expose. Never
    /// reconstruct the original sensor quaternion from rounded model fields.
    pub(crate) fn validate_sensor_recorders(&self, imu: &str, enc: &str) -> Result<(), String> {
        let mut actual = Vec::new();
        fn append(
            csv: &str,
            prefix: &str,
            fields: &[&str],
            output: &mut Vec<(String, String)>,
            encoder: bool,
        ) -> Result<(), String> {
            let mut lines = csv.lines();
            let h = lines
                .next()
                .ok_or("Missing sensor header")?
                .split(',')
                .collect::<Vec<_>>();
            let col = |name: &str| {
                h.iter()
                    .position(|x| *x == name)
                    .ok_or_else(|| format!("Missing sensor column {name}"))
            };
            let columns = fields
                .iter()
                .map(|f| col(f))
                .collect::<Result<Vec<_>, _>>()?;
            let tick = col("tick")?;
            let mut n = 0;
            for line in lines {
                let r = line.split(',').collect::<Vec<_>>();
                if r.len() != h.len() || r[tick] != "0" {
                    return Err("Expected tick-zero sensor metadata".into());
                }
                let tag = if encoder {
                    let i = r[columns[0]]
                        .parse::<usize>()
                        .map_err(|_| "Invalid encoder index")?;
                    format!("{prefix}{i:02}_")
                } else {
                    prefix.to_owned()
                };
                for (field, &i) in fields.iter().zip(&columns) {
                    output.push((format!("{tag}{field}"), r[i].into()));
                }
                n += 1;
            }
            if n == 0 || (!encoder && n != 1) {
                return Err("Missing initial sensor rows".into());
            }
            Ok(())
        }
        append(
            imu,
            "meta_imu_",
            &[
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
            ],
            &mut actual,
            false,
        )?;
        append(
            enc,
            "meta_encoder_",
            &[
                "joint_index",
                "body_a_uuid",
                "body_b_uuid",
                "encoder_mode",
                "counts_per_turn",
                "metres_per_count",
                "position_unit",
            ],
            &mut actual,
            true,
        )?;
        if actual != self.sensors {
            return Err("Sensor setup does not match the selected trained model context".into());
        }
        Ok(())
    }
}

pub(crate) struct SavedSharedForecast {
    source: String,
    engine: String,
    pub(super) coordinate: Coordinate,
    pub(super) joint: usize,
    pub(super) model: Model,
    contexts: Vec<Context>,
}

impl SavedSharedForecast {
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        Self::parse(&read_bounded(path, 512 * 1024)?)
    }

    pub(super) fn parse(bytes: &[u8]) -> Result<Self, String> {
        let r: SharedRecord = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
        let coordinate = match r.coordinate_unit.as_str() {
            "m" => Coordinate::Linear,
            "rad" => Coordinate::Rotary,
            _ => return Err("Unknown shared forecast unit".into()),
        };
        let mut features = coordinate.features().to_vec();
        features.extend(["effective_body_mass_kg", "effective_floor_friction"]);
        if r.format != FORMAT
            || r.engine != SolverProfile::ArticulatedFloorMotors.engine()
            || !valid_hash(&r.source_sha256)
            || r.sample_rate_hz != 240
            || r.horizon_ticks != 1
            || !(1..=mecha_simulation::assembly_3d::MAX_JOINTS).contains(&r.joint_index)
            || r.ridge != RIDGE
            || r.guard != GUARD
            || r.features.iter().map(String::as_str).collect::<Vec<_>>() != features
            || r.contexts.len() != 4
        {
            return Err("Invalid shared forecast contract".into());
        }
        let model = checked_coefficients(&r.model, coordinate, N + 2)?;
        let mut contexts = Vec::new();
        let mut seen = BTreeSet::new();
        let mut common_mount = None;
        for (entry, id) in r.contexts.into_iter().zip(IDS) {
            let settings = SolverSettings::from_json(entry.settings_binding.as_bytes())?;
            let binding = settings.binding_json()?;
            if entry.id != id
                || settings.profile() != SolverProfile::ArticulatedFloorMotors
                || binding != entry.settings_binding
                || hash(binding.as_bytes()) != entry.settings_sha256
                || !seen.insert(entry.settings_sha256.clone())
            {
                return Err("Invalid or duplicate shared context binding".into());
            }
            // The canonical typed parser above authenticates field shape and
            // units; inspect its normalized body order and exact source.
            let v: serde_json::Value = serde_json::from_str(&binding).map_err(|e| e.to_string())?;
            let a = &v["assumptions"];
            if a["source_sha256"].as_str() != Some(&r.source_sha256) {
                return Err("Shared context belongs to another CAD revision".into());
            }
            let bodies = a["bodies"]
                .as_array()
                .ok_or("Missing saved body masses")?
                .iter()
                .map(|b| {
                    Ok((
                        uuid::Uuid::parse_str(b["body_id"].as_str().ok_or("Missing body UUID")?)
                            .map_err(|e| e.to_string())?,
                        b["mass_kg"].as_f64(),
                    ))
                })
                .collect::<Result<Vec<_>, String>>()?;
            let mass = bodies
                .iter()
                .find(|(id, _)| *id == r.mass_body_uuid)
                .and_then(|(_, m)| *m)
                .ok_or("Shared mass body is missing or fixed")?;
            let friction = settings.assumptions().friction;
            let mut keys = BTreeSet::new();
            if entry.sensor_contract.is_empty()
                || entry.sensor_contract.len() > 128
                || entry.sensor_contract.iter().any(|(k, v)| {
                    !(k.starts_with("meta_encoder_") || k.starts_with("meta_imu_"))
                        || k.len() > 128
                        || v.len() > 128
                        || !keys.insert(k)
                })
            {
                return Err("Invalid shared sensor contract".into());
            }
            let get = |key: &str| {
                entry
                    .sensor_contract
                    .iter()
                    .find(|(k, _)| k == key)
                    .map(|(_, v)| v.as_str())
            };
            let tag = format!("{:02}", r.joint_index);
            if get(&format!("meta_encoder_{tag}_position_unit")) != Some(coordinate.unit())
                || get(&format!("meta_encoder_{tag}_encoder_mode")) != Some(coordinate.mode())
            {
                return Err("Shared forecast lacks target encoder".into());
            }
            let imu_index = get("meta_imu_body_index")
                .and_then(|v| v.parse::<usize>().ok())
                .and_then(|i| i.checked_sub(1))
                .ok_or("Missing IMU body index")?;
            let (imu_id, imu_mass) = bodies.get(imu_index).ok_or("Invalid IMU body index")?;
            if get("meta_imu_body_uuid") != Some(imu_id.to_string().as_str())
                || get("meta_imu_body_mass_kg")
                    != Some(
                        imu_mass
                            .map(|m| format!("{m:.12}"))
                            .unwrap_or_default()
                            .as_str(),
                    )
            {
                return Err("IMU metadata disagrees with saved body settings".into());
            }
            shared::compare_sensor_mount(
                &mut common_mount,
                &entry.sensor_contract,
                r.mass_body_uuid,
                mass,
            )?;
            contexts.push(Context {
                id: entry.id,
                sha: entry.settings_sha256,
                settings,
                bodies,
                mass,
                friction,
                sensors: entry.sensor_contract,
            });
        }
        let [nominal, heavy, smooth, corner] = contexts.as_slice() else {
            unreachable!()
        };
        if !(heavy.mass > nominal.mass && smooth.friction < nominal.friction)
            || heavy.friction != nominal.friction
            || smooth.mass != nominal.mass
            || corner.mass != heavy.mass
            || corner.friction != smooth.friction
            || (heavy.mass / nominal.mass) > 2.000000000001
            || contexts.iter().any(|c| {
                c.bodies.len() != nominal.bodies.len()
                    || c.bodies.iter().zip(&nominal.bodies).any(
                        |((id, m), (base_id, base_mass))| {
                            id != base_id || (*id != r.mass_body_uuid && m != base_mass)
                        },
                    )
            })
        {
            return Err("Shared forecast must use one exact four-cell mass/friction grid".into());
        }
        // Physical features must lie inside the fitted model's own ranges;
        // membership, rather than marginal bounds, decides eligible contexts.
        if contexts.iter().any(|c| {
            [c.mass, c.friction]
                .iter()
                .enumerate()
                .any(|(j, v)| *v < model.feature_min[N + j] || *v > model.feature_max[N + j])
        }) {
            return Err("Shared context values disagree with fitted feature bounds".into());
        }
        Ok(Self {
            source: r.source_sha256,
            engine: r.engine,
            coordinate,
            joint: r.joint_index,
            model,
            contexts,
        })
    }

    pub(crate) fn replay_context(&self, index: usize) -> Option<SharedReplayContext> {
        self.contexts.get(index).map(|c| SharedReplayContext {
            id: c.id.clone(),
            sha: c.sha.clone(),
            settings: c.settings.clone(),
            mass: c.mass,
            friction: c.friction,
            sensors: c.sensors.clone(),
        })
    }

    pub(crate) fn source(&self) -> &str {
        &self.source
    }
    pub(crate) fn engine(&self) -> &str {
        &self.engine
    }
    pub(crate) fn describe(&self) -> String {
        format!(
            "Shared articulated joint {} • 4.2 ms • {} • 4 exact trained settings",
            self.joint,
            self.coordinate.unit()
        )
    }
    pub(crate) fn context_description(&self, csv: &str) -> Result<String, String> {
        let c = self.context(csv)?;
        Ok(format!(
            "Matched {}: {:.3} kg, floor friction {:.3}",
            c.id, c.mass, c.friction
        ))
    }

    fn context(&self, csv: &str) -> Result<&Context, String> {
        let mut lines = csv.lines();
        let header = lines
            .next()
            .ok_or("Missing shared trace header")?
            .split(',')
            .collect::<Vec<_>>();
        if header.len() > 1024
            || header
                .iter()
                .enumerate()
                .any(|(i, h)| h.is_empty() || header[..i].contains(h))
        {
            return Err("Invalid shared trace columns".into());
        }
        let col = |n: &str| {
            header
                .iter()
                .position(|h| *h == n)
                .ok_or_else(|| format!("Missing shared trace column {n}"))
        };
        let sha = col("meta_effective_solver_settings_sha256")?;
        let first = lines
            .clone()
            .next()
            .ok_or("Missing shared trace row")?
            .split(',')
            .collect::<Vec<_>>();
        let context=self.contexts.iter().find(|c|first.get(sha)==Some(&c.sha.as_str()))
            .ok_or("Physical settings not among the four trained contexts. Use an exact-setting model or rerun the shared study.")?;
        let floor = col("meta_floor_enabled")?;
        let friction = col("meta_friction")?;
        let collision = col("meta_collision_model")?;
        let mass_cols = context
            .bodies
            .iter()
            .enumerate()
            .map(|(i, (_, m))| {
                Ok((
                    col(&format!("meta_body_{:02}_mass_kg", i + 1))?,
                    m.map(|v| format!("{v:.12}")).unwrap_or_default(),
                ))
            })
            .collect::<Result<Vec<_>, String>>()?;
        if header
            .iter()
            .filter(|h| h.starts_with("meta_body_") && h.ends_with("_mass_kg"))
            .count()
            != mass_cols.len()
        {
            return Err("Shared trace has different body mass channels".into());
        }
        let expected_friction = format!("{:.12}", context.friction);
        for (i, line) in lines.enumerate() {
            let row = line.split(',').collect::<Vec<_>>();
            if i >= MAX_ROWS
                || row.len() != header.len()
                || row[sha] != context.sha
                || row[floor] != "true"
                || row[friction] != expected_friction
                || row[collision] != CollisionMode::Boxes.csv_name()
                || mass_cols.iter().any(|(i, v)| row[*i] != v)
            {
                return Err(
                    "Shared trace physical metadata disagrees with selected settings".into(),
                );
            }
        }
        Ok(context)
    }

    pub(super) fn samples(&self, csv: &str, labeled: Option<usize>) -> Result<Vec<Sample>, String> {
        let c = self.context(csv)?;
        let mut sensors = Some(c.sensors.clone());
        let mut samples = read_v2_samples(
            csv,
            self.source(),
            self.engine(),
            &c.sha,
            SavedArticulatedForecast::timeline(csv)?,
            self.joint,
            self.coordinate,
            labeled,
            &mut sensors,
        )?;
        for s in &mut samples {
            s.companion[..2].copy_from_slice(&[c.mass, c.friction]);
        }
        Ok(samples)
    }

    fn compute(&self, csv: &str) -> Result<Vec<(Sample, f64, f64, bool)>, String> {
        self.samples(csv, None)?
            .into_iter()
            .map(|s| {
                let raw = self.model.predict(&s);
                if !raw.is_finite() {
                    return Err("Nonfinite shared prediction".into());
                }
                let (guarded, fallback) = self.model.guarded(&s, raw);
                Ok((s, raw, guarded, fallback))
            })
            .collect()
    }

    pub(crate) fn review(&self, labeled: &str) -> Result<ForecastReview, String> {
        let (origins, n) = articulated_origin_csv(labeled)?;
        let points = self.compute(&origins)?;
        let labels = self.samples(labeled, Some(n))?;
        join_articulated_review(points, labels, self.coordinate, self.joint)
    }
}

/// Explicitly export the all-four-cell trained model, not the excluded-cell
/// experimental model or the ablation. Works with existing study reports.
pub fn export_shared_forecast(study: &Path, output: &Path) -> Result<(), String> {
    if output.exists() {
        return Err("Choose a new model file".into());
    }
    let v: serde_json::Value = serde_json::from_slice(&read_bounded(study, 8 * 1024 * 1024)?)
        .map_err(|e| e.to_string())?;
    save_output(output, &shared_model_bytes(&v)?)
}

pub(super) fn shared_model_bytes(v: &serde_json::Value) -> Result<Vec<u8>, String> {
    if v["format"] != "mechalab_articulated_shared_study_v1"
        || v["known_training_contexts"] != json!(IDS)
    {
        return Err("Expected a four-context shared study report".into());
    }
    shared_record_bytes(v, &v["contexts"], &v["known_context_model"])
}

pub(super) fn shared_record_bytes(v: &serde_json::Value, cells: &serde_json::Value, fit: &serde_json::Value) -> Result<Vec<u8>, String> {
    let cells = cells.as_array().ok_or("Missing study contexts")?;
    if cells.len() != 4 {
        return Err("Expected exactly four study cells".into());
    }
    let contexts = cells
        .iter()
        .map(|c| {
            let settings = SolverSettings::from_json(
                &serde_json::to_vec(&c["effective_settings"]).map_err(|e| e.to_string())?,
            )?;
            Ok(json!({"id":c["id"],"settings_sha256":c["settings_sha256"],
            "settings_binding":settings.binding_json()?,"sensor_contract":c["sensor_contract"]}))
        })
        .collect::<Result<Vec<_>, String>>()?;
    let record = json!({"format":FORMAT,"source_sha256":v["source_sha256"],"engine":v["engine"],"joint_index":v["joint_index"],
        "coordinate_unit":v["position_unit"],"horizon_ticks":v["horizon_ticks"],"sample_rate_hz":v["sample_rate_hz"],
        "mass_body_uuid":v["mass_body_uuid"],"ridge":v["ridge"],"guard":GUARD,
        "features":fit["features"],"model":fit["model"],"contexts":contexts});
    let bytes = serde_json::to_vec_pretty(&record).map_err(|e| e.to_string())?;
    SavedSharedForecast::parse(&bytes)?;
    Ok(bytes)
}

pub fn predict_shared_forecast(model: &Path, input: &Path, output: &Path) -> Result<usize, String> {
    let model = SavedSharedForecast::load(model)?;
    let bytes = read_bounded(input, 64 * 1024 * 1024)?;
    let points = model.compute(std::str::from_utf8(&bytes).map_err(|_| "Trace is not UTF-8")?)?;
    let mut csv = String::from(
        "origin_tick,endpoint_tick,position_unit,origin_position,raw_delta,guarded_delta,guarded_endpoint,fallback_reason\n",
    );
    for (i, (s, raw, guarded, fallback)) in points.iter().enumerate() {
        csv.push_str(&frozen::prediction_row(
            i + 2,
            1,
            model.coordinate,
            s,
            *raw,
            *guarded,
            *fallback,
        ));
    }
    save_output(output, csv.as_bytes())?;
    Ok(points.len())
}
