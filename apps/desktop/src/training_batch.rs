//! Sequential, homogeneous training batches. No automatic cross-CAD pooling.
use crate::{
    assembly_physics_workbench::simulate_training_episode, episode_sensors::EpisodeSensors,
};
use mecha_application::{
    native_assembly::{AssemblySettings, AssemblySnapshot, read_saved},
    position_timeline::PositionTimeline,
};
use mecha_simulation::assembly_3d::JointKind;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Read, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
};

const MAX_PLAN_BYTES: u64 = 64 * 1024;
const MAX_EPISODES: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Split {
    Train,
    Validation,
    Test,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Case {
    pub id: String,
    pub family: String,
    pub split: Split,
    pub settings: PathBuf,
    pub timeline: PathBuf,
    #[serde(default = "normal_tempo", skip_serializing_if = "is_normal_tempo")]
    pub tempo_percent: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_variant: Option<MassVariant>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct MassVariant {
    pub body_id: uuid::Uuid,
    pub percent: u32,
}
fn normal_tempo() -> u32 {
    100
}
fn is_normal_tempo(value: &u32) -> bool {
    *value == 100
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Plan {
    pub version: u32,
    pub project: PathBuf,
    pub sensors: PathBuf,
    pub episodes: Vec<Case>,
}
fn digest(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn identity<T: Serialize>(value: &T) -> Result<String, String> {
    Ok(digest(
        &serde_json::to_vec(value).map_err(|e| e.to_string())?,
    ))
}
pub(crate) fn identifier(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 64
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}
fn relative(base: &Path, p: &Path) -> PathBuf {
    if p.is_absolute() {
        p.to_owned()
    } else {
        base.join(p)
    }
}

impl Plan {
    fn load(path: &Path) -> Result<Self, String> {
        let mut data = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(MAX_PLAN_BYTES + 1)
            .read_to_end(&mut data)
            .map_err(|e| e.to_string())?;
        if data.len() as u64 > MAX_PLAN_BYTES {
            return Err("Batch plan exceeds 64 KiB.".into());
        }
        let plan: Self = serde_json::from_slice(&data)
            .map_err(|e| format!("Invalid homogeneous batch plan: {e}"))?;
        plan.validate()?;
        Ok(plan)
    }
    pub(crate) fn load_absolute(path: &Path) -> Result<Self, String> {
        let mut plan = Self::load(path)?;
        let base = path.parent().unwrap_or_else(|| Path::new("."));
        plan.project = relative(base, &plan.project);
        plan.sensors = relative(base, &plan.sensors);
        for c in &mut plan.episodes {
            c.settings = relative(base, &c.settings);
            c.timeline = relative(base, &c.timeline);
        }
        Ok(plan)
    }
    pub(crate) fn save_new(&self, path: &Path) -> Result<(), String> {
        self.validate()?;
        let value = serde_json::to_value(self).map_err(|e| e.to_string())?;
        if serde_json::to_vec_pretty(&value)
            .map_err(|e| e.to_string())?
            .len() as u64
            > MAX_PLAN_BYTES
        {
            return Err("Batch plan exceeds 64 KiB.".into());
        }
        write_json(path, &value)
    }
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1 || !(1..=MAX_EPISODES).contains(&self.episodes.len()) {
            return Err("Batch version 1 supports one to 32 cases.".into());
        }
        if self.project.as_os_str().is_empty() || self.sensors.as_os_str().is_empty() {
            return Err("Select a saved CAD project and sensor setup.".into());
        }
        let mut ids = BTreeSet::new();
        let mut families = BTreeMap::new();
        for c in &self.episodes {
            if c.mass_variant
                .is_some_and(|v| !(50..=200).contains(&v.percent) || v.body_id.is_nil())
            {
                return Err(format!(
                    "Case {} needs a moving body UUID and mass scale 50–200 percent.",
                    c.id
                ));
            }
            if !(50..=200).contains(&c.tempo_percent) {
                return Err(format!("Case {} needs tempo 50–200 percent.", c.id));
            }
            if c.settings.as_os_str().is_empty() || c.timeline.as_os_str().is_empty() {
                return Err(format!("Case {} needs saved settings and timeline.", c.id));
            }
            if !identifier(&c.id) || !identifier(&c.family) || !ids.insert(c.id.as_str()) {
                return Err(
                    "Use distinct case IDs and valid family labels (1–64 letters, digits, _ or -)."
                        .into(),
                );
            }
            if families
                .insert(c.family.as_str(), c.split)
                .is_some_and(|previous| previous != c.split)
            {
                return Err(format!("Family {} crosses dataset splits.", c.family));
            }
        }
        Ok(())
    }
}
#[derive(Clone)]
struct Seen {
    split: Split,
    id: String,
    file: String,
    dataset_sha256: String,
}
fn check_seen<'a>(
    seen: &'a BTreeMap<String, Seen>,
    key: &str,
    split: Split,
) -> Result<Option<&'a Seen>, String> {
    match seen.get(key) {
        Some(s) if s.split != split => Err(format!(
            "Replay or identical dataset {} crosses dataset splits.",
            s.id
        )),
        other => Ok(other),
    }
}

fn joint_contract(input: &AssemblySnapshot) -> Value {
    let joints=input.joints.iter().enumerate().map(|(i,(name,j))|{
        let (kind,unit,limits)=match j.kind{
            JointKind::Fixed=>("fixed","none",None),
            JointKind::Revolute{radians}=>("revolute","rad",radians),
            JointKind::Prismatic{metres}=>("prismatic","m",metres),
        };
        json!({"joint_index":i+1,"name":name,"kind":kind,"coordinate_unit":unit,"limits":limits,
             "endpoints":j.endpoints.map(|idx|json!({"body_index":idx+1,"body_uuid":input.bodies[idx].id,"name":input.bodies[idx].name})),
             "frames":j.frames.map(|frame|json!({"position_m":frame.position_m,"rotation_xyzw":frame.rotation_xyzw})),
             "axis":"authored_joint_local_positive_z"})
    }).collect::<Vec<_>>();
    json!(joints)
}
fn write_json(path: &Path, value: &Value) -> Result<(), String> {
    let bytes = serde_json::to_vec_pretty(value).map_err(|e| e.to_string())?;
    let mut file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|e| e.to_string())?;
    file.write_all(&bytes)
        .and_then(|_| file.sync_all())
        .map_err(|e| e.to_string())
}

#[derive(Default)]
pub(crate) struct BatchControl {
    cancel: AtomicBool,
    stage: AtomicUsize,
    done: AtomicUsize,
    total: AtomicUsize,
}
impl BatchControl {
    pub(crate) fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
    pub(crate) fn is_cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }
    fn check(&self) -> Result<(), String> {
        if self.is_cancelled() {
            Err("Batch cancelled; no completed manifest published.".into())
        } else {
            Ok(())
        }
    }
    fn begin(&self, stage: usize, total: usize) {
        self.done.store(0, Ordering::Relaxed);
        self.total.store(total, Ordering::Relaxed);
        self.stage.store(stage, Ordering::Relaxed);
    }
    fn advance(&self) {
        self.done.fetch_add(1, Ordering::Relaxed);
    }
    pub(crate) fn progress(&self) -> (&'static str, usize, usize) {
        let label = match self.stage.load(Ordering::Relaxed) {
            1 => "Preflighting settings, timelines and splits",
            2 => "Generating simulation episodes",
            3 => "Writing manifest",
            _ => "Loading saved CAD and sensors",
        };
        (
            label,
            self.done.load(Ordering::Relaxed),
            self.total.load(Ordering::Relaxed),
        )
    }
}
pub fn run(plan_path: &Path, output: &Path) -> Result<(usize, usize), String> {
    let plan = Plan::load(plan_path)?;
    let base = plan_path.parent().unwrap_or_else(|| Path::new("."));
    run_plan(&plan, base, output, &BatchControl::default())
}

pub(crate) fn run_plan(
    plan: &Plan,
    base: &Path,
    output: &Path,
    control: &BatchControl,
) -> Result<(usize, usize), String> {
    if output.exists() {
        return Err("Batch output must be a new directory.".into());
    }
    plan.validate()?;
    control.check()?;
    // One source snapshot and one sensor layout for the entire batch.
    // Per-case project/sensor overrides are intentionally not offered.
    let input = read_saved(&relative(base, &plan.project), None, 1.0)?;
    let source = input
        .saved_sha256
        .clone()
        .ok_or("Batch requires saved CAD.")?;
    let sensors = EpisodeSensors::load(&input, &relative(base, &plan.sensors))?;
    let sensor_key = identity(&sensors)?;
    let (imu, mounts) = sensors.mounts(&input)?;
    let mut cases = Vec::new();
    let mut preflight = BTreeMap::new();
    let mut timeline_splits = BTreeMap::new();
    control.begin(1, plan.episodes.len());
    for c in &plan.episodes {
        control.check()?;
        let authored_settings = AssemblySettings::load(&relative(base, &c.settings))?;
        let authored_settings_key = identity(&authored_settings)?;
        let settings = match c.mass_variant {
            Some(v) => authored_settings
                .with_mass_scale(&input, v.body_id, v.percent)
                .map_err(|e| format!("Case {}: {e}", c.id))?,
            None => authored_settings,
        };
        let applied = settings.apply_to(&input)?;
        let authored = PositionTimeline::load(&applied, &relative(base, &c.timeline))?;
        let authored_key = identity(&authored)?;
        let timeline = if c.tempo_percent == 100 {
            authored
        } else {
            authored
                .retimed(&applied, c.tempo_percent)
                .map_err(|e| format!("Case {}: {e}", c.id))?
        };
        if !timeline.can_play() || timeline.last_tick() < 2 {
            return Err(format!("Case {} needs at least two ticks.", c.id));
        }
        let settings_key = identity(&settings)?;
        let timeline_key = identity(&timeline)?;
        // Replaying an authored schedule with different settings or tempo
        // does not make it an unseen motion family. Check both original and
        // effective hashes to catch a pre-scaled timeline alias as well.
        for key in [&authored_key, &timeline_key] {
            if timeline_splits
                .insert(key.clone(), c.split)
                .is_some_and(|old| old != c.split)
            {
                return Err(format!(
                    "Identical authored timeline in case {} crosses splits; keep its settings and tempo variants together.",
                    c.id
                ));
            }
        }
        let input_key =
            digest(format!("{source}{sensor_key}{settings_key}{timeline_key}").as_bytes());
        check_seen(&preflight, &input_key, c.split)?;
        preflight.entry(input_key.clone()).or_insert_with(|| Seen {
            split: c.split,
            id: c.id.clone(),
            file: String::new(),
            dataset_sha256: String::new(),
        });
        cases.push((
            c,
            settings,
            timeline,
            settings_key,
            authored_settings_key,
            authored_key,
            timeline_key,
            input_key,
        ));
        control.advance();
    }
    control.check()?;
    std::fs::create_dir(output).map_err(|e| format!("Cannot create batch directory: {e}"))?;
    let mut seen_inputs = BTreeMap::new();
    let mut seen_outputs = BTreeMap::new();
    let mut records = Vec::new();
    let mut unique = 0;
    control.begin(2, plan.episodes.len());
    let result = (|| {
        for (
            c,
            settings,
            timeline,
            settings_key,
            authored_settings_key,
            authored_key,
            timeline_key,
            input_key,
        ) in cases
        {
            control.check()?;
            let expected = (timeline.last_tick() - 1) as usize;
            let mut record = json!({"id":c.id,"family":c.family,"split":c.split,
                "source_sha256":source,"settings":c.settings,"timeline":c.timeline,
                "settings_sha256":settings_key,"timeline_sha256":timeline_key,"sensor_sha256":sensor_key,
                "input_identity_sha256":input_key,"expected_transitions":expected});
            if let Some(v) = c.mass_variant {
                record["mass_variant"] = json!(v);
                record["authored_settings_sha256"] = json!(authored_settings_key);
            }
            if c.tempo_percent != 100 {
                record["tempo_percent"] = json!(c.tempo_percent);
                record["authored_timeline_sha256"] = json!(authored_key);
            }
            if let Some(prev) = check_seen(&seen_inputs, &input_key, c.split)? {
                record["outcome"] = json!("duplicate_input");
                record["duplicate_of"] = json!(prev.id);
                record["output"] = json!(prev.file);
                record["dataset_sha256"] = json!(prev.dataset_sha256);
                record["actual_transitions"] = json!(expected);
            } else {
                let applied = settings.apply_to(&input)?;
                let dataset = simulate_training_episode(
                    &applied,
                    settings.floor,
                    settings.friction,
                    &timeline,
                    imu,
                    mounts.clone(),
                )
                .map_err(|err| format!("Case {}: {err}", c.id))?;
                control.check()?;
                if dataset.transitions != expected {
                    return Err(format!("Case {} has unexpected transition count.", c.id));
                }
                let data_key = digest(dataset.csv().as_bytes());
                record["dataset_sha256"] = json!(data_key);
                record["actual_transitions"] = json!(dataset.transitions);
                let (file, owner) =
                    if let Some(prev) = check_seen(&seen_outputs, &data_key, c.split)? {
                        record["outcome"] = json!("duplicate_output");
                        record["duplicate_of"] = json!(prev.id);
                        (prev.file.clone(), prev.id.clone())
                    } else {
                        let file = format!("{}.csv", c.id);
                        dataset
                            .save_new(&output.join(&file))
                            .map_err(|err| err.to_string())?;
                        record["outcome"] = json!("complete");
                        unique += 1;
                        seen_outputs.insert(
                            data_key.clone(),
                            Seen {
                                split: c.split,
                                id: c.id.clone(),
                                file: file.clone(),
                                dataset_sha256: data_key.clone(),
                            },
                        );
                        (file, c.id.clone())
                    };
                record["output"] = json!(file);
                seen_inputs.insert(
                    input_key,
                    Seen {
                        split: c.split,
                        id: owner,
                        file,
                        dataset_sha256: data_key,
                    },
                );
            }
            records.push(record);
            control.advance();
        }
        control.check()?;
        Ok::<(), String>(())
    })();
    control.begin(3, 1);
    let manifest = json!({"version":1,"schema_version":1,"sample_rate_hz":240,
        "status":if result.is_ok(){"complete"}else{"failed"},
        "error":result.as_ref().err(),"project":plan.project,"source_sha256":source,
        "sensor_config":sensors,"sensor_sha256":sensor_key,"joint_contract":joint_contract(&input),
        "action_semantics":"applied commands and limits, not measured torques",
        "unique_dataset_count":unique,"episodes":records});
    // Only the completed manifest makes the collection eligible for training.
    let filename = if result.is_ok() {
        "manifest.json"
    } else {
        "failed-manifest.json"
    };
    write_json(&output.join(filename), &manifest)?;
    control.advance();
    result?;
    Ok((plan.episodes.len(), unique))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn case(id: &str, family: &str, split: Split) -> Case {
        Case {
            id: id.into(),
            family: family.into(),
            split,
            settings: "s.json".into(),
            timeline: "t.json".into(),
            tempo_percent: 100,
            mass_variant: None,
        }
    }
    #[test]
    fn split_guard_blocks_duplicate_replays_even_with_different_names() {
        let mut seen = BTreeMap::new();
        seen.insert(
            "same".into(),
            Seen {
                split: Split::Train,
                id: "case-one".into(),
                file: "case-one.csv".into(),
                dataset_sha256: "same".into(),
            },
        );
        assert!(check_seen(&seen, "same", Split::Test).is_err());
        assert_eq!(
            check_seen(&seen, "same", Split::Train).unwrap().unwrap().id,
            "case-one"
        );
        assert!(
            check_seen(&seen, "different", Split::Test)
                .unwrap()
                .is_none()
        );
        let plan = Plan {
            version: 1,
            project: "a.json".into(),
            sensors: "s.json".into(),
            episodes: vec![
                case("first", "family", Split::Train),
                case("other", "family", Split::Test),
            ],
        };
        assert!(plan.validate().is_err());
    }
    #[test]
    fn per_case_cross_design_or_sensor_override_is_rejected() {
        let text = r#"{"version":1,"project":"rotary.json","sensors":"rotary-sensors.json","episodes":[{"id":"a","family":"a","split":"train","settings":"s.json","timeline":"t.json","project":"linear.json","sensors":"linear-sensors.json"}]}"#;
        assert!(serde_json::from_str::<Plan>(text).is_err());
        // Even matching channel numbers cannot change joint semantics within a batch.
        let mut rotary = mecha_application::native_assembly::demo();
        rotary.saved_sha256 = Some("a".repeat(64));
        let mut linear = rotary.clone();
        linear.saved_sha256 = Some("b".repeat(64));
        linear.joints[1].1.kind = JointKind::Prismatic { metres: None };
        assert_eq!(
            joint_contract(&rotary)[1]["joint_index"],
            joint_contract(&linear)[1]["joint_index"]
        );
        assert_ne!(
            joint_contract(&rotary)[1]["coordinate_unit"],
            joint_contract(&linear)[1]["coordinate_unit"]
        );
        let m = mecha_simulation::virtual_imu::ImuMount::from_euler_degrees(2, [0.; 3], [0.; 3])
            .unwrap();
        let enc = mecha_simulation::virtual_encoder::EncoderMount {
            joint_index: 1,
            resolution: mecha_simulation::virtual_encoder::Resolution::Rotary {
                counts_per_turn: 4096,
            },
        };
        let cfg = EpisodeSensors::new(&rotary, m, &[enc]).unwrap();
        assert!(cfg.mounts(&linear).is_err());
    }
}
