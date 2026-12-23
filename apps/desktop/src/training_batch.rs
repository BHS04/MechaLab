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
};

const MAX_PLAN_BYTES: u64 = 64 * 1024;
const MAX_EPISODES: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Split {
    Train,
    Validation,
    Test,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Case {
    id: String,
    family: String,
    split: Split,
    settings: PathBuf,
    timeline: PathBuf,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Plan {
    version: u32,
    project: PathBuf,
    sensors: PathBuf,
    episodes: Vec<Case>,
}
fn digest(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}
fn identity<T: Serialize>(value: &T) -> Result<String, String> {
    Ok(digest(
        &serde_json::to_vec(value).map_err(|e| e.to_string())?,
    ))
}
fn identifier(s: &str) -> bool {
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
    fn validate(&self) -> Result<(), String> {
        if self.version != 1 || !(1..=MAX_EPISODES).contains(&self.episodes.len()) {
            return Err("Batch version 1 supports one to 32 cases.".into());
        }
        let mut ids = BTreeSet::new();
        let mut families = BTreeMap::new();
        for c in &self.episodes {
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

pub fn run(plan_path: &Path, output: &Path) -> Result<(usize, usize), String> {
    if output.exists() {
        return Err("Batch output must be a new directory.".into());
    }
    let plan = Plan::load(plan_path)?;
    let base = plan_path.parent().unwrap_or_else(|| Path::new("."));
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
    for c in &plan.episodes {
        let settings = AssemblySettings::load(&relative(base, &c.settings))?;
        let applied = settings.apply_to(&input)?;
        let timeline = PositionTimeline::load(&applied, &relative(base, &c.timeline))?;
        if !timeline.can_play() || timeline.last_tick() < 2 {
            return Err(format!("Case {} needs at least two ticks.", c.id));
        }
        let settings_key = identity(&settings)?;
        let timeline_key = identity(&timeline)?;
        let input_key =
            digest(format!("{source}{sensor_key}{settings_key}{timeline_key}").as_bytes());
        check_seen(&preflight, &input_key, c.split)?;
        preflight.entry(input_key.clone()).or_insert_with(|| Seen {
            split: c.split,
            id: c.id.clone(),
            file: String::new(),
            dataset_sha256: String::new(),
        });
        cases.push((c, settings, timeline, settings_key, timeline_key, input_key));
    }
    std::fs::create_dir(output).map_err(|e| format!("Cannot create batch directory: {e}"))?;
    let mut seen_inputs = BTreeMap::new();
    let mut seen_outputs = BTreeMap::new();
    let mut records = Vec::new();
    let mut unique = 0;
    let result = (|| {
        for (c, settings, timeline, settings_key, timeline_key, input_key) in cases {
            let expected = (timeline.last_tick() - 1) as usize;
            let mut record = json!({"id":c.id,"family":c.family,"split":c.split,
                "source_sha256":source,"settings":c.settings,"timeline":c.timeline,
                "settings_sha256":settings_key,"timeline_sha256":timeline_key,"sensor_sha256":sensor_key,
                "input_identity_sha256":input_key,"expected_transitions":expected});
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
        }
        Ok::<(), String>(())
    })();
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
