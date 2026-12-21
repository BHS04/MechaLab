//! Decode a previously recorded, bounded MechaSim motor result.
//!
//! This deliberately does not spawn a process or implement lockstep co-simulation.
//! A recorder wraps either the decoded MCP text result or the output of the
//! opt-in electrical demo runner with repository, revision, tool name and units.
//! Those declarations are checked against the
//! supported source but are **not** proof of where an untrusted file originated.
//!
//! See the pinned [runner] and [electrical motor model] for the upstream contract.
//! Both runners start a fresh engine and report only the final snapshot. MCP
//! does not forward the circuit mode; the local demo explicitly selects electrical
//! mode. Motor current is an unsigned magnitude;
//! voltage and RPM are signed for the source motor's orientation. This recording
//! has no physical torque, armature transient, or rotor-load feedback. Mechanical
//! interpretation and direction mapping are separate application responsibilities.
//!
//! [runner]: https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/mcp/server.ts#L103-L131
//! [electrical motor model]: https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/engine/electricalSolver.ts#L5215-L5246

use serde::{Deserialize, Deserializer, de};
use std::{collections::HashMap, fmt};
use uuid::Uuid;

pub const MECHASIM_REPOSITORY: &str = "BayazidHabibSiddikee/MechaSim";
pub const MECHASIM_REVISION: &str = "7813fcfc55e00f5772b70182b3b92f64682eedcc";
pub const MECHASIM_REPLAY_SCHEMA_VERSION: u32 = 1;
pub const MECHASIM_MCP_BATCH_TOOL: &str = "run_simulation";
pub const MECHASIM_ELECTRICAL_DEMO_TOOL: &str = "FluidSimEngine.step/electrical-v1";
pub const MECHASIM_MAX_RECORDING_BYTES: usize = 1024 * 1024;
const MAX_COMPONENTS: usize = 500;
const MAX_COMPONENT_ID_BYTES: usize = 128;
const STEP_MS: u32 = 20;
const MIN_DURATION_MS: f64 = 10.0;
const MAX_DURATION_MS: f64 = 10_000.0;
const MAX_STEPS: u32 = 500;

/// Explicit binding, never inferred from circuit labels, array order or case.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MechaSimMotorBinding {
    pub mechalab_component_id: Uuid,
    pub mechalab_port_id: Uuid,
    pub mechasim_component_id: String,
}

/// Declared runner, verified against the pinned replay contract but not authenticated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MechaSimReplayOrigin {
    McpBatch,
    LocalElectricalDemo,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MechaSimMotorReplay {
    pub binding: MechaSimMotorBinding,
    pub origin: MechaSimReplayOrigin,
    pub steps_executed: u32,
    pub simulated_duration_ms: u32,
    pub voltage_v: f64,
    pub current_magnitude_a: f64,
    pub signed_speed_rpm: f64,
}

impl MechaSimMotorReplay {
    #[must_use]
    pub fn signed_angular_speed_rad_s(&self) -> f64 {
        self.signed_speed_rpm * (std::f64::consts::TAU / 60.0)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MechaSimReplayError {
    InvalidBinding,
    InputTooLarge,
    InvalidRecording,
    UnsupportedSchema,
    UnsupportedProvenance,
    UnsupportedUnits,
    InvalidSimulationClock,
    MissingFinalState,
    MissingBoundComponent,
    InvalidVoltage,
    InvalidCurrentMagnitude,
    InvalidSignedSpeed,
}

impl fmt::Display for MechaSimReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidBinding => "the MechaSim motor binding requires non-nil local IDs and a valid exact source component ID",
            Self::InputTooLarge => "the MechaSim recording exceeds 1 MiB",
            Self::InvalidRecording => "the MechaSim recording is not valid replay JSON",
            Self::UnsupportedSchema => "the MechaSim replay schema version is unsupported",
            Self::UnsupportedProvenance => "the MechaSim recording does not declare the supported pinned repository, revision and tool",
            Self::UnsupportedUnits => "motor units must be V, A and rpm",
            Self::InvalidSimulationClock => "the MechaSim recording does not describe a valid bounded 20 ms run",
            Self::MissingFinalState => "the MechaSim recording does not contain a final snapshot",
            Self::MissingBoundComponent => "the final snapshot does not contain the exact bound MechaSim component ID",
            Self::InvalidVoltage => "the bound component does not report a finite voltage",
            Self::InvalidCurrentMagnitude => "the bound component does not report a finite nonnegative current magnitude",
            Self::InvalidSignedSpeed => "the bound component does not report a finite signed speed",
        })
    }
}

impl std::error::Error for MechaSimReplayError {}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Recording {
    schema_version: u32,
    source: Source,
    units: Units,
    result: RunResult,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Source {
    repository: String,
    revision: String,
    tool: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Units {
    voltage: String,
    current: String,
    speed: String,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct RunResult {
    steps_executed: u32,
    duration_ms: f64,
    simulated_duration_ms: u32,
    step_ms: u32,
    final_state: Option<FinalState>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct FinalState {
    time: f64,
    #[serde(deserialize_with = "unique_component_states")]
    component_states: HashMap<String, MotorState>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct MotorState {
    voltage: Option<f64>,
    current_a: Option<f64>,
    speed: Option<f64>,
}

fn valid_source_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= MAX_COMPONENT_ID_BYTES
        && id.trim() == id
        && !id.chars().any(char::is_control)
}

fn unique_component_states<'de, D>(deserializer: D) -> Result<HashMap<String, MotorState>, D::Error>
where
    D: Deserializer<'de>,
{
    struct Components;
    impl<'de> de::Visitor<'de> for Components {
        type Value = HashMap<String, MotorState>;

        fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
            formatter.write_str("a map of at most 500 unique component states")
        }

        fn visit_map<A: de::MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
            let mut entries =
                HashMap::with_capacity(map.size_hint().unwrap_or(0).min(MAX_COMPONENTS));
            while let Some(id) = map.next_key::<String>()? {
                if entries.len() >= MAX_COMPONENTS {
                    return Err(de::Error::custom("too many MechaSim component states"));
                }
                if !valid_source_id(&id) {
                    return Err(de::Error::custom(
                        "invalid case-sensitive MechaSim component ID",
                    ));
                }
                if entries.contains_key(&id) {
                    return Err(de::Error::custom("duplicate MechaSim component ID"));
                }
                entries.insert(id, map.next_value()?);
            }
            Ok(entries)
        }
    }
    deserializer.deserialize_map(Components)
}

/// Validate a v1 recording envelope and extract motor telemetry for one exact binding.
///
/// The envelope contains `schemaVersion`, `source` (repository, revision,
/// recognized runner name), `units` (voltage: V, current: A, speed: rpm), and
/// `result` (the JSON run result object, not the MCP protocol wrapper).
/// The caller must independently ensure both local UUIDs exist and represent the
/// intended component and port in the active MechaLab project.
pub fn decode_mechasim_motor_replay(
    bytes: &[u8],
    binding: &MechaSimMotorBinding,
) -> Result<MechaSimMotorReplay, MechaSimReplayError> {
    use MechaSimReplayError as Error;

    if binding.mechalab_component_id.is_nil()
        || binding.mechalab_port_id.is_nil()
        || !valid_source_id(&binding.mechasim_component_id)
    {
        return Err(Error::InvalidBinding);
    }
    if bytes.len() > MECHASIM_MAX_RECORDING_BYTES {
        return Err(Error::InputTooLarge);
    }
    let recording: Recording =
        serde_json::from_slice(bytes).map_err(|_| Error::InvalidRecording)?;
    if recording.schema_version != MECHASIM_REPLAY_SCHEMA_VERSION {
        return Err(Error::UnsupportedSchema);
    }
    if recording.source.repository != MECHASIM_REPOSITORY
        || recording.source.revision != MECHASIM_REVISION
    {
        return Err(Error::UnsupportedProvenance);
    }
    let origin = match recording.source.tool.as_str() {
        MECHASIM_MCP_BATCH_TOOL => MechaSimReplayOrigin::McpBatch,
        MECHASIM_ELECTRICAL_DEMO_TOOL => MechaSimReplayOrigin::LocalElectricalDemo,
        _ => return Err(Error::UnsupportedProvenance),
    };
    if recording.units.voltage != "V"
        || recording.units.current != "A"
        || recording.units.speed != "rpm"
    {
        return Err(Error::UnsupportedUnits);
    }
    let run = recording.result;
    if run.step_ms != STEP_MS
        || !(MIN_DURATION_MS..=MAX_DURATION_MS).contains(&run.duration_ms)
        || !(1..=MAX_STEPS).contains(&run.steps_executed)
        || f64::from(run.steps_executed) != (run.duration_ms / f64::from(STEP_MS)).floor()
        || run.simulated_duration_ms != run.steps_executed * STEP_MS
    {
        return Err(Error::InvalidSimulationClock);
    }

    let state = run.final_state.ok_or(Error::MissingFinalState)?;
    let actual_elapsed_seconds = f64::from(run.simulated_duration_ms) / 1000.0;
    if !state.time.is_finite() || (state.time - actual_elapsed_seconds).abs() > 1e-9 {
        return Err(Error::InvalidSimulationClock);
    }
    let motor = state
        .component_states
        .get(&binding.mechasim_component_id)
        .ok_or(Error::MissingBoundComponent)?;
    Ok(MechaSimMotorReplay {
        binding: binding.clone(),
        origin,
        steps_executed: run.steps_executed,
        simulated_duration_ms: run.simulated_duration_ms,
        voltage_v: motor
            .voltage
            .filter(|value| value.is_finite())
            .ok_or(Error::InvalidVoltage)?,
        current_magnitude_a: motor
            .current_a
            .filter(|value| value.is_finite() && *value >= 0.0)
            .ok_or(Error::InvalidCurrentMagnitude)?,
        signed_speed_rpm: motor
            .speed
            .filter(|value| value.is_finite())
            .ok_or(Error::InvalidSignedSpeed)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{Value, json};

    fn binding() -> MechaSimMotorBinding {
        MechaSimMotorBinding {
            mechalab_component_id: Uuid::from_u128(11),
            mechalab_port_id: Uuid::from_u128(12),
            mechasim_component_id: "Motor-A".to_owned(),
        }
    }

    fn fixture() -> Value {
        json!({
            "schemaVersion": 1,
            "source": {
                "repository": MECHASIM_REPOSITORY,
                "revision": MECHASIM_REVISION,
                "tool": "run_simulation"
            },
            "units": {"voltage": "V", "current": "A", "speed": "rpm"},
            "result": {
                "stepsExecuted": 3,
                "durationMs": 65.0,
                "simulatedDurationMs": 60,
                "stepMs": 20,
                "finalState": {
                    "time": 0.06,
                    "componentStates": {
                        "Motor-A": {"voltage": -11.8, "currentA": 0.98, "speed": -2400.0},
                        "motor-a": {"voltage": 3, "currentA": 0.1, "speed": 200},
                        "Lamp": {"voltage": 2.7},
                    },
                    "connectionStates": {},
                }
            }
        })
    }

    fn decode(value: &Value) -> Result<MechaSimMotorReplay, MechaSimReplayError> {
        decode_mechasim_motor_replay(&serde_json::to_vec(value).unwrap(), &binding())
    }

    #[test]
    fn extracts_only_the_bound_motor_with_signed_voltage_and_rpm() {
        let reading = decode(&fixture()).unwrap();
        assert_eq!(reading.binding, binding());
        assert_eq!(reading.origin, MechaSimReplayOrigin::McpBatch);
        assert_eq!(reading.steps_executed, 3);
        assert_eq!(reading.simulated_duration_ms, 60);
        assert_eq!(reading.voltage_v, -11.8);
        assert_eq!(reading.current_magnitude_a, 0.98);
        assert_eq!(reading.signed_speed_rpm, -2400.0);
        assert!((reading.signed_angular_speed_rad_s() + 80.0 * std::f64::consts::PI).abs() < 1e-12);
        let mut value = fixture();
        value["result"]["finalState"]["componentStates"]
            .as_object_mut()
            .unwrap()
            .remove("Motor-A");
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::MissingBoundComponent)
        );
    }

    #[test]
    fn distinguishes_local_electrical_demo_from_mcp_recordings() {
        let mut value = fixture();
        value["source"]["tool"] = json!(MECHASIM_ELECTRICAL_DEMO_TOOL);
        assert_eq!(
            decode(&value).unwrap().origin,
            MechaSimReplayOrigin::LocalElectricalDemo
        );
    }

    #[test]
    fn rejects_unpinned_or_unrecognized_source_and_units() {
        let mut value = fixture();
        value["source"]["revision"] = json!("main");
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::UnsupportedProvenance)
        );
        let mut value = fixture();
        value["source"]["tool"] = json!("run_validation_suite");
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::UnsupportedProvenance)
        );
        let mut value = fixture();
        value["units"]["speed"] = json!("rad/s");
        assert_eq!(decode(&value), Err(MechaSimReplayError::UnsupportedUnits));
        let mut value = fixture();
        value["schemaVersion"] = json!(2);
        assert_eq!(decode(&value), Err(MechaSimReplayError::UnsupportedSchema));
    }

    #[test]
    fn rejects_impossible_clock_and_missing_final_state() {
        let mut value = fixture();
        value["result"]["stepMs"] = json!(10);
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::InvalidSimulationClock)
        );
        let mut value = fixture();
        value["result"]["durationMs"] = json!(15);
        value["result"]["stepsExecuted"] = json!(0);
        value["result"]["simulatedDurationMs"] = json!(0);
        value["result"]["finalState"] = Value::Null;
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::InvalidSimulationClock)
        );
        let mut value = fixture();
        value["result"]["finalState"]["time"] = json!(0.065);
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::InvalidSimulationClock)
        );
        let mut value = fixture();
        value["result"]["finalState"] = Value::Null;
        assert_eq!(decode(&value), Err(MechaSimReplayError::MissingFinalState));
    }

    #[test]
    fn rejects_missing_telemetry_and_signed_current() {
        let mut value = fixture();
        value["result"]["finalState"]["componentStates"]["Motor-A"]["voltage"] = Value::Null;
        assert_eq!(decode(&value), Err(MechaSimReplayError::InvalidVoltage));
        let mut value = fixture();
        value["result"]["finalState"]["componentStates"]["Motor-A"]["currentA"] = json!(-0.1);
        assert_eq!(
            decode(&value),
            Err(MechaSimReplayError::InvalidCurrentMagnitude)
        );
        let mut value = fixture();
        value["result"]["finalState"]["componentStates"]["Motor-A"]["speed"] = Value::Null;
        assert_eq!(decode(&value), Err(MechaSimReplayError::InvalidSignedSpeed));
    }

    #[test]
    fn rejects_oversized_duplicate_nonfinite_and_invalid_binding_inputs() {
        let value = serde_json::to_vec(&fixture()).unwrap();
        let mut invalid_binding = binding();
        invalid_binding.mechalab_port_id = Uuid::nil();
        assert_eq!(
            decode_mechasim_motor_replay(&value, &invalid_binding),
            Err(MechaSimReplayError::InvalidBinding)
        );
        invalid_binding = binding();
        invalid_binding.mechasim_component_id = "Motor-A ".to_owned();
        assert_eq!(
            decode_mechasim_motor_replay(&value, &invalid_binding),
            Err(MechaSimReplayError::InvalidBinding)
        );
        assert_eq!(
            decode_mechasim_motor_replay(&vec![b' '; MECHASIM_MAX_RECORDING_BYTES + 1], &binding()),
            Err(MechaSimReplayError::InputTooLarge)
        );

        let raw = String::from_utf8(value).unwrap();
        let duplicate = raw.replace(
            "\"componentStates\":{",
            "\"componentStates\":{\"Motor-A\":{\"voltage\":0},",
        );
        assert_ne!(duplicate, raw);
        assert_eq!(
            decode_mechasim_motor_replay(duplicate.as_bytes(), &binding()),
            Err(MechaSimReplayError::InvalidRecording)
        );
        let nonfinite = raw.replace("-2400.0", "-1e400");
        assert_ne!(nonfinite, raw);
        assert_eq!(
            decode_mechasim_motor_replay(nonfinite.as_bytes(), &binding()),
            Err(MechaSimReplayError::InvalidRecording)
        );

        let mut value = fixture();
        for i in 0..500 {
            value["result"]["finalState"]["componentStates"][format!("extra-{i}")] = json!({});
        }
        assert_eq!(decode(&value), Err(MechaSimReplayError::InvalidRecording));
    }
}

#[cfg(test)]
mod recorded_electrical_fixture_test {
    use super::*;

    #[test]
    fn decodes_the_pinned_electrical_demo_recording() {
        let sample = decode_mechasim_motor_replay(
            include_bytes!("../../../examples/mechasim-electrical/motor-recording.json"),
            &MechaSimMotorBinding {
                mechalab_component_id: Uuid::from_u128(4),
                mechalab_port_id: Uuid::from_u128(0x70),
                mechasim_component_id: "val_motor".to_owned(),
            },
        )
        .unwrap();
        assert_eq!(sample.origin, MechaSimReplayOrigin::LocalElectricalDemo);
        assert_eq!(sample.steps_executed, 10);
        assert_eq!(sample.simulated_duration_ms, 200);
        assert!((sample.voltage_v - 11.8).abs() < 1.0e-6);
        assert!((sample.current_magnitude_a - 0.984).abs() < 1.0e-3);
        assert!((sample.signed_speed_rpm - 2537.7).abs() < 0.05);
    }
}
