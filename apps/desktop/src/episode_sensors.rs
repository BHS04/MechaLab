//! Versioned saved sensor configuration bound to one immutable CAD snapshot.
use mecha_application::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    virtual_encoder::{EncoderMount, Resolution},
    virtual_imu::{IdealImu, ImuMount},
};
use serde::{Deserialize, Serialize};
use std::{
    io::{Read, Write},
    path::Path,
};

const MAX_BYTES: u64 = 16 * 1024;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct ImuConfig {
    body_index: usize,
    offset_from_com_body_m: [f64; 3],
    sensor_to_body_xyzw: [f64; 4],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum EncoderConfig {
    Rotary {
        joint_index: usize,
        counts_per_turn: u32,
    },
    Linear {
        joint_index: usize,
        metres_per_count: f64,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EpisodeSensors {
    version: u32,
    source_sha256: String,
    imu: ImuConfig,
    encoders: Vec<EncoderConfig>,
}

impl EpisodeSensors {
    pub fn new(
        input: &AssemblySnapshot,
        imu: ImuMount,
        encoders: &[EncoderMount],
    ) -> Result<Self, String> {
        let source_sha256 = input
            .saved_sha256
            .clone()
            .ok_or("Save CAD before exporting sensor configuration.")?;
        let config = Self {
            version: 1,
            source_sha256,
            imu: ImuConfig {
                body_index: imu
                    .body_index
                    .checked_add(1)
                    .ok_or("Invalid IMU body index")?,
                offset_from_com_body_m: imu.offset_from_com_body_m,
                sensor_to_body_xyzw: imu.sensor_to_body_xyzw,
            },
            encoders: encoders
                .iter()
                .map(|e| {
                    let joint_index = e
                        .joint_index
                        .checked_add(1)
                        .ok_or("Invalid encoder index")?;
                    Ok::<_, String>(match e.resolution {
                        Resolution::Rotary { counts_per_turn } => EncoderConfig::Rotary {
                            joint_index,
                            counts_per_turn,
                        },
                        Resolution::Linear { metres_per_count } => EncoderConfig::Linear {
                            joint_index,
                            metres_per_count,
                        },
                    })
                })
                .collect::<Result<Vec<_>, _>>()?,
        };
        config.mounts(input)?;
        Ok(config)
    }

    pub fn mounts(
        &self,
        input: &AssemblySnapshot,
    ) -> Result<(ImuMount, Vec<EncoderMount>), String> {
        if self.version != 1 || input.saved_sha256.as_deref() != Some(self.source_sha256.as_str()) {
            return Err("Sensor configuration refers to a different saved CAD revision.".into());
        }
        let body_index = self
            .imu
            .body_index
            .checked_sub(1)
            .ok_or("IMU body indices start at 1.")?;
        if input.bodies.get(body_index).is_none() {
            return Err("Unknown IMU body index.".into());
        }
        let imu = ImuMount {
            body_index,
            offset_from_com_body_m: self.imu.offset_from_com_body_m,
            sensor_to_body_xyzw: self.imu.sensor_to_body_xyzw,
        };
        IdealImu::new(imu)?;
        if !(1..=super::encoder_recording::MAX_ENCODERS).contains(&self.encoders.len()) {
            return Err("Select one to eight encoders.".into());
        }
        let mut mounts = Vec::new();
        for item in &self.encoders {
            let (index, resolution) = match *item {
                EncoderConfig::Rotary {
                    joint_index,
                    counts_per_turn,
                } => (joint_index, Resolution::Rotary { counts_per_turn }),
                EncoderConfig::Linear {
                    joint_index,
                    metres_per_count,
                } => (joint_index, Resolution::Linear { metres_per_count }),
            };
            let joint_index = index
                .checked_sub(1)
                .ok_or("Encoder joint indices start at 1.")?;
            let (_, joint) = input
                .joints
                .get(joint_index)
                .ok_or("Unknown encoder joint index.")?;
            let m = EncoderMount {
                joint_index,
                resolution,
            };
            m.validate(joint.kind)?;
            if mounts
                .iter()
                .any(|other: &EncoderMount| other.joint_index == joint_index)
            {
                return Err("Duplicate encoder joint.".into());
            }
            mounts.push(m);
        }
        Ok((imu, mounts))
    }

    pub fn load(input: &AssemblySnapshot, path: &Path) -> Result<Self, String> {
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(MAX_BYTES + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        if bytes.len() as u64 > MAX_BYTES {
            return Err("Sensor configuration exceeds 16 KiB.".into());
        }
        let config: Self = serde_json::from_slice(&bytes)
            .map_err(|e| format!("Invalid sensor configuration: {e}"))?;
        config.mounts(input)?;
        Ok(config)
    }

    pub fn save_new(&self, path: &Path) -> Result<(), String> {
        let data = serde_json::to_vec_pretty(self).map_err(|e| e.to_string())?;
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|e| e.to_string())?;
        file.write_all(&data)
            .and_then(|_| file.sync_all())
            .map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::native_assembly::demo;
    #[test]
    fn sensor_config_roundtrip_and_rejects_wrong_source_duplicates_and_wrong_kind() {
        let mut input = demo();
        input.saved_sha256 = Some("a".repeat(64));
        let imu = ImuMount::from_euler_degrees(2, [0.01, 0.02, 0.03], [45., 0., 90.]).unwrap();
        let enc = EncoderMount {
            joint_index: 1,
            resolution: Resolution::Rotary {
                counts_per_turn: 1024,
            },
        };
        let cfg = EpisodeSensors::new(&input, imu, &[enc]).unwrap();
        let path = std::env::temp_dir().join(format!(
            "mecha-episode-sensors-{}.json",
            uuid::Uuid::new_v4()
        ));
        cfg.save_new(&path).unwrap();
        assert!(cfg.save_new(&path).is_err());
        let loaded = EpisodeSensors::load(&input, &path).unwrap();
        assert_eq!(loaded.mounts(&input).unwrap(), (imu, vec![enc]));
        let mut bad = input.clone();
        bad.saved_sha256 = Some("b".repeat(64));
        assert!(EpisodeSensors::load(&bad, &path).is_err());
        assert!(EpisodeSensors::new(&input, imu, &[enc, enc]).is_err());
        assert!(
            EpisodeSensors::new(
                &input,
                imu,
                &[EncoderMount {
                    joint_index: 2,
                    ..enc
                }]
            )
            .is_err()
        );
        std::fs::remove_file(&path).unwrap();
    }
}
