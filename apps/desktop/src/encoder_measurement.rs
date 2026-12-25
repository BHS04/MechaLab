//! Causal synthetic encoder acquisition/delivery overlay. Ideal observations
//! remain authoritative. No hardware interface or actuator feedback.
use super::recording_binding::SampleBinding;
use mecha_simulation::{
    native_3d::STEP_S,
    virtual_encoder::{EncoderMount, EncoderSample, Resolution},
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{collections::VecDeque, fmt::Write as _, io::Read, path::Path};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct EncoderErrorProfile {
    pub version: u32,
    pub seed: u64,
    pub sample_period_ticks: u32,
    pub delay_ticks: u32,
    pub bias_counts: i64,
    pub noise_half_width_counts: u32,
}
impl EncoderErrorProfile {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1
            || !(1..=240).contains(&self.sample_period_ticks)
            || self.delay_ticks > 240
            || self
                .bias_counts
                .unsigned_abs()
                .saturating_add(u64::from(self.noise_half_width_counts))
                > 10_000
        {
            return Err("Encoder error profile requires version 1, sample period 1–240 ticks, delay 0–240 ticks and total count error bound ≤10000.".into());
        }
        Ok(())
    }
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(8193)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        if bytes.len() > 8192 {
            return Err("Encoder profile exceeds 8 KiB".into());
        }
        let p: Self = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
        p.validate()?;
        Ok(p)
    }
    pub(crate) fn canonical_bytes(&self) -> Result<Vec<u8>, String> {
        self.validate()?;
        serde_json::to_vec(self).map_err(|e| e.to_string())
    }
    pub(crate) fn error(&self, tick: u32, joint_index: usize) -> i64 {
        let counter = (u64::from(tick) << 32) | (joint_index as u64);
        let mut z =
            (self.seed ^ 0xd6e8feb86659fd93).wrapping_add(counter.wrapping_mul(0x9e3779b97f4a7c15));
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^= z >> 31;
        let width = 2 * u128::from(self.noise_half_width_counts) + 1;
        let noise =
            ((u128::from(z) * width) >> 64) as i64 - i64::from(self.noise_half_width_counts);
        self.bias_counts + noise
    }
    pub(crate) fn capture(
        &self,
        m: EncoderMount,
        s: EncoderSample,
    ) -> Result<EncoderSample, String> {
        let count = s
            .count
            .checked_add(self.error(s.tick, m.joint_index))
            .ok_or("Encoder count overflow")?;
        let (count, position) = match m.resolution {
            Resolution::Rotary { counts_per_turn } => {
                let n = i64::from(counts_per_turn);
                if n < 2 {
                    return Err("Invalid rotary resolution".into());
                }
                let count = count.rem_euclid(n);
                (count, count as f64 * std::f64::consts::TAU / n as f64)
            }
            Resolution::Linear { metres_per_count } => {
                if !metres_per_count.is_finite() || metres_per_count <= 0. {
                    return Err("Invalid linear resolution".into());
                }
                (count, count as f64 * metres_per_count)
            }
        };
        if !position.is_finite() {
            return Err("Nonfinite measured encoder position".into());
        }
        Ok(EncoderSample {
            tick: s.tick,
            count,
            position,
        })
    }
}
struct Packet {
    capture_tick: u32,
    delivery_tick: u32,
    capture_sha: String,
    samples: Vec<EncoderSample>,
}

pub(crate) const MEASURED_ENCODER_HEADER: &str = concat!(
    "measurement_schema,encoder_profile_sha256,seed,sample_period_ticks,delay_ticks,bias_counts,noise_half_width_counts,",
    "tick,time_s,source_sha256,joint_index,body_a_uuid,body_b_uuid,collision_model,floor_enabled,friction,body_masses_kg_semicolon,encoder_mode,counts_per_turn,metres_per_count,position_unit,",
    "measurement_status,acquisition_tick,acquisition_time_s,age_ticks,measured_count,measured_position,acquisition_sample_sha256,",
    "articulated_solver_profile,effective_solver_settings_sha256,simulation_sample_sha256\n"
);

pub(crate) struct MeasuredEncoders {
    profile: EncoderErrorProfile,
    metadata: String,
    pending: VecDeque<Packet>,
    delivered: Option<Packet>,
    pub(crate) csv: String,
    pub(crate) samples: usize,
    pub(crate) latest: Vec<EncoderSample>,
    pub(crate) latest_source_tick: Option<u32>,
    pub(crate) latest_tick: u32,
    pub(crate) fresh: bool,
    pub(crate) error: Option<String>,
}

impl MeasuredEncoders {
    pub(crate) fn new(
        profile: EncoderErrorProfile,
        mounts: &[EncoderMount],
        ideal: &[EncoderSample],
        identity: &[String],
        binding: &SampleBinding,
    ) -> Result<Self, String> {
        if binding.tick != Some(0) {
            return Err("Measured encoders require reset tick zero".into());
        }
        let sha = format!("{:x}", Sha256::digest(profile.canonical_bytes()?));
        let metadata = format!(
            "1,{sha},{},{},{},{},{}",
            profile.seed,
            profile.sample_period_ticks,
            profile.delay_ticks,
            profile.bias_counts,
            profile.noise_half_width_counts
        );
        let mut m = Self {
            profile,
            metadata,
            pending: VecDeque::new(),
            delivered: None,
            csv: MEASURED_ENCODER_HEADER.into(),
            samples: 0,
            latest: vec![],
            latest_source_tick: None,
            latest_tick: 0,
            fresh: false,
            error: None,
        };
        m.append(mounts, ideal, identity, binding)?;
        Ok(m)
    }
    pub(crate) fn profile(&self) -> EncoderErrorProfile {
        self.profile.clone()
    }
    pub(crate) fn observe(
        &mut self,
        mounts: &[EncoderMount],
        ideal: &[EncoderSample],
        identity: &[String],
        binding: &SampleBinding,
    ) {
        if self.error.is_some() {
            return;
        }
        if let Err(e) = self.append(mounts, ideal, identity, binding) {
            self.error = Some(e);
        }
    }
    fn append(
        &mut self,
        mounts: &[EncoderMount],
        ideal: &[EncoderSample],
        identity: &[String],
        binding: &SampleBinding,
    ) -> Result<(), String> {
        let tick = binding.tick.ok_or("Missing encoder measurement tick")?;
        if self.samples >= 7201
            || tick as usize != self.samples
            || mounts.len() != ideal.len()
            || mounts.len() != identity.len()
            || mounts.is_empty()
            || ideal.iter().any(|s| s.tick != tick)
        {
            return Err(
                "Measured encoder stream is incomplete or exceeds 30 seconds; reset and replay."
                    .into(),
            );
        }
        if tick % self.profile.sample_period_ticks == 0 {
            let samples = mounts
                .iter()
                .zip(ideal)
                .map(|(m, s)| self.profile.capture(*m, *s))
                .collect::<Result<Vec<_>, _>>()?;
            self.pending.push_back(Packet {
                capture_tick: tick,
                delivery_tick: tick
                    .checked_add(self.profile.delay_ticks)
                    .ok_or("Delivery tick overflow")?,
                capture_sha: binding.sample_sha256.clone(),
                samples,
            });
        }
        self.fresh = false;
        if self
            .pending
            .front()
            .is_some_and(|p| p.delivery_tick == tick)
        {
            self.delivered = self.pending.pop_front();
            self.fresh = true;
        }
        if self.pending.len() > 241
            || self
                .pending
                .front()
                .is_some_and(|p| p.delivery_tick <= tick)
        {
            return Err("Encoder delivery queue inconsistent".into());
        }
        let status = if self.fresh {
            "fresh"
        } else if self.delivered.is_some() {
            "held"
        } else {
            "unavailable"
        };
        for (i, id) in identity.iter().enumerate() {
            let _ = write!(
                self.csv,
                "{},{},{:.12}{},{}",
                self.metadata,
                tick,
                f64::from(tick) * STEP_S,
                id,
                status
            );
            if let Some(p) = &self.delivered {
                let s = p.samples[i];
                let _ = write!(
                    self.csv,
                    ",{},{:.12},{},{},{:.12},{}",
                    p.capture_tick,
                    f64::from(p.capture_tick) * STEP_S,
                    tick - p.capture_tick,
                    s.count,
                    s.position,
                    p.capture_sha
                );
            } else {
                self.csv.push_str(",,,,,,");
            }
            let _ = writeln!(
                self.csv,
                ",{},{},{}",
                binding.engine.engine(),
                binding.settings_sha256,
                binding.sample_sha256
            );
        }
        self.latest = self
            .delivered
            .as_ref()
            .map_or_else(Vec::new, |p| p.samples.clone());
        self.latest_source_tick = self.delivered.as_ref().map(|p| p.capture_tick);
        self.latest_tick = tick;
        self.samples += 1;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn spec() -> EncoderErrorProfile {
        EncoderErrorProfile {
            version: 1,
            seed: 42,
            sample_period_ticks: 4,
            delay_ticks: 3,
            bias_counts: -1,
            noise_half_width_counts: 0,
        }
    }
    #[test]
    fn signed_count_noise_wraps_rotary_and_preserves_linear_sign() {
        let p = spec();
        p.validate().unwrap();
        let s = EncoderSample {
            tick: 7,
            count: 0,
            position: 0.,
        };
        let r = p
            .capture(
                EncoderMount {
                    joint_index: 1,
                    resolution: Resolution::Rotary {
                        counts_per_turn: 1024,
                    },
                },
                s,
            )
            .unwrap();
        assert_eq!(r.count, 1023);
        assert!(r.position >= 0. && r.position < std::f64::consts::TAU);
        let l = p
            .capture(
                EncoderMount {
                    joint_index: 2,
                    resolution: Resolution::Linear {
                        metres_per_count: 0.0001,
                    },
                },
                s,
            )
            .unwrap();
        assert_eq!(l.count, -1);
        assert_eq!(l.position, -0.0001);
        assert_eq!(l.tick, 7);
        let mut n = p.clone();
        n.noise_half_width_counts = 7;
        for t in 0..100 {
            assert!((-8..=6).contains(&n.error(t, 1)));
            assert_eq!(n.error(t, 1), n.error(t, 1));
        }
        n.delay_ticks = 241;
        assert!(n.validate().is_err());
        n.delay_ticks = 3;
        n.bias_counts = i64::MIN;
        assert!(n.validate().is_err());
    }
}
