//! Synchronized, bounded absolute encoder trace for a single simulation run.
use super::{
    encoder_measurement::{EncoderErrorProfile, MeasuredEncoders},
    recording_binding::{SENSOR_HEADER, SampleBinding},
};
use mecha_application::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    assembly_3d::{Frame, JointKind},
    native_3d::STEP_S,
    virtual_encoder::{EncoderMount, EncoderSample, Resolution},
};
use std::{fmt::Write as _, io::Write as _, path::Path};

pub const MAX_ENCODERS: usize = 8;

pub struct EncoderRecording {
    mounts: Vec<EncoderMount>,
    kinds: Vec<JointKind>,
    identity: Vec<String>,
    binding: Option<SampleBinding>,
    csv: String,
    pub latest: Vec<EncoderSample>,
    pub samples: usize,
    pub error: Option<String>,
    pub(crate) measured: Option<MeasuredEncoders>,
}

impl EncoderRecording {
    pub fn new(
        input: &AssemblySnapshot,
        mounts: Vec<EncoderMount>,
        frame: &Frame,
        floor: bool,
        friction: f64,
    ) -> Result<Self, String> {
        Self::new_bound(input, mounts, frame, floor, friction, None)
    }
    pub(crate) fn new_bound(
        input: &AssemblySnapshot,
        mut mounts: Vec<EncoderMount>,
        frame: &Frame,
        floor: bool,
        friction: f64,
        binding: Option<&SampleBinding>,
    ) -> Result<Self, String> {
        if binding.is_some_and(|b| b.tick != Some(frame.ticks)) {
            return Err("Encoder recording binding does not match the current tick.".into());
        }
        mounts.sort_by_key(|m| m.joint_index);
        if mounts.is_empty()
            || mounts.len() > MAX_ENCODERS
            || mounts
                .windows(2)
                .any(|w| w[0].joint_index == w[1].joint_index)
        {
            return Err("Select one to eight distinct movable joints.".into());
        }
        let mut kinds = Vec::new();
        let mut identity = Vec::new();
        let mut mass_context = String::new();
        for (i, b) in input.bodies.iter().enumerate() {
            if i > 0 {
                mass_context.push(';');
            }
            if let Some(m) = b.input.mass_kg {
                let _ = write!(mass_context, "{m:.12}");
            }
        }
        for m in &mounts {
            let (_, j) = input
                .joints
                .get(m.joint_index)
                .ok_or("Encoder joint no longer exists.")?;
            m.validate(j.kind)?;
            kinds.push(j.kind);
            let resolution = match m.resolution {
                Resolution::Rotary { counts_per_turn } => format!("rotary,{counts_per_turn},,rad"),
                Resolution::Linear { metres_per_count } => {
                    format!("linear,,{metres_per_count:.12},m")
                }
            };
            let endpoint = |idx: usize| {
                input
                    .bodies
                    .get(idx)
                    .and_then(|b| b.id)
                    .map(|u| u.to_string())
                    .unwrap_or_default()
            };
            identity.push(format!(
                ",{},{},{},{},{},{floor},{friction:.12},{mass_context},{resolution}",
                input.saved_sha256.as_deref().unwrap_or(""),
                m.joint_index + 1,
                endpoint(j.endpoints[0]),
                endpoint(j.endpoints[1]),
                input.collision_mode().csv_name()
            ));
        }
        let mut rec = Self {
            mounts,kinds,identity,
            binding: binding.cloned(),
            csv: "tick,time_s,source_sha256,joint_index,body_a_uuid,body_b_uuid,collision_model,floor_enabled,friction,body_masses_kg_semicolon,encoder_mode,counts_per_turn,metres_per_count,position_unit,count,position\n".into(),
            latest:vec![],samples:0,error:None,measured:None,
        };
        if binding.is_some() {
            rec.csv.pop();
            rec.csv.push_str(SENSOR_HEADER);
            rec.csv.push('\n');
        }
        rec.append(frame, binding)?;
        Ok(rec)
    }
    pub(crate) fn configure_errors(
        &mut self,
        profile: Option<EncoderErrorProfile>,
    ) -> Result<(), String> {
        if self.samples != 1
            || self.error.is_some()
            || self.binding.as_ref().and_then(|b| b.tick) != Some(0)
        {
            return Err("Configure encoder measurement errors at a bound reset tick.".into());
        }
        let prepared = profile
            .map(|p| {
                MeasuredEncoders::new(
                    p,
                    &self.mounts,
                    &self.latest,
                    &self.identity,
                    self.binding.as_ref().unwrap(),
                )
            })
            .transpose()?;
        self.measured = prepared;
        Ok(())
    }
    pub(crate) fn error_profile(&self) -> Option<EncoderErrorProfile> {
        self.measured.as_ref().map(MeasuredEncoders::profile)
    }
    pub(crate) fn save_measured_new(&self, path: &Path) -> std::io::Result<()> {
        let m = self
            .measured
            .as_ref()
            .ok_or_else(|| std::io::Error::other("No measured encoder stream"))?;
        if m.error.is_some() || self.error.is_some() || m.samples != self.samples {
            return Err(std::io::Error::other(
                "Measured encoder stream incomplete; reset and replay",
            ));
        }
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(m.csv.as_bytes())
    }
    pub fn mounts(&self) -> &[EncoderMount] {
        &self.mounts
    }
    pub fn observe(&mut self, frame: &Frame) {
        self.observe_bound(frame, None);
    }
    pub(crate) fn observe_bound(&mut self, frame: &Frame, binding: Option<&SampleBinding>) {
        if self.error.is_some() {
            return;
        }
        if self
            .binding
            .as_ref()
            .is_some_and(|b| !b.matches(binding, frame.ticks))
            || (self.binding.is_none() && binding.is_some())
        {
            self.error = Some(
                "Encoder observation does not match the bound simulation tick or settings.".into(),
            );
            return;
        }
        if let Err(e) = self.append(frame, binding) {
            self.error = Some(e);
        }
    }
    fn append(&mut self, frame: &Frame, binding: Option<&SampleBinding>) -> Result<(), String> {
        if self
            .latest
            .first()
            .is_some_and(|s| s.tick.checked_add(1) != Some(frame.ticks))
        {
            return Err("Encoder trace stopped: missing or repeated tick.".into());
        }
        let next = self
            .mounts
            .iter()
            .zip(&self.kinds)
            .map(|(m, k)| m.observe(*k, frame))
            .collect::<Result<Vec<_>, _>>()?;
        for (s, id) in next.iter().zip(&self.identity) {
            let _ = write!(
                self.csv,
                "{},{:.12}{},{},{:.12}",
                s.tick,
                f64::from(s.tick) * STEP_S,
                id,
                s.count,
                s.position
            );
            if let Some(b) = binding {
                self.csv.push_str(&b.sensor_suffix());
            }
            self.csv.push('\n');
        }
        if let Some(m) = &mut self.measured {
            if let Some(b) = binding {
                m.observe(&self.mounts, &next, &self.identity, b);
            } else {
                m.error = Some("Missing bound encoder measurement".into());
            }
        }
        self.binding = binding.cloned();
        self.latest = next;
        self.samples += 1;
        Ok(())
    }
    pub fn save_new(&self, path: &Path) -> std::io::Result<()> {
        if self.binding.is_some() && self.error.is_some() {
            return Err(std::io::Error::other(
                "Bound recording stopped on a sensor error; reset and replay.",
            ));
        }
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

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::native_assembly::demo;
    #[test]
    fn two_encoders_same_tick_sorted_and_fail_closed_on_gap() {
        let mut input = demo();
        input.saved_sha256 = Some("a".repeat(64));
        let mut world = input.start(true, 0.6).unwrap();
        let r = EncoderMount {
            joint_index: 1,
            resolution: Resolution::Rotary {
                counts_per_turn: 1024,
            },
        };
        let l = EncoderMount {
            joint_index: 2,
            resolution: Resolution::Linear {
                metres_per_count: 0.0001,
            },
        };
        let mut rec = EncoderRecording::new(&input, vec![l, r], &world.frame(), true, 0.6).unwrap();
        assert_eq!(rec.mounts(), &[r, l]);
        assert_eq!(rec.latest.len(), 2);
        world.step().unwrap();
        rec.observe(&world.frame());
        assert_eq!(rec.samples, 2);
        let rows = rec
            .csv()
            .lines()
            .map(|x| x.split(',').collect::<Vec<_>>())
            .collect::<Vec<_>>();
        assert_eq!(rows.len(), 5);
        assert!(rows.iter().all(|row| row.len() == 16));
        assert_eq!(rows[1][2], "a".repeat(64));
        assert_eq!(rows[1][3], "2");
        assert_eq!(rows[2][3], "3");
        assert_eq!(rows[3][0], rows[4][0]);
        let path = std::env::temp_dir().join(format!("mecha-encoder-{}.csv", uuid::Uuid::new_v4()));
        rec.save_new(&path).unwrap();
        assert!(rec.save_new(&path).is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), rec.csv());
        std::fs::remove_file(path).unwrap();
        world.step().unwrap();
        world.step().unwrap();
        rec.observe(&world.frame());
        assert!(rec.error.is_some());
        assert_eq!(rec.samples, 2);
        assert!(EncoderRecording::new(&input, vec![r, r], &world.frame(), true, 0.6).is_err());
    }
}
