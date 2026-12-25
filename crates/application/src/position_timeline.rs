//! Bounded editable joint targets, sampled at exact native physics ticks.
//! A timeline is not a state recording, hardware command, or CAD edit.
use crate::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    assembly_3d::{JointKind, MAX_POSITION_DRIVES, PositionDrive},
    native_3d::EPISODE_STEPS,
};
use serde::{Deserialize, Serialize};
use std::{
    io::{Read, Write},
    path::Path,
};

pub const MAX_KEYFRAMES: usize = 64;
const MAX_FILE_BYTES: u64 = 256 * 1024;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct MotorRecord {
    target: f64,
    stiffness: f64,
    damping: f64,
    max_effort: f64,
}

impl From<PositionDrive> for MotorRecord {
    fn from(d: PositionDrive) -> Self {
        Self {
            target: d.target,
            stiffness: d.stiffness,
            damping: d.damping,
            max_effort: d.max_effort,
        }
    }
}
impl From<MotorRecord> for PositionDrive {
    fn from(d: MotorRecord) -> Self {
        Self {
            target: d.target,
            stiffness: d.stiffness,
            damping: d.damping,
            max_effort: d.max_effort,
        }
    }
}
impl MotorRecord {
    fn same_parameters(self, other: Self) -> bool {
        self.stiffness == other.stiffness
            && self.damping == other.damping
            && self.max_effort == other.max_effort
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Keyframe {
    tick: u32,
    targets: Vec<Option<MotorRecord>>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PositionTimeline {
    version: u32,
    source_sha256: Option<String>,
    joint_names: Vec<String>,
    frames: Vec<Keyframe>,
}

impl PositionTimeline {
    pub fn new(
        input: &AssemblySnapshot,
        commands: &[Option<PositionDrive>],
    ) -> Result<Self, String> {
        let timeline = Self {
            version: 1,
            source_sha256: input.saved_sha256.clone(),
            joint_names: input.joints.iter().map(|(name, _)| name.clone()).collect(),
            frames: vec![Keyframe {
                tick: 0,
                targets: commands.iter().map(|d| d.map(MotorRecord::from)).collect(),
            }],
        };
        timeline.validate_for(input)?;
        Ok(timeline)
    }

    pub fn append(
        &mut self,
        input: &AssemblySnapshot,
        tick: u32,
        commands: &[Option<PositionDrive>],
    ) -> Result<(), String> {
        if self.frames.len() >= MAX_KEYFRAMES {
            return Err("Timeline is limited to 64 keyframes.".into());
        }
        let mut draft = self.clone();
        draft.frames.push(Keyframe {
            tick,
            targets: commands.iter().map(|d| d.map(MotorRecord::from)).collect(),
        });
        draft.validate_for(input)?;
        *self = draft;
        Ok(())
    }

    pub fn remove_last(&mut self) {
        if self.frames.len() > 1 {
            self.frames.pop();
        }
    }

    pub fn ticks(&self) -> impl Iterator<Item = u32> + '_ {
        self.frames.iter().map(|f| f.tick)
    }
    pub fn len(&self) -> usize {
        self.frames.len()
    }
    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }
    pub fn last_tick(&self) -> u32 {
        self.frames.last().map_or(0, |f| f.tick)
    }
    pub fn can_play(&self) -> bool {
        self.frames.len() >= 2
    }

    /// Change authored playback speed without altering keyframe targets,
    /// motor gains, effort limits, source identity or the native solver rate.
    /// 100% is unchanged; 50% doubles duration; 200% halves it.
    /// Round each authored time once, rejecting collapsed or out-of-range ticks.
    pub fn retimed(&self, input: &AssemblySnapshot, tempo_percent: u32) -> Result<Self, String> {
        self.validate_for(input)?;
        if !(50..=200).contains(&tempo_percent) {
            return Err("Timeline tempo must be 50–200 percent.".into());
        }
        if !self.can_play() {
            return Err("Capture at least two keyframes before retiming.".into());
        }
        let mut result = self.clone();
        let divisor = u64::from(tempo_percent);
        for f in &mut result.frames {
            let tick = (u64::from(f.tick) * 100 + divisor / 2) / divisor;
            if tick > u64::from(EPISODE_STEPS) {
                return Err("Retimed timeline exceeds the 30-second episode limit.".into());
            }
            f.tick = tick as u32;
        }
        if result.frames.windows(2).any(|w| w[0].tick >= w[1].tick) {
            return Err(
                "Tempo would collapse distinct keyframes into the same solver tick.".into(),
            );
        }
        if result.last_tick() < 2 {
            return Err("Retimed motion must cover at least two solver ticks.".into());
        }
        result.validate_for(input)?;
        Ok(result)
    }

    fn bound_to(&self, input: &AssemblySnapshot) -> bool {
        self.source_sha256 == input.saved_sha256
            && self.joint_names.len() == input.joints.len()
            && self
                .joint_names
                .iter()
                .zip(&input.joints)
                .all(|(name, (other, _))| name == other)
    }

    pub fn validate_for(&self, input: &AssemblySnapshot) -> Result<(), String> {
        if self.version != 1 || !self.bound_to(input) {
            return Err("Timeline refers to another saved CAD revision or joint layout.".into());
        }
        if self.frames.is_empty()
            || self.frames.len() > MAX_KEYFRAMES
            || self.frames[0].tick != 0
            || self.frames.windows(2).any(|w| w[0].tick >= w[1].tick)
            || self.last_tick() > EPISODE_STEPS
        {
            return Err("Timeline must start at tick zero, have increasing times, and last at most 30 seconds.".into());
        }
        // The native position mode is intentionally open-chain only.
        let mut parents: Vec<_> = (0..input.bodies.len()).collect();
        let root = |ids: &[usize], mut i: usize| {
            while ids[i] != i {
                i = ids[i];
            }
            i
        };
        for (_, joint) in &input.joints {
            let [a, b] = joint.endpoints;
            if a >= parents.len() || b >= parents.len() {
                return Err("Invalid timeline assembly endpoints.".into());
            }
            let (a, b) = (root(&parents, a), root(&parents, b));
            if a == b {
                return Err("Position timelines require an open-chain assembly.".into());
            }
            parents[b] = a;
        }
        let first = &self.frames[0].targets;
        let count = first.iter().flatten().count();
        if count == 0 || count > MAX_POSITION_DRIVES {
            return Err("Enable between one and eight position motors.".into());
        }
        for frame in &self.frames {
            if frame.targets.len() != input.joints.len() {
                return Err("Timeline joint table has the wrong length.".into());
            }
            for (i, (record, initial)) in frame.targets.iter().zip(first).enumerate() {
                match (record,initial){
                    (None,None)=>{},
                    (Some(record),Some(initial)) if record.same_parameters(*initial)
                        && PositionDrive::from(*record).is_valid_for(input.joints[i].1.kind)=>{},
                    _=>return Err("Keep the same enabled joints and motor gains at every keyframe; targets must be within joint limits.".into()),
                }
            }
        }
        Ok(())
    }

    /// A validated timeline is sampled by fixed integer tick, never wall time.
    /// Unrestricted hinges take the shortest path; limited hinges and slides
    /// interpolate within their allowed coordinate range.
    pub fn sample_at(
        &self,
        input: &AssemblySnapshot,
        tick: u32,
    ) -> Result<Vec<Option<PositionDrive>>, String> {
        if !self.bound_to(input) || tick > self.last_tick() || self.frames.is_empty() {
            return Err("Timeline sample is outside the active assembly or duration.".into());
        }
        let right = self.frames.partition_point(|frame| frame.tick < tick);
        let hi = self.frames.get(right).ok_or("Missing timeline sample.")?;
        if hi.targets.len() != input.joints.len() {
            return Err("Timeline sample has the wrong joint count.".into());
        }
        if hi.tick == tick {
            return Ok(hi
                .targets
                .iter()
                .map(|d| d.map(PositionDrive::from))
                .collect());
        }
        let lo = &self.frames[right.checked_sub(1).ok_or("Missing initial keyframe.")?];
        if lo.tick >= tick || hi.tick <= tick || lo.targets.len() != input.joints.len() {
            return Err("Timeline interpolation interval is invalid.".into());
        }
        let fraction = f64::from(tick - lo.tick) / f64::from(hi.tick - lo.tick);
        Ok(lo
            .targets
            .iter()
            .zip(&hi.targets)
            .enumerate()
            .map(|(i, (a, b))| {
                let (a, b) = ((*a)?, (*b)?);
                let mut command = PositionDrive::from(a);
                let delta = b.target - a.target;
                command.target = if matches!(
                    input.joints[i].1.kind,
                    JointKind::Revolute { radians: None }
                ) {
                    let pi = std::f64::consts::PI;
                    let delta = (delta + pi).rem_euclid(2.0 * pi) - pi;
                    (a.target + delta * fraction + pi).rem_euclid(2.0 * pi) - pi
                } else {
                    // Clamp roundoff to the two valid endpoints.
                    (a.target + delta * fraction)
                        .clamp(a.target.min(b.target), a.target.max(b.target))
                };
                Some(command)
            })
            .collect())
    }

    /// Canonical saved command recipe, independent of the selected solver.
    /// Pair it with effective solver settings when identifying an actual replay.
    pub fn binding_json(&self, input: &AssemblySnapshot) -> Result<String, String> {
        self.validate_for(input)?;
        if !self.source_sha256.as_deref().is_some_and(valid_sha) {
            return Err("A reproducible replay requires a saved CAD fingerprint.".into());
        }
        serde_json::to_string(self).map_err(|e| e.to_string())
    }

    pub fn save_new(&self, input: &AssemblySnapshot, path: &Path) -> Result<(), String> {
        self.validate_for(input)?;
        if !self.source_sha256.as_deref().is_some_and(valid_sha) {
            return Err("Save a verified CAD assembly before saving its timeline.".into());
        }
        let bytes = serde_json::to_vec_pretty(self).map_err(|e| e.to_string())?;
        if bytes.len() as u64 > MAX_FILE_BYTES {
            return Err("Timeline file exceeds its size limit.".into());
        }
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .and_then(|mut file| file.write_all(&bytes))
            .map_err(|e| e.to_string())
    }

    pub fn load(input: &AssemblySnapshot, path: &Path) -> Result<Self, String> {
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(MAX_FILE_BYTES + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| e.to_string())?;
        if bytes.len() as u64 > MAX_FILE_BYTES {
            return Err("Timeline file exceeds its size limit.".into());
        }
        let timeline: Self = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
        if !timeline.source_sha256.as_deref().is_some_and(valid_sha) {
            return Err("Timeline lacks a verified CAD fingerprint.".into());
        }
        timeline.validate_for(input)?;
        Ok(timeline)
    }
}

fn valid_sha(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|c| c.is_ascii_hexdigit())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::native_assembly::{demo, four_bar_demo};
    fn commands(hinge: f64, slide: f64) -> Vec<Option<PositionDrive>> {
        vec![
            None,
            Some(PositionDrive {
                target: hinge,
                stiffness: 120.,
                damping: 8.,
                max_effort: 15.,
            }),
            Some(PositionDrive {
                target: slide,
                stiffness: 200.,
                damping: 20.,
                max_effort: 30.,
            }),
        ]
    }

    #[test]
    fn interpolates_deterministically_and_replays_two_joints() {
        let input = demo();
        let mut timeline = PositionTimeline::new(&input, &commands(0., 0.)).unwrap();
        timeline.append(&input, 240, &commands(0.6, 0.1)).unwrap();
        timeline.append(&input, 480, &commands(-0.3, -0.1)).unwrap();
        let mid = timeline.sample_at(&input, 120).unwrap();
        assert!((mid[1].unwrap().target - 0.3).abs() < 1e-12);
        assert!((mid[2].unwrap().target - 0.05).abs() < 1e-12);
        assert_eq!(
            timeline.sample_at(&input, 480).unwrap(),
            commands(-0.3, -0.1)
        );
        assert!(timeline.sample_at(&input, 481).is_err());
        let run = || {
            let mut world = input.start(true, 0.6).unwrap();
            world
                .configure_position_drives(&timeline.sample_at(&input, 0).unwrap())
                .unwrap();
            let mut frames = Vec::new();
            for tick in 1..=timeline.last_tick() {
                world
                    .configure_position_drives(&timeline.sample_at(&input, tick).unwrap())
                    .unwrap();
                world.step().unwrap();
                frames.push(world.frame());
            }
            frames
        };
        let a = run();
        assert_eq!(a, run());
        assert_eq!(a[239].position_drives[1].unwrap().command.target, 0.6);
        assert!(a[239].joint_coordinate[1] > 0.35);
        assert!(a[479].joint_coordinate[1] < -0.1);
        assert!(a[479].joint_coordinate[2] < -0.06);
        println!(
            "timeline hinge at keyframes {:.5}, {:.5}; slider {:.5}, {:.5}",
            a[239].joint_coordinate[1],
            a[479].joint_coordinate[1],
            a[239].joint_coordinate[2],
            a[479].joint_coordinate[2]
        );
    }

    #[test]
    fn unrestricted_hinge_interpolates_across_angle_wrap() {
        let mut input = demo();
        input.joints[1].1.kind = JointKind::Revolute { radians: None };
        let start = 179.0_f64.to_radians();
        let end = (-179.0_f64).to_radians();
        let mut t = PositionTimeline::new(&input, &commands(start, 0.)).unwrap();
        t.append(&input, 240, &commands(end, 0.)).unwrap();
        let mid = t.sample_at(&input, 120).unwrap()[1].unwrap().target;
        assert!((mid.abs() - std::f64::consts::PI).abs() < 1e-12);
        assert_eq!(t.sample_at(&input, 240).unwrap()[1].unwrap().target, end);
    }

    #[test]
    fn retime_preserves_targets_gains_and_bounds_with_integer_ticks() {
        let input = demo();
        let mut t = PositionTimeline::new(&input, &commands(0., 0.)).unwrap();
        t.append(&input, 120, &commands(0.6, 0.05)).unwrap();
        t.append(&input, 480, &commands(-0.3, -0.1)).unwrap();
        let original = t.clone();
        let slow = t.retimed(&input, 75).unwrap();
        let fast = t.retimed(&input, 125).unwrap();
        assert_eq!(slow.ticks().collect::<Vec<_>>(), vec![0, 160, 640]);
        assert_eq!(fast.ticks().collect::<Vec<_>>(), vec![0, 96, 384]);
        assert_eq!(t.retimed(&input, 100).unwrap(), original);
        for i in 0..t.frames.len() {
            assert_eq!(slow.frames[i].targets, t.frames[i].targets);
            assert_eq!(fast.frames[i].targets, t.frames[i].targets);
        }
        assert_eq!(
            slow.sample_at(&input, 80).unwrap(),
            t.sample_at(&input, 60).unwrap()
        );
        assert_eq!(
            fast.sample_at(&input, 48).unwrap(),
            t.sample_at(&input, 60).unwrap()
        );
        assert_eq!(t, original);
        assert!(t.retimed(&input, 49).is_err());
        assert!(t.retimed(&input, 201).is_err());
        let mut dense = PositionTimeline::new(&input, &commands(0., 0.)).unwrap();
        dense.append(&input, 1, &commands(0.1, 0.)).unwrap();
        dense.append(&input, 2, &commands(0.2, 0.)).unwrap();
        assert!(dense.retimed(&input, 200).is_err());
        let mut long = PositionTimeline::new(&input, &commands(0., 0.)).unwrap();
        long.append(&input, 7200, &commands(0.1, 0.)).unwrap();
        assert!(long.retimed(&input, 50).is_err());
        assert_eq!(long.last_tick(), 7200);
    }

    #[test]
    fn rejects_invalid_capture_without_changing_existing_keyframes() {
        let input = demo();
        let mut t = PositionTimeline::new(&input, &commands(0., 0.)).unwrap();
        let before = t.clone();
        assert!(t.append(&input, 0, &commands(0.5, 0.1)).is_err());
        assert!(t.append(&input, 240, &commands(2., 0.1)).is_err());
        assert!(t.append(&input, 7201, &commands(0.5, 0.1)).is_err());
        let mut bad = commands(0.5, 0.1);
        bad[1].as_mut().unwrap().max_effort = 10.;
        assert!(t.append(&input, 240, &bad).is_err());
        bad[1] = None;
        assert!(t.append(&input, 240, &bad).is_err());
        assert_eq!(t, before);
        let loop_input = four_bar_demo();
        assert!(
            PositionTimeline::new(&loop_input, &[commands(0., 0.)[1], None, None, None]).is_err()
        );
    }

    #[test]
    fn saved_timeline_is_revision_bound_and_refuses_overwrites() {
        let mut input = demo();
        input.saved_sha256 = Some("a".repeat(64));
        let mut t = PositionTimeline::new(&input, &commands(0., 0.)).unwrap();
        t.append(&input, 240, &commands(0.5, 0.1)).unwrap();
        let path =
            std::env::temp_dir().join(format!("mecha-timeline-{}.json", uuid::Uuid::new_v4()));
        t.save_new(&input, &path).unwrap();
        assert!(t.save_new(&input, &path).is_err());
        assert_eq!(PositionTimeline::load(&input, &path).unwrap(), t);
        input.saved_sha256 = Some("b".repeat(64));
        assert!(PositionTimeline::load(&input, &path).is_err());
        std::fs::remove_file(path).unwrap();
    }
}
