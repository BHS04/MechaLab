//! Deterministic association of articulated run and sensor samples.
//! The chain binds the exported row history, not unrounded solver internals.
use mecha_application::native_assembly::{AssemblySnapshot, SolverProfile, SolverSettings};
use sha2::{Digest, Sha256};

#[derive(Clone, Debug)]
pub(crate) struct SampleBinding {
    pub engine: SolverProfile,
    pub settings_sha256: String,
    pub sample_sha256: String,
    pub tick: Option<u32>,
    previous_sample_sha256: Option<String>,
}

impl SampleBinding {
    pub fn new(
        input: &AssemblySnapshot,
        floor: bool,
        friction: f64,
        engine: SolverProfile,
    ) -> Result<Self, String> {
        if engine.is_legacy() {
            return Err("Original recordings use the existing legacy schema.".into());
        }
        let settings = SolverSettings::from_snapshot(input, floor, friction, engine)?;
        let settings_sha256 = format!("{:x}", Sha256::digest(settings.binding_json()?.as_bytes()));
        let mut seed = Sha256::new();
        seed.update(b"mechalab-articulated-recording-v2\0");
        seed.update(settings_sha256.as_bytes());
        Ok(Self {
            engine,
            settings_sha256,
            sample_sha256: format!("{:x}", seed.finalize()),
            tick: None,
            previous_sample_sha256: None,
        })
    }

    pub fn advance(&mut self, tick: u32, row: &str) {
        // All callers append exactly one post-step row, including authored tick zero.
        let mut hash = Sha256::new();
        hash.update(self.sample_sha256.as_bytes());
        hash.update(b"\0");
        hash.update(row.as_bytes());
        self.previous_sample_sha256 = Some(std::mem::replace(
            &mut self.sample_sha256,
            format!("{:x}", hash.finalize()),
        ));
        self.tick = Some(tick);
    }

    pub fn matches(&self, next: Option<&Self>, tick: u32) -> bool {
        next.is_some_and(|b| {
            b.engine == self.engine
                && b.settings_sha256 == self.settings_sha256
                && b.tick == Some(tick)
                && self.tick.and_then(|t| t.checked_add(1)) == Some(tick)
                && b.previous_sample_sha256.as_deref() == Some(self.sample_sha256.as_str())
        })
    }

    pub fn sensor_suffix(&self) -> String {
        format!(
            ",2,{},{},{}",
            self.engine.engine(),
            self.settings_sha256,
            self.sample_sha256
        )
    }
}

pub(crate) const SENSOR_HEADER: &str = ",recording_schema,articulated_solver_profile,effective_solver_settings_sha256,simulation_sample_sha256";

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn different_history_cannot_share_later_sample_identity() {
        let mut input = mecha_application::native_assembly::demo();
        input.saved_sha256 = Some("a".repeat(64));
        for (i, body) in input.bodies.iter_mut().enumerate() {
            body.id = Some(uuid::Uuid::from_u128(i as u128 + 1));
        }
        let mut a =
            SampleBinding::new(&input, false, 0.4, SolverProfile::ArticulatedMotors).unwrap();
        let mut b = a.clone();
        a.advance(0, "same-zero");
        b.advance(0, "same-zero");
        assert_eq!(a.sample_sha256, b.sample_sha256);
        a.advance(1, "target A");
        b.advance(1, "target B");
        let previous_a = a.clone();
        a.advance(2, "same later row");
        b.advance(2, "same later row");
        assert_ne!(a.sample_sha256, b.sample_sha256);
        assert!(previous_a.matches(Some(&a), 2));
        assert!(!previous_a.matches(Some(&b), 2));
        let other =
            SampleBinding::new(&input, false, 0.4, SolverProfile::ArticulatedPassive).unwrap();
        assert!(!a.matches(Some(&other), 2));
        assert!(!a.matches(Some(&b), 1));
    }
}
