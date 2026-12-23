//! Ideal absolute joint encoders. No hardware, noise, or estimated velocity.
use crate::{
    assembly_3d::{Frame, JointKind},
    native_3d::EPISODE_STEPS,
};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Resolution {
    Rotary { counts_per_turn: u32 },
    Linear { metres_per_count: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EncoderMount {
    pub joint_index: usize,
    pub resolution: Resolution,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EncoderSample {
    pub tick: u32,
    pub count: i64,
    /// Rotary: radians in [0, 2π); linear: signed metres.
    pub position: f64,
}

impl EncoderMount {
    pub fn validate(self, kind: JointKind) -> Result<(), &'static str> {
        match (self.resolution, kind) {
            (Resolution::Rotary { counts_per_turn }, JointKind::Revolute { .. })
                if (2..=1_048_576).contains(&counts_per_turn) =>
            {
                Ok(())
            }
            (Resolution::Linear { metres_per_count }, JointKind::Prismatic { .. })
                if (0.000001..=0.1).contains(&metres_per_count) =>
            {
                Ok(())
            }
            _ => Err("Invalid encoder resolution or incompatible joint type."),
        }
    }

    pub fn observe(self, kind: JointKind, frame: &Frame) -> Result<EncoderSample, &'static str> {
        self.validate(kind)?;
        if frame.ticks > EPISODE_STEPS {
            return Err("Encoder tick exceeds the episode bound.");
        }
        let q = *frame
            .joint_coordinate
            .get(self.joint_index)
            .ok_or("Encoder joint missing.")?;
        if !q.is_finite() || q.abs() > 1000.0 {
            return Err("Encoder joint position is outside the supported numeric range.");
        }
        let (count, position) = match self.resolution {
            Resolution::Rotary { counts_per_turn } => {
                let n = i64::from(counts_per_turn);
                let count = ((q.rem_euclid(TAU) / TAU * n as f64).round() as i64).rem_euclid(n);
                (count, count as f64 * TAU / n as f64)
            }
            Resolution::Linear { metres_per_count } => {
                let count = (q / metres_per_count).round() as i64;
                (count, count as f64 * metres_per_count)
            }
        };
        Ok(EncoderSample {
            tick: frame.ticks,
            count,
            position,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly_3d::Frame;
    fn frame(q: f64) -> Frame {
        Frame {
            drive: None,
            position_drives: vec![],
            ticks: 5,
            bodies: vec![],
            body_velocity: vec![],
            joint_coordinate: vec![q],
            active_contacts: 0,
            closed_loop: None,
        }
    }
    #[test]
    fn rotary_wraps_and_quantizes_across_zero() {
        let m = EncoderMount {
            joint_index: 0,
            resolution: Resolution::Rotary {
                counts_per_turn: 1024,
            },
        };
        let kind = JointKind::Revolute { radians: None };
        for (angle, expected) in [
            (0.0, 0),
            (TAU / 4.0, 256),
            (-TAU / 4.0, 768),
            (-0.001, 0),
            (TAU - 0.001, 0),
            (TAU / 2.0, 512),
            (-TAU / 2.0, 512),
        ] {
            let s = m.observe(kind, &frame(angle)).unwrap();
            assert_eq!(s.count, expected);
            assert_eq!(s.tick, 5);
            assert!((0.0..TAU).contains(&s.position));
        }
    }
    #[test]
    fn linear_signed_quantization() {
        let m = EncoderMount {
            joint_index: 0,
            resolution: Resolution::Linear {
                metres_per_count: 0.0001,
            },
        };
        let kind = JointKind::Prismatic { metres: None };
        for (q, expected) in [(0.00004, 0), (0.00127, 13), (-0.00127, -13)] {
            let s = m.observe(kind, &frame(q)).unwrap();
            assert_eq!(s.count, expected);
            assert!((s.position - q).abs() <= 0.00005);
        }
    }
    #[test]
    fn rejects_invalid_mounts_and_samples() {
        let m = EncoderMount {
            joint_index: 0,
            resolution: Resolution::Rotary {
                counts_per_turn: 1024,
            },
        };
        let kind = JointKind::Revolute { radians: None };
        assert!(m.observe(JointKind::Fixed, &frame(0.0)).is_err());
        assert!(m.observe(kind, &frame(f64::NAN)).is_err());
        assert!(
            EncoderMount {
                joint_index: 1,
                ..m
            }
            .observe(kind, &frame(0.0))
            .is_err()
        );
        assert!(
            EncoderMount {
                resolution: Resolution::Rotary { counts_per_turn: 0 },
                ..m
            }
            .validate(kind)
            .is_err()
        );
        assert!(
            EncoderMount {
                resolution: Resolution::Linear {
                    metres_per_count: f64::NAN
                },
                ..m
            }
            .validate(JointKind::Prismatic { metres: None })
            .is_err()
        );
    }
}
