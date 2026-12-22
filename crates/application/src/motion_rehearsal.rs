//! Bounded single-joint rehearsal using a planar rigid arm and a conventional servo.
//! No project edits, geometry collisions, device commands, or ROS access.
pub const DT_S: f64 = 1.0 / 240.0;
pub const STOP_DEG: f64 = 65.0;
const SETTLE_S: f64 = 0.35;
const RATE_DEG_S: f64 = 220.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyPose {
    pub degrees: f64,
    pub duration_s: f64,
}

pub const CUPCAKE_WAVE: [KeyPose; 4] = [
    KeyPose {
        degrees: 52.0,
        duration_s: 0.70,
    },
    KeyPose {
        degrees: 26.0,
        duration_s: 0.50,
    },
    KeyPose {
        degrees: 52.0,
        duration_s: 0.50,
    },
    KeyPose {
        degrees: 0.0,
        duration_s: 0.80,
    },
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arm {
    pub mass_kg: f64,
    pub length_m: f64,
    pub torque_limit_nm: f64,
}

impl Default for Arm {
    fn default() -> Self {
        Self {
            mass_kg: 0.035,
            length_m: 0.12,
            torque_limit_nm: 0.14,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub elapsed_s: f64,
    pub target_deg: f64,
    pub angle_deg: f64,
    pub applied_torque_nm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Rehearsal {
    pub frames: Vec<Frame>,
    pub peak_error_deg: f64,
    pub final_error_deg: f64,
    pub peak_torque_nm: f64,
    pub torque_limited_steps: usize,
    pub rate_limited_steps: usize,
    pub hard_stop_steps: usize,
}

impl Rehearsal {
    pub fn duration_s(&self) -> f64 {
        self.frames.last().map_or(0.0, |f| f.elapsed_s)
    }

    pub fn frame_at(&self, elapsed_s: f64) -> Frame {
        let n = ((elapsed_s / DT_S).round() as usize).min(self.frames.len() - 1);
        self.frames[n]
    }
}

/// Start hanging down at rest; ease between requested key poses. This fixed
/// integral is a small rigid-arm approximation, not servo characterization.
pub fn rehearse(arm: Arm, plan: &[KeyPose]) -> Result<Rehearsal, &'static str> {
    if !(0.015..=0.15).contains(&arm.mass_kg)
        || !(0.06..=0.2).contains(&arm.length_m)
        || !(0.005..=0.25).contains(&arm.torque_limit_nm)
    {
        return Err("Arm mass, length, or torque limit is outside the rehearsal range.");
    }
    if !(1..=8).contains(&plan.len()) {
        return Err("Choose between 1 and 8 key poses.");
    }
    let mut knots = vec![(0., 0.)];
    for pose in plan {
        if !(-STOP_DEG..=STOP_DEG).contains(&pose.degrees) {
            return Err("A key pose exceeds the ±65° test joint limits.");
        }
        if !(0.10..=2.50).contains(&pose.duration_s) {
            return Err("Each pose duration must be between 0.10 and 2.50 seconds.");
        }
        knots.push((
            knots.last().unwrap().0 + pose.duration_s,
            pose.degrees.to_radians(),
        ));
    }
    let (motion_end, final_target) = *knots.last().unwrap();
    let steps = ((motion_end + SETTLE_S) / DT_S).ceil() as usize;
    let inertia = arm.mass_kg * arm.length_m.powi(2) / 3.0;
    let gravity_lever = arm.mass_kg * 9.81 * arm.length_m / 2.0;
    let stop = STOP_DEG.to_radians();
    let rate = RATE_DEG_S.to_radians();
    let mut angle = 0.0_f64;
    let mut speed = 0.0;
    let mut segment = 0;
    let mut result = Rehearsal {
        frames: vec![Frame {
            elapsed_s: 0.0,
            target_deg: 0.0,
            angle_deg: 0.0,
            applied_torque_nm: 0.0,
        }],
        peak_error_deg: 0.0,
        final_error_deg: 0.0,
        peak_torque_nm: 0.0,
        torque_limited_steps: 0,
        rate_limited_steps: 0,
        hard_stop_steps: 0,
    };
    for tick in 1..=steps {
        let t = tick as f64 * DT_S;
        while segment + 1 < knots.len() - 1 && t > knots[segment + 1].0 {
            segment += 1;
        }
        let (a, start) = knots[segment];
        let (b, end) = knots[segment + 1];
        let u = ((t - a) / (b - a)).clamp(0.0, 1.0);
        let target = start + (end - start) * u * u * (3.0 - 2.0 * u);
        // PD with model gravity compensation, then explicitly limited torque.
        let request = 0.14 * (target - angle) - 0.012 * speed + gravity_lever * angle.sin();
        let torque = request.clamp(-arm.torque_limit_nm, arm.torque_limit_nm);
        result.torque_limited_steps += usize::from(torque != request);
        let next_speed =
            speed + DT_S * (torque - gravity_lever * angle.sin() - 0.001 * speed) / inertia;
        speed = next_speed.clamp(-rate, rate);
        result.rate_limited_steps += usize::from(next_speed != speed);
        let next_angle = angle + DT_S * speed;
        angle = next_angle.clamp(-stop, stop);
        if angle != next_angle {
            result.hard_stop_steps += 1;
            speed = 0.0;
        }
        let angle_deg = angle.to_degrees();
        let target_deg = target.to_degrees();
        result.peak_torque_nm = result.peak_torque_nm.max(torque.abs());
        result.peak_error_deg = result.peak_error_deg.max((target_deg - angle_deg).abs());
        result.frames.push(Frame {
            elapsed_s: t,
            target_deg,
            angle_deg,
            applied_torque_nm: torque,
        });
    }
    result.final_error_deg = (final_target - angle).abs().to_degrees();
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_wave_resets_and_tracks_without_hitting_joint_stops() {
        let run = rehearse(Arm::default(), &CUPCAKE_WAVE).unwrap();
        assert_eq!(run, rehearse(Arm::default(), &CUPCAKE_WAVE).unwrap());
        assert_eq!(run.frames[0].angle_deg, 0.0);
        assert!(run.frames.iter().any(|f| f.angle_deg > 43.0));
        assert_eq!(run.hard_stop_steps, 0);
        assert!(run.peak_error_deg < 12.0 && run.final_error_deg < 2.0);
    }

    #[test]
    fn heavy_arm_and_weak_servo_surface_saturation_and_lag() {
        let arm = Arm {
            mass_kg: 0.15,
            length_m: 0.20,
            torque_limit_nm: 0.015,
        };
        let run = rehearse(arm, &CUPCAKE_WAVE).unwrap();
        assert!(run.torque_limited_steps > 0 && run.peak_error_deg > 20.0);
        assert!(run.peak_torque_nm <= arm.torque_limit_nm);
    }

    #[test]
    fn rejects_nonfinite_instructions_and_out_of_bounds_keyframes() {
        for degrees in [65.01, -66.0, f64::NAN, f64::INFINITY] {
            assert!(
                rehearse(
                    Arm::default(),
                    &[KeyPose {
                        degrees,
                        duration_s: 1.0
                    }]
                )
                .is_err()
            );
        }
        assert!(
            rehearse(
                Arm::default(),
                &[KeyPose {
                    degrees: 0.0,
                    duration_s: 0.0
                }]
            )
            .is_err()
        );
        assert!(rehearse(Arm::default(), &[]).is_err());
    }
}
