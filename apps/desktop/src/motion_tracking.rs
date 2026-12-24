//! Read-only diagnostics over post-step simulated joint/motor samples.
//! No additional simulation stepping, sensor requirement or controller changes.
use eframe::egui;
use mecha_application::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    assembly_3d::{Frame, JointKind, PositionDriveSample},
    native_3d::STEP_S,
};

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct JointTracking {
    pub(crate) count: u32,
    pub(crate) sum_squared: f64,
    pub(crate) peak_abs: f64,
    pub(crate) peak_tick: u32,
    pub(crate) last_error: f64,
    pub(crate) last_tick: u32,
    pub(crate) near_effort_cap: u32,
    pub(crate) near_limit: u32,
    pub(crate) omitted: u32,
}

fn wrap(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}
fn limits(kind: JointKind) -> Option<([f64; 2], f64)> {
    match kind {
        JointKind::Revolute {
            radians: Some(range),
        } => Some((range, 1_f64.to_radians())),
        JointKind::Prismatic {
            metres: Some(range),
        } => Some((range, 0.001)),
        _ => None,
    }
}
impl JointTracking {
    pub(crate) fn rms(&self) -> f64 {
        if self.count == 0 {
            0.0
        } else {
            (self.sum_squared / f64::from(self.count)).sqrt()
        }
    }
    fn observe(&mut self, tick: u32, kind: JointKind, actual: f64, sample: PositionDriveSample) {
        let command = sample.command;
        let impulse = sample.last_solver_impulse_abs;
        let cap = sample.solver_substep_impulse_cap;
        if !actual.is_finite()
            || !command.target.is_finite()
            || !command.max_effort.is_finite()
            || command.max_effort <= 0.0
            || !impulse.is_finite()
            || impulse < 0.0
            || !cap.is_finite()
            || cap <= 0.0
        {
            self.omitted += 1;
            return;
        }
        let delta = command.target - actual;
        let error = match kind {
            JointKind::Fixed => return,
            JointKind::Revolute { .. } => wrap(delta),
            JointKind::Prismatic { .. } => delta,
        };
        if !error.is_finite() || !error.powi(2).is_finite() {
            self.omitted += 1;
            return;
        }
        self.count += 1;
        self.sum_squared += error * error;
        if self.count == 1 || error.abs() > self.peak_abs {
            self.peak_abs = error.abs();
            self.peak_tick = tick;
        }
        self.last_error = error;
        self.last_tick = tick;
        // The reported impulse is from Rapier's final small solver step,
        // not an accumulated impulse over the full 240 Hz tick.
        if impulse >= 0.95 * cap {
            self.near_effort_cap += 1;
        }
        if let Some(([lo, hi], tolerance)) = limits(kind) {
            let q = if matches!(kind, JointKind::Revolute { .. }) {
                let midpoint = (lo + hi) * 0.5;
                midpoint + wrap(actual - midpoint)
            } else {
                actual
            };
            if q <= lo + tolerance || q >= hi - tolerance {
                self.near_limit += 1;
            }
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct TrackingReview {
    kinds: Vec<JointKind>,
    pub(crate) joints: Vec<JointTracking>,
    last_tick: u32,
}
impl TrackingReview {
    pub(crate) fn new(input: &AssemblySnapshot) -> Self {
        let kinds = input.joints.iter().map(|(_, j)| j.kind).collect::<Vec<_>>();
        Self {
            joints: vec![JointTracking::default(); kinds.len()],
            kinds,
            last_tick: 0,
        }
    }

    pub(crate) fn observe(&mut self, frame: &Frame) {
        // Tick zero has no integration/impulse and must never count. Only
        // successful post-step frames are appended by the run recorder.
        if frame.ticks <= self.last_tick {
            return;
        }
        self.last_tick = frame.ticks;
        for (i, (&kind, stats)) in self.kinds.iter().zip(&mut self.joints).enumerate() {
            if let Some(Some(sample)) = frame.position_drives.get(i) {
                if let Some(actual) = frame.joint_coordinate.get(i) {
                    stats.observe(frame.ticks, kind, *actual, *sample);
                } else {
                    stats.omitted += 1;
                }
            }
        }
    }

    pub(crate) fn draw(
        &self,
        ui: &mut egui::Ui,
        input: &AssemblySnapshot,
        stale: bool,
        nudged: bool,
    ) {
        egui::CollapsingHeader::new("Motion tracking review").default_open(true).show(ui, |ui| {
            ui.weak("Current recording: commanded targets vs actual post-step solver coordinates, only while each position motor was connected. Reset or replay starts a new review.");
            if stale { ui.colored_label(egui::Color32::YELLOW, "Recorded CAD snapshot is stale."); }
            if nudged { ui.colored_label(egui::Color32::YELLOW, "Recording includes an external simulation nudge."); }
            if !self.joints.iter().any(|s| s.count > 0 || s.omitted > 0) {
                ui.label("Run or replay with position targets applied to collect tracking data.");
                return;
            }
            for (i, ((name, joint), s)) in input.joints.iter().zip(&self.joints).enumerate() {
                if s.count == 0 && s.omitted == 0 {continue;}
                let (scale, unit) = match joint.kind {
                    JointKind::Revolute { .. } => (180.0 / std::f64::consts::PI, "°"),
                    JointKind::Prismatic { .. } => (1000.0, " mm"),
                    JointKind::Fixed => continue,
                };
                ui.group(|ui| {
                    ui.strong(format!("{}. {} · {} driven ticks", i+1, name, s.count));
                    if s.count > 0 {
                        ui.label(format!("RMS {:.3}{unit}   Peak {:.3}{unit} at {:.3} s",
                            s.rms()*scale,s.peak_abs*scale,f64::from(s.peak_tick)*STEP_S));
                        ui.label(format!("Last signed error {:+.3}{unit} at {:.3} s",
                            s.last_error*scale,f64::from(s.last_tick)*STEP_S));
                        ui.label(format!("Near configured effort cap: {} / {} ticks ({:.1}%)",
                            s.near_effort_cap,s.count,100.0*f64::from(s.near_effort_cap)/f64::from(s.count)));
                        if limits(joint.kind).is_some() {
                            ui.label(format!("Near/beyond authored coordinate limit: {} / {} ticks",s.near_limit,s.count));
                        } else { ui.weak("No authored coordinate limit."); }
                    }
                    if s.omitted > 0 { ui.colored_label(egui::Color32::YELLOW,format!("{} invalid samples omitted.",s.omitted)); }
                });
            }
            ui.weak("Hinge error is the shortest signed target-minus-actual angle. Near cap means reported motor impulse ≥95% of the configured final solver-substep impulse cap. It does not measure saturation throughout the full tick. Near limit means within 1° or 1 mm of an authored boundary, or beyond it. These are simulated indicators, not proof of contact, measured torque, safety or hardware performance. Export run CSV for the underlying samples.");
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_simulation::assembly_3d::PositionDrive;

    fn sample(target: f64, fraction: f64) -> PositionDriveSample {
        PositionDriveSample {
            command: PositionDrive {
                target,
                stiffness: 1.,
                damping: 1.,
                max_effort: 10.,
            },
            last_solver_impulse_abs: fraction * 10. * STEP_S / 4.,
            solver_substep_impulse_cap: 10. * STEP_S / 4.,
        }
    }

    #[test]
    fn rotary_wrap_and_cap_are_counted_on_post_step_samples() {
        let mut stats = JointTracking::default();
        let kind = JointKind::Revolute { radians: None };
        stats.observe(
            1,
            kind,
            179_f64.to_radians(),
            sample(-179_f64.to_radians(), 0.95),
        );
        stats.observe(2, kind, 0., sample(4_f64.to_radians(), 0.94));
        assert_eq!(stats.count, 2);
        assert!((stats.rms().to_degrees() - 10_f64.sqrt()).abs() < 1e-10);
        assert!((stats.peak_abs.to_degrees() - 4.).abs() < 1e-10);
        assert_eq!(stats.peak_tick, 2);
        assert_eq!(stats.near_effort_cap, 1);
        assert_eq!(stats.near_limit, 0);
    }

    #[test]
    fn linear_and_limited_hinge_proximity_and_bad_samples() {
        let mut stats = JointTracking::default();
        let kind = JointKind::Prismatic {
            metres: Some([-0.1, 0.1]),
        };
        stats.observe(1, kind, 0.0995, sample(0.09, 0.1));
        stats.observe(2, kind, -0.101, sample(-0.08, 1.0));
        stats.observe(3, kind, 0.0, sample(0.05, 0.9));
        stats.observe(4, kind, f64::NAN, sample(0., 0.1));
        assert_eq!(stats.count, 3);
        assert_eq!(stats.near_limit, 2);
        assert_eq!(stats.near_effort_cap, 1);
        assert_eq!(stats.omitted, 1);
        assert_eq!(stats.last_tick, 3);
        assert_eq!(stats.peak_tick, 3);
        let mut hinge = JointTracking::default();
        hinge.observe(
            1,
            JointKind::Revolute {
                radians: Some([0., std::f64::consts::PI]),
            },
            -std::f64::consts::PI,
            sample(3.1, 0.),
        );
        assert_eq!(hinge.near_limit, 1);
    }
}
