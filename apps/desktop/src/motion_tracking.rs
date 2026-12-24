//! Read-only diagnostics over post-step simulated joint/motor samples.
//! No additional simulation stepping, sensor requirement or controller changes.
use eframe::egui;
use mecha_application::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    assembly_3d::{Frame, JointKind, PositionDriveSample},
    native_3d::STEP_S,
};
use sha2::{Digest, Sha256};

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
    target_digest: [u8; 32],
    tuning_digest: [u8; 32],
    incompatible: bool,
}
impl TrackingReview {
    pub(crate) fn new(input: &AssemblySnapshot) -> Self {
        let kinds = input.joints.iter().map(|(_, j)| j.kind).collect::<Vec<_>>();
        Self {
            joints: vec![JointTracking::default(); kinds.len()],
            kinds,
            ..Self::default()
        }
    }

    pub(crate) fn observe(&mut self, frame: &Frame) {
        // Tick zero has no integration/impulse and must never count. Only
        // successful post-step frames are appended by the run recorder.
        if frame.ticks <= self.last_tick {
            return;
        }
        if frame.ticks != self.last_tick + 1
            || frame.position_drives.len() != self.kinds.len()
            || frame.drive.is_some()
        {
            self.incompatible = true;
        }
        self.last_tick = frame.ticks;
        // Hash the complete driven target stream (including disconnected
        // ticks) independently from tuning. Bounded memory; changes to gains
        // are intentionally allowed but differences in requested path are not.
        let mut target = Sha256::new();
        let mut tuning = Sha256::new();
        target.update(self.target_digest);
        tuning.update(self.tuning_digest);
        target.update(frame.ticks.to_le_bytes());
        tuning.update(frame.ticks.to_le_bytes());
        for drive in &frame.position_drives {
            match drive {
                Some(sample) => {
                    target.update([1]);
                    tuning.update([1]);
                    let zero_normalized = |v: f64| if v == 0.0 { 0 } else { v.to_bits() };
                    target.update(zero_normalized(sample.command.target).to_le_bytes());
                    for value in [
                        sample.command.stiffness,
                        sample.command.damping,
                        sample.command.max_effort,
                    ] {
                        tuning.update(zero_normalized(value).to_le_bytes());
                    }
                }
                None => {
                    target.update([0]);
                    tuning.update([0]);
                }
            }
        }
        self.target_digest = target.finalize().into();
        self.tuning_digest = tuning.finalize().into();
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

/// One in-session reference; not a project edit or a physics restart.
#[derive(Clone, Debug)]
pub(crate) struct TrackingBaseline {
    source: String,
    review: TrackingReview,
    masses: Vec<Option<f64>>,
    floor: bool,
    friction: f64,
    collision: &'static str,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct TrackingDelta {
    pub(crate) index: usize,
    pub(crate) rms_before: f64,
    pub(crate) rms_after: f64,
    pub(crate) peak_before: f64,
    pub(crate) peak_after: f64,
    pub(crate) near_cap_before: u32,
    pub(crate) near_cap_after: u32,
    pub(crate) near_limit_before: u32,
    pub(crate) near_limit_after: u32,
}
impl TrackingReview {
    fn comparable(&self) -> Result<(), &'static str> {
        if self.incompatible || self.joints.iter().any(|s| s.omitted > 0) {
            return Err(
                "Incomplete telemetry or a DC circuit run; replay position targets from reset.",
            );
        }
        if !self.joints.iter().any(|s| s.count > 0) {
            return Err("Run position targets before pinning or comparing.");
        }
        Ok(())
    }
}
impl TrackingBaseline {
    pub(crate) fn capture(
        review: &TrackingReview,
        input: &AssemblySnapshot,
        floor: bool,
        friction: f64,
    ) -> Result<Self, &'static str> {
        review.comparable()?;
        let source = input
            .saved_sha256
            .clone()
            .ok_or("Load saved CAD to pin a reference run.")?;
        Ok(Self {
            source,
            review: review.clone(),
            masses: input.bodies.iter().map(|b| b.input.mass_kg).collect(),
            floor,
            friction,
            collision: input.collision_mode().csv_name(),
        })
    }

    pub(crate) fn compare(
        &self,
        current: &TrackingReview,
        input: &AssemblySnapshot,
    ) -> Result<Vec<TrackingDelta>, &'static str> {
        current.comparable()?;
        if input.saved_sha256.as_deref() != Some(self.source.as_str())
            || current.kinds != self.review.kinds
        {
            return Err("Reference belongs to a different saved CAD revision.");
        }
        if current.last_tick != self.review.last_tick
            || current.target_digest != self.review.target_digest
        {
            return Err(
                "Different duration or target sequence. Replay the identical motion from reset to compare.",
            );
        }
        if current
            .joints
            .iter()
            .zip(&self.review.joints)
            .any(|(a, b)| a.count != b.count)
        {
            return Err("Driven sample counts differ.");
        }
        Ok(current
            .joints
            .iter()
            .zip(&self.review.joints)
            .enumerate()
            .filter(|(_, (a, _))| a.count > 0)
            .map(|(index, (a, b))| TrackingDelta {
                index,
                rms_before: b.rms(),
                rms_after: a.rms(),
                peak_before: b.peak_abs,
                peak_after: a.peak_abs,
                near_cap_before: b.near_effort_cap,
                near_cap_after: a.near_effort_cap,
                near_limit_before: b.near_limit,
                near_limit_after: a.near_limit,
            })
            .collect())
    }
}

pub(crate) fn draw_comparison(
    ui: &mut egui::Ui,
    baseline: &mut Option<TrackingBaseline>,
    review: &TrackingReview,
    input: &AssemblySnapshot,
    floor: bool,
    friction: f64,
    eligible: bool,
) {
    egui::CollapsingHeader::new("Compare tracking runs").default_open(true).show(ui,|ui| {
        ui.weak("Pause a clean saved-CAD run and pin it. Change applied simulation settings or motor parameters, replay the same position targets from reset, then compare. Reference stays in memory until cleared or replaced.");
        let can_pin=eligible && input.saved_sha256.is_some() && review.comparable().is_ok();
        ui.horizontal_wrapped(|ui|{
            if ui.add_enabled(can_pin,egui::Button::new(if baseline.is_some() {"Replace reference with current"}else{"Pin current as reference"})).clicked() {
                if let Ok(reference)=TrackingBaseline::capture(review,input,floor,friction) {*baseline=Some(reference);}
            }
            if ui.add_enabled(baseline.is_some(),egui::Button::new("Clear reference")).clicked(){*baseline=None;}
        });
        let Some(reference)=baseline.as_ref() else {return};
        ui.label(format!("Reference duration: {:.3} s",f64::from(reference.review.last_tick)*STEP_S));
        if !eligible {
            ui.weak("Pause a clean, non-stale recording without nudges or a solver error to compare.");
            return;
        }
        match reference.compare(review,input) {
            Err(e)=>{ui.weak(e);},
            Ok(deltas)=>{
                let tuning_changed=reference.review.tuning_digest!=review.tuning_digest;
                ui.strong("Matched target sequence and duration");
                ui.label(if tuning_changed {"Motor tuning or effort limits changed."}else{"Motor tuning and effort limits match."});
                if reference.floor!=floor || reference.friction!=friction || reference.collision!=input.collision_mode().csv_name() {
                    ui.label(format!("Floor {} → {}; friction {:.3} → {:.3}; collision {} → {}",
                        reference.floor,floor,reference.friction,friction,reference.collision,input.collision_mode().csv_name()));
                }
                for ((body,old),new) in input.bodies.iter().zip(&reference.masses).zip(input.bodies.iter().map(|b|b.input.mass_kg)) {
                    if *old!=new {
                        let fmt=|v:Option<f64>|v.map(|kg|format!("{kg:.4} kg")).unwrap_or_else(||"fixed".into());
                        ui.label(format!("{}: {} → {}",body.name,fmt(*old),fmt(new)));
                    }
                }
                for delta in deltas {
                    let (name,joint)=&input.joints[delta.index];
                    let (scale,unit)=if matches!(joint.kind,JointKind::Revolute{..}){(180.0/std::f64::consts::PI,"°")}else{(1000.," mm")};
                    ui.group(|ui|{
                        ui.strong(format!("{}. {name}",delta.index+1));
                        ui.label(format!("RMS {:.3}{unit} → {:.3}{unit} ({:+.3}{unit})",
                            delta.rms_before*scale,delta.rms_after*scale,(delta.rms_after-delta.rms_before)*scale));
                        ui.label(format!("Peak {:.3}{unit} → {:.3}{unit}",delta.peak_before*scale,delta.peak_after*scale));
                        ui.label(format!("Near effort cap: {} → {} ticks",delta.near_cap_before,delta.near_cap_after));
                        if limits(joint.kind).is_some(){ui.label(format!("Near authored limit: {} → {} ticks",delta.near_limit_before,delta.near_limit_after));}
                    });
                }
                ui.weak("Lower tracking error is not alone evidence of a better design. Multiple changed assumptions may explain a difference. Cap and limit counts are simulated indicators only.");
            }
        }
    });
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
    fn comparison_rejects_changed_target_schedule_and_incomplete_recordings() {
        use mecha_application::native_assembly::demo;
        let mut input = demo();
        input.saved_sha256 = Some("a".repeat(64));
        let world = input.start(false, 0.4).unwrap();
        let mut frame = world.frame();
        frame.ticks = 1;
        frame.position_drives[1] = Some(sample(0.5, 0.1));
        let mut original = TrackingReview::new(&input);
        original.observe(&frame);
        let baseline = TrackingBaseline::capture(&original, &input, false, 0.4).unwrap();
        let mut changed = TrackingReview::new(&input);
        frame.position_drives[1].as_mut().unwrap().command.stiffness = 2.;
        changed.observe(&frame);
        assert!(baseline.compare(&changed, &input).is_ok());
        assert_ne!(changed.tuning_digest, original.tuning_digest);
        let mut shifted = TrackingReview::new(&input);
        frame.position_drives[1].as_mut().unwrap().command.target = 0.6;
        shifted.observe(&frame);
        assert!(
            baseline
                .compare(&shifted, &input)
                .unwrap_err()
                .contains("target sequence")
        );
        let mut gap = TrackingReview::new(&input);
        frame.ticks = 2;
        gap.observe(&frame);
        assert!(TrackingBaseline::capture(&gap, &input, false, 0.4).is_err());
        input.saved_sha256 = Some("b".repeat(64));
        assert!(
            baseline
                .compare(&original, &input)
                .unwrap_err()
                .contains("CAD revision")
        );
        input.saved_sha256 = None;
        assert!(TrackingBaseline::capture(&original, &input, false, 0.4).is_err());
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
