use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, Pos2, Stroke, Vec2};
use mecha_application::motion_rehearsal::{
    Arm, CUPCAKE_WAVE, KeyPose, Rehearsal, STOP_DEG, ShoulderModel, cupcake_cad_profile,
    rehearse_with_model,
};

const ACTUAL: Color32 = Color32::from_rgb(67, 202, 185);
const TARGET: Color32 = Color32::from_rgb(248, 191, 104);

pub struct MotionRehearsalWorkbench {
    pub open: bool,
    arm: Arm,
    model: ShoulderModel,
    plan: [KeyPose; CUPCAKE_WAVE.len()],
    run: Option<Rehearsal>,
    reference_run: Option<Rehearsal>,
    error: Option<&'static str>,
    cursor: f64,
    started: Option<Instant>,
}

impl Default for MotionRehearsalWorkbench {
    fn default() -> Self {
        Self {
            open: false,
            arm: Arm::default(),
            model: ShoulderModel::default(),
            plan: CUPCAKE_WAVE,
            run: None,
            reference_run: None,
            error: None,
            cursor: 0.0,
            started: None,
        }
    }
}

impl MotionRehearsalWorkbench {
    pub fn draw(&mut self, ctx: &egui::Context) {
        if !self.open {
            self.started = None;
            return;
        }
        if let (Some(start), Some(run)) = (self.started, &self.run) {
            self.cursor = start.elapsed().as_secs_f64().min(run.duration_s());
            if self.cursor >= run.duration_s() {
                self.started = None;
            } else {
                ctx.request_repaint_after(Duration::from_millis(16));
            }
        }
        let mut open = self.open;
        egui::Window::new("Motion Rehearsal")
            .open(&mut open)
            .default_width(620.0)
            .show(ctx, |ui| {
                ui.strong("One simulated shoulder");
                let mut changed = false;
                let previous_model = self.model;
                ui.horizontal_wrapped(|ui| {
                    changed |= ui.selectable_value(&mut self.model, ShoulderModel::Placeholder, "Placeholder arm").changed();
                    changed |= ui.selectable_value(&mut self.model, ShoulderModel::CupCakeReverseT, "CupCake CAD").changed();
                });
                if self.model != previous_model {
                    self.arm = Arm::for_model(self.model);
                }
                if self.model == ShoulderModel::CupCakeReverseT {
                    let cad = cupcake_cad_profile();
                    ui.label(format!(
                        "Nominal gap (minimum sampled): {:.2} mm to body · {:.2} mm to base",
                        cad.body_sample_min_mm, cad.base_sample_min_mm
                    ));
                    ui.weak(format!(
                        "Both shoulders at 1° steps through ±65°. Conservative geometry bounds: ≥{:.2} mm to body, ≥{:.2} mm to base.",
                        (cad.body_bound_mm * 100.0).floor() / 100.0,
                        (cad.base_bound_mm * 100.0).floor() / 100.0,
                    ));
                    ui.weak("Pinned Reverse-T CAD. No servo horn, wires, print tolerances, or hardware check. Diagram is schematic.");
                    ui.weak("Servo gains and gravity estimate stay fixed at the illustrative 7 g reference. Change arm mass to test load mismatch, not to retune the servo.");
                } else {
                    ui.weak("Placeholder arm. No CupCake CAD, collision checks, or hardware connection.");
                }
                ui.separator();
                egui::Grid::new("motion_key_poses")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label("Key pose");
                        ui.label("Angle");
                        ui.label("Time from previous pose");
                        ui.end_row();
                        for (i, pose) in self.plan.iter_mut().enumerate() {
                            ui.label(format!("Pose {}", i + 1));
                            changed |= ui
                                .add(
                                    egui::DragValue::new(&mut pose.degrees)
                                        .prefix("")
                                        .suffix("°")
                                        .speed(0.5)
                                        .range(-STOP_DEG..=STOP_DEG),
                                )
                                .changed();
                            changed |= ui
                                .add(
                                    egui::DragValue::new(&mut pose.duration_s)
                                        .suffix(" s")
                                        .fixed_decimals(2)
                                        .speed(0.01)
                                        .range(0.10..=2.50),
                                )
                                .changed();
                            ui.end_row();
                        }
                    });
                ui.horizontal_wrapped(|ui| {
                    ui.label("Assumed arm mass");
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.arm.mass_kg)
                                .suffix(" kg")
                                .fixed_decimals(3)
                                .speed(0.001)
                                .range(self.model.minimum_arm_mass_kg()..=0.15),
                        )
                        .changed();
                    ui.label("Servo torque cap");
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.arm.torque_limit_nm)
                                .suffix(" N·m")
                                .fixed_decimals(3)
                                .speed(0.001)
                                .range(0.005..=0.25),
                        )
                        .changed();
                });
                if changed {
                    self.clear();
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.button("Play wave").clicked() {
                        self.play();
                        ctx.request_repaint();
                    }
                    if ui
                        .add_enabled(self.started.is_some(), egui::Button::new("Pause"))
                        .clicked()
                    {
                        self.started = None;
                    }
                    if ui.button("Restore preset").clicked() {
                        self.plan = CUPCAKE_WAVE;
                        self.arm = Arm::for_model(self.model);
                        self.clear();
                    }
                });
                if let Some(error) = self.error {
                    ui.colored_label(Color32::LIGHT_RED, error);
                }
                let sample = self.run.as_ref().map(|run| run.frame_at(self.cursor));
                draw_arm(
                    ui,
                    sample.map_or(0.0, |s| s.angle_deg),
                    sample.map(|s| s.target_deg),
                );
                if let Some(run) = &self.run {
                    if ui
                        .add(
                            egui::Slider::new(&mut self.cursor, 0.0..=run.duration_s())
                                .suffix(" s")
                                .text("Timeline"),
                        )
                        .changed()
                    {
                        self.started = None;
                    }
                    draw_curves(ui, run, self.cursor);
                    ui.horizontal_wrapped(|ui| {
                        ui.colored_label(ACTUAL, "Simulated arm");
                        ui.colored_label(TARGET, "Requested pose");
                    });
                    ui.label(format!(
                        "Peak error {:.1}° · moving RMS {:.1}° · final error {:.1}° · peak torque {:.3} N·m",
                        run.peak_error_deg, run.motion_rms_error_deg, run.final_error_deg, run.peak_torque_nm
                    ));
                    if let Some(reference) = &self.reference_run {
                        ui.label(format!(
                            "7 g reference (same poses and torque cap): peak {:.1}° · moving RMS {:.1}°",
                            reference.peak_error_deg, reference.motion_rms_error_deg,
                        ));
                    }
                    if run.torque_limited_steps + run.rate_limited_steps + run.hard_stop_steps > 0 {
                        ui.colored_label(
                            Color32::YELLOW,
                            format!(
                                "Limited steps: torque {} · speed {} · hard stops {}",
                                run.torque_limited_steps,
                                run.rate_limited_steps,
                                run.hard_stop_steps
                            ),
                        );
                    } else {
                        ui.label(
                            "No torque or speed clipping and no joint-stop hits in this preview.",
                        );
                    }
                } else {
                    ui.weak("Edit a pose or press Play wave to see the simulated response.");
                }
            });
        self.open = open;
    }

    fn play(&mut self) {
        self.clear();
        match rehearse_with_model(self.arm, &self.plan, self.model) {
            Ok(run) => {
                self.started = Some(Instant::now());
                self.run = Some(run);
                if self.model == ShoulderModel::CupCakeReverseT {
                    let reference = Arm {
                        mass_kg: Arm::for_model(self.model).mass_kg,
                        ..self.arm
                    };
                    self.reference_run =
                        rehearse_with_model(reference, &self.plan, self.model).ok();
                }
            }
            Err(error) => self.error = Some(error),
        }
    }

    fn clear(&mut self) {
        self.run = None;
        self.reference_run = None;
        self.error = None;
        self.cursor = 0.0;
        self.started = None;
    }
}

fn draw_arm(ui: &mut egui::Ui, angle: f64, target: Option<f64>) {
    let width = ui.available_width().max(180.0);
    let (rect, painter) = ui.allocate_painter(Vec2::new(width, 155.0), egui::Sense::hover());
    painter.rect_filled(rect.rect, 8.0, Color32::from_gray(24));
    let shoulder = Pos2::new(rect.rect.center().x, rect.rect.top() + 42.0);
    let tip = |angle: f64| {
        let r = angle.to_radians() as f32;
        shoulder + Vec2::new(r.sin(), r.cos()) * 85.0
    };
    let stops = (-65..=65)
        .step_by(5)
        .map(|a| tip(a as f64))
        .collect::<Vec<_>>();
    painter.add(egui::Shape::line(
        stops,
        Stroke::new(1.0, Color32::DARK_GRAY),
    ));
    if let Some(deg) = target {
        painter.line_segment([shoulder, tip(deg)], Stroke::new(3.0, TARGET));
        painter.circle_stroke(tip(deg), 7.0, Stroke::new(2.0, TARGET));
    }
    painter.line_segment([shoulder, tip(angle)], Stroke::new(8.0, ACTUAL));
    painter.circle_filled(tip(angle), 5.0, ACTUAL);
    painter.circle_filled(shoulder, 9.0, Color32::LIGHT_GRAY);
    painter.text(
        rect.rect.left_top() + Vec2::new(12.0, 12.0),
        egui::Align2::LEFT_TOP,
        format!("SHOULDER   {angle:+.1}°"),
        egui::FontId::monospace(14.0),
        Color32::LIGHT_GRAY,
    );
}

fn draw_curves(ui: &mut egui::Ui, run: &Rehearsal, cursor: f64) {
    let width = ui.available_width().max(180.0);
    let (response, painter) = ui.allocate_painter(Vec2::new(width, 85.0), egui::Sense::hover());
    let rect = response.rect;
    painter.rect_filled(rect, 6.0, Color32::from_gray(24));
    let x = |t: f64| rect.left() + (t / run.duration_s()).clamp(0.0, 1.0) as f32 * rect.width();
    let y = |d: f64| rect.center().y - ((d / STOP_DEG) * 0.45) as f32 * rect.height();
    painter.line_segment(
        [
            Pos2::new(rect.left(), y(0.0)),
            Pos2::new(rect.right(), y(0.0)),
        ],
        Stroke::new(1.0, Color32::DARK_GRAY),
    );
    for (is_target, color) in [(true, TARGET), (false, ACTUAL)] {
        painter.add(egui::Shape::line(
            run.frames
                .iter()
                .step_by(3)
                .map(|f| {
                    Pos2::new(
                        x(f.elapsed_s),
                        y(if is_target { f.target_deg } else { f.angle_deg }),
                    )
                })
                .collect(),
            Stroke::new(1.6, color),
        ));
    }
    painter.line_segment(
        [
            Pos2::new(x(cursor), rect.top()),
            Pos2::new(x(cursor), rect.bottom()),
        ],
        Stroke::new(1.0, Color32::LIGHT_GRAY),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cad_play_compares_fixed_reference_and_clears_stale_results() {
        let mut panel = MotionRehearsalWorkbench {
            model: ShoulderModel::CupCakeReverseT,
            arm: Arm {
                mass_kg: 0.035,
                ..Arm::for_model(ShoulderModel::CupCakeReverseT)
            },
            ..MotionRehearsalWorkbench::default()
        };
        panel.play();
        assert!(panel.started.is_some());
        let actual = panel.run.as_ref().unwrap();
        let nominal = panel.reference_run.as_ref().unwrap();
        assert!(actual.motion_rms_error_deg > nominal.motion_rms_error_deg * 4.0);
        panel.open = true;
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| panel.draw(ui.ctx()));
        // Headless frame: no GPU renderer consumes the texture updates.
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty());
        assert!(panel.run.is_some() && panel.reference_run.is_some());
        panel.clear();
        assert!(panel.run.is_none() && panel.reference_run.is_none());
        assert!(panel.started.is_none());
        panel.model = ShoulderModel::Placeholder;
        panel.arm = Arm::default();
        panel.play();
        assert!(panel.run.is_some() && panel.reference_run.is_none());
    }
}
