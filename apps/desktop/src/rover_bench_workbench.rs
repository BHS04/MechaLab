use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, Pos2, Stroke, Vec2};
use mecha_simulation::{
    driven_rover::{DrivenRover, DrivenRoverSample},
    rover_bench::{BenchConfig, STEP_S},
};

pub struct RoverBenchWorkbench {
    open: bool,
    rover: Option<DrivenRover>,
    voltage_v: f64,
    accumulator_s: f64,
    running_since: Option<Instant>,
    error: Option<String>,
}

impl Default for RoverBenchWorkbench {
    fn default() -> Self {
        Self {
            open: false,
            rover: None,
            voltage_v: 6.0,
            accumulator_s: 0.0,
            running_since: None,
            error: None,
        }
    }
}

impl RoverBenchWorkbench {
    pub fn open(&mut self) {
        self.open = true;
        if self.rover.is_none() {
            match DrivenRover::demonstration() {
                Ok(rover) => self.rover = Some(rover),
                Err(error) => self.error = Some(error.to_string()),
            }
        }
    }

    fn step(&mut self) {
        if let Some(rover) = self.rover.as_mut()
            && let Err(error) = rover.step(self.voltage_v)
        {
            self.error = Some(error.to_string());
            self.running_since = None;
            self.accumulator_s = 0.0;
        }
    }

    fn advance_frame(&mut self, now: Instant) {
        if let Some(previous) = self.running_since {
            self.running_since = Some(now);
            self.accumulator_s += now
                .saturating_duration_since(previous)
                .as_secs_f64()
                .min(0.1);
            for _ in 0..12 {
                if self.accumulator_s < STEP_S || self.running_since.is_none() {
                    break;
                }
                self.accumulator_s -= STEP_S;
                self.step();
            }
        }
    }

    pub fn draw(&mut self, ctx: &egui::Context) {
        if !self.open {
            self.running_since = None;
            return;
        }
        let now = Instant::now();
        self.advance_frame(now);
        let mut open = self.open;
        egui::Window::new("Rover Simulation Bench")
            .open(&mut open)
            .default_width(530.0)
            .show(ctx, |ui| {
                ui.weak("Synthetic 2D side view. Rear direct drive, passive front wheel, and level ground. This does not control hardware or modify the saved project.");
                ui.horizontal_wrapped(|ui| {
                    ui.label("Motor voltage command");
                    ui.add(
                        egui::DragValue::new(&mut self.voltage_v)
                            .range(-12.0..=12.0)
                            .speed(0.1)
                            .suffix(" V"),
                    );
                    let enabled = self.rover.is_some() && self.error.is_none();
                    if ui.add_enabled(enabled, egui::Button::new(if self.running_since.is_some() { "Pause" } else { "Run" })).clicked() {
                        self.running_since = self.running_since.is_none().then_some(now);
                        self.accumulator_s = 0.0;
                    }
                    if ui.add_enabled(enabled && self.running_since.is_none(), egui::Button::new("Step")).clicked() {
                        self.step();
                    }
                    if ui.button("Reset").clicked()
                        && let Some(rover) = &mut self.rover
                    {
                        rover.reset();
                        self.running_since = None;
                        self.accumulator_s = 0.0;
                        self.error = None;
                    }
                });
                if let Some(error) = &self.error {
                    ui.colored_label(Color32::LIGHT_RED, error);
                }
                if let Some(rover) = &self.rover {
                    let sample = rover.sample();
                    let motion = sample.motion;
                    ui.label(format!(
                        "Time {:.2} s · position {:.3} m · speed {:.3} m/s",
                        motion.time_s, motion.chassis_xy_m[0], motion.chassis_velocity_m_s[0]
                    ));
                    if let Some(motor) = sample.motor {
                        ui.label(format!(
                            "Winding {:.2} A · shaft {:.2} rad/s · torque {:.3} N·m",
                            motor.state.current_a, motor.shaft_speed_rad_per_s, motor.shaft_torque_nm
                        ));
                    }
                    draw_scene(ui, sample);
                }
            });
        self.open = open;
        if self.open && self.running_since.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
}

fn draw_scene(ui: &mut egui::Ui, sample: DrivenRoverSample) {
    let motion = sample.motion;
    let config = BenchConfig::default();
    let width = ui.available_width().max(160.0);
    let (response, painter) = ui.allocate_painter(Vec2::new(width, 170.0), egui::Sense::hover());
    let rect = response.rect;
    let pixels_per_m = rect.width().min(205.0);
    let baseline = rect.bottom() - 16.0;
    let project = |[x, y]: [f64; 2]| {
        Pos2::new(
            rect.center().x + (x - motion.chassis_xy_m[0]) as f32 * pixels_per_m,
            baseline - y as f32 * pixels_per_m,
        )
    };
    painter.line_segment(
        [
            Pos2::new(rect.left(), baseline),
            Pos2::new(rect.right(), baseline),
        ],
        Stroke::new(1.0, Color32::GRAY),
    );
    for (index, wheel) in motion.wheel_xy_m.into_iter().enumerate() {
        painter.circle_stroke(
            project(wheel),
            config.wheel_radius_m as f32 * pixels_per_m,
            Stroke::new(
                2.0,
                if motion.wheel_on_floor[index] {
                    Color32::LIGHT_GREEN
                } else {
                    Color32::GRAY
                },
            ),
        );
    }
    let (sin, cos) = motion.chassis_pitch_rad.sin_cos();
    let x = config.chassis_half_length_m;
    let y = config.chassis_half_height_m;
    let outline = [[-x, -y], [x, -y], [x, y], [-x, y]].map(|[a, b]| {
        project([
            motion.chassis_xy_m[0] + a * cos - b * sin,
            motion.chassis_xy_m[1] + a * sin + b * cos,
        ])
    });
    painter.add(egui::Shape::closed_line(
        outline.to_vec(),
        Stroke::new(2.0, Color32::LIGHT_BLUE),
    ));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_frame_keeps_simulation_time_bounded() {
        let mut workbench = RoverBenchWorkbench::default();
        workbench.open();
        let now = Instant::now();
        workbench.running_since = Some(now);
        workbench.advance_frame(now + Duration::from_secs(60));
        let motion = workbench.rover.unwrap().sample().motion;
        assert!((11..=12).contains(&motion.step));
        assert!(motion.time_s <= 0.1);
    }
}
