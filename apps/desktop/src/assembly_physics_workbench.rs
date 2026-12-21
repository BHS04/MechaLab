use std::{
    path::Path,
    time::{Duration, Instant},
};

use eframe::egui::{self, Color32, Stroke};
use mecha_application::{
    DocumentSession,
    native_assembly::{AssemblySnapshot, check_four_bar_demo, demo, four_bar_demo, read_saved},
};
use mecha_simulation::{
    assembly_3d::{AssemblyWorld, Frame, JointKind},
    native_3d::STEP_S,
};
use uuid::Uuid;

use super::native_3d_workbench::rotate;

struct Scene {
    inputs: AssemblySnapshot,
    world: AssemblyWorld,
    source: Option<(Uuid, u64)>,
}

pub struct AssemblyPhysicsWorkbench {
    open: bool,
    scene: Option<Scene>,
    last: Option<Instant>,
    debt_s: f64,
    selected: usize,
    drive_joint: Option<usize>,
    drive_voltage: f64,
    moving_mass: f64,
    friction: f64,
    floor: bool,
    yaw: f64,
    zoom: f64,
    error: Option<String>,
}

impl Default for AssemblyPhysicsWorkbench {
    fn default() -> Self {
        Self {
            open: false,
            scene: None,
            last: None,
            debt_s: 0.0,
            selected: 0,
            drive_joint: None,
            drive_voltage: 6.0,
            moving_mass: 1.0,
            friction: 0.6,
            floor: true,
            yaw: 0.55,
            zoom: 1.0,
            error: None,
        }
    }
}

impl AssemblyPhysicsWorkbench {
    pub fn open(&mut self) {
        self.open = true;
        if self.scene.is_none() {
            self.set_scene(Ok(demo()), None);
        }
    }

    fn pause(&mut self) {
        self.last = None;
        self.debt_s = 0.0;
    }

    fn set_scene(&mut self, config: Result<AssemblySnapshot, String>, source: Option<(Uuid, u64)>) {
        self.pause();
        match config.and_then(|inputs| {
            let world = inputs.start(self.floor, self.friction)?;
            Ok(Scene {
                inputs,
                world,
                source,
            })
        }) {
            Ok(scene) => {
                self.selected = scene
                    .inputs
                    .bodies
                    .iter()
                    .position(|b| b.input.mass_kg.is_some())
                    .unwrap_or(0);
                self.scene = Some(scene);
                self.drive_joint = None;
                self.error = None;
            }
            Err(error) => self.error = Some(error),
        }
    }

    fn load_four_bar_demo(&mut self) {
        self.set_scene(Ok(four_bar_demo()), None);
        if self.error.is_none()
            && let Some(scene) = &mut self.scene
        {
            self.drive_voltage = 2.0;
            match scene.world.configure_drive(Some(0), self.drive_voltage) {
                Ok(()) => self.drive_joint = Some(0),
                Err(error) => self.error = Some(error.to_owned()),
            }
        }
    }

    fn bind(&mut self, session: &DocumentSession, path: Option<&Path>) {
        let input = path
            .ok_or_else(|| {
                "Save the assembly first so its mesh sidecars can be verified.".to_owned()
            })
            .and_then(|p| read_saved(p, Some(session.document()), self.moving_mass));
        self.set_scene(
            input,
            Some((session.document().project_id, session.revision())),
        );
    }

    fn step(&mut self) {
        if let Some(scene) = &mut self.scene
            && let Err(err) = scene.world.step()
        {
            self.pause();
            self.error = Some(err.to_owned());
        }
    }

    fn tick(&mut self, now: Instant) {
        if let Some(last) = self.last {
            self.last = Some(now);
            self.debt_s += now.saturating_duration_since(last).as_secs_f64().min(0.05);
            for _ in 0..12 {
                if self.last.is_none() || self.debt_s < STEP_S {
                    break;
                }
                self.debt_s -= STEP_S;
                self.step();
            }
        }
    }

    pub fn draw(&mut self, ctx: &egui::Context, session: &DocumentSession, path: Option<&Path>) {
        if !self.open {
            self.pause();
            return;
        }
        let stale = self
            .scene
            .as_ref()
            .and_then(|scene| scene.source)
            .is_some_and(|source| source != (session.document().project_id, session.revision()));
        if stale {
            self.pause();
        }
        let now = Instant::now();
        self.tick(now);
        let mut open = self.open;
        egui::Window::new("Assembly Physics").open(&mut open).default_width(720.0).vscroll(true).show(ctx, |ui| {
            ui.label("Bundled 3D rigid-body solver • Fixed, revolute and prismatic constraints");
            ui.weak("Read-only simulation snapshot. Adjacent body contacts are filtered. Closed-loop support is limited to one planar four-bar without joint limits.");
            ui.horizontal_wrapped(|ui| {
                if ui.button("Load demo mechanism").clicked() { self.set_scene(Ok(demo()),None); }
                if ui.button("Load four-bar demo").clicked() { self.load_four_bar_demo(); }
                if ui.button("Load saved CAD assembly").clicked() { self.bind(session,path); }
                if ui.button("Reset simulation").clicked() && let Some(scene)= &self.scene {
                    if scene.source.is_some() { self.bind(session,path); }
                    else { self.set_scene(Ok(scene.inputs.clone()),None); }
                }
            });
            ui.collapsing("Assumptions (apply by loading or resetting)",|ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut self.floor,"Add level floor");
                    ui.label("Friction");
                    ui.add(egui::DragValue::new(&mut self.friction).range(0.0..=2.0).speed(0.02));
                    ui.label("Each moving CAD body");
                    ui.add(egui::DragValue::new(&mut self.moving_mass).range(0.025..=250.0).speed(0.05).suffix(" kg"));
                });
                ui.weak("CAD boxes come from verified mesh bounds. They do not measure material properties or exact part interference.");
            });
            if stale { ui.colored_label(Color32::YELLOW,"CAD changed. Reload the saved assembly before running."); }
            if let Some(error) = &self.error { ui.colored_label(Color32::LIGHT_RED,error); }
            let enabled = !stale && self.error.is_none() && self.scene.is_some();
            ui.horizontal_wrapped(|ui| {
                let label = if self.last.is_some() {"Pause"} else {"Run"};
                if ui.add_enabled(enabled,egui::Button::new(label)).clicked() {
                    if self.last.is_some() { self.pause(); } else { self.last = Some(now); }
                }
                if ui.add_enabled(enabled && self.last.is_none(),egui::Button::new("Step")).clicked() { self.step(); }
                if let Some(scene) = &mut self.scene {
                    let name = scene.inputs.bodies.get(self.selected).map_or("Select body", |body| body.name.as_str());
                    egui::ComboBox::from_id_salt("assembly_physics_body").selected_text(name).show_ui(ui, |ui| {
                        for (i, p) in scene.inputs.bodies.iter().enumerate().filter(|(_,p)| p.input.mass_kg.is_some()) {
                            ui.selectable_value(&mut self.selected,i, &p.name);
                        }
                    });
                    if ui.add_enabled(enabled,egui::Button::new("Nudge +X")).clicked()
                        && let Err(err) = scene.world.impulse(self.selected, [0.5,0.0,0.0]) {
                            self.error = Some(err.to_owned());
                    }
                }
            });
            if let Some(scene) = &mut self.scene {
                ui.collapsing("Simulated hinge circuit", |ui| {
                    let before = self.drive_joint;
                    let label = self.drive_joint.and_then(|i| scene.inputs.joints.get(i))
                        .map_or("Disconnected", |(name,_)| name.as_str());
                    ui.horizontal_wrapped(|ui| {
                        egui::ComboBox::from_id_salt("assembly_hinge_motor").selected_text(label).show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.drive_joint,None,"Disconnected");
                            for (i,(label,j)) in scene.inputs.joints.iter().enumerate() {
                                if matches!(j.kind,JointKind::Revolute { .. }) {
                                    ui.selectable_value(&mut self.drive_joint,Some(i),label);
                                }
                            }
                        });
                        let changed = ui.add(egui::DragValue::new(&mut self.drive_voltage).range(-12.0..=12.0).speed(0.1).suffix(" V")).changed();
                        if (changed || self.drive_joint != before) && let Err(err) = scene.world.configure_drive(self.drive_joint,self.drive_voltage) {
                            self.error = Some(err.to_owned());
                        }
                    });
                    ui.weak("Synthetic DC circuit only. This does not talk to controllers or hardware.");
                });
                let frame = scene.world.frame();
                if let Some(loop_) = frame.closed_loop {
                    ui.monospace(format!("Four-bar | hinge gap {:.3} mm | off-plane {:.3} mm",
                        loop_.anchor_gap_m * 1000.0, loop_.off_plane_m * 1000.0));
                }
                if let Some(sample)=frame.drive {
                    ui.monospace(format!("Motor {:+.3} A | back-EMF {:+.2} V | torque {:+.3} N·m",
                        sample.current_a,sample.back_emf_v,sample.torque_nm));
                }
                ui.monospace(format!("t {:.3} s | {} bodies | {} active contact pairs",
                    f64::from(frame.ticks)*STEP_S,frame.bodies.len(),frame.active_contacts));
                for ((name, joint), displacement) in scene.inputs.joints.iter().zip(&frame.joint_coordinate) {
                    let detail = match joint.kind {
                        JointKind::Fixed => "fixed".into(),
                        JointKind::Revolute { .. } => format!("{:+.2}°",displacement.to_degrees()),
                        JointKind::Prismatic { .. } => format!("{:+.2} mm",displacement*1000.0),
                    };
                    ui.monospace(format!("{name}: {detail}"));
                }
                let (response,painter) = ui.allocate_painter(egui::vec2(ui.available_width().max(240.0),300.0),egui::Sense::drag());
                if response.dragged() { self.yaw += f64::from(ui.input(|i| i.pointer.delta().x))*0.012; }
                ui.add(egui::Slider::new(&mut self.zoom,0.35..=3.0).text("Preview zoom"));
                paint(&painter,response.rect,&scene.inputs,&frame,self.yaw,self.zoom);
                ui.weak("Drag the preview to orbit. Nudge applies a simulated impulse, not a hardware command.");
            }
        });
        self.open = open;
        if !open {
            self.pause();
        }
        if self.last.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
}

fn paint(
    p: &egui::Painter,
    rect: egui::Rect,
    input: &AssemblySnapshot,
    frame: &Frame,
    yaw: f64,
    zoom: f64,
) {
    let p = p.with_clip_rect(rect);
    p.rect_filled(rect, 8.0, Color32::from_rgb(17, 24, 35));
    let first = input.bodies[0].input.pose.position_m;
    let mut extent = 0.25_f64;
    for body in &input.bodies {
        let m = body.input.pose.position_m;
        extent = extent
            .max((m[0] - first[0]).abs())
            .max((m[1] - first[1]).abs())
            .max((m[2] - first[2]).abs());
        if let Some(c) = body.input.collider {
            extent = extent.max(c.half_m.into_iter().fold(0.0_f64, f64::max));
        }
    }
    let target = [first[0], first[1], first[2] - 0.2 * extent];
    let scale = f64::from(rect.width().min(rect.height())) * 0.38 * zoom / extent;
    let (s, c) = yaw.sin_cos();
    let project = |[x, y, z]: [f64; 3]| {
        let [a, b, d] = [x - target[0], y - target[1], z - target[2]];
        rect.center()
            + egui::vec2(
                (scale * (a * c - b * s)) as f32,
                (-scale * (d + (a * s + b * c) * 0.37)) as f32,
            )
    };
    for (body, pose) in input.bodies.iter().zip(&frame.bodies) {
        let color = if body.input.mass_kg.is_none() {
            Color32::GRAY
        } else {
            Color32::LIGHT_BLUE
        };
        if let Some(b) = body.input.collider {
            let points: [_; 8] = std::array::from_fn(|i| {
                rotate(
                    *pose,
                    std::array::from_fn(|axis| {
                        b.center_m[axis]
                            + if i & (1 << axis) == 0 {
                                -b.half_m[axis]
                            } else {
                                b.half_m[axis]
                            }
                    }),
                )
            });
            for i in 0..8 {
                for bit in [1, 2, 4] {
                    if i & bit == 0 {
                        p.line_segment(
                            [project(points[i]), project(points[i | bit])],
                            Stroke::new(2.0, color),
                        );
                    }
                }
            }
        } else {
            p.circle_filled(project(pose.position_m), 3.0, color);
        }
    }
    if frame.closed_loop.is_some() {
        for (_, joint) in &input.joints {
            let a = rotate(frame.bodies[joint.endpoints[0]], joint.frames[0].position_m);
            let b = rotate(frame.bodies[joint.endpoints[1]], joint.frames[1].position_m);
            let pivot = std::array::from_fn(|axis| (a[axis] + b[axis]) / 2.0);
            p.circle_filled(project(pivot), 4.0, Color32::GOLD);
        }
    }
}

pub fn check_embedded_assembly() -> Result<(), String> {
    let mut world = demo()
        .start(true, 0.6)
        .map_err(|_| "cannot start bundled assembly")?;
    world.impulse(3, [0.7, 0.0, 0.0])?;
    for _ in 0..240 {
        world.step()?;
    }
    let frame = world.frame();
    if !(0.15..=0.185).contains(&frame.joint_coordinate[2])
        || !(0.2..=1.23).contains(&frame.joint_coordinate[1])
    {
        return Err("bundled mechanism did not respect its slide and hinge".into());
    }
    check_four_bar_demo()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_and_drives_the_four_bar_from_the_workbench() {
        let mut workbench = AssemblyPhysicsWorkbench::default();
        workbench.open();
        workbench.load_four_bar_demo();
        assert_eq!(workbench.drive_joint, Some(0));
        for _ in 0..120 {
            workbench.step();
        }
        assert!(workbench.error.is_none(), "{:?}", workbench.error);
        let scene = workbench.scene.as_ref().unwrap();
        let frame = scene.world.frame();
        assert_eq!(frame.ticks, 120);
        assert!(frame.joint_coordinate[0] > 0.035);
        assert!(frame.closed_loop.unwrap().anchor_gap_m < 0.0007);
    }

    #[test]
    fn bundled_assembly_steps_and_draws_mechanism() {
        let mut workbench = AssemblyPhysicsWorkbench::default();
        workbench.open();
        workbench.step();
        let scene = workbench.scene.as_ref().unwrap();
        let frame = scene.world.frame();
        assert_eq!(frame.ticks, 1);
        assert_eq!(frame.bodies.len(), 4);
        let ctx = egui::Context::default();
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(720.0, 320.0));
        let mut frame_output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |root| paint(root.painter(), rect, &scene.inputs, &frame, 0.5, 1.0),
        );
        let primitives = ctx.tessellate(
            std::mem::take(&mut frame_output.shapes),
            frame_output.pixels_per_point,
        );
        frame_output.textures_delta.clear();
        assert!(!primitives.is_empty());
    }
}
