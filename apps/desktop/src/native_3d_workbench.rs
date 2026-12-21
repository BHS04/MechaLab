use std::{
    path::Path,
    time::{Duration, Instant},
};

use eframe::egui::{self, Color32, Pos2, Rect, Stroke, Vec2};
use mecha_application::{
    DocumentSession, native_3d::bind_verified_meshes, saved_rover_bench::RoverBodies,
};
use mecha_simulation::native_3d::{MAX_VOLTS, Pose, STEP_S, Sample, Setup, World};
use uuid::Uuid;

pub struct PhysicsWorkbench {
    open: bool,
    world: Option<World>,
    source: Option<(Uuid, u64)>,
    binding: [Option<Uuid>; 5],
    proposed: Setup,
    voltage: f64,
    lateral_n: f64,
    running_since: Option<Instant>,
    accumulated: f64,
    error: Option<String>,
    yaw: f64,
}

impl Default for PhysicsWorkbench {
    fn default() -> Self {
        Self {
            open: false,
            world: None,
            source: None,
            binding: [None; 5],
            proposed: Setup::default(),
            voltage: 6.0,
            lateral_n: 0.0,
            running_since: None,
            accumulated: 0.0,
            error: None,
            yaw: 0.62,
        }
    }
}

impl PhysicsWorkbench {
    pub fn open(&mut self) {
        self.open = true;
        if self.world.is_none() {
            self.load_demo();
        }
    }

    fn pause(&mut self) {
        self.running_since = None;
        self.accumulated = 0.0;
    }

    fn replace(&mut self, world: Result<World, String>, source: Option<(Uuid, u64)>) {
        self.pause();
        match world {
            Ok(world) => {
                self.error = None;
                self.world = Some(world);
                self.source = source;
            }
            Err(err) => self.error = Some(err),
        }
    }

    fn load_demo(&mut self) {
        self.replace(World::new(self.proposed).map_err(str::to_owned), None);
    }

    fn load_selection(&mut self, session: &DocumentSession, path: Option<&Path>) {
        let Some(path) = path else {
            self.pause();
            self.error = Some("Save this CAD project before binding its verified meshes.".into());
            return;
        };
        let [
            Some(chassis_body),
            Some(rear_wheel_body),
            Some(front_wheel_body),
            Some(rear_axle_joint),
            Some(front_axle_joint),
        ] = self.binding
        else {
            self.pause();
            self.error = Some("Select three bodies and both axle joints.".into());
            return;
        };
        let doc = session.document();
        self.replace(
            bind_verified_meshes(
                path,
                doc,
                RoverBodies {
                    chassis_body,
                    rear_wheel_body,
                    front_wheel_body,
                    rear_axle_joint,
                    front_axle_joint,
                },
                self.proposed,
            ),
            Some((doc.project_id, session.revision())),
        );
    }

    fn step(&mut self) {
        if let Some(world) = &mut self.world
            && let Err(err) = world.step(self.voltage, self.lateral_n)
        {
            self.pause();
            self.error = Some(err.into());
        }
    }

    fn advance_frame(&mut self, now: Instant) {
        if let Some(before) = self.running_since {
            self.running_since = Some(now);
            self.accumulated += now
                .saturating_duration_since(before)
                .as_secs_f64()
                .min(0.05);
            // At most twelve 240 Hz steps per frame. Large pauses never
            // trigger an unlimited catch-up burst on the desktop.
            for _ in 0..12 {
                if self.accumulated < STEP_S || self.running_since.is_none() {
                    break;
                }
                self.accumulated -= STEP_S;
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
            .source
            .is_some_and(|source| source != (session.document().project_id, session.revision()));
        if stale {
            self.pause();
        }
        let now = Instant::now();
        self.advance_frame(now);
        let mut open = self.open;
        egui::Window::new("Native 3D Physics")
            .open(&mut open)
            .default_width(670.0)
            .vscroll(true)
            .show(ctx, |ui| {
                ui.label("Built-in Rapier 3D • Z-up • Fixed 240 Hz • No external simulator");
                ui.weak("This uses a signed DC test circuit and simplified colliders. It never edits CAD or controls hardware.");
                ui.collapsing("Bind the open CAD assembly", |ui| {
                    let doc = session.document();
                    for (index, label) in ["Chassis body", "Rear wheel body", "Front wheel body", "Rear axle joint", "Front axle joint"].into_iter().enumerate() {
                        let options: Vec<_> = if index < 3 {
                            doc.bodies.iter().filter(|b| !b.grounded).take(100).map(|b| (b.id, b.name.as_str())).collect()
                        } else {
                            doc.joints.iter().take(100).map(|j| (j.id, j.name.as_str())).collect()
                        };
                        let selected = options.iter().find(|(id, _)| Some(*id) == self.binding[index]).map_or("Select…", |(_, text)| *text);
                        egui::ComboBox::from_id_salt(("native_3d_binding", index))
                            .selected_text(selected).show_ui(ui, |ui| {
                                for (id, name) in options {
                                    ui.selectable_value(&mut self.binding[index], Some(id), format!("{name} ({})", &id.to_string()[..8]));
                                }
                            });
                        ui.weak(label);
                    }
                    if ui.button("Bind saved geometry").clicked() { self.load_selection(session, path); }
                });
                ui.collapsing("Model assumptions (apply with Reset)", |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Ground friction");
                        ui.add(egui::DragValue::new(&mut self.proposed.friction).range(0.0..=2.0).speed(0.02));
                        ui.label("Chassis mass");
                        ui.add(egui::DragValue::new(&mut self.proposed.chassis_kg).range(0.1..=50.0).speed(0.05).suffix(" kg"));
                        ui.label("Driver series resistance");
                        ui.add(egui::DragValue::new(&mut self.proposed.series_ohm).range(0.05..=10.0).speed(0.05).suffix(" Ω"));
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Winding resistance");
                        ui.add(egui::DragValue::new(&mut self.proposed.winding_ohm).range(0.5..=10.0).speed(0.05).suffix(" Ω"));
                        ui.label("Winding inductance");
                        ui.add(egui::DragValue::new(&mut self.proposed.winding_h).range(0.001..=0.1).speed(0.001).suffix(" H"));
                        ui.label("Motor constant");
                        ui.add(egui::DragValue::new(&mut self.proposed.motor_constant_si).range(0.01..=0.12).speed(0.001));
                    });
                    ui.weak("Adjacent part collisions are excluded; this is not a CAD interference pass.");
                });
                if stale { ui.colored_label(Color32::YELLOW, "The CAD document changed. Bind it again to run."); }
                if let Some(error) = &self.error { ui.colored_label(Color32::LIGHT_RED, error); }
                ui.horizontal_wrapped(|ui| {
                    let label = if self.running_since.is_some() { "Pause" } else { "Run" };
                    let enabled = self.world.is_some() && self.error.is_none() && !stale;
                    if ui.add_enabled(enabled, egui::Button::new(label)).clicked() {
                        if self.running_since.is_some() { self.pause(); } else { self.running_since = Some(now); }
                    }
                    if ui.add_enabled(enabled && self.running_since.is_none(), egui::Button::new("Step")).clicked() { self.step(); }
                    if ui.button("Reset").clicked() {
                        if self.source.is_some() { self.load_selection(session, path); } else { self.load_demo(); }
                    }
                    if ui.button("Load built-in demo").clicked() { self.load_demo(); }
                    ui.add(egui::DragValue::new(&mut self.voltage).range(-MAX_VOLTS..=MAX_VOLTS).speed(0.1).suffix(" V"));
                    ui.add(egui::DragValue::new(&mut self.lateral_n).range(-2.0..=2.0).speed(0.05).suffix(" N sideways"));
                });
                if let Some(world) = &self.world {
                    let sample = world.sample();
                    let setup = world.setup();
                    if setup.adjacent_bounds_overlap().contains(&true) {
                        ui.colored_label(Color32::YELLOW, "Initial wheel/chassis bounds overlap; check interference separately.");
                    }
                    let [x, y, z] = sample.chassis.position_m;
                    ui.weak(if self.source.is_some() { "Source: saved CAD axles and verified mesh dimensions" } else { "Source: built-in demo" });
                    ui.monospace(format!("t {:.2} s  |  X {x:+.3}  Y {y:+.3}  Z {z:+.3} m  |  tyres {}", f64::from(sample.ticks) * STEP_S, sample.wheel_contacts.iter().filter(|v| **v).count()));
                    ui.monospace(format!("I {:+.3} A  |  motor {:+.2} V  |  back-EMF {:+.2} V  |  shaft {:+.3} N·m",
                        sample.current_a, sample.motor_terminal_v, sample.back_emf_v, sample.rear_torque_nm));
                    let (response, painter) = ui.allocate_painter(Vec2::new(ui.available_width().max(220.0), 320.0), egui::Sense::drag());
                    if response.dragged() {
                        self.yaw = (self.yaw + f64::from(ui.input(|i| i.pointer.delta().x)) * 0.012).rem_euclid(std::f64::consts::TAU);
                    }
                    scene(&painter, response.rect, self.yaw, sample, setup);
                    ui.weak("Drag to orbit the collision preview. The underlying CAD document is unchanged.");
                }
            });
        self.open = open;
        if !open {
            self.pause();
        }
        if self.running_since.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
}

/// Headless check of the actual packaged executable, never a second runtime.
pub fn check_embedded() -> Result<f64, String> {
    let mut world = World::new(Setup::default())?;
    for _ in 0..240 {
        world.step(0.0, 0.0)?;
    }
    let initial = world.sample();
    if initial.wheel_contacts != [true, true] {
        return Err("the built-in rover did not settle on both wheels".into());
    }
    for _ in 0..240 {
        world.step(6.0, 0.0)?;
    }
    let end = world.sample();
    let moved = end.chassis.position_m[0] - initial.chassis.position_m[0];
    if moved < 0.05 || end.back_emf_v < 0.05 {
        return Err("the built-in circuit did not drive the native rover".into());
    }
    super::assembly_physics_workbench::check_embedded_assembly()?;
    Ok(moved)
}

pub(crate) fn rotate(p: Pose, v: [f64; 3]) -> [f64; 3] {
    let [qx, qy, qz, w] = p.rotation_xyzw;
    let [x, y, z] = v;
    let ux = 2.0 * (qy * z - qz * y);
    let uy = 2.0 * (qz * x - qx * z);
    let uz = 2.0 * (qx * y - qy * x);
    let [px, py, pz] = p.position_m;
    [
        px + x + w * ux + qy * uz - qz * uy,
        py + y + w * uy + qz * ux - qx * uz,
        pz + z + w * uz + qx * uy - qy * ux,
    ]
}

fn scene(p: &egui::Painter, rect: Rect, yaw: f64, sample: Sample, setup: Setup) {
    let p = p.with_clip_rect(rect);
    p.rect_filled(rect, 8.0, Color32::from_rgb(17, 24, 35));
    let [cx, cy, _] = sample.chassis.position_m;
    let (s, c) = yaw.sin_cos();
    let scale = f64::from((rect.width() * 0.43).min(234.0));
    let origin = rect.center() + Vec2::new(0.0, 60.0);
    let project = |[x, y, z]: [f64; 3]| {
        let (x, y) = (x - cx, y - cy);
        origin
            + Vec2::new(
                (scale * (x * c - y * s)) as f32,
                (-scale * (z + (x * s + y * c) * 0.45)) as f32,
            )
    };
    let line = |a, b, stroke| p.line_segment([project(a), project(b)], stroke);
    let base_x = (cx * 4.0).floor() / 4.0;
    let base_y = (cy * 4.0).floor() / 4.0;
    for i in -5..=5 {
        let k = f64::from(i) * 0.25;
        let grid = Stroke::new(1.0, Color32::from_rgb(51, 67, 83));
        line(
            [base_x + k, base_y - 1.25, 0.0],
            [base_x + k, base_y + 1.25, 0.0],
            grid,
        );
        line(
            [base_x - 1.25, base_y + k, 0.0],
            [base_x + 1.25, base_y + k, 0.0],
            grid,
        );
    }
    let [a, b, c] = setup.chassis_half_m;
    let corners = std::array::from_fn::<_, 8, _>(|i| {
        rotate(
            sample.chassis,
            [
                if i & 1 == 0 { -a } else { a },
                if i & 2 == 0 { -b } else { b },
                if i & 4 == 0 { -c } else { c },
            ],
        )
    });
    for i in 0..8 {
        for mask in [1, 2, 4] {
            if i & mask == 0 {
                line(
                    corners[i],
                    corners[i | mask],
                    Stroke::new(2.2, Color32::LIGHT_BLUE),
                );
            }
        }
    }
    for (index, wheel) in sample.wheels.into_iter().enumerate() {
        let color = if sample.wheel_contacts[index] {
            Color32::LIGHT_GREEN
        } else {
            Color32::GOLD
        };
        let rim = |y, slice| {
            let t = f64::from(slice) * std::f64::consts::TAU / 24.0;
            rotate(
                wheel,
                [
                    setup.wheel_radius_m * t.cos(),
                    y,
                    setup.wheel_radius_m * t.sin(),
                ],
            )
        };
        let stroke = Stroke::new(1.7, color);
        for j in 0..24 {
            let w = setup.wheel_half_width_m;
            line(rim(-w, j), rim(-w, j + 1), stroke);
            line(rim(w, j), rim(w, j + 1), stroke);
            if j % 6 == 0 {
                line(rim(-w, j), rim(w, j), stroke);
            }
        }
        line(
            rotate(wheel, [0.0, -setup.wheel_half_width_m, 0.0]),
            rim(-setup.wheel_half_width_m, 0),
            stroke,
        );
    }
    let label = Pos2::new(rect.left() + 12.0, rect.top() + 10.0);
    p.text(
        label,
        egui::Align2::LEFT_TOP,
        "3D collision preview",
        egui::FontId::monospace(12.0),
        Color32::LIGHT_GRAY,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workbench_opens_and_steps_with_only_the_bundled_engine() {
        let mut ui = PhysicsWorkbench::default();
        ui.open();
        for _ in 0..12 {
            ui.step();
        }
        assert!(ui.error.is_none());
        assert_eq!(ui.world.as_ref().unwrap().sample().ticks, 12);
        ui.load_demo();
        assert_eq!(ui.world.as_ref().unwrap().sample().ticks, 0);
    }

    #[test]
    fn the_native_scene_submits_chassis_geometry_to_egui() {
        let world = World::new(Setup::default()).unwrap();
        let ctx = egui::Context::default();
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(670.0, 400.0));
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |root| scene(root.painter(), rect, 0.62, world.sample(), world.setup()),
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        output.textures_delta.clear();
        assert!(primitives.iter().any(|p| match &p.primitive {
            egui::epaint::Primitive::Mesh(mesh) =>
                mesh.vertices.iter().any(|v| v.color == Color32::LIGHT_BLUE),
            _ => false,
        }));
    }

    #[test]
    fn quaternion_projection_moves_the_local_axle() {
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let pose = Pose {
            position_m: [0.0, 2.0, 3.0],
            rotation_xyzw: [0.0, h, 0.0, h],
        };
        let [x, y, z] = rotate(pose, [1.0, 0.0, 0.0]);
        assert!(x.abs() < 1e-12);
        assert!((y - 2.0).abs() < 1e-12 && (z - 2.0).abs() < 1e-12);
    }
}
