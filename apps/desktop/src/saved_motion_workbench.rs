use std::{
    collections::{HashMap, HashSet},
    time::{Duration, Instant},
};

use eframe::egui::{self, Color32, Vec2};
use mecha_application::{DocumentSession, saved_four_bar::SavedFourBar};
use mecha_domain::{JointType, ProjectDocument};
use mecha_kinematics::{FourBarSolver, four_bar_motion::FourBarDrive};
use uuid::Uuid;

use crate::{FourBarTimeline, viewport};

struct BoundMotion {
    session: Uuid,
    revision: u64,
    linkage: SavedFourBar,
    scene: ProjectDocument,
}

#[derive(Default)]
pub struct SavedMotionWorkbench {
    pub open: bool,
    chosen: Vec<Uuid>,
    driver: Option<Uuid>,
    bound: Option<BoundMotion>,
    timeline: FourBarTimeline,
    camera: viewport::ViewportCamera,
    scratch: viewport::ViewportScratch,
    selected_part: Option<Uuid>,
    error: Option<String>,
}

impl SavedMotionWorkbench {
    fn bind(&mut self, session: &DocumentSession) {
        self.bound = None;
        self.timeline.time_s = 0.0;
        self.timeline.playing_since = None;
        self.error = None;
        let (Ok(joints), Some(driver)) =
            (<[Uuid; 4]>::try_from(self.chosen.as_slice()), self.driver)
        else {
            self.error = Some(
                "Select exactly four joints and designate the ground-to-crank driver.".to_owned(),
            );
            return;
        };
        let doc = session.document();
        let binding = SavedFourBar::bind(doc, joints, driver).and_then(|linkage| {
            let start = linkage.preview(linkage.authored_input_angle_rad())?;
            let components: HashMap<_, _> = doc.components.iter().map(|c| (c.id, c)).collect();
            let mut ids = HashSet::new();
            for pose in start.link_poses {
                let mut id = Some(pose.component_id);
                while let Some(next) = id {
                    if !ids.insert(next) {
                        break;
                    }
                    id = components.get(&next).and_then(|c| c.parent_component_id);
                }
            }
            let mut scene = ProjectDocument::new("Read-only linkage preview");
            scene.components.extend(
                doc.components
                    .iter()
                    .filter(|c| ids.contains(&c.id))
                    .cloned(),
            );
            let assets: HashSet<_> = scene
                .components
                .iter()
                .filter_map(|c| c.geometry_asset_id)
                .collect();
            scene.geometry_assets.extend(
                doc.geometry_assets
                    .iter()
                    .filter(|a| assets.contains(&a.id))
                    .cloned(),
            );
            scene.generated_geometry_assets.extend(
                doc.generated_geometry_assets
                    .iter()
                    .filter(|a| assets.contains(&a.id))
                    .cloned(),
            );
            Ok(BoundMotion {
                session: session.session_id(),
                revision: session.revision(),
                linkage,
                scene,
            })
        });
        match binding {
            Ok(bound) => {
                self.bound = Some(bound);
                self.camera = viewport::ViewportCamera::default();
                self.camera.snap_enabled = false;
                self.selected_part = None;
            }
            Err(error) => self.error = Some(error.to_string()),
        }
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &DocumentSession,
        mesh_cache: &HashMap<Uuid, viewport::ViewportMesh>,
    ) {
        if !self.open {
            self.timeline.playing_since = None;
            return;
        }
        if self.bound.as_ref().is_some_and(|bound| {
            bound.session != session.session_id() || bound.revision != session.revision()
        }) {
            self.bound = None;
            self.timeline.playing_since = None;
            self.error = Some(
                "Project changed. Bind the linkage again to preview the new revision.".to_owned(),
            );
        }
        let now = Instant::now();
        self.timeline.tick(now);
        let mut open = self.open;
        egui::Window::new("Saved Linkage Motion")
            .open(&mut open)
            .default_width(530.0)
            .show(ctx, |ui| {
                ui.weak("Select four authored revolute joints. Preview poses are never saved or applied to the active project.");
                let mut changed = false;
                egui::CollapsingHeader::new("Select linkage and driver").default_open(true).show(ui, |ui| {
                    egui::ScrollArea::vertical().id_salt("saved-4r-joints").max_height(120.0).show(ui, |ui| {
                        for joint in session.document().joints.iter().filter(|joint| joint.kind == JointType::Revolute) {
                            ui.push_id(egui::IdSalt::new(joint.id), |ui| {
                                let mut chosen = self.chosen.contains(&joint.id);
                                if ui.add_enabled(chosen || self.chosen.len() < 4, egui::Checkbox::new(&mut chosen, &joint.name)).changed() {
                                    if chosen {
                                        self.chosen.push(joint.id);
                                    } else {
                                        self.chosen.retain(|id| *id != joint.id);
                                        if self.driver == Some(joint.id) { self.driver = None; }
                                    }
                                    changed = true;
                                }
                                if chosen && ui.radio(self.driver == Some(joint.id), "Driver").clicked() {
                                    self.driver = Some(joint.id);
                                    changed = true;
                                }
                            });
                        }
                    });
                    if ui.button("Bind to this project revision").clicked() {
                        changed = false;
                        self.bind(session);
                    }
                });
                if changed {
                    self.bound = None;
                    self.timeline.playing_since = None;
                    self.error = None;
                }
                if let Some(error) = &self.error {
                    ui.colored_label(Color32::LIGHT_RED, error);
                }
                let Some(bound) = self.bound.as_mut() else { return; };
                ui.horizontal_wrapped(|ui| {
                    ui.label("Crank speed");
                    ui.add(egui::DragValue::new(&mut self.timeline.start_speed_deg_s)
                        .range(-180.0..=180.0).suffix(" deg/s"));
                    let playing = self.timeline.playing_since.is_some();
                    if ui.button(if playing { "Pause" } else { "Play" }).clicked() {
                        if self.timeline.time_s >= self.timeline.duration_s {
                            self.timeline.time_s = 0.0;
                        }
                        self.timeline.playing_since = (!playing).then_some(now);
                    }
                    if ui.button("Reset pose").clicked() {
                        self.timeline.time_s = 0.0;
                        self.timeline.playing_since = None;
                    }
                    if ui.add(egui::Slider::new(&mut self.timeline.time_s, 0.0..=self.timeline.duration_s).suffix(" s")).changed() {
                        self.timeline.playing_since = None;
                    }
                });
                let drive = FourBarDrive {
                    start_angle_rad: bound.linkage.authored_input_angle_rad(),
                    start_velocity_rad_s: self.timeline.start_speed_deg_s.to_radians(),
                    acceleration_rad_s2: 0.0,
                    duration_s: self.timeline.duration_s,
                };
                let angle = match drive.input_at(self.timeline.time_s) {
                    Ok((angle, _)) => angle,
                    Err(error) => {
                        ui.colored_label(Color32::LIGHT_RED, error.to_string());
                        self.timeline.playing_since = None;
                        return;
                    }
                };
                match bound.linkage.preview(angle) {
                    Ok(preview) => {
                        for pose in preview.link_poses {
                            if let Some(component) = bound.scene.components.iter_mut()
                                .find(|c| c.id == pose.component_id)
                            {
                                component.transform = pose.local_transform;
                            }
                        }
                        if let Ok(solver) = FourBarSolver::new(bound.linkage.dimensions()) {
                            match drive.sample(&solver, bound.linkage.branch(), self.timeline.time_s) {
                                Ok(sample) => {
                                    ui.label(format!("Rocker speed {:.2} deg/s · acceleration {:.2} deg/s²",
                                        sample.angular_velocity_rad_s[2].to_degrees(),
                                        sample.angular_acceleration_rad_s2[2].to_degrees()));
                                }
                                Err(error) => {
                                    ui.colored_label(Color32::YELLOW, error.to_string());
                                    self.timeline.playing_since = None;
                                }
                            }
                        }
                        if !bound.scene.components.iter().any(|component| component.geometry_asset_id.is_some_and(|id| mesh_cache.contains_key(&id))) {
                            ui.weak("No linked geometry is loaded in the main viewport cache yet.");
                        }
                        ui.allocate_ui(Vec2::new(480.0, 270.0), |ui| {
                            viewport::draw_with_scratch(ui, &bound.scene, mesh_cache, &mut self.camera, &mut self.selected_part, &mut self.scratch);
                        });
                    }
                    Err(error) => {
                        ui.colored_label(Color32::LIGHT_RED, error.to_string());
                        self.timeline.playing_since = None;
                    }
                }
            });
        self.open = open;
        if self.open && self.timeline.playing_since.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
}
