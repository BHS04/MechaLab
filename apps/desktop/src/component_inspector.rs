use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_inspection::{ComponentInspection, inspect_component},
};
use mecha_domain::JointType;
use uuid::Uuid;

#[derive(Default)]
pub struct ComponentInspector {
    filter: String,
    list_key: Option<(Uuid, u64, String)>,
    visible_rows: Vec<usize>,
    inspection_key: Option<(Uuid, u64, Uuid)>,
    inspection: Option<Result<Option<ComponentInspection>, String>>,
}

impl ComponentInspector {
    fn update_rows(&mut self, session: &DocumentSession) {
        let key = (
            session.session_id(),
            session.revision(),
            self.filter.clone(),
        );
        if self.list_key.as_ref() == Some(&key) {
            return;
        }
        let query = self.filter.trim().to_lowercase();
        self.visible_rows = session
            .document()
            .components
            .iter()
            .enumerate()
            .filter(|(_, c)| {
                query.is_empty()
                    || c.name.to_lowercase().contains(&query)
                    || c.id.to_string().contains(&query)
            })
            .map(|(i, _)| i)
            .collect();
        self.list_key = Some(key);
    }

    pub fn draw_list(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        selected: &mut Option<Uuid>,
    ) {
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.filter)
                    .hint_text("Find name or ID")
                    .desired_width(145.0),
            );
            if ui.small_button("Clear").clicked() {
                self.filter.clear();
            }
        });
        self.update_rows(session);
        ui.small(format!(
            "{} / {} components",
            self.visible_rows.len(),
            session.document().components.len()
        ));
        if self.visible_rows.is_empty() {
            ui.weak("No matching components.");
            return;
        }
        let components = &session.document().components;
        let row_height = ui.spacing().interact_size.y;
        egui::ScrollArea::vertical()
            .id_salt("component_search")
            .show_rows(ui, row_height, self.visible_rows.len(), |ui, range| {
                for i in range {
                    let component = &components[self.visible_rows[i]];
                    ui.push_id(component.id, |ui| {
                        let label = format!("{}  ·  {:?}", component.name, component.kind);
                        if ui
                            .add_sized(
                                [ui.available_width(), row_height],
                                egui::Button::selectable(*selected == Some(component.id), label)
                                    .truncate(),
                            )
                            .on_hover_text(format!("{}\n{}", component.name, component.id))
                            .clicked()
                        {
                            *selected = Some(component.id);
                        }
                    });
                }
            });
    }

    fn update_inspection(&mut self, session: &DocumentSession, selected: Option<Uuid>) {
        let key = selected.map(|id| (session.session_id(), session.revision(), id));
        if key == self.inspection_key {
            return;
        }
        self.inspection =
            selected.map(|id| inspect_component(session, id).map_err(|e| e.to_string()));
        self.inspection_key = key;
    }

    pub fn draw_properties(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        selected: &mut Option<Uuid>,
    ) {
        self.update_inspection(session, *selected);
        let Some(result) = &self.inspection else {
            ui.weak("Select a component to inspect its properties.");
            return;
        };
        let report = match result {
            Ok(Some(report)) => report,
            Ok(None) => {
                ui.weak("Component no longer exists.");
                return;
            }
            Err(error) => {
                ui.label(format!("Inspection unavailable: {error}"));
                return;
            }
        };
        egui::ScrollArea::vertical()
            .id_salt("component_properties")
            .show(ui, |ui| {
                let c = &report.component;
                ui.strong(&c.name);
                ui.label(format!("{:?}", c.kind));
                ui.small(c.id.to_string());
                if let Some((id, name)) = &report.parent {
                    if ui.link(format!("Parent: {name}")).clicked() {
                        *selected = Some(*id);
                    }
                } else {
                    ui.label("Root occurrence");
                }
                if !report.children.is_empty() {
                    ui.collapsing(format!("Children ({})", report.children.len()), |ui| {
                        for (id, name) in &report.children {
                            ui.push_id(id, |ui| {
                                if ui.link(name).on_hover_text(id.to_string()).clicked() {
                                    *selected = Some(*id);
                                }
                            });
                        }
                    });
                }
                ui.separator();
                ui.strong("Placement");
                ui.label("Origin relative to parent");
                coordinate_label(ui, c.transform.position_m);
                ui.label("Origin in project coordinates");
                coordinate_label(ui, report.world_origin_m);
                ui.small(format!("Local scale: {:.4?}", c.transform.scale));
                ui.small(format!(
                    "Local rotation (xyzw): {:.4?}",
                    c.transform.rotation_xyzw
                ));
                ui.separator();
                ui.strong("Geometry");
                if let Some(g) = &report.geometry {
                    ui.label(&g.name);
                    ui.small(&g.source);
                    ui.label(format!(
                        "{} vertices · {} triangles",
                        g.vertices, g.triangles
                    ));
                    ui.label(format!("{} occurrence(s) share this asset", g.occurrences));
                    ui.label(
                        g.brep_kernel
                            .as_ref()
                            .map_or("No recorded B-rep kernel".into(), |k| {
                                format!("B-rep kernel: {k}")
                            }),
                    );
                    ui.small(g.id.to_string());
                    ui.weak("Manifest metadata; not a geometry verification.");
                } else {
                    ui.weak("No directly attached geometry.");
                }
                ui.separator();
                ui.strong("Assembly connections");
                if let Some(body) = &report.body {
                    ui.label(format!(
                        "{} ({})",
                        body.name,
                        if body.grounded { "Grounded" } else { "Moving" }
                    ));
                    ui.collapsing(format!("Frames ({})", report.frames.len()), |ui| {
                        for frame in &report.frames {
                            ui.label(&frame.name).on_hover_text(frame.id.to_string());
                            coordinate_label(ui, frame.transform.position_m);
                        }
                    });
                    ui.label(format!(
                        "{} directly connected joint(s)",
                        report.joints.len()
                    ));
                    for (joint, peer_id, peer_name) in &report.joints {
                        ui.push_id(joint.id, |ui| {
                            ui.separator();
                            ui.label(format!("{} · {:?}", joint.name, joint.kind));
                            if let Some(limits) = &joint.limits {
                                let (lo, hi, unit) = match joint.kind {
                                    JointType::Revolute => (
                                        limits.minimum.to_degrees(),
                                        limits.maximum.to_degrees(),
                                        "°",
                                    ),
                                    JointType::Prismatic => {
                                        (limits.minimum * 1000.0, limits.maximum * 1000.0, "mm")
                                    }
                                    _ => (limits.minimum, limits.maximum, "SI"),
                                };
                                ui.small(format!("Authored limits: {lo:.3} to {hi:.3} {unit}"));
                            }
                            if ui
                                .link(format!("Connected to: {peer_name}"))
                                .on_hover_text(peer_id.to_string())
                                .clicked()
                            {
                                *selected = Some(*peer_id);
                            }
                        });
                    }
                } else {
                    ui.weak("No rigid body directly attached.");
                }
            });
    }
}

fn coordinate_label(ui: &mut egui::Ui, position: [f64; 3]) {
    let mm = position.map(|v| v * 1000.0);
    if mm.iter().all(|v| v.is_finite()) {
        ui.monospace(format!("X {:.3}\nY {:.3}\nZ {:.3} mm", mm[0], mm[1], mm[2]));
    } else {
        ui.monospace(format!("{position:?} m"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::DocumentCommand;
    use mecha_domain::{Component, ProjectDocument, Transform};

    #[test]
    fn cache_follows_revision_and_session_and_search_keeps_ids_distinct() {
        let mut doc = ProjectDocument::new("Assembly");
        let a = Component::placeholder("Duplicate");
        let b = Component::placeholder("Duplicate");
        let id = a.id;
        doc.components = vec![a, b];
        let mut session = DocumentSession::new_clean(doc).unwrap();
        let mut inspector = ComponentInspector::default();
        inspector.filter = "DUPLICATE".into();
        inspector.update_rows(&session);
        assert_eq!(inspector.visible_rows, vec![0, 1]);
        inspector.filter = id.to_string();
        inspector.update_rows(&session);
        assert_eq!(inspector.visible_rows, vec![0]);
        inspector.update_inspection(&session, Some(id));
        let mut transform = Transform::identity();
        transform.position_m = [0.01, 0.02, 0.03];
        session
            .execute(
                DocumentCommand::SetComponentTransform {
                    component_id: id,
                    transform,
                },
                session.revision(),
            )
            .unwrap();
        inspector.update_inspection(&session, Some(id));
        assert_eq!(
            inspector
                .inspection
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .world_origin_m,
            [0.01, 0.02, 0.03]
        );
        session.undo(session.revision()).unwrap();
        inspector.update_inspection(&session, Some(id));
        assert_eq!(
            inspector
                .inspection
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .world_origin_m,
            [0.0; 3]
        );
        let other = DocumentSession::new_clean(ProjectDocument::new("Other")).unwrap();
        inspector.update_rows(&other);
        inspector.update_inspection(&other, Some(id));
        assert!(inspector.visible_rows.is_empty());
        assert!(
            inspector
                .inspection
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .is_none()
        );
    }

    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn inspect_saved_cad_and_render_egui() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let doc = mecha_project::load_project(
            std::path::Path::new(&root).join("assembly.json").as_path(),
        )
        .unwrap();
        let session = DocumentSession::new_clean(doc).unwrap();
        let mut inspector = ComponentInspector::default();
        let mut selected = None;
        for body in &session.document().bodies {
            selected = Some(body.component_id);
            inspector.update_inspection(&session, selected);
            let report = inspector
                .inspection
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap();
            assert!(report.geometry.as_ref().unwrap().triangles > 0);
            assert!(report.body.is_some());
            assert!(!report.joints.is_empty());
            assert!(report.world_origin_m.iter().all(|x| x.is_finite()));
        }
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960.0, 640.0),
                )),
                ..Default::default()
            },
            |ui| {
                egui::Panel::left("test_component_list").show(ui, |ui| {
                    inspector.draw_list(ui, &session, &mut selected);
                });
                egui::Panel::right("test_component_properties").show(ui, |ui| {
                    inspector.draw_properties(ui, &session, &mut selected);
                });
            },
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        output.textures_delta.clear();
        assert!(!primitives.is_empty());
        assert!(!session.is_dirty());
    }
}
