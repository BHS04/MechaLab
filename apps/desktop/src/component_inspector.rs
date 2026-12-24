use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_inspection::{ComponentInspection, inspect_component},
};
use mecha_domain::{Component, JointType};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TreeRow {
    index: usize,
    depth: usize,
    has_children: bool,
    expanded: bool,
    matches: bool,
}

/// Flat, indexed forest built once per document revision. Traversal is
/// iterative, including deeply nested STEP assemblies.
#[derive(Default)]
struct ComponentTree {
    by_id: HashMap<Uuid, usize>,
    parents: Vec<Option<usize>>,
    children: Vec<Vec<usize>>,
    roots: Vec<usize>,
}
impl ComponentTree {
    fn new(components: &[Component]) -> Self {
        let by_id: HashMap<_, _> = components
            .iter()
            .enumerate()
            .map(|(i, c)| (c.id, i))
            .collect();
        let parents: Vec<_> = components
            .iter()
            .map(|c| c.parent_component_id.and_then(|p| by_id.get(&p).copied()))
            .collect();
        let mut children = vec![Vec::new(); components.len()];
        let mut roots = Vec::new();
        for (index, parent) in parents.iter().enumerate() {
            if let Some(parent) = parent {
                children[*parent].push(index);
            } else {
                roots.push(index);
            }
        }
        Self {
            by_id,
            parents,
            children,
            roots,
        }
    }

    fn reveal(&self, components: &[Component], id: Uuid, collapsed: &mut HashSet<Uuid>) {
        let Some(&index) = self.by_id.get(&id) else {
            return;
        };
        let mut parent = self.parents[index];
        while let Some(i) = parent {
            collapsed.remove(&components[i].id);
            parent = self.parents[i];
        }
    }

    fn rows(
        &self,
        components: &[Component],
        query: &str,
        collapsed: &HashSet<Uuid>,
    ) -> Vec<TreeRow> {
        let searching = !query.is_empty();
        let mut matched = vec![true; components.len()];
        let mut included = vec![true; components.len()];
        if searching {
            for (i, c) in components.iter().enumerate() {
                matched[i] =
                    c.name.to_lowercase().contains(query) || c.id.to_string().contains(query);
            }
            included.fill(false);
            for (i, is_match) in matched.iter().enumerate() {
                if !is_match {
                    continue;
                }
                let mut next = Some(i);
                while let Some(j) = next {
                    if included[j] {
                        break;
                    }
                    included[j] = true;
                    next = self.parents[j];
                }
            }
        }
        let mut pending: Vec<_> = self.roots.iter().rev().map(|i| (*i, 0usize)).collect();
        let mut rows = Vec::with_capacity(components.len());
        while let Some((index, depth)) = pending.pop() {
            if !included[index] {
                continue;
            }
            let has_children = !self.children[index].is_empty();
            let expanded =
                has_children && (searching || !collapsed.contains(&components[index].id));
            rows.push(TreeRow {
                index,
                depth,
                has_children,
                expanded,
                matches: matched[index],
            });
            if expanded {
                pending.extend(self.children[index].iter().rev().map(|i| (*i, depth + 1)));
            }
        }
        rows
    }
}

#[derive(Default)]
pub struct ComponentInspector {
    filter: String,
    tree_key: Option<(Uuid, u64)>,
    tree: ComponentTree,
    collapsed: HashSet<Uuid>,
    list_key: Option<(Uuid, u64, String)>,
    visible_rows: Vec<TreeRow>,
    match_count: usize,
    last_selected: Option<Uuid>,
    inspection_key: Option<(Uuid, u64, Uuid)>,
    inspection: Option<Result<Option<ComponentInspection>, String>>,
}

impl ComponentInspector {
    fn update_rows(&mut self, session: &DocumentSession) {
        let tree_key = (session.session_id(), session.revision());
        if self.tree_key != Some(tree_key) {
            if self.tree_key.is_none_or(|key| key.0 != tree_key.0) {
                self.collapsed.clear();
                self.last_selected = None;
            }
            self.tree = ComponentTree::new(&session.document().components);
            self.collapsed.retain(|id| {
                self.tree
                    .by_id
                    .get(id)
                    .is_some_and(|i| !self.tree.children[*i].is_empty())
            });
            self.tree_key = Some(tree_key);
            self.list_key = None;
        }
        let key = (tree_key.0, tree_key.1, self.filter.clone());
        if self.list_key.as_ref() == Some(&key) {
            return;
        }
        let query = self.filter.trim().to_lowercase();
        self.visible_rows = self
            .tree
            .rows(&session.document().components, &query, &self.collapsed);
        self.match_count = self.visible_rows.iter().filter(|r| r.matches).count();
        self.list_key = Some(key);
    }

    fn reveal_selected(
        &mut self,
        session: &DocumentSession,
        selected: Uuid,
        clear_filter: bool,
    ) -> Option<usize> {
        self.update_rows(session);
        if clear_filter {
            self.filter.clear();
        }
        if self.filter.trim().is_empty() {
            self.tree.reveal(
                &session.document().components,
                selected,
                &mut self.collapsed,
            );
            self.list_key = None;
            self.update_rows(session);
        }
        self.visible_rows
            .iter()
            .position(|r| session.document().components[r.index].id == selected)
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
        let mut scroll_to = None;
        if *selected != self.last_selected {
            if let Some(id) = *selected {
                // External viewport/properties selection reveals its ancestors,
                // but does not silently clear a user's active search.
                scroll_to = self.reveal_selected(session, id, false);
            }
        }
        let searching = !self.filter.trim().is_empty();
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(!searching, egui::Button::new("Expand all").small())
                .clicked()
            {
                self.collapsed.clear();
                self.list_key = None;
            }
            if ui
                .add_enabled(!searching, egui::Button::new("Collapse all").small())
                .clicked()
            {
                self.collapsed = self
                    .tree
                    .children
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| !c.is_empty())
                    .map(|(i, _)| session.document().components[i].id)
                    .collect();
                self.list_key = None;
            }
            if ui
                .add_enabled(selected.is_some(), egui::Button::new("Reveal").small())
                .on_hover_text("Show selected occurrence and its ancestors")
                .clicked()
            {
                if let Some(id) = *selected {
                    scroll_to = self.reveal_selected(session, id, true);
                }
            }
        });
        self.update_rows(session);
        let searching = !self.filter.trim().is_empty();
        if searching {
            ui.small(format!(
                "{} matches · {} visible (with parents)",
                self.match_count,
                self.visible_rows.len()
            ));
        } else {
            ui.small(format!(
                "{} / {} visible components",
                self.visible_rows.len(),
                session.document().components.len()
            ));
        }
        if self.visible_rows.is_empty() {
            ui.weak(if session.document().components.is_empty() {
                "No components yet."
            } else {
                "No matching components."
            });
            self.last_selected = *selected;
            return;
        }
        let components = &session.document().components;
        let row_height = ui.spacing().interact_size.y;
        let mut area = egui::ScrollArea::vertical().id_salt("component_search");
        if let Some(index) = scroll_to {
            area = area
                .vertical_scroll_offset(index as f32 * (row_height + ui.spacing().item_spacing.y));
        }
        let mut toggled = None;
        area.show_rows(ui, row_height, self.visible_rows.len(), |ui, range| {
            for i in range {
                let row = self.visible_rows[i];
                let component = &components[row.index];
                ui.push_id(component.id, |ui| {
                    ui.horizontal(|ui| {
                        // Cap indentation so very deep assemblies still have a selectable label.
                        let indent = (row.depth.min(8) as f32 * 11.)
                            .min((ui.available_width() - 75.).max(0.));
                        ui.add_space(indent);
                        if row.has_children {
                            let icon = if row.expanded { "▾" } else { "▸" };
                            let response = ui.add_enabled(
                                !searching,
                                egui::Button::new(icon)
                                    .min_size(egui::vec2(18., row_height))
                                    .frame(false),
                            );
                            if response
                                .on_hover_text(if searching {
                                    "Search expands matching parent paths."
                                } else if row.expanded {
                                    "Collapse subassembly"
                                } else {
                                    "Expand subassembly"
                                })
                                .clicked()
                            {
                                toggled = Some(component.id);
                            }
                        } else {
                            ui.add_space(18.);
                        }
                        let label = format!("{} · {:?}", component.name, component.kind);
                        if ui
                            .add_sized(
                                [ui.available_width().max(10.), row_height],
                                egui::Button::selectable(*selected == Some(component.id), label)
                                    .truncate(),
                            )
                            .on_hover_text(format!(
                                "{}\n{}\nDepth {}",
                                component.name, component.id, row.depth
                            ))
                            .clicked()
                        {
                            *selected = Some(component.id);
                        }
                    });
                });
            }
        });
        if let Some(id) = toggled {
            if !self.collapsed.remove(&id) {
                self.collapsed.insert(id);
            }
            self.list_key = None;
            ui.ctx().request_repaint();
        }
        self.last_selected = *selected;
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
        assert_eq!(
            inspector
                .visible_rows
                .iter()
                .map(|r| r.index)
                .collect::<Vec<_>>(),
            vec![0, 1]
        );
        inspector.filter = id.to_string();
        inspector.update_rows(&session);
        assert_eq!(
            inspector
                .visible_rows
                .iter()
                .map(|r| r.index)
                .collect::<Vec<_>>(),
            vec![0]
        );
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
    fn hierarchy_order_collapse_search_and_reveal_preserve_user_state() {
        let mut doc = ProjectDocument::new("Tree");
        let root = Component::assembly("Assembly", Transform::identity());
        let mut group = Component::assembly("Group", Transform::identity());
        group.parent_component_id = Some(root.id);
        let mut target = Component::placeholder("Find me");
        target.parent_component_id = Some(group.id);
        let mut sibling = Component::placeholder("Other");
        sibling.parent_component_id = Some(root.id);
        let (r, g, t) = (root.id, group.id, target.id);
        doc.components = vec![target, sibling, group, root];
        let session = DocumentSession::new_clean(doc).unwrap();
        let mut inspector = ComponentInspector::default();
        inspector.update_rows(&session);
        let rows = |i: &ComponentInspector| {
            i.visible_rows
                .iter()
                .map(|r| (r.index, r.depth))
                .collect::<Vec<_>>()
        };
        assert_eq!(rows(&inspector), vec![(3, 0), (1, 1), (2, 1), (0, 2)]);
        inspector.collapsed.insert(r);
        inspector.list_key = None;
        inspector.update_rows(&session);
        assert_eq!(rows(&inspector), vec![(3, 0)]);
        inspector.filter = "find me".into();
        inspector.update_rows(&session);
        assert_eq!(rows(&inspector), vec![(3, 0), (2, 1), (0, 2)]);
        assert_eq!(
            inspector
                .visible_rows
                .iter()
                .filter(|row| row.matches)
                .count(),
            1
        );
        assert!(inspector.collapsed.contains(&r));
        assert_eq!(inspector.reveal_selected(&session, t, false), Some(2));
        assert!(inspector.collapsed.contains(&r));
        inspector.filter.clear();
        inspector.update_rows(&session);
        assert_eq!(rows(&inspector), vec![(3, 0)]);
        inspector.collapsed.insert(g);
        assert_eq!(inspector.reveal_selected(&session, t, true), Some(3));
        assert!(inspector.collapsed.is_empty());
        assert_eq!(rows(&inspector), vec![(3, 0), (1, 1), (2, 1), (0, 2)]);
        let ctx = egui::Context::default();
        let mut selected = Some(t);
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960., 640.),
                )),
                ..Default::default()
            },
            |ui| {
                egui::Panel::left("nested_tree")
                    .default_size(230.)
                    .show(ui, |ui| inspector.draw_list(ui, &session, &mut selected));
            },
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        output.textures_delta.clear();
        assert!(!primitives.is_empty());
        assert_eq!(selected, Some(t));
        assert!(!session.is_dirty());
    }

    #[test]
    fn deep_tree_is_iterative_and_search_includes_ancestors() {
        let mut components = Vec::new();
        let mut parent = None;
        for i in 0..4096 {
            let mut c = Component::assembly(format!("Level {i}"), Transform::identity());
            c.parent_component_id = parent;
            parent = Some(c.id);
            components.push(c);
        }
        let tree = ComponentTree::new(&components);
        let mut collapsed = HashSet::new();
        collapsed.insert(components[0].id);
        assert_eq!(tree.rows(&components, "", &collapsed).len(), 1);
        let rows = tree.rows(&components, "level 4095", &collapsed);
        assert_eq!(rows.len(), 4096);
        assert_eq!(rows.last().unwrap().depth, 4095);
        assert_eq!(rows.iter().filter(|r| r.matches).count(), 1);
        assert_eq!(collapsed.len(), 1);
        tree.reveal(&components, components[4095].id, &mut collapsed);
        assert!(collapsed.is_empty());
    }

    #[test]
    fn grouping_revision_rebuilds_tree_and_session_change_clears_collapse_state() {
        use mecha_application::component_grouping::{apply_group, begin_group};
        let mut doc = ProjectDocument::new("Loose");
        let a = Component::placeholder("A");
        let b = Component::placeholder("B");
        let (a_id, b_id) = (a.id, b.id);
        doc.components = vec![a, b];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut inspector = ComponentInspector::default();
        inspector.update_rows(&session);
        let draft = begin_group(&session, a_id).unwrap();
        let group = apply_group(&mut session, &draft, "Mounts", &[a_id, b_id]).unwrap();
        inspector.update_rows(&session);
        assert_eq!(
            inspector
                .visible_rows
                .iter()
                .map(|r| (r.index, r.depth))
                .collect::<Vec<_>>(),
            vec![(2, 0), (0, 1), (1, 1)]
        );
        inspector.collapsed.insert(group);
        inspector.list_key = None;
        inspector.update_rows(&session);
        assert_eq!(inspector.visible_rows.len(), 1);
        session.undo(session.revision()).unwrap();
        inspector.update_rows(&session);
        assert_eq!(inspector.visible_rows.len(), 2);
        assert!(inspector.collapsed.is_empty());
        session.redo(session.revision()).unwrap();
        inspector.update_rows(&session);
        assert_eq!(inspector.visible_rows.len(), 3);
        inspector.collapsed.insert(group);
        let other = DocumentSession::new_clean(session.document().clone()).unwrap();
        inspector.update_rows(&other);
        assert!(inspector.collapsed.is_empty());
        assert_eq!(inspector.visible_rows.len(), 3);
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
