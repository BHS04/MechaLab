//! Read-only native-result inspection. Worker loads a staged/verified sidecar,
//! builds a neutral catalog, and drops native topology before returning.

use eframe::egui;
use mecha_application::{
    DocumentSession, TruckKernel,
    geometry::topology::{CurveKind, TopologyAddress, TopologyElement, TopologyKind},
    native_topology::NativeTopologyReview,
};
use mecha_domain::{ExtrudeFeatureState, ProjectDocument};
use mecha_project::AssetObject;
use std::{
    path::Path,
    sync::{
        Arc,
        mpsc::{self, Receiver, TryRecvError},
    },
    time::Duration,
};
use uuid::Uuid;

const MAX_BREP_BYTES: u64 = 32 * 1024 * 1024;
const MAX_OVERLAY_SEGMENTS: usize = 8192;
pub(crate) const HIGHLIGHT_COLOR: egui::Color32 = egui::Color32::from_rgb(228, 116, 255);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Key {
    session: Uuid,
    revision: u64,
    feature: Uuid,
    asset: Uuid,
}

struct Pending {
    key: Key,
    receiver: Receiver<Result<NativeTopologyReview, String>>,
}

struct Ready {
    key: Key,
    review: NativeTopologyReview,
}

#[derive(Clone, Debug)]
pub(crate) struct TopologyOverlay {
    pub component_id: Uuid,
    pub asset_id: Uuid,
    pub points: Vec<[f64; 3]>,
    pub lines: Vec<[[f64; 3]; 2]>,
    pub label: String,
}

#[derive(Default)]
pub(crate) struct NativeTopologyWorkbench {
    open: bool,
    pending: Option<Pending>,
    ready: Option<Ready>,
    error: Option<String>,
    address: Option<TopologyAddress>,
    occurrence: Option<Uuid>,
}

impl Key {
    fn for_feature(session: &DocumentSession, feature: Uuid) -> Option<Self> {
        let result = session
            .document()
            .extrude_features
            .iter()
            .find(|f| f.id == feature && f.state == ExtrudeFeatureState::UpToDate)?;
        Some(Self {
            session: session.session_id(),
            revision: session.revision(),
            feature,
            asset: result.result_geometry_asset_id?,
        })
    }
    fn current(self, session: &DocumentSession) -> bool {
        Self::for_feature(session, self.feature) == Some(self)
    }
}

fn occurrences(
    doc: &ProjectDocument,
    asset: Uuid,
) -> impl Iterator<Item = &mecha_domain::Component> {
    // Upstream result is deliberately hidden by the normal feature viewport.
    let visible = !doc
        .generated_geometry_provenance
        .iter()
        .any(|p| p.upstream_geometry_asset_id == Some(asset));
    doc.components
        .iter()
        .filter(move |c| visible && c.geometry_asset_id == Some(asset))
}

impl NativeTopologyWorkbench {
    pub fn is_busy(&self) -> bool {
        self.pending.is_some()
    }

    pub fn request(
        &mut self,
        session: &DocumentSession,
        feature: Uuid,
        staged: &[Arc<AssetObject>],
        path: Option<&Path>,
        selected_component: Option<Uuid>,
    ) -> Result<(), String> {
        if self.pending.is_some() {
            return Err("Native topology inspection still running.".into());
        }
        let key = Key::for_feature(session, feature)
            .ok_or("Recompute this feature before inspecting topology.")?;
        let asset = session
            .document()
            .generated_geometry_assets
            .iter()
            .find(|a| a.id == key.asset)
            .ok_or("Generated asset missing.")?;
        let digest = asset
            .brep_sha256
            .as_deref()
            .ok_or("Native B-rep not available.")?;
        let length = asset
            .brep_byte_length
            .ok_or("Native B-rep length missing.")?;
        if length > MAX_BREP_BYTES {
            return Err("Native result exceeds the 32 MiB inspection budget.".into());
        }
        let staged = staged.iter().find(|o| o.sha256 == digest).cloned();
        let path = path.map(Path::to_owned);
        if staged.is_none() && path.is_none() {
            return Err("Save or recompute the native feature first.".into());
        }
        // Use the immutable input document; the returned result is accepted
        // only if the *same* session/revision/current result still exists.
        let doc = session.document().clone();
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("native-topology-review".into())
            .spawn(move || {
                let result = (|| -> Result<NativeTopologyReview, String> {
                    let object = match staged {
                        Some(obj) => obj,
                        None => {
                            let (_, obj) = mecha_project::load_project_generated_geometry_brep(
                                path.as_deref().ok_or("Project path missing.")?,
                                key.asset,
                            )
                            .map_err(|e| e.to_string())?;
                            Arc::new(obj)
                        }
                    };
                    if object.bytes.len() as u64 > MAX_BREP_BYTES {
                        return Err("Native B-rep exceeds inspection budget.".into());
                    }
                    NativeTopologyReview::inspect(&doc, key.feature, &object, &TruckKernel::new())
                        .map_err(|e| e.to_string())
                })();
                let _ = tx.send(result);
            })
            .map_err(|e| e.to_string())?;
        self.open = true;
        self.pending = Some(Pending { key, receiver: rx });
        self.ready = None;
        self.error = None;
        self.address = None;
        let mut candidates = occurrences(session.document(), key.asset);
        self.occurrence = selected_component
            .filter(|id| occurrences(session.document(), key.asset).any(|c| c.id == *id))
            .or_else(|| {
                let first = candidates.next()?.id;
                candidates.next().is_none().then_some(first)
            });
        Ok(())
    }

    pub fn poll(&mut self, session: &DocumentSession, ctx: &egui::Context) {
        if self.ready.as_ref().is_some_and(|r| !r.key.current(session)) {
            self.ready = None;
            self.address = None;
            self.error = Some("Document changed. Inspect the current feature result again.".into());
        }
        if let Some(pending) = self.pending.as_ref() {
            match pending.receiver.try_recv() {
                Ok(result) => {
                    let key = pending.key;
                    self.pending = None;
                    if !key.current(session) {
                        self.error = Some("Discarded an outdated topology result.".into());
                        return;
                    }
                    match result {
                        Ok(review) => {
                            self.address = Some(TopologyAddress {
                                shell: 0,
                                kind: TopologyKind::Face,
                                index: 0,
                            });
                            self.ready = Some(Ready { key, review });
                        }
                        Err(error) => self.error = Some(error),
                    }
                }
                Err(TryRecvError::Empty) => ctx.request_repaint_after(Duration::from_millis(50)),
                Err(TryRecvError::Disconnected) => {
                    self.pending = None;
                    self.error = Some("Native topology worker stopped.".into());
                }
            }
        }
    }

    pub fn draw(&mut self, ctx: &egui::Context, session: &DocumentSession) {
        self.poll(session, ctx);
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("Native topology").open(&mut open).default_width(360.).show(ctx, |ui| {
            ui.weak("Inspect the native result. Purple highlights are X-ray outlines, sampled for curved edges; not measurements or depth-occluded picking.");
            if self.pending.is_some() { ui.spinner(); ui.label("Inspecting native B-rep…"); }
            if let Some(error) = &self.error { ui.colored_label(egui::Color32::YELLOW, error); }
            let Some(ready) = &self.ready else { return; };
            let doc = session.document();
            let name = doc.extrude_features.iter().find(|f| f.id == ready.key.feature).map(|f| f.name.as_str()).unwrap_or("Feature");
            ui.strong(name);
            let catalog = ready.review.catalog();
            let mut address = self.address.unwrap_or(TopologyAddress { shell: 0, kind: TopologyKind::Face, index: 0 });
            ui.horizontal_wrapped(|ui| {
                ui.label(format!("{} shells", catalog.shells.len()));
                let old_shell = address.shell;
                ui.add(egui::DragValue::new(&mut address.shell).prefix("Shell ").range(0..=catalog.shells.len().saturating_sub(1) as u32));
                if address.shell != old_shell { address.index = 0; }
            });
            let Some(shell) = catalog.shells.get(address.shell as usize) else { return; };
            ui.label(format!("{} faces · {} edges · {} vertices", shell.faces.len(), shell.edges.len(), shell.vertices_m.len()));
            let old_kind = address.kind;
            ui.horizontal(|ui| {
                ui.selectable_value(&mut address.kind, TopologyKind::Face, "Face");
                ui.selectable_value(&mut address.kind, TopologyKind::Edge, "Edge");
                ui.selectable_value(&mut address.kind, TopologyKind::Vertex, "Vertex");
            });
            if old_kind != address.kind { address.index = 0; }
            let count = match address.kind { TopologyKind::Face => shell.faces.len(), TopologyKind::Edge => shell.edges.len(), TopologyKind::Vertex => shell.vertices_m.len() };
            address.index = address.index.min(count.saturating_sub(1) as u32);
            ui.horizontal(|ui| {
                if ui.add_enabled(address.index > 0, egui::Button::new("Previous")).clicked() { address.index -= 1; }
                ui.add(egui::DragValue::new(&mut address.index).prefix("Index ").range(0..=count.saturating_sub(1) as u32));
                if ui.add_enabled((address.index as usize)+1 < count, egui::Button::new("Next")).clicked() { address.index += 1; }
            });
            self.address = Some(address);
            if let Ok(reference) = ready.review.reference(doc, address) {
                if let Ok(element) = ready.review.resolve(doc, &reference) {
                    match element {
                        TopologyElement::Vertex(v) => { ui.label(format!("Native XYZ: {:.3}, {:.3}, {:.3} mm", v[0]*1000.,v[1]*1000.,v[2]*1000.)); },
                        TopologyElement::Edge(e) => { ui.label(format!("{:?} · vertices {} / {}", e.curve, e.vertices[0], e.vertices[1])); },
                        TopologyElement::Face(f) => { ui.label(format!("{:?} · {} boundary wires · {} edge uses", f.surface, f.wires.len(), f.wires.iter().map(Vec::len).sum::<usize>())); },
                    }
                }
                if ui.button("Copy verified topology reference").clicked() {
                    if let Ok(json) = serde_json::to_string_pretty(&reference) { ctx.copy_text(json); }
                }
            }
            let candidates: Vec<_> = occurrences(doc, ready.key.asset).collect();
            if candidates.is_empty() {
                self.occurrence = None;
                ui.weak("No visible occurrence (possibly an upstream feature). Catalog only.");
            } else {
                egui::ComboBox::from_label("Highlight occurrence").selected_text(candidates.iter().find(|c| Some(c.id) == self.occurrence).map(|c| c.name.as_str()).unwrap_or("Choose occurrence")).show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.occurrence, None, "No highlight");
                    for c in candidates { ui.selectable_value(&mut self.occurrence, Some(c.id), c.name.as_str()); }
                });
            }
            ui.weak("References are bound to this exact native result; recompute requires reinspection.");
        });
        self.open = open;
    }

    pub fn overlay(&self, session: &DocumentSession) -> Option<TopologyOverlay> {
        if !self.open {
            return None;
        }
        let ready = self.ready.as_ref().filter(|r| r.key.current(session))?;
        let component_id = self
            .occurrence
            .filter(|id| occurrences(session.document(), ready.key.asset).any(|c| c.id == *id))?;
        let address = self.address?;
        let reference = ready.review.reference(session.document(), address).ok()?;
        let element = ready.review.resolve(session.document(), &reference).ok()?;
        let shell = ready.review.catalog().shells.get(address.shell as usize)?;
        let mut overlay = TopologyOverlay {
            component_id,
            asset_id: ready.key.asset,
            points: Vec::new(),
            lines: Vec::new(),
            label: format!(
                "Native {:?} {}:{}",
                address.kind, address.shell, address.index
            ),
        };
        let mut incomplete = false;
        let mut add_edge = |index: usize| -> Option<()> {
            let edge = shell.edges.get(index)?;
            let a = *shell.vertices_m.get(edge.vertices[0] as usize)?;
            let b = *shell.vertices_m.get(edge.vertices[1] as usize)?;
            if edge.curve == CurveKind::Line {
                if overlay.lines.len() >= MAX_OVERLAY_SEGMENTS {
                    incomplete = true;
                    return Some(());
                }
                overlay.lines.push([a, b]);
            } else if let Some(samples) = &edge.display_samples_m {
                if overlay.lines.len() + samples.len().saturating_sub(1) > MAX_OVERLAY_SEGMENTS {
                    incomplete = true;
                    return Some(());
                }
                overlay
                    .lines
                    .extend(samples.windows(2).map(|p| [p[0], p[1]]));
            } else {
                // Never draw a straight chord pretending to be the curve.
                if overlay.points.len() < MAX_OVERLAY_SEGMENTS {
                    overlay.points.extend([a, b]);
                }
                incomplete = true;
            }
            Some(())
        };
        match element {
            TopologyElement::Vertex(v) => overlay.points.push(*v),
            TopologyElement::Edge(_) => add_edge(address.index as usize)?,
            TopologyElement::Face(f) => {
                for wire in &f.wires {
                    for edge in wire {
                        add_edge(edge.edge as usize)?;
                    }
                }
            }
        }
        if incomplete {
            overlay.label.push_str(" · partial outline");
        }
        Some(overlay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MechaLabApp, viewport};
    use mecha_application::{DocumentCommand, create_extrude_feature};
    use mecha_domain::{Sketch, SketchEntity, SketchGeometry};
    use std::{collections::HashMap, time::Instant};

    fn wait_for_review(
        panel: &mut NativeTopologyWorkbench,
        session: &DocumentSession,
        ctx: &egui::Context,
    ) {
        let deadline = Instant::now() + Duration::from_secs(15);
        while panel.is_busy() {
            panel.poll(session, ctx);
            assert!(Instant::now() < deadline, "topology worker timed out");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn native_workbench_draws_verified_topology_and_discards_stale_worker_results() {
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let mut sketch = Sketch::new("Native outline rectangle", None);
        let points = [[0., 0.], [0.1, 0.], [0.1, 0.1], [0., 0.1], [0., 0.]];
        sketch.entities.extend(points.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        let feature =
            create_extrude_feature(&sketch, "Outline box", 0.1, Default::default()).unwrap();
        let feature_id = feature.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(sketch),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(feature),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(feature_id, true);
        let deadline = Instant::now() + Duration::from_secs(20);
        while app.session.document().extrude_features[0].state != ExtrudeFeatureState::UpToDate {
            app.poll_feature_recompute();
            assert!(Instant::now() < deadline, "{}", app.status);
            std::thread::sleep(Duration::from_millis(10));
        }
        let doc = app.session.document().clone();
        let revision = app.session.revision();
        let asset = doc.generated_geometry_assets[0].clone();
        let component = doc
            .components
            .iter()
            .find(|c| c.geometry_asset_id == Some(asset.id))
            .unwrap();
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                feature_id,
                &app.staged_asset_objects,
                None,
                Some(component.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let overlay = panel.overlay(&app.session).expect("native face outline");
        assert_eq!(overlay.component_id, component.id);
        assert_eq!(overlay.lines.len(), 4);

        let mesh_object = app
            .staged_asset_objects
            .iter()
            .find(|o| o.sha256 == asset.mesh_sha256)
            .unwrap();
        let mut cache = HashMap::new();
        cache.insert(
            asset.id,
            viewport::ViewportMesh::decode_generated_with_budget(
                &asset,
                &mesh_object.bytes,
                100_000,
            )
            .unwrap(),
        );
        let mut scratch = viewport::ViewportScratch::default();
        scratch.native_topology_overlay = Some(overlay);
        let mut camera = viewport::ViewportCamera::default();
        let mut selection = Some(component.id);
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960., 640.),
                )),
                ..Default::default()
            },
            |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    viewport::draw_with_scratch(
                        ui,
                        &doc,
                        &cache,
                        &mut camera,
                        &mut selection,
                        &mut scratch,
                    );
                });
            },
        );
        assert!(output.shapes.iter().any(|s| matches!(&s.shape, egui::Shape::LineSegment { stroke, .. } if stroke.color == HIGHLIGHT_COLOR)), "native outline line was not submitted");
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            shell: 0,
            kind: TopologyKind::Edge,
            index: 0,
        });
        assert_eq!(panel.overlay(&app.session).unwrap().lines.len(), 1);
        panel.address = Some(TopologyAddress {
            shell: 0,
            kind: TopologyKind::Vertex,
            index: 0,
        });
        assert_eq!(panel.overlay(&app.session).unwrap().points.len(), 1);
        assert_eq!(app.session.document(), &doc);
        assert_eq!(app.session.revision(), revision);

        let dir = std::env::temp_dir().join(format!("mecha-topology-workbench-{}", Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("outline.json");
        let objects: Vec<_> = app
            .staged_asset_objects
            .iter()
            .map(|o| o.as_ref().clone())
            .collect();
        mecha_project::save_project_with_assets(&path, &doc, &objects).unwrap();
        let reopened =
            DocumentSession::new_clean(mecha_project::load_project(&path).unwrap()).unwrap();
        assert!(panel.overlay(&reopened).is_none()); // Different session.
        panel
            .request(&reopened, feature_id, &[], Some(&path), Some(component.id))
            .unwrap();
        wait_for_review(&mut panel, &reopened, &ctx);
        assert_eq!(panel.overlay(&reopened).unwrap().lines.len(), 4);
        assert_eq!(reopened.document(), &doc);
        let mut edited = reopened.document().extrude_features[0].clone();
        edited.distance_m = 0.15;
        let mut reopened = reopened;
        // Start another request, change the feature before accepting the answer.
        panel
            .request(&reopened, feature_id, &[], Some(&path), Some(component.id))
            .unwrap();
        reopened
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(edited),
                },
                reopened.revision(),
            )
            .unwrap();
        wait_for_review(&mut panel, &reopened, &ctx);
        assert!(panel.overlay(&reopened).is_none());
        assert!(panel.ready.is_none());
        assert!(panel.error.as_deref().unwrap().contains("outdated"));
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
