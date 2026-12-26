//! Read-only native-result inspection. Worker loads a staged/verified sidecar,
//! builds a neutral catalog, and drops native topology before returning.

use eframe::egui;
use mecha_application::{
    DocumentSession, TruckKernel,
    geometry::topology::{
        CurveKind, TopologyAddress, TopologyCatalog, TopologyElement, TopologyKind,
    },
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

const MAX_PICK_PRIMITIVES: usize = 32_768;
const PICK_RADIUS_PX: f32 = 8.0;
const AMBIGUITY_MARGIN_PX: f32 = 1.0;
pub(crate) const PICK_HOVER_COLOR: egui::Color32 = egui::Color32::from_rgb(117, 245, 244);

#[derive(Clone, Copy, Debug)]
struct PickPrimitive {
    address: TopologyAddress,
    endpoints: [[f64; 3]; 2],
}

#[derive(Clone, Debug)]
struct PickGeometry {
    primitives: Arc<[PickPrimitive]>,
    triangles: Arc<[PickTriangle]>,
    omitted: usize,
}
#[derive(Clone, Copy, Debug)]
struct PickTriangle {
    address: TopologyAddress,
    points_m: [[f64; 3]; 3],
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum PickOutcome {
    Hit(TopologyAddress),
    Ambiguous,
    Miss,
}

#[derive(Clone, Debug)]
pub(crate) struct PickScene {
    key: Key,
    pub component_id: Uuid,
    pub asset_id: Uuid,
    pub kind: TopologyKind,
    geometry: PickGeometry,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct PickEvent {
    key: Key,
    component_id: Uuid,
    kind: TopologyKind,
    outcome: PickOutcome,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct PickResult {
    pub outcome: PickOutcome,
    pub nearest: Option<egui::Pos2>,
}

impl PickScene {
    /// Screen-space X-ray selection. Repeated samples of one native edge are
    /// ONE candidate; different addresses within the ambiguity margin are
    /// intentionally not resolved by arbitrary index or mesh triangle order.
    pub fn pick(
        &self,
        pointer: egui::Pos2,
        project: impl Fn([f64; 3]) -> Option<(egui::Pos2, f64)>,
    ) -> PickResult {
        if self.kind == TopologyKind::Face {
            pick_face_triangles(&self.geometry.triangles, pointer, project)
        } else {
            pick_primitives(&self.geometry.primitives, pointer, |p| {
                project(p).map(|(screen, _)| screen)
            })
        }
    }
    pub fn event(&self, result: PickResult) -> PickEvent {
        PickEvent {
            key: self.key,
            component_id: self.component_id,
            kind: self.kind,
            outcome: result.outcome,
        }
    }
    pub fn omitted(&self) -> usize {
        self.geometry.omitted
    }
}

fn pick_primitives(
    primitives: &[PickPrimitive],
    pointer: egui::Pos2,
    project: impl Fn([f64; 3]) -> Option<egui::Pos2>,
) -> PickResult {
    let mut hits = std::collections::HashMap::<TopologyAddress, (f32, egui::Pos2)>::new();
    for primitive in primitives {
        let (Some(a), Some(b)) = (
            project(primitive.endpoints[0]),
            project(primitive.endpoints[1]),
        ) else {
            continue;
        };
        let ab = b - a;
        let denominator = ab.length_sq();
        let t = if denominator > 0.0 {
            ((pointer - a).dot(ab) / denominator).clamp(0., 1.)
        } else {
            0.
        };
        let nearest = a + ab * t;
        let distance = pointer.distance(nearest);
        if !distance.is_finite() || distance > PICK_RADIUS_PX {
            continue;
        }
        let prior = hits.entry(primitive.address).or_insert((distance, nearest));
        if distance < prior.0 {
            *prior = (distance, nearest);
        }
    }
    let Some((&address, &(distance, nearest))) = hits.iter().min_by(|a, b| a.1.0.total_cmp(&b.1.0))
    else {
        return PickResult {
            outcome: PickOutcome::Miss,
            nearest: None,
        };
    };
    if hits
        .iter()
        .any(|(&other, (d, _))| other != address && *d - distance <= AMBIGUITY_MARGIN_PX)
    {
        return PickResult {
            outcome: PickOutcome::Ambiguous,
            nearest: None,
        };
    }
    PickResult {
        outcome: PickOutcome::Hit(address),
        nearest: Some(nearest),
    }
}

/// Orthographic face picking against individually trimmed native face
/// triangles. Greater camera-space depth is closest to the eye.
/// Compare distinct face addresses, not triangles on one face.
fn pick_face_triangles(
    triangles: &[PickTriangle],
    pointer: egui::Pos2,
    project: impl Fn([f64; 3]) -> Option<(egui::Pos2, f64)>,
) -> PickResult {
    let mut hits = std::collections::HashMap::<TopologyAddress, f64>::new();
    for triangle in triangles {
        let [Some((a, da)), Some((b, db)), Some((c, dc))] = triangle.points_m.map(&project) else {
            continue;
        };
        let sub = |a: egui::Pos2, b: egui::Pos2| {
            [
                f64::from(a.x) - f64::from(b.x),
                f64::from(a.y) - f64::from(b.y),
            ]
        };
        let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
        let ab = sub(b, a);
        let ac = sub(c, a);
        let ap = sub(pointer, a);
        let den = cross(ab, ac);
        if !den.is_finite() || den.abs() <= 1e-6 {
            continue;
        }
        let u = cross(ap, ac) / den;
        let v = cross(ab, ap) / den;
        let w = 1. - u - v;
        // No pixel-radius dilation: holes and trimmed boundaries remain
        // holes. The small barycentric tolerance is numerical only.
        if [u, v, w].iter().any(|x| !x.is_finite() || *x < -1e-7) {
            continue;
        }
        let depth = w * da + u * db + v * dc;
        if !depth.is_finite() {
            continue;
        }
        let best = hits.entry(triangle.address).or_insert(depth);
        *best = best.max(depth);
    }
    let Some((&address, &depth)) = hits.iter().max_by(|a, b| a.1.total_cmp(b.1)) else {
        return PickResult {
            outcome: PickOutcome::Miss,
            nearest: None,
        };
    };
    if hits
        .iter()
        .any(|(&other, &d)| other != address && depth - d <= 1e-8)
    {
        return PickResult {
            outcome: PickOutcome::Ambiguous,
            nearest: None,
        };
    }
    PickResult {
        outcome: PickOutcome::Hit(address),
        nearest: Some(pointer),
    }
}

fn build_pick_geometry(
    catalog: &TopologyCatalog,
    kind: TopologyKind,
) -> Result<PickGeometry, String> {
    let mut primitives = Vec::new();
    let mut triangles = Vec::new();
    let mut omitted = 0;
    for (shell_index, shell) in catalog.shells.iter().enumerate() {
        let shell_index = u32::try_from(shell_index).map_err(|_| "Shell index overflow.")?;
        match kind {
            TopologyKind::Vertex => {
                if shell.vertices_m.len() > MAX_PICK_PRIMITIVES.saturating_sub(primitives.len()) {
                    return Err("Vertex picking budget exceeded. Use catalog selection.".into());
                }
                for (index, &point) in shell.vertices_m.iter().enumerate() {
                    primitives.push(PickPrimitive {
                        address: topo_address(shell_index, kind, index)?,
                        endpoints: [point, point],
                    });
                }
            }
            TopologyKind::Edge => {
                for (index, edge) in shell.edges.iter().enumerate() {
                    let address = topo_address(shell_index, kind, index)?;
                    if edge.curve == CurveKind::Line {
                        if primitives.len() >= MAX_PICK_PRIMITIVES {
                            return Err(
                                "Edge picking budget exceeded. Use catalog selection.".into()
                            );
                        }
                        primitives.push(PickPrimitive {
                            address,
                            endpoints: [
                                *shell
                                    .vertices_m
                                    .get(edge.vertices[0] as usize)
                                    .ok_or("Invalid edge vertex.")?,
                                *shell
                                    .vertices_m
                                    .get(edge.vertices[1] as usize)
                                    .ok_or("Invalid edge vertex.")?,
                            ],
                        });
                    } else if let Some(samples) = &edge.display_samples_m {
                        if samples.len().saturating_sub(1)
                            > MAX_PICK_PRIMITIVES.saturating_sub(primitives.len())
                        {
                            return Err(
                                "Edge picking budget exceeded. Use catalog selection.".into()
                            );
                        }
                        primitives.extend(samples.windows(2).map(|p| PickPrimitive {
                            address,
                            endpoints: [p[0], p[1]],
                        }));
                    } else {
                        omitted += 1;
                    }
                }
            }
            TopologyKind::Face => {
                for (index, face) in shell.faces.iter().enumerate() {
                    let address = topo_address(shell_index, kind, index)?;
                    // If a front face is missing, selecting a rear face would
                    // be misleading: withhold picking for the entire solid.
                    let mesh = face
                        .display_triangles_m
                        .as_ref()
                        .ok_or("Incomplete native face tessellation. Use catalog selection.")?;
                    if mesh.len() > MAX_PICK_PRIMITIVES.saturating_sub(triangles.len()) {
                        return Err("Face picking budget exceeded. Use catalog selection.".into());
                    }
                    triangles.extend(
                        mesh.iter()
                            .map(|&points_m| PickTriangle { address, points_m }),
                    );
                }
            }
        }
    }
    if primitives.is_empty() && triangles.is_empty() {
        return Err("No supported native pick primitives. Use catalog selection.".into());
    }
    Ok(PickGeometry {
        primitives: Arc::from(primitives),
        triangles: Arc::from(triangles),
        omitted,
    })
}

fn topo_address(shell: u32, kind: TopologyKind, index: usize) -> Result<TopologyAddress, String> {
    Ok(TopologyAddress {
        shell,
        kind,
        index: u32::try_from(index).map_err(|_| "Topology index overflow.")?,
    })
}

#[derive(Default)]
pub(crate) struct NativeTopologyWorkbench {
    open: bool,
    pending: Option<Pending>,
    ready: Option<Ready>,
    error: Option<String>,
    address: Option<TopologyAddress>,
    occurrence: Option<Uuid>,
    pick_enabled: bool,
    pick_cache: Option<(Key, TopologyKind, PickGeometry)>,
    pick_notice: Option<String>,
    datum_inward: bool,
    datum_offset_mm: f64,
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
        self.pick_enabled = false;
        self.pick_cache = None;
        self.pick_notice = None;
        self.datum_inward = false;
        self.datum_offset_mm = 0.0;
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
            self.pick_enabled = false;
            self.pick_cache = None;
            self.pick_notice = None;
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

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &DocumentSession,
        locked: bool,
    ) -> Option<(u64, mecha_domain::ReferenceFrame, mecha_domain::Sketch)> {
        self.poll(session, ctx);
        if !self.open {
            return None;
        }
        let mut draft = None;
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
            ui.add_enabled_ui(self.occurrence.is_some(), |ui| {
                ui.checkbox(&mut self.pick_enabled, if address.kind==TopologyKind::Face {"Pick front face of selected occurrence"} else {"Pick in viewport (X-ray)"});
            });
            if self.pick_enabled {
                if address.kind==TopologyKind::Face {
                    ui.weak("Click inside a trimmed native face. Nearest face of this occurrence wins; other components are not occlusion-tested. Equal-depth faces are refused.");
                } else {
                    ui.weak("Click near a native edge or vertex. Overlapping candidates are refused; rotate or zoom to separate them. Curved edge picking uses display samples.");
                }
            }
            if let Some(notice) = &self.pick_notice { ui.weak(notice); }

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
            if address.kind == TopologyKind::Face {
                ui.separator();
                ui.strong("Sketch on fixed face datum");
                ui.weak("Snapshot the exact plane into a body-local reference frame. It follows component placement, NOT face changes after recompute.");
                ui.checkbox(&mut self.datum_inward, "Inward sketch normal (for cutting)");
                ui.add(egui::DragValue::new(&mut self.datum_offset_mm).range(0.0..=1000.0).suffix(" mm outside face").speed(0.1));
                if let Some(occurrence) = self.occurrence {
                    if let Some(c) = doc.components.iter().find(|c| c.id == occurrence) {
                        ui.label(format!("Target: {} ({})", c.name, c.id));
                    }
                    let proposal = ready.review.reference(doc, address).and_then(|reference|
                        ready.review.fixed_face_sketch(doc, &reference, occurrence, self.datum_inward, self.datum_offset_mm * 0.001));
                    match proposal {
                        Ok((frame, sketch)) => {
                            let p = frame.transform.position_m.map(|v| v*1000.0);
                            ui.label(format!("Body-local origin: {:.3}, {:.3}, {:.3} mm", p[0], p[1], p[2]));
                            if ui.add_enabled(!locked, egui::Button::new("Create fixed datum and sketch")).clicked() {
                                draft = Some((ready.key.revision, frame, sketch));
                            }
                        }
                        Err(error) => { ui.weak(error.to_string()); }
                    }
                } else {
                    ui.weak("Choose a visible occurrence first.");
                }
            }
            ui.weak("References are bound to this exact native result; recompute requires reinspection.");
        });
        self.open = open;
        if draft.is_some() {
            self.open = false;
            self.pick_enabled = false;
        }
        draft
    }

    pub fn pick_scene(&mut self, session: &DocumentSession) -> Option<PickScene> {
        if !self.open || !self.pick_enabled {
            return None;
        }
        let ready = self.ready.as_ref().filter(|r| r.key.current(session))?;
        let component_id = self
            .occurrence
            .filter(|id| occurrences(session.document(), ready.key.asset).any(|c| c.id == *id))?;
        let kind = self.address?.kind;
        if self
            .pick_cache
            .as_ref()
            .is_none_or(|(key, k, _)| *key != ready.key || *k != kind)
        {
            match build_pick_geometry(ready.review.catalog(), kind) {
                Ok(geometry) => self.pick_cache = Some((ready.key, kind, geometry)),
                Err(error) => {
                    self.pick_enabled = false;
                    self.pick_notice = Some(error);
                    return None;
                }
            }
        }
        let (_, _, geometry) = self.pick_cache.as_ref()?;
        Some(PickScene {
            key: ready.key,
            component_id,
            asset_id: ready.key.asset,
            kind,
            geometry: geometry.clone(),
        })
    }

    pub fn accept_pick(&mut self, session: &DocumentSession, event: PickEvent) {
        // A viewport event is valid only for the same exact review, selected
        // occurrence, active category and currently enabled interaction.
        if !self.open
            || !self.pick_enabled
            || !event.key.current(session)
            || self.occurrence != Some(event.component_id)
            || self.address.is_none_or(|a| a.kind != event.kind)
        {
            return;
        }
        let Some(ready) = self.ready.as_ref().filter(|r| r.key == event.key) else {
            return;
        };
        match event.outcome {
            PickOutcome::Hit(address)
                if address.kind == event.kind
                    && ready.review.reference(session.document(), address).is_ok() =>
            {
                self.address = Some(address);
                self.pick_notice = None;
            }
            PickOutcome::Ambiguous => {
                self.pick_notice = Some(
                    "Overlapping native candidates: rotate/zoom or select from the catalog.".into(),
                )
            }
            PickOutcome::Miss => {
                self.pick_notice = Some(
                    if event.kind == TopologyKind::Face {
                        "No trimmed native face under this pointer."
                    } else {
                        "No supported native element within 8 pixels."
                    }
                    .into(),
                )
            }
            _ => {}
        }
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
    fn pick_distinguishes_native_addresses_and_refuses_ambiguous_projection() {
        let a = TopologyAddress {
            shell: 0,
            kind: TopologyKind::Edge,
            index: 2,
        };
        let b = TopologyAddress {
            shell: 0,
            kind: TopologyKind::Edge,
            index: 3,
        };
        let vertex = TopologyAddress {
            kind: TopologyKind::Vertex,
            index: 0,
            ..a
        };
        let p = |x, y| [x, y, 0.];
        let mut primitives = vec![
            PickPrimitive {
                address: a,
                endpoints: [p(0., 0.), p(20., 0.)],
            },
            PickPrimitive {
                address: a,
                endpoints: [p(20., 0.), p(40., 0.)],
            },
        ];
        let project = |p: [f64; 3]| Some(egui::pos2(p[0] as f32, p[1] as f32));
        let pointer = egui::pos2(20., 0.);
        // Two segments of one curve are a single address, not an ambiguity.
        assert_eq!(
            pick_primitives(&primitives, pointer, project).outcome,
            PickOutcome::Hit(a)
        );
        primitives.push(PickPrimitive {
            address: b,
            endpoints: [p(0., 0.5), p(40., 0.5)],
        });
        assert_eq!(
            pick_primitives(&primitives, pointer, project).outcome,
            PickOutcome::Ambiguous
        );
        primitives.reverse();
        assert_eq!(
            pick_primitives(&primitives, pointer, project).outcome,
            PickOutcome::Ambiguous
        );
        assert_eq!(
            pick_primitives(&primitives, egui::pos2(20., 30.), project).outcome,
            PickOutcome::Miss
        );
        let points = [PickPrimitive {
            address: vertex,
            endpoints: [p(3., 4.), p(3., 4.)],
        }];
        assert_eq!(
            pick_primitives(&points, egui::pos2(4., 5.), project).outcome,
            PickOutcome::Hit(vertex)
        );
        assert_eq!(
            pick_primitives(&points, egui::pos2(20., 20.), project).outcome,
            PickOutcome::Miss
        );
    }

    #[test]
    fn trimmed_kernel_face_picking_leaves_through_hole_empty_and_chooses_front_cap() {
        use mecha_application::geometry::{
            ExtrudeRequest, GeometryKernel, ProfileLoop2d, ProfileSegment2d,
        };
        let points = [[0., 0.], [0.1, 0.], [0.1, 0.1], [0., 0.1], [0., 0.]];
        let kernel = TruckKernel::new();
        let solid = kernel
            .create_extrusion(&ExtrudeRequest {
                outer_boundary: ProfileLoop2d {
                    segments: points
                        .windows(2)
                        .map(|p| ProfileSegment2d::Line {
                            start_m: p[0],
                            end_m: p[1],
                        })
                        .collect(),
                },
                hole_boundaries: vec![ProfileLoop2d {
                    segments: vec![ProfileSegment2d::CircularArc {
                        center_m: [0.05, 0.05],
                        radius_m: 0.02,
                        start_angle_rad: 0.,
                        sweep_angle_rad: -std::f64::consts::TAU,
                    }],
                }],
                direction_unit: [0., 0., 1.],
                distance_m: 0.05,
                linear_tolerance_m: 1e-9,
            })
            .unwrap();
        let native = kernel.serialize_shape(&solid).unwrap();
        let catalog = kernel
            .inspect_topology(&kernel.deserialize_shape(&native).unwrap())
            .unwrap();
        let geom = build_pick_geometry(&catalog, TopologyKind::Face).unwrap();
        assert!(!geom.triangles.is_empty());
        let top = catalog.shells[0]
            .faces
            .iter()
            .position(|f| {
                f.wires.len() == 2
                    && f.display_triangles_m
                        .as_ref()
                        .unwrap()
                        .iter()
                        .flatten()
                        .all(|p| (p[2] - 0.05).abs() < 1e-8)
            })
            .unwrap();
        let bottom = catalog.shells[0]
            .faces
            .iter()
            .position(|f| {
                f.wires.len() == 2
                    && f.display_triangles_m
                        .as_ref()
                        .unwrap()
                        .iter()
                        .flatten()
                        .all(|p| p[2].abs() < 1e-8)
            })
            .unwrap();
        let projection = |p: [f64; 3]| {
            Some((
                egui::pos2((p[0] * 1000.) as f32, (p[1] * 1000.) as f32),
                p[2],
            ))
        };
        let pointer = egui::pos2(20., 20.);
        assert_eq!(
            pick_face_triangles(&geom.triangles, pointer, projection).outcome,
            PickOutcome::Hit(topo_address(0, TopologyKind::Face, top).unwrap())
        );
        assert_eq!(
            pick_face_triangles(&geom.triangles, pointer, |p| projection(p)
                .map(|(s, d)| (s, -d)))
            .outcome,
            PickOutcome::Hit(topo_address(0, TopologyKind::Face, bottom).unwrap())
        );
        assert_eq!(
            pick_face_triangles(&geom.triangles, egui::pos2(50., 50.), projection).outcome,
            PickOutcome::Miss
        );
        // An unavailable front-face mesh must never expose the rear face.
        let mut incomplete = catalog.clone();
        incomplete.shells[0].faces[top].display_triangles_m = None;
        assert!(build_pick_geometry(&incomplete, TopologyKind::Face).is_err());
        // A distinct face sharing the same front triangle is ambiguous.
        let mut overlap = geom.triangles.to_vec();
        let mut front = overlap
            .iter()
            .find(|t| {
                t.address.index == top as u32
                    && pick_face_triangles(std::slice::from_ref(t), pointer, projection).outcome
                        == PickOutcome::Hit(t.address)
            })
            .copied()
            .unwrap();
        front.address.index = 999;
        overlap.push(front);
        assert_eq!(
            pick_face_triangles(&overlap, pointer, projection).outcome,
            PickOutcome::Ambiguous
        );
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn verified_face_creates_fixed_datum_and_real_blind_recess() {
        use mecha_application::{
            create_pocket_feature,
            sketch_placement::{RigidTransform, resolve_sketch_plane},
        };
        use mecha_domain::{AssemblyBody, Transform};
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let mut profile = Sketch::new("60 x 35 plate", None);
        let pts = [[0., 0.], [0.06, 0.], [0.06, 0.035], [0., 0.035], [0., 0.]];
        profile.entities.extend(pts.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        let base =
            create_extrude_feature(&profile, "6 mm plate", 0.006, Default::default()).unwrap();
        let base_id = base.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(profile),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(base),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(base_id, true);
        let finish = |app: &mut MechaLabApp, id| {
            let deadline = Instant::now() + Duration::from_secs(30);
            while app
                .session
                .document()
                .extrude_features
                .iter()
                .find(|f| f.id == id)
                .unwrap()
                .state
                != ExtrudeFeatureState::UpToDate
            {
                app.poll_feature_recompute();
                assert!(Instant::now() < deadline, "{}", app.status);
                std::thread::sleep(Duration::from_millis(10));
            }
        };
        finish(&mut app, base_id);
        let asset_id = app
            .session
            .document()
            .extrude_features
            .iter()
            .find(|f| f.id == base_id)
            .unwrap()
            .result_geometry_asset_id
            .unwrap();
        let component = app
            .session
            .document()
            .components
            .iter()
            .find(|c| c.geometry_asset_id == Some(asset_id))
            .unwrap()
            .clone();
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddAssemblyBody {
                        body: AssemblyBody::new("Plate body", component.id, true),
                    },
                    DocumentCommand::SetComponentTransform {
                        component_id: component.id,
                        transform: Transform {
                            position_m: [0.1, -0.02, 0.03],
                            rotation_xyzw: [
                                0.,
                                0.,
                                std::f64::consts::FRAC_1_SQRT_2,
                                std::f64::consts::FRAC_1_SQRT_2,
                            ],
                            scale: [1.; 3],
                        },
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        let mut panel = NativeTopologyWorkbench::default();
        panel
            .request(
                &app.session,
                base_id,
                &app.staged_asset_objects,
                None,
                Some(component.id),
            )
            .unwrap();
        wait_for_review(&mut panel, &app.session, &ctx);
        let ready = panel.ready.as_ref().unwrap();
        let top = ready.review.catalog().shells[0]
            .faces
            .iter()
            .position(|f| {
                f.planar_frame.is_some_and(|p| {
                    p.normal_unit[2] > 0.999 && (p.origin_m[2] - 0.006).abs() < 1e-9
                })
            })
            .unwrap();
        let address = topo_address(0, TopologyKind::Face, top).unwrap();
        let reference = ready
            .review
            .reference(app.session.document(), address)
            .unwrap();
        // Shared occurrence cannot be interpreted as a one-copy change.
        let mut shared = app.session.document().clone();
        let mut twin = component.clone();
        twin.id = Uuid::new_v4();
        twin.transform.position_m = [0.2, 0.2, 0.];
        let twin_id = twin.id;
        shared.components.push(twin);
        for id in [component.id, twin_id] {
            assert!(
                ready
                    .review
                    .fixed_face_sketch(&shared, &reference, id, true, 0.0002)
                    .is_err()
            );
        }
        let mut no_body = app.session.document().clone();
        no_body.bodies.clear();
        assert!(
            ready
                .review
                .fixed_face_sketch(&no_body, &reference, component.id, true, 0.)
                .is_err()
        );
        assert!(
            ready
                .review
                .fixed_face_sketch(
                    app.session.document(),
                    &reference,
                    component.id,
                    true,
                    f64::NAN
                )
                .is_err()
        );
        let edge = ready
            .review
            .reference(
                app.session.document(),
                topo_address(0, TopologyKind::Edge, 0).unwrap(),
            )
            .unwrap();
        assert!(
            ready
                .review
                .fixed_face_sketch(app.session.document(), &edge, component.id, true, 0.)
                .is_err()
        );
        let (frame, mut sketch) = ready
            .review
            .fixed_face_sketch(
                app.session.document(),
                &reference,
                component.id,
                true,
                0.0002,
            )
            .unwrap();
        let frame_id = frame.id;
        let sketch_id = sketch.id;
        let local = RigidTransform::from_transform(&frame.transform)
            .unwrap()
            .inverse();
        // Establish exact target-local in-plane location independently of native U/V orientation.
        let corners = [
            [0.012, 0.009],
            [0.024, 0.009],
            [0.024, 0.017],
            [0.012, 0.017],
            [0.012, 0.009],
        ];
        let corners = corners.map(|p| {
            let q = local.transform_point([p[0], p[1], 0.0062]);
            assert!(q[2].abs() < 1e-9);
            [q[0], q[1]]
        });
        // Create an empty sketch exactly as the UI does; draw the cutter afterward.
        let rev = app.session.revision();
        let before = app.session.document().clone();
        app.create_fixed_face_sketch(rev, frame, sketch.clone());
        assert_eq!(app.sketch_selected_id, Some(sketch_id));
        assert!(app.show_sketch_workbench);
        let after = app.session.document().clone();
        let plane = resolve_sketch_plane(&after, Some(frame_id)).unwrap();
        assert!((plane.origin_m[2] - 0.0362).abs() < 1e-9);
        assert!((plane.normal_unit[2] + 1.).abs() < 1e-9);
        app.session.undo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &before);
        app.session.redo(app.session.revision()).unwrap();
        assert_eq!(app.session.document(), &after);
        // A pending draft from an older revision must not create another sketch.
        let (f, s) = ready
            .review
            .fixed_face_sketch(app.session.document(), &reference, component.id, true, 0.)
            .unwrap();
        app.create_fixed_face_sketch(rev, f, s);
        assert_eq!(app.session.document(), &after);
        sketch.entities.extend(corners.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        let pocket = create_pocket_feature(
            &sketch,
            "12 x 8 x 2 mm blind relief",
            0.0022,
            base_id,
            Default::default(),
        )
        .unwrap();
        let pocket_id = pocket.id;
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::UpdateSketch {
                        sketch: Box::new(sketch),
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(pocket),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        app.request_feature_recompute(pocket_id, true);
        finish(&mut app, pocket_id);
        let result = app
            .session
            .document()
            .extrude_features
            .iter()
            .find(|f| f.id == pocket_id)
            .unwrap()
            .result_geometry_asset_id
            .unwrap();
        let asset = app
            .session
            .document()
            .generated_geometry_assets
            .iter()
            .find(|a| a.id == result)
            .unwrap();
        let object = app
            .staged_asset_objects
            .iter()
            .find(|o| Some(&o.sha256) == asset.brep_sha256.as_ref())
            .unwrap();
        let review = NativeTopologyReview::inspect(
            app.session.document(),
            pocket_id,
            object,
            &TruckKernel::new(),
        )
        .unwrap();
        let vertices = &review.catalog().shells[0].vertices_m;
        for [x, y] in [
            [0.012, 0.009],
            [0.024, 0.009],
            [0.024, 0.017],
            [0.012, 0.017],
        ] {
            assert!(
                vertices.iter().any(|p| (p[0] - x).abs() < 1e-8
                    && (p[1] - y).abs() < 1e-8
                    && (p[2] - 0.004).abs() < 1e-8),
                "missing recess floor vertex"
            );
        }
        let dir = std::env::temp_dir().join(Uuid::new_v4().to_string());
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("face-sketch.json");
        let objects = app
            .staged_asset_objects
            .iter()
            .map(|o| (**o).clone())
            .collect::<Vec<_>>();
        mecha_project::save_project_with_assets(&path, app.session.document(), &objects).unwrap();
        let reopened = mecha_project::load_project(&path).unwrap();
        assert_eq!(reopened, *app.session.document());
        assert_eq!(
            resolve_sketch_plane(&reopened, Some(frame_id)).unwrap(),
            plane
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn native_workbench_draws_verified_topology_and_discards_stale_worker_results() {
        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        let mut sketch = Sketch::new("Native outline rectangle", None);
        let points = [[0., 0.], [0.1, 0.], [0.1, 0.07], [0., 0.07], [0., 0.]];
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
        // Drive a genuine viewport pointer press/release at the projected
        // native edge, not a fabricated triangle or picked list index.
        let edge_zero = panel.address.unwrap();
        panel.pick_enabled = true;
        scratch.native_topology_overlay = panel.overlay(&app.session);
        scratch.native_topology_pick_scene = panel.pick_scene(&app.session);
        let mut frame = |events: Vec<egui::Event>,
                         scratch: &mut viewport::ViewportScratch,
                         selection: &mut Option<Uuid>| {
            ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(960., 640.),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        viewport::draw_with_scratch(
                            ui,
                            &doc,
                            &cache,
                            &mut camera,
                            selection,
                            scratch,
                        );
                    });
                },
            )
        };
        let mut output = frame(vec![], &mut scratch, &mut selection);
        let point = output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                egui::Shape::LineSegment { points, stroke } if stroke.color == HIGHLIGHT_COLOR => {
                    Some(points[0].lerp(points[1], 0.5))
                }
                _ => None,
            })
            .expect("projected edge outline");
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            index: 1,
            ..edge_zero
        });
        // Start with no component selection: a native click must not
        // silently trigger the ordinary component picker.
        selection = None;
        for pressed in [true, false] {
            let mut output = frame(
                vec![
                    egui::Event::PointerMoved(point),
                    egui::Event::PointerButton {
                        pos: point,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                &mut scratch,
                &mut selection,
            );
            output.textures_delta.clear();
        }
        let event = scratch
            .native_topology_pick_event
            .take()
            .expect("native viewport click event");
        assert_eq!(event.outcome, PickOutcome::Hit(edge_zero));
        panel.accept_pick(&app.session, event);
        assert_eq!(panel.address, Some(edge_zero));
        assert_eq!(selection, None);
        let old_event = event;
        panel.address = Some(TopologyAddress {
            shell: 0,
            kind: TopologyKind::Vertex,
            index: 0,
        });
        assert_eq!(panel.overlay(&app.session).unwrap().points.len(), 1);
        let vertex_address = panel.address;
        panel.accept_pick(&app.session, old_event);
        assert_eq!(panel.address, vertex_address); // Old pick category is rejected.
        scratch.native_topology_overlay = panel.overlay(&app.session);
        scratch.native_topology_pick_scene = panel.pick_scene(&app.session);
        let mut output = frame(vec![], &mut scratch, &mut selection);
        let point = output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                egui::Shape::Circle(circle) if circle.fill == HIGHLIGHT_COLOR => {
                    Some(circle.center)
                }
                _ => None,
            })
            .expect("projected native vertex");
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            index: 1,
            ..vertex_address.unwrap()
        });
        for pressed in [true, false] {
            let mut output = frame(
                vec![
                    egui::Event::PointerMoved(point),
                    egui::Event::PointerButton {
                        pos: point,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                &mut scratch,
                &mut selection,
            );
            output.textures_delta.clear();
        }
        let event = scratch
            .native_topology_pick_event
            .take()
            .expect("native vertex click event");
        assert_eq!(event.outcome, PickOutcome::Hit(vertex_address.unwrap()));
        panel.accept_pick(&app.session, event);
        assert_eq!(panel.address, vertex_address);
        assert_eq!(selection, None);
        // Top view projects the two caps over the same pixels. The real
        // viewport must pick the front native cap, not the rear triangle.
        drop(frame);
        camera.set_preset(viewport::CameraPreset::Top);
        let catalog = panel.ready.as_ref().unwrap().review.catalog();
        let top = catalog.shells[0]
            .faces
            .iter()
            .position(|f| {
                f.display_triangles_m
                    .as_ref()
                    .unwrap()
                    .iter()
                    .flatten()
                    .all(|p| (p[2] - 0.1).abs() < 1e-8)
            })
            .unwrap();
        let top_address = topo_address(0, TopologyKind::Face, top).unwrap();
        panel.address = Some(top_address);
        scratch.native_topology_overlay = panel.overlay(&app.session);
        scratch.native_topology_pick_scene = panel.pick_scene(&app.session);
        let mut frame = |events: Vec<egui::Event>,
                         scratch: &mut viewport::ViewportScratch,
                         selection: &mut Option<Uuid>| {
            ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(960., 640.),
                    )),
                    events,
                    ..Default::default()
                },
                |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        viewport::draw_with_scratch(
                            ui,
                            &doc,
                            &cache,
                            &mut camera,
                            selection,
                            scratch,
                        );
                    });
                },
            )
        };
        let mut output = frame(vec![], &mut scratch, &mut selection);
        let positions: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::LineSegment { points, stroke } if stroke.color == HIGHLIGHT_COLOR => {
                    Some(*points)
                }
                _ => None,
            })
            .flatten()
            .collect();
        assert_eq!(positions.len(), 8);
        let center = egui::pos2(
            positions.iter().map(|p| p.x).sum::<f32>() / 8.,
            positions.iter().map(|p| p.y).sum::<f32>() / 8.,
        );
        output.textures_delta.clear();
        panel.address = Some(TopologyAddress {
            index: ((top + 1) % 6) as u32,
            ..top_address
        });
        for pressed in [true, false] {
            let mut output = frame(
                vec![
                    egui::Event::PointerMoved(center),
                    egui::Event::PointerButton {
                        pos: center,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                &mut scratch,
                &mut selection,
            );
            output.textures_delta.clear();
        }
        let event = scratch
            .native_topology_pick_event
            .take()
            .expect("native face click event");
        assert_eq!(event.outcome, PickOutcome::Hit(top_address));
        panel.accept_pick(&app.session, event);
        assert_eq!(panel.address, Some(top_address));
        assert_eq!(selection, None);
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
        panel.address = Some(TopologyAddress {
            kind: TopologyKind::Edge,
            index: 1,
            shell: 0,
        });
        panel.pick_enabled = true;
        panel.accept_pick(&reopened, old_event);
        assert_eq!(panel.address.unwrap().index, 1); // Old session is rejected.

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
