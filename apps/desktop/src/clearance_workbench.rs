use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, TryRecvError},
    thread,
    time::Duration,
};

use eframe::egui::{self, Color32};
use mecha_application::{
    DocumentSession,
    clearance::{BroadPhaseClearanceReport, BroadPhaseStatus, ClearanceTolerance},
    clearance_selection::{saved_mesh_members, saved_mesh_pairs},
    saved_clearance::assess_saved_mesh_clearance_at,
};
use mecha_domain::Component;
use uuid::Uuid;

type Outcome = Result<BroadPhaseClearanceReport, String>;

#[derive(Clone, Debug, PartialEq)]
struct Request {
    session_id: Uuid,
    revision: u64,
    file: PathBuf,
    fingerprint: String,
    selected: [Uuid; 2],
    gap_mm: f64,
}

pub struct ClearanceWorkbench {
    pub open: bool,
    session_id: Option<Uuid>,
    selected: [Option<Uuid>; 2],
    gap_mm: f64,
    pending: Option<(Request, Receiver<Outcome>)>,
    result: Option<(Request, Outcome)>,
}

impl Default for ClearanceWorkbench {
    fn default() -> Self {
        Self {
            open: false,
            session_id: None,
            selected: [None; 2],
            gap_mm: 1.0,
            pending: None,
            result: None,
        }
    }
}

impl ClearanceWorkbench {
    pub(crate) fn prefill(&mut self, session: &DocumentSession, parts: [Option<Uuid>; 2]) -> bool {
        self.poll();
        if self.pending.is_some() {
            return false;
        }
        self.session_id = Some(session.session_id());
        self.selected = parts;
        self.result = None;
        self.open = true;
        true
    }

    #[cfg(test)]
    pub(crate) fn draft_parts(&self) -> [Option<Uuid>; 2] {
        self.selected
    }

    fn poll(&mut self) {
        if let Some((_, channel)) = &self.pending {
            let result = match channel.try_recv() {
                Ok(result) => result,
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => {
                    Err("Clearance worker stopped unexpectedly.".into())
                }
            };
            if let Some((request, _)) = self.pending.take() {
                self.result = Some((request, result));
            }
        }
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
    ) {
        self.poll();
        if self.session_id != Some(session.session_id()) {
            self.session_id = Some(session.session_id());
            self.selected = [None; 2];
            self.result = None;
        }
        if !self.open {
            return;
        }
        let components = &session.document().components;
        let mut open = self.open;
        egui::Window::new("Saved assembly clearance")
            .open(&mut open)
            .default_width(560.0)
            .show(ctx, |ui| {
                ui.label("Check the space between two parts or assemblies in the saved model.");
                ui.weak("Conservative mesh bounds only. Not exact CAD collision, wiring, or hardware validation.");
                ui.add_enabled_ui(self.pending.is_none(), |ui| {
                    select_component(ui, "First component", &mut self.selected[0], components);
                    select_component(ui, "Second component", &mut self.selected[1], components);
                    ui.horizontal(|ui| {
                        ui.label("Required gap (mm)");
                        ui.add(egui::DragValue::new(&mut self.gap_mm).range(0.0..=10_000.0).speed(0.1));
                    });
                });
                if saved.is_none() || session.is_dirty() {
                    ui.label("Save this project before checking clearance.");
                }
                let request = match (saved, self.selected) {
                    (Some((path, fingerprint)), [Some(a), Some(b)]) if !session.is_dirty() && a != b
                        && components.iter().any(|c| c.id == a) && components.iter().any(|c| c.id == b) => {
                        Some(Request {
                            session_id: session.session_id(),
                            revision: session.revision(),
                            file: path.to_path_buf(),
                            fingerprint: fingerprint.into(),
                            selected: [a, b],
                            gap_mm: self.gap_mm,
                        })
                    }
                    _ => None,
                };
                if ui.add_enabled(self.pending.is_none() && request.is_some(), egui::Button::new("Check clearance")).clicked()
                    && let Some(request) = &request
                {
                    self.start(request.clone(), components, ctx);
                }
                if self.pending.is_some() {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label("Checking saved meshes…");
                    });
                    ctx.request_repaint_after(Duration::from_millis(60));
                } else if let Some((old, result)) = &self.result {
                    if request.as_ref() == Some(old) {
                        draw_result(ui, result, components);
                    } else {
                        ui.weak("Selection or project changed. Run a new check.");
                    }
                }
            });
        self.open = open;
    }

    fn start(&mut self, request: Request, components: &[Component], ctx: &egui::Context) {
        self.result = None;
        let (tx, rx) = mpsc::channel();
        let input = request.clone();
        let components = components.to_vec();
        let ctx = ctx.clone();
        match thread::Builder::new()
            .name("saved-clearance".into())
            .spawn(move || {
                let _ = tx.send(run(&input, &components));
                ctx.request_repaint();
            }) {
            Ok(_) => self.pending = Some((request, rx)),
            Err(error) => {
                self.result = Some((
                    request,
                    Err(format!("Could not start clearance check: {error}")),
                ))
            }
        }
    }
}

fn run(request: &Request, components: &[Component]) -> Outcome {
    let [a, b] = request.selected;
    let groups = saved_mesh_pairs(
        &saved_mesh_members(components, a)?,
        &saved_mesh_members(components, b)?,
    )?;
    let tolerance = ClearanceTolerance::new(request.gap_mm / 1000.0).map_err(|e| e.to_string())?;
    assess_saved_mesh_clearance_at(
        &request.file,
        &groups,
        tolerance,
        Some(&request.fingerprint),
    )
    .map_err(|e| e.to_string())
}

fn select_component(
    ui: &mut egui::Ui,
    label: &str,
    selected: &mut Option<Uuid>,
    components: &[Component],
) {
    let current = selected
        .and_then(|id| components.iter().find(|c| c.id == id))
        .map_or("Choose a part or assembly", |c| c.name.as_str());
    ui.weak(label);
    egui::ComboBox::from_id_salt(label)
        .selected_text(current)
        .width(380.0)
        .show_ui(ui, |ui| {
            for c in components {
                let short_id = c.id.simple().to_string();
                ui.selectable_value(
                    selected,
                    Some(c.id),
                    format!("{} · {}", c.name, &short_id[..8]),
                );
            }
        });
}

fn draw_result(ui: &mut egui::Ui, result: &Outcome, components: &[Component]) {
    let report = match result {
        Ok(report) => report,
        Err(error) => {
            ui.colored_label(Color32::LIGHT_RED, error);
            return;
        }
    };
    let labels: HashMap<_, _> = components.iter().map(|c| (c.id, c.name.as_str())).collect();
    let clear = report
        .findings
        .iter()
        .filter(|f| f.status == BroadPhaseStatus::MinimumClearanceEstablished)
        .count();
    let needs_review = report.findings.len() - clear;
    ui.label(format!(
        "{clear} pairs meet the modeled gap · {needs_review} need review"
    ));
    let mut findings: Vec<_> = report.findings.iter().collect();
    findings.sort_by_key(|f| match f.status {
        BroadPhaseStatus::PossibleInterference => 0,
        BroadPhaseStatus::MinimumClearanceNotEstablished => 1,
        BroadPhaseStatus::MinimumClearanceEstablished => 2,
    });
    egui::ScrollArea::vertical().max_height(320.0).show_rows(
        ui,
        23.0,
        findings.len(),
        |ui, rows| {
            for idx in rows {
                let f = findings[idx];
                let [a, b] = f.pair.ids();
                let (status, color) = match f.status {
                    BroadPhaseStatus::PossibleInterference => {
                        ("Possible interference", Color32::YELLOW)
                    }
                    BroadPhaseStatus::MinimumClearanceNotEstablished => {
                        ("Gap not established", Color32::YELLOW)
                    }
                    BroadPhaseStatus::MinimumClearanceEstablished => {
                        ("Gap established", Color32::LIGHT_GREEN)
                    }
                };
                ui.horizontal(|ui| {
                    ui.colored_label(color, status);
                    ui.add(
                        egui::Label::new(format!(
                            "{:.3} mm · {} / {}",
                            f.aabb_separation_m * 1000.0,
                            labels[&a],
                            labels[&b]
                        ))
                        .truncate(),
                    )
                    .on_hover_text(format!(
                        "Mesh bounds lower bound\n{} ({a})\n{} ({b})",
                        labels[&a], labels[&b]
                    ));
                });
            }
        },
    );
}
