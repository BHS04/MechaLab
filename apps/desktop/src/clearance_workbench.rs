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
pub(crate) struct Request {
    session_id: Uuid,
    pub(crate) revision: u64,
    file: PathBuf,
    pub(crate) fingerprint: String,
    pub(crate) selected: [Uuid; 2],
    pub(crate) gap_mm: f64,
}

pub struct ClearanceWorkbench {
    pub open: bool,
    session_id: Option<Uuid>,
    selected: [Option<Uuid>; 2],
    gap_mm: f64,
    pending: Option<(Request, Receiver<Outcome>)>,
    result: Option<(Request, Outcome)>,
    review_token: Option<Uuid>,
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
            review_token: None,
        }
    }
}

impl ClearanceWorkbench {
    pub(crate) fn request(
        &self,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
    ) -> Option<Request> {
        let (path, fingerprint) = saved?;
        let [Some(a), Some(b)] = self.selected else {
            return None;
        };
        if self.session_id != Some(session.session_id())
            || session.is_dirty()
            || a == b
            || !(0.0..=10_000.0).contains(&self.gap_mm)
            || ![a, b]
                .iter()
                .all(|id| session.document().components.iter().any(|c| c.id == *id))
        {
            return None;
        }
        Some(Request {
            session_id: session.session_id(),
            revision: session.revision(),
            file: path.to_owned(),
            fingerprint: fingerprint.into(),
            selected: [a, b],
            gap_mm: self.gap_mm,
        })
    }

    pub(crate) fn fit_request(
        &self,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
    ) -> Option<Request> {
        if self.pending.is_some() {
            return None;
        }
        self.request(session, saved)
    }

    pub(crate) fn start_confirmed(
        &mut self,
        request: &Request,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
        ctx: &egui::Context,
    ) -> bool {
        self.poll();
        if self.fit_request(session, saved).as_ref() != Some(request) {
            return false;
        }
        self.open = true;
        self.start(request.clone(), &session.document().components, ctx);
        self.pending.is_some()
    }

    pub(crate) fn fit_token(&self) -> Option<Uuid> {
        self.review_token
    }

    // Outer None means superseded; inner None means this exact job is pending.
    pub(crate) fn fit_result(&self, request: &Request, token: Uuid) -> Option<Option<&Outcome>> {
        if self.review_token != Some(token) {
            return None;
        }
        if self.pending.as_ref().is_some_and(|(r, _)| r == request) {
            return Some(None);
        }
        self.result
            .as_ref()
            .filter(|(r, _)| r == request)
            .map(|(_, outcome)| Some(outcome))
    }

    pub(crate) fn review_evidence(
        &self,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
    ) -> Option<crate::coworker_review::Evidence> {
        let (path, fingerprint) = saved?;
        let (request, Ok(report)) = self.result.as_ref()? else {
            return None;
        };
        if self.pending.is_some()
            || self.session_id != Some(session.session_id())
            || request.session_id != session.session_id()
            || request.revision != session.revision()
            || session.is_dirty()
            || request.file != path
            || request.fingerprint != fingerprint
            || request.selected.map(Some) != self.selected
            || request.gap_mm != self.gap_mm
        {
            return None;
        }
        let possible = report
            .findings
            .iter()
            .filter(|f| f.status == BroadPhaseStatus::PossibleInterference)
            .count();
        let short = report
            .findings
            .iter()
            .filter(|f| f.status == BroadPhaseStatus::MinimumClearanceNotEstablished)
            .count();
        Some(crate::coworker_review::Evidence {
            token: self.review_token?,
            summary: format!(
                "Saved clearance report: {} pairs at {:.3} mm; {} possible interference, {} margin not established. Bounds only.",
                report.findings.len(),
                request.gap_mm,
                possible,
                short
            ),
        })
    }

    pub(crate) fn prefill(&mut self, session: &DocumentSession, parts: [Option<Uuid>; 2]) -> bool {
        self.prefill_with_gap(session, parts, None)
    }

    pub(crate) fn prefill_with_gap(
        &mut self,
        session: &DocumentSession,
        parts: [Option<Uuid>; 2],
        gap_mm: Option<f64>,
    ) -> bool {
        if gap_mm.is_some_and(|g| !(0.0..=10_000.0).contains(&g)) {
            return false;
        }
        self.poll();
        if self.pending.is_some() {
            return false;
        }
        self.session_id = Some(session.session_id());
        if let Some(gap) = gap_mm {
            self.gap_mm = gap;
        }
        self.selected = parts;
        self.result = None;
        self.review_token = None;
        self.open = true;
        true
    }

    #[cfg(test)]
    pub(crate) fn completed_report(&self) -> Option<&BroadPhaseClearanceReport> {
        self.result.as_ref().and_then(|(_, r)| r.as_ref().ok())
    }

    #[cfg(test)]
    pub(crate) fn set_test_gap_mm(&mut self, gap: f64) {
        self.gap_mm = gap;
    }

    #[cfg(test)]
    pub(crate) fn draft_parts(&self) -> [Option<Uuid>; 2] {
        self.selected
    }

    pub(crate) fn poll(&mut self) {
        if let Some((_, channel)) = &self.pending {
            let result = match channel.try_recv() {
                Ok(result) => result,
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => {
                    Err("Clearance worker stopped unexpectedly.".into())
                }
            };
            if let Some((request, _)) = self.pending.take() {
                self.review_token.get_or_insert_with(Uuid::new_v4);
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
                let request = self.request(session,saved);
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
        self.review_token = Some(Uuid::new_v4());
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

#[cfg(test)]
mod coworker_tests {
    use super::*;
    use mecha_application::clearance::{
        ClearancePair, ComponentBounds, WorldAabb, assess_broad_phase_clearance,
    };
    use mecha_domain::ProjectDocument;
    #[test]
    fn fit_request_requires_current_saved_distinct_selection_and_exact_gap() {
        let mut doc = ProjectDocument::new("Fit");
        doc.components = vec![Component::placeholder("A"), Component::placeholder("B")];
        let a = doc.components[0].id;
        let b = doc.components[1].id;
        let mut session = DocumentSession::new_clean(doc).unwrap();
        let mut workbench = ClearanceWorkbench::default();
        let saved = Some((Path::new("fixture.json"), "fixture-sha"));
        assert!(workbench.fit_request(&session, saved).is_none());
        assert!(workbench.prefill(&session, [Some(a), Some(a)]));
        assert!(workbench.fit_request(&session, saved).is_none());
        assert!(workbench.prefill(&session, [Some(a), Some(b)]));
        assert!(workbench.fit_request(&session, None).is_none());
        let plan = workbench.fit_request(&session, saved).unwrap();
        workbench.gap_mm = 2.;
        assert_ne!(workbench.fit_request(&session, saved), Some(plan.clone()));
        assert!(!workbench.start_confirmed(&plan, &session, saved, &egui::Context::default()));
        workbench.gap_mm = f64::NAN;
        assert!(workbench.fit_request(&session, saved).is_none());
        workbench.gap_mm = 1.;
        assert_eq!(workbench.fit_request(&session, saved), Some(plan.clone()));
        let mut transform = mecha_domain::Transform::identity();
        transform.position_m[0] = 0.1;
        session
            .execute(
                mecha_application::DocumentCommand::SetComponentTransform {
                    component_id: a,
                    transform,
                },
                session.revision(),
            )
            .unwrap();
        assert!(workbench.fit_request(&session, saved).is_none());
        assert!(!workbench.start_confirmed(&plan, &session, saved, &egui::Context::default()));
    }

    #[test]
    fn coworker_clearance_report_keeps_warnings_and_rejects_changed_request() {
        let mut doc = ProjectDocument::new("Review");
        doc.components = vec![Component::placeholder("A"), Component::placeholder("B")];
        let a = doc.components[0].id;
        let b = doc.components[1].id;
        let session = DocumentSession::new_clean(doc).unwrap();
        let report = assess_broad_phase_clearance(
            &[
                ComponentBounds {
                    component_id: a,
                    world_aabb: WorldAabb::new([0.; 3], [1.; 3]).unwrap(),
                },
                ComponentBounds {
                    component_id: b,
                    world_aabb: WorldAabb::new([0.5; 3], [1.5; 3]).unwrap(),
                },
            ],
            &[ClearancePair::new(a, b).unwrap()],
            ClearanceTolerance::new(0.001).unwrap(),
        )
        .unwrap();
        let mut workbench = ClearanceWorkbench::default();
        let path = Path::new("fixture.json");
        assert!(workbench.prefill(&session, [Some(a), Some(b)]));
        assert!(
            workbench
                .review_evidence(&session, Some((path, "fixture-sha")))
                .is_none()
        );
        let request = Request {
            session_id: session.session_id(),
            revision: session.revision(),
            file: path.to_owned(),
            fingerprint: "fixture-sha".into(),
            selected: [a, b],
            gap_mm: 1.0,
        };
        let (tx, rx) = mpsc::channel();
        workbench.pending = Some((request, rx));
        tx.send(Ok(report)).unwrap();
        workbench.poll();
        let evidence = workbench
            .review_evidence(&session, Some((path, "fixture-sha")))
            .unwrap();
        assert!(evidence.summary.contains("1 possible interference"));
        assert!(
            workbench
                .review_evidence(&session, Some((path, "other-sha")))
                .is_none()
        );
        workbench.gap_mm = 2.;
        assert!(
            workbench
                .review_evidence(&session, Some((path, "fixture-sha")))
                .is_none()
        );
        workbench.gap_mm = 1.;
        assert!(workbench.prefill(&session, [Some(b), Some(a)]));
        assert!(
            workbench
                .review_evidence(&session, Some((path, "fixture-sha")))
                .is_none()
        );
    }
}
