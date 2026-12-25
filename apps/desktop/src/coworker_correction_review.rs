//! Review the actual authored revision after the user explicitly applies a
//! coworker placement draft. Never infer a pass from the proposal itself.
use crate::{coworker_fit_report::FocusTarget, viewport::ViewportMesh};
use eframe::egui;
use mecha_application::{
    DocumentSession,
    clearance::{BroadPhaseStatus, ClearancePair, ClearanceTolerance},
    clearance_correction::{Correction, DestinationReview, review_destination},
};
use std::collections::HashMap;
use uuid::Uuid;

pub(crate) struct AppliedCorrection {
    session_id: Uuid,
    revision: u64,
    moving: Uuid,
    fixed: Uuid,
    gap_mm: f64,
    original_mm: f64,
    proposed_mm: f64,
    matched_proposal: bool,
}

impl AppliedCorrection {
    pub(crate) fn new(
        session: &DocumentSession,
        target: FocusTarget,
        correction: &Correction,
        matched_proposal: bool,
    ) -> Self {
        Self {
            session_id: session.session_id(),
            revision: session.revision(),
            moving: target.selected,
            fixed: if target.pair[0] == target.selected {
                target.pair[1]
            } else {
                target.pair[0]
            },
            gap_mm: correction.required_gap_mm,
            original_mm: correction.pair_before_mm,
            proposed_mm: correction.pair_after_mm,
            matched_proposal,
        }
    }
    fn current(&self, session: &DocumentSession) -> bool {
        self.session_id == session.session_id() && self.revision == session.revision()
    }
}

pub(crate) struct AppliedReview {
    applied: AppliedCorrection,
    result: Result<DestinationReview, String>,
}
impl AppliedReview {
    pub(crate) fn run(
        applied: AppliedCorrection,
        session: &DocumentSession,
        meshes: &HashMap<Uuid, ViewportMesh>,
    ) -> Self {
        let mut this = Self {
            applied,
            result: Err("Review not run.".into()),
        };
        this.recheck(session, meshes);
        this
    }
    pub(crate) fn recheck(
        &mut self,
        session: &DocumentSession,
        meshes: &HashMap<Uuid, ViewportMesh>,
    ) {
        if !self.applied.current(session) {
            self.result = Err("Revision changed.".into());
            return;
        }
        self.result = ClearanceTolerance::new(self.applied.gap_mm / 1000.)
            .map_err(|e| e.to_string())
            .and_then(|t| {
                review_destination(session, self.applied.moving, self.applied.fixed, t, |id| {
                    meshes.get(&id).map(ViewportMesh::measurement_bounds)
                })
            });
    }
    pub(crate) fn current_result(
        &self,
        session: &DocumentSession,
    ) -> Option<&Result<DestinationReview, String>> {
        self.applied.current(session).then_some(&self.result)
    }
    pub(crate) fn draw(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        locked: bool,
        meshes: &HashMap<Uuid, ViewportMesh>,
    ) -> bool {
        let mut dismiss = false;
        egui::CollapsingHeader::new("Engineering coworker • applied placement review").default_open(true).show(ui,|ui|{
            if self.current_result(session).is_none() {
                ui.colored_label(egui::Color32::YELLOW,"Review expired: document changed or was undone. Run a new fit audit.");
            }else{
                ui.strong(if session.is_dirty(){"Actual current CAD (unsaved)"}else{"Actual current CAD (clean document)"});
                let name=|id|session.document().components.iter().find(|c|c.id==id).map(|c|c.name.as_str()).unwrap_or("Missing part");
                ui.label(format!("{} → {}",name(self.applied.moving),name(self.applied.fixed)));
                ui.label(format!("Requested bound gap: {:.3} mm; revision {}",self.applied.gap_mm,self.applied.revision));
                if !self.applied.matched_proposal {ui.colored_label(egui::Color32::YELLOW,"Applied a modified draft; original suggestion is not evidence.");}
                match &self.result {
                    Ok(review)=>{
                        let findings=&review.report.findings;
                        let established=findings.iter().filter(|f|f.status==BroadPhaseStatus::MinimumClearanceEstablished).count();
                        let overlaps=findings.iter().filter(|f|f.status==BroadPhaseStatus::PossibleInterference).count();
                        let pair=ClearancePair::new(self.applied.moving,self.applied.fixed).ok();
                        if let Some(f)=findings.iter().find(|f|Some(f.pair)==pair) {
                            ui.label(format!("Pair lower bound: before {:.3} mm · proposed {:.3} mm · actual {:.3} mm",self.applied.original_mm,self.applied.proposed_mm,f.aabb_separation_m*1000.));
                        }
                        ui.colored_label(if established==findings.len() {egui::Color32::LIGHT_BLUE}else{egui::Color32::YELLOW},
                            format!("{established}/{} destination mesh pairs establish gap; {overlaps} possible interference; {} margin not established.",findings.len(),findings.len()-established-overlaps));
                        if let Some(closest)=findings.iter().map(|f|f.aabb_separation_m).reduce(f64::min){ui.label(format!("Closest bound gap: {:.3} mm",closest*1000.));}
                        for f in findings.iter().filter(|f|f.status!=BroadPhaseStatus::MinimumClearanceEstablished).take(8){
                            let other=f.pair.ids().into_iter().find(|id|*id!=self.applied.moving).unwrap_or(self.applied.fixed);
                            ui.weak(format!("Review {}: {:.3} mm bound gap",name(other),f.aabb_separation_m*1000.));
                        }
                        ui.weak(format!("{} meshless leaves not evaluated.",review.meshless_leaves));
                    }
                    Err(e)=>{ui.colored_label(egui::Color32::YELLOW,format!("Not verified: {e}"));}
                }
                if ui.add_enabled(!locked,egui::Button::new("Recheck actual placement")).clicked(){self.recheck(session,meshes);}
                ui.weak("Current in-memory mesh bounds only. Save explicitly and rerun saved fit audit for persisted evidence. No exact surface, swept path, electrical or fabrication certification.");
            }
            if ui.small_button("Dismiss placement review").clicked(){dismiss=true;}
        });
        dismiss
    }
}
