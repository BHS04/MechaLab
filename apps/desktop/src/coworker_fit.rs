//! Reviewed one-click fit audit over the current saved CAD snapshot.
//! All three checks reuse existing read-only workbenches.
use crate::clearance_workbench::Request;
use eframe::egui;
use mecha_application::DocumentSession;

#[derive(Default)]
pub(crate) struct FitReviewPanel {
    preview: Option<Request>,
}

pub(crate) enum FitAction {
    Setup,
    Run(Request),
    Focus(crate::coworker_fit_report::FocusTarget),
    ClearFocus,
    Suggest(crate::coworker_fit_report::FocusTarget),
}

impl FitReviewPanel {
    pub(crate) fn draw(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        current: Option<Request>,
        locked: bool,
        has_run: bool,
        focused: bool,
        report: Option<&crate::coworker_fit_report::FitReport>,
    ) -> Option<FitAction> {
        let mut action = None;
        ui.collapsing("Engineering coworker • automatic fit review", |ui| {
            ui.weak("Run Measure, saved mesh clearance and engineering validation as one read-only task. No CAD edits, saves or fabrication decisions.");
            if ui.add_enabled(!locked, egui::Button::new("Open clearance setup")).clicked() {
                action = Some(FitAction::Setup);
            }
            if current.is_none() {
                ui.weak("Save the project; select two distinct parts and set the required gap in Clearance. Wait for any running clearance check.");
            }
            if let Some(preview) = &self.preview
                && current.as_ref() != Some(preview)
            {
                self.preview = None;
                ui.weak("Clearance setup or document changed. Prepare a new review.");
            }
            if ui.add_enabled(current.is_some() && !locked, egui::Button::new("Preview fit review")).clicked() {
                self.preview = current;
            }
            if let Some(preview) = &self.preview {
                ui.separator();
                ui.strong("Review the exact inputs");
                for (i,id) in preview.selected.iter().enumerate() {
                    if let Some(c) = session.document().components.iter().find(|c| c.id==*id) {
                        ui.label(format!("Part {}: {} ({})",i+1,c.name,id));
                    }
                }
                ui.label(format!("Required gap: {:.3} mm",preview.gap_mm));
                ui.label(format!("Saved revision: {}",preview.revision));
                ui.weak("Reports may include missing mesh bounds, insufficient margin, possible interference, failed rules or unevaluated checks. Review the three existing workbenches afterward.");
                if ui.add_enabled(!locked,egui::Button::new("Run all three checks")).clicked() {
                    action=Some(FitAction::Run(preview.clone()));
                    self.preview=None;
                }
                if ui.small_button("Cancel preview").clicked(){self.preview=None;}
            }
            if let Some(report)=report {
                if let Some((target,suggest))=report.draw(ui,locked){action=Some(if suggest{FitAction::Suggest(target)}else{FitAction::Focus(target)});}
            }
            if focused&&ui.small_button("Clear warning highlight").clicked(){action=Some(FitAction::ClearFocus);}
            if report.is_none()&&has_run { ui.weak("Previous audit is no longer current. The document, setup or a workbench report changed; prepare a new fit review."); }
        });
        action
    }
}
