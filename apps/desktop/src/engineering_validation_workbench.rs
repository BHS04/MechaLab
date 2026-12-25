use eframe::egui::{self, Color32};
use mecha_application::DocumentSession;
use mecha_application::engineering_validation::{
    EngineeringValidationOptions, EngineeringValidationReport, ValidationStatus,
    build_engineering_validation_report,
};
use uuid::Uuid;

#[derive(Default)]
pub struct EngineeringValidationWorkbench {
    pub open: bool,
    report: Option<(Uuid, u64, EngineeringValidationReport)>,
    review_token: Option<Uuid>,
}

impl EngineeringValidationWorkbench {
    pub(crate) fn fit_token(&self) -> Option<Uuid> {
        self.review_token
    }
    pub(crate) fn fit_result(
        &self,
        session: &DocumentSession,
        token: Uuid,
    ) -> Option<&EngineeringValidationReport> {
        let (id, rev, report) = self.report.as_ref()?;
        (self.review_token == Some(token)
            && *id == session.session_id()
            && *rev == session.revision())
        .then_some(report)
    }
    pub(crate) fn review_evidence(
        &self,
        session: &DocumentSession,
    ) -> Option<crate::coworker_review::Evidence> {
        let (id, rev, report) = self.report.as_ref()?;
        if *id != session.session_id() || *rev != session.revision() {
            return None;
        }
        let count = |status| {
            report
                .findings
                .iter()
                .filter(|f| f.status == status)
                .count()
        };
        Some(crate::coworker_review::Evidence {
            token: self.review_token?,
            summary: format!(
                "Validation report: {} pass, {} fail, {} warning, {} not evaluated; no overall certification.",
                count(ValidationStatus::Pass),
                count(ValidationStatus::Fail),
                count(ValidationStatus::Warning),
                count(ValidationStatus::NotEvaluated)
            ),
        })
    }

    #[cfg(test)]
    pub(crate) fn completed_report(&self) -> Option<&EngineeringValidationReport> {
        self.report.as_ref().map(|(_, _, report)| report)
    }

    pub(crate) fn run(&mut self, session: &DocumentSession) {
        let report = build_engineering_validation_report(
            session.document(),
            EngineeringValidationOptions::default(),
        );
        self.report = Some((session.session_id(), session.revision(), report));
        self.review_token = Some(Uuid::new_v4());
    }

    pub fn draw(&mut self, ctx: &egui::Context, session: &DocumentSession) {
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("Engineering Validation")
            .open(&mut open)
            .default_width(560.0)
            .show(ctx, |ui| {
                ui.weak("Read-only checks of the active document. This is not a certification or an overall pass result.");
                if ui.button("Run validation").clicked() {
                    self.run(session);
                }
                let Some((session_id, revision, report)) = &self.report else {
                    return;
                };
                let current = *session_id == session.session_id() && *revision == session.revision();
                if !current {
                    ui.colored_label(Color32::YELLOW, "This report is out of date. Run validation again.");
                }
                if ui.add_enabled(current, egui::Button::new("Copy JSON report")).clicked()
                    && let Ok(json) = serde_json::to_string_pretty(&report.to_json())
                {
                    ctx.copy_text(json);
                }
                egui::ScrollArea::vertical().max_height(420.0).show(ui, |ui| {
                    for finding in &report.findings {
                        let (label, color) = match finding.status {
                            ValidationStatus::Pass => ("Pass", Color32::LIGHT_GREEN),
                            ValidationStatus::Fail => ("Fail", Color32::LIGHT_RED),
                            ValidationStatus::Warning => ("Warning", Color32::YELLOW),
                            ValidationStatus::NotEvaluated => ("Not evaluated", Color32::GRAY),
                        };
                        ui.horizontal_wrapped(|ui| {
                            ui.colored_label(color, label);
                            ui.strong(finding.rule.id());
                        });
                        ui.label(&finding.message);
                        ui.separator();
                    }
                });
            });
        self.open = open;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn coworker_evidence_uses_actual_report_and_rejects_new_document_session() {
        let doc = mecha_domain::ProjectDocument::new("Review");
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut workbench = EngineeringValidationWorkbench::default();
        assert!(workbench.review_evidence(&session).is_none());
        workbench.run(&session);
        let first = workbench.review_evidence(&session).unwrap();
        assert!(first.summary.contains("not evaluated"));
        assert!(first.summary.contains("no overall certification"));
        workbench.run(&session);
        assert_ne!(
            first.token,
            workbench.review_evidence(&session).unwrap().token
        );
        let other = DocumentSession::new_clean(doc).unwrap();
        assert!(workbench.review_evidence(&other).is_none());
    }
}
