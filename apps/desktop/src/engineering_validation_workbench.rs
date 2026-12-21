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
}

impl EngineeringValidationWorkbench {
    pub fn draw(&mut self, ctx: &egui::Context, session: &DocumentSession) {
        if !self.open {
            return;
        }
        egui::Window::new("Engineering Validation")
            .open(&mut self.open)
            .default_width(560.0)
            .show(ctx, |ui| {
                ui.weak("Read-only checks of the active document. This is not a certification or an overall pass result.");
                if ui.button("Run validation").clicked() {
                    let report = build_engineering_validation_report(
                        session.document(),
                        EngineeringValidationOptions::default(),
                    );
                    self.report = Some((session.session_id(), session.revision(), report));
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
    }
}
