//! Aggregate only results from the exact approved fit audit. No inferred pass
//! or model-written engineering recommendations: follow-ups map to findings.
use crate::clearance_workbench::{ClearanceWorkbench, Request};
use crate::engineering_validation_workbench::EngineeringValidationWorkbench;
use crate::measurement_workbench::MeasurementWorkbench;
use mecha_application::{
    DocumentSession,
    clearance::{BroadPhaseClearanceReport, BroadPhaseStatus, ClearanceFinding},
    engineering_validation::{EngineeringValidationReport, ValidationStatus},
    live_measurement::LiveMeasurement,
};
use serde::Serialize;
use serde_json::{Value, json};
use std::path::Path;
use uuid::Uuid;

pub(crate) struct FitRun {
    pub request: Request,
    pub measure_token: Uuid,
    pub clearance_token: Uuid,
    pub validation_token: Uuid,
}

#[derive(Clone, Copy, Debug, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
enum State {
    ReportAvailable,
    ReviewNeeded,
    Pending,
    Error,
}

#[derive(Debug, Serialize)]
struct Check {
    check: &'static str,
    state: State,
    summary: String,
    details: Value,
    follow_up: &'static str,
}

const MAX_WARNING_ROWS: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FocusTarget {
    pub(crate) token: Uuid,
    pub(crate) pair: [Uuid; 2],
    pub(crate) selected: Uuid,
}
#[derive(Debug, Serialize)]
struct WarningRow {
    pair: [Uuid; 2],
    names: [String; 2],
    status: &'static str,
    aabb_separation_mm: f64,
}

fn warning_findings(report: &BroadPhaseClearanceReport) -> Vec<&ClearanceFinding> {
    let mut warnings = report
        .findings
        .iter()
        .filter(|f| f.status != BroadPhaseStatus::MinimumClearanceEstablished)
        .collect::<Vec<_>>();
    warnings.sort_by(|a, b| {
        let severity = |f: &ClearanceFinding| {
            if f.status == BroadPhaseStatus::PossibleInterference {
                0
            } else {
                1
            }
        };
        severity(a)
            .cmp(&severity(b))
            .then(a.aabb_separation_m.total_cmp(&b.aabb_separation_m))
            .then(a.pair.cmp(&b.pair))
    });
    warnings.truncate(MAX_WARNING_ROWS);
    warnings
}

#[derive(Debug, Serialize)]
pub(crate) struct FitReport {
    format: &'static str,
    project_id: Uuid,
    revision: u64,
    manifest_sha256: String,
    parts: [Value; 2],
    required_gap_mm: f64,
    checks: [Check; 3],
    limitations: &'static str,
    warning_pairs: Vec<WarningRow>,
    warning_pair_display_limit: usize,
    #[serde(skip)]
    clearance_token: Uuid,
}

impl FitRun {
    pub(crate) fn report(
        &self,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
        measure: &MeasurementWorkbench,
        clearance: &ClearanceWorkbench,
        validation: &EngineeringValidationWorkbench,
    ) -> Option<FitReport> {
        if clearance.request(session, saved).as_ref() != Some(&self.request) {
            return None;
        }
        let m = measure.fit_result(session, self.measure_token)?;
        let c = clearance.fit_result(&self.request, self.clearance_token)?;
        let v = validation.fit_result(session, self.validation_token)?;
        let parts = self.request.selected.map(|id| {
            // Request already validated that each occurrence exists.
            let part = session
                .document()
                .components
                .iter()
                .find(|c| c.id == id)
                .unwrap();
            json!({"id":id,"name":part.name})
        });
        let warning_pairs = c
            .and_then(|r| r.as_ref().ok())
            .map(|report| {
                warning_findings(report)
                    .into_iter()
                    .map(|f| {
                        let pair = f.pair.ids();
                        WarningRow {
                            pair,
                            names: pair.map(|id| {
                                session
                                    .document()
                                    .components
                                    .iter()
                                    .find(|c| c.id == id)
                                    .map(|c| c.name.clone())
                                    .unwrap_or_else(|| id.to_string())
                            }),
                            status: if f.status == BroadPhaseStatus::PossibleInterference {
                                "possible_interference"
                            } else {
                                "margin_not_established"
                            },
                            aabb_separation_mm: f.aabb_separation_m * 1000.,
                        }
                    })
                    .collect()
            })
            .unwrap_or_default();
        Some(FitReport {
            format: "mechalab.coworker.fit-review.v1",
            project_id: session.document().project_id,
            revision: self.request.revision,
            manifest_sha256: self.request.fingerprint.clone(),
            parts,
            required_gap_mm: self.request.gap_mm,
            checks: [measurement(m), clearance_check(c), validation_check(v)],
            warning_pairs,
            warning_pair_display_limit: MAX_WARNING_ROWS,
            clearance_token: self.clearance_token,
            limitations: "Selected saved snapshot only. Conservative mesh bounds, authored CAD and limited validation rules; not exact collision, electrical, dynamic, or fabrication certification. A report being available or reviewed does not mean the design passed.",
        })
    }
    pub(crate) fn focus_allowed(
        &self,
        target: FocusTarget,
        session: &DocumentSession,
        saved: Option<(&Path, &str)>,
        measure: &MeasurementWorkbench,
        clearance: &ClearanceWorkbench,
        validation: &EngineeringValidationWorkbench,
    ) -> bool {
        if target.token != self.clearance_token
            || !target.pair.contains(&target.selected)
            || clearance.request(session, saved).as_ref() != Some(&self.request)
            || measure.fit_result(session, self.measure_token).is_none()
            || validation
                .fit_result(session, self.validation_token)
                .is_none()
        {
            return false;
        }
        let Some(Some(Ok(report))) = clearance.fit_result(&self.request, self.clearance_token)
        else {
            return false;
        };
        report.findings.iter().any(|f| {
            f.pair.ids() == target.pair && f.status != BroadPhaseStatus::MinimumClearanceEstablished
        }) && target.pair.iter().all(|id| {
            session
                .document()
                .components
                .iter()
                .any(|c| c.id == *id && c.geometry_asset_id.is_some())
        })
    }
}

fn error(check: &'static str, message: &str, follow_up: &'static str) -> Check {
    Check {
        check,
        state: State::Error,
        summary: message.to_owned(),
        details: json!({"error":message}),
        follow_up,
    }
}

fn measurement(result: &Result<LiveMeasurement, String>) -> Check {
    let report = match result {
        Ok(report) => report,
        Err(e) => {
            return error(
                "Measure",
                e,
                "Review the selected occurrences and measurement error, then rerun the audit.",
            );
        }
    };
    let mut incomplete = 0;
    let occurrence = |part: &mecha_application::live_measurement::MeasuredOccurrence| {
        let envelope = match &part.world_envelope {
            Ok((bounds, count)) => {
                json!({"min_mm":bounds.min_m().map(|v|v*1000.),"max_mm":bounds.max_m().map(|v|v*1000.),"mesh_occurrences":count})
            }
            Err(e) => json!({"unavailable":e}),
        };
        json!({"id":part.id,"name":part.name,"origin_mm":part.origin_m.map(|v|v*1000.),"world_envelope":envelope})
    };
    if report.a.world_envelope.is_err() {
        incomplete += 1;
    }
    if report.b.as_ref().is_none_or(|b| b.world_envelope.is_err()) {
        incomplete += 1;
    }
    Check {
        check: "Measure",
        state: if incomplete == 0 {
            State::ReportAvailable
        } else {
            State::ReviewNeeded
        },
        summary: format!(
            "{} of 2 selected occurrences have complete conservative mesh envelopes.",
            2 - incomplete
        ),
        details: json!({"a":occurrence(&report.a),"b":report.b.as_ref().map(occurrence),
            "origin_distance_mm":report.origin_distance.as_ref().map(|d|d.distance_m*1000.)}),
        follow_up: if incomplete == 0 {
            "Review dimensions and origins; origin distance is not a surface gap."
        } else {
            "Load or repair missing mesh assets, inspect the measurement limitations, and rerun."
        },
    }
}

fn clearance_check(result: Option<&Result<BroadPhaseClearanceReport, String>>) -> Check {
    let report = match result {
        None => {
            return Check {
                check: "Clearance",
                state: State::Pending,
                summary: "Saved clearance worker is running.".into(),
                details: Value::Null,
                follow_up: "Wait for the saved mesh check to finish.",
            };
        }
        Some(Err(e)) => {
            return error(
                "Clearance",
                e,
                "Review the saved mesh and selection error; save or reload the correct snapshot before retrying.",
            );
        }
        Some(Ok(report)) => report,
    };
    let mut established = 0;
    let mut margin = 0;
    let mut interference = 0;
    for f in &report.findings {
        match f.status {
            BroadPhaseStatus::MinimumClearanceEstablished => established += 1,
            BroadPhaseStatus::MinimumClearanceNotEstablished => margin += 1,
            BroadPhaseStatus::PossibleInterference => interference += 1,
        }
    }
    let min = report
        .findings
        .iter()
        .map(|f| f.aabb_separation_m * 1000.)
        .reduce(f64::min);
    Check {
        check: "Clearance",
        state: if margin + interference > 0 || report.findings.is_empty() {
            State::ReviewNeeded
        } else {
            State::ReportAvailable
        },
        summary: format!(
            "{established} gap established, {margin} margin not established, {interference} possible interference."
        ),
        details: json!({"pairs":report.findings.len(),"established":established,"margin_not_established":margin,"possible_interference":interference,"minimum_aabb_separation_mm":min}),
        follow_up: if interference > 0 {
            "Inspect flagged mesh pairs in Clearance; confirm exact geometry before changing placement."
        } else if margin > 0 {
            "Inspect the closest pairs and verify the required margin; conservative bounds do not prove contact."
        } else if report.findings.is_empty() {
            "No pairs were evaluated; choose valid distinct groups and rerun."
        } else {
            "Review the selected pair bounds and applicable tolerances; other parts and exact collisions remain unchecked."
        },
    }
}

fn validation_check(report: &EngineeringValidationReport) -> Check {
    let count = |s| report.findings.iter().filter(|f| f.status == s).count();
    let pass = count(ValidationStatus::Pass);
    let fail = count(ValidationStatus::Fail);
    let warning = count(ValidationStatus::Warning);
    let not_evaluated = count(ValidationStatus::NotEvaluated);
    Check {
        check: "Engineering validation",
        state: if fail + warning + not_evaluated > 0 || report.findings.is_empty() {
            State::ReviewNeeded
        } else {
            State::ReportAvailable
        },
        summary: format!(
            "{pass} pass, {fail} fail, {warning} warning, {not_evaluated} not evaluated."
        ),
        details: json!({"pass":pass,"fail":fail,"warning":warning,"not_evaluated":not_evaluated}),
        follow_up: if fail > 0 {
            "Open Engineering Validation and address the failed rules before rerunning."
        } else if warning > 0 {
            "Review warning findings and explicitly evaluate unsupported checks."
        } else if not_evaluated > 0 || report.findings.is_empty() {
            "Review the unevaluated rules; perform the separate engineering checks that are still missing."
        } else {
            "Review the evaluated rules and their scope; no overall certification is implied."
        },
    }
}

impl FitReport {
    pub(crate) fn draw(
        &self,
        ui: &mut eframe::egui::Ui,
        locked: bool,
    ) -> Option<(FocusTarget, bool)> {
        let mut focus = None;
        ui.separator();
        ui.strong("Current fit-audit summary");
        for check in &self.checks {
            let (state, color) = match check.state {
                State::ReportAvailable => ("Report available", eframe::egui::Color32::LIGHT_BLUE),
                State::ReviewNeeded => ("Review needed", eframe::egui::Color32::YELLOW),
                State::Pending => ("Running", eframe::egui::Color32::GRAY),
                State::Error => ("Error", eframe::egui::Color32::LIGHT_RED),
            };
            ui.horizontal_wrapped(|ui| {
                ui.strong(check.check);
                ui.colored_label(color, state);
            });
            ui.label(&check.summary);
            ui.weak(check.follow_up);
        }
        if !self.warning_pairs.is_empty() {
            ui.strong("Flagged mesh pairs (up to 32; interference first)");
            eframe::egui::ScrollArea::vertical()
                .id_salt("fit_warning_pairs")
                .max_height(160.)
                .show(ui, |ui| {
                    for (i, row) in self.warning_pairs.iter().enumerate() {
                        ui.push_id(i, |ui| {
                            ui.label(format!(
                                "{} · {:.3} mm lower bound: {} / {}",
                                row.status.replace('_', " "),
                                row.aabb_separation_mm,
                                row.names[0],
                                row.names[1]
                            ));
                            ui.horizontal(|ui| {
                                for j in 0..2 {
                                    if ui
                                        .add_enabled(
                                            !locked,
                                            eframe::egui::Button::new(format!(
                                                "Select {}",
                                                if j == 0 { "A" } else { "B" }
                                            )),
                                        )
                                        .on_hover_text(row.pair[j].to_string())
                                        .clicked()
                                    {
                                        focus = Some((
                                            FocusTarget {
                                                token: self.clearance_token,
                                                pair: row.pair,
                                                selected: row.pair[j],
                                            },
                                            false,
                                        ));
                                    }
                                }
                            });
                            ui.horizontal(|ui| {
                                for j in 0..2 {
                                    if ui
                                        .add_enabled(
                                            !locked,
                                            eframe::egui::Button::new(format!(
                                                "Suggest move {}",
                                                if j == 0 { "A" } else { "B" }
                                            )),
                                        )
                                        .clicked()
                                    {
                                        focus = Some((
                                            FocusTarget {
                                                token: self.clearance_token,
                                                pair: row.pair,
                                                selected: row.pair[j],
                                            },
                                            true,
                                        ));
                                    }
                                }
                            });
                        });
                    }
                });
            ui.weak("Both occurrence bounds are highlighted if their verified viewport meshes are available. These are not exact collision surfaces.");
        }
        ui.weak(self.limitations);
        if ui
            .add_enabled(
                self.checks.iter().all(|c| c.state != State::Pending),
                eframe::egui::Button::new("Copy audit summary JSON"),
            )
            .clicked()
            && let Ok(text) = serde_json::to_string_pretty(self)
        {
            ui.ctx().copy_text(text);
        }
        focus
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::clearance::{
        ClearancePair, ClearanceTolerance, ComponentBounds, WorldAabb, assess_broad_phase_clearance,
    };
    #[test]
    fn warning_rows_exclude_established_prioritize_interference_and_bound_output() {
        let mut findings = Vec::new();
        for i in 0..40 {
            let a = Uuid::from_u128(1 + i);
            let b = Uuid::from_u128(100 + i);
            findings.push(ClearanceFinding {
                pair: ClearancePair::new(a, b).unwrap(),
                status: if i % 3 == 0 {
                    BroadPhaseStatus::MinimumClearanceEstablished
                } else if i % 3 == 1 {
                    BroadPhaseStatus::PossibleInterference
                } else {
                    BroadPhaseStatus::MinimumClearanceNotEstablished
                },
                aabb_separation_m: i as f64 * 0.0001,
                axis_gap_m: [0.; 3],
                axis_overlap_m: None,
            });
        }
        // Include more findings to exercise the cap.
        for i in 0..20 {
            findings.push(ClearanceFinding {
                pair: ClearancePair::new(Uuid::from_u128(1000 + i), Uuid::from_u128(2000 + i))
                    .unwrap(),
                status: BroadPhaseStatus::MinimumClearanceNotEstablished,
                aabb_separation_m: 0.1,
                axis_gap_m: [0.; 3],
                axis_overlap_m: None,
            });
        }
        let report = BroadPhaseClearanceReport {
            tolerance: ClearanceTolerance::new(0.001).unwrap(),
            findings,
        };
        let rows = warning_findings(&report);
        assert_eq!(rows.len(), MAX_WARNING_ROWS);
        assert_eq!(rows[0].status, BroadPhaseStatus::PossibleInterference);
        assert!(
            rows.iter()
                .all(|f| f.status != BroadPhaseStatus::MinimumClearanceEstablished)
        );
        assert!(rows.windows(2).all(|p| !(p[0].status
            == BroadPhaseStatus::MinimumClearanceNotEstablished
            && p[1].status == BroadPhaseStatus::PossibleInterference)));
    }

    #[test]
    fn conservative_overlap_and_errors_never_become_pass() {
        let a = Uuid::new_v4();
        let b = Uuid::new_v4();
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
        let check = clearance_check(Some(&Ok(report)));
        assert_eq!(check.state, State::ReviewNeeded);
        assert_eq!(check.details["possible_interference"], 1);
        assert!(check.follow_up.contains("confirm exact geometry"));
        assert_eq!(clearance_check(None).state, State::Pending);
        assert_eq!(
            clearance_check(Some(&Err("Missing mesh".into()))).state,
            State::Error
        );
        assert_eq!(
            measurement(&Err("No components".into())).state,
            State::Error
        );
    }
}
