use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_placement::{
        PlacementDraft, PlacementPreview, RotationAxis, apply_placement, begin_translation,
        preview_placement,
    },
};
use uuid::Uuid;

pub(crate) struct PlacementOutcome {
    pub status: String,
    pub correction: Option<crate::coworker_correction_review::AppliedCorrection>,
}

#[derive(Default)]
pub struct PlacementEditor {
    open: bool,
    correction: Option<(
        crate::coworker_fit_report::FocusTarget,
        mecha_application::clearance_correction::Correction,
    )>,
    draft: Option<PlacementDraft>,
    target_mm: [f64; 3],
    rotation_axis: RotationAxis,
    rotation_deg: f64,
    message: Option<String>,
    preview_key: Option<([u64; 3], RotationAxis, u64)>,
    preview_result: Option<Result<PlacementPreview, String>>,
}

impl PlacementEditor {
    pub fn open(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.correction = None;
        self.message = None;
        self.preview_key = None;
        self.preview_result = None;
        self.rotation_axis = RotationAxis::Z;
        self.rotation_deg = 0.0;
        self.draft = match begin_translation(session, id) {
            Ok(draft) => {
                self.target_mm = draft.original_mm;
                Some(draft)
            }
            Err(error) => {
                self.message = Some(error);
                None
            }
        };
    }

    pub(crate) fn open_correction(
        &mut self,
        session: &DocumentSession,
        target: crate::coworker_fit_report::FocusTarget,
        correction: mecha_application::clearance_correction::Correction,
    ) {
        self.open(session, target.selected);
        if self.draft.as_ref() == Some(&correction.draft) {
            self.target_mm = correction.target_mm;
            self.correction = Some((target, correction));
        }
    }

    pub(crate) fn correction_target(&self) -> Option<crate::coworker_fit_report::FocusTarget> {
        self.correction
            .as_ref()
            .filter(|_| self.open)
            .map(|(t, _)| *t)
    }

    pub(crate) fn invalidate_correction(&mut self) {
        if self.correction.take().is_some() {
            self.open = false;
            self.draft = None;
            self.preview_result = None;
            self.preview_key = None;
        }
    }

    fn refresh_preview(&mut self, session: &DocumentSession, locked: bool) {
        let Some(draft) = self
            .draft
            .as_ref()
            .filter(|d| self.open && !locked && d.is_current(session))
        else {
            self.preview_key = None;
            self.preview_result = None;
            return;
        };
        let key = (
            self.target_mm.map(f64::to_bits),
            self.rotation_axis,
            self.rotation_deg.to_bits(),
        );
        if self.preview_key == Some(key) {
            return;
        }
        self.preview_result = Some(preview_placement(
            session,
            draft,
            self.target_mm,
            self.rotation_axis,
            self.rotation_deg,
        ));
        self.preview_key = Some(key);
    }

    /// The main viewport uses only this display snapshot and never changes selection/picking.
    pub fn viewport_preview(
        &mut self,
        session: &DocumentSession,
        locked: bool,
    ) -> Option<&PlacementPreview> {
        self.refresh_preview(session, locked);
        if let Some(draft) = &self.draft
            && self.target_mm == draft.original_mm
            && (self.rotation_deg == 0.0 || self.rotation_deg.abs() == 360.0)
        {
            return None;
        }
        self.preview_result
            .as_ref()
            .and_then(|result| result.as_ref().ok())
    }

    #[cfg(test)]
    pub(crate) fn set_test_target_mm(&mut self, target: [f64; 3]) {
        self.target_mm = target;
    }

    /// The same explicit Apply action used by the button and regression tests.
    pub(crate) fn apply_current(
        &mut self,
        session: &mut DocumentSession,
        locked: bool,
    ) -> Result<PlacementOutcome, String> {
        if locked || !self.open {
            return Err("Placement editor is not available.".into());
        }
        let draft = self.draft.as_ref().ok_or("No placement draft.")?;
        let changed = apply_placement(
            session,
            draft,
            self.target_mm,
            self.rotation_axis,
            self.rotation_deg,
        )?;
        let correction = if changed {
            self.correction.as_ref().map(|(target, c)| {
                crate::coworker_correction_review::AppliedCorrection::new(
                    session,
                    *target,
                    c,
                    self.target_mm == c.target_mm && self.rotation_deg == 0.0,
                )
            })
        } else {
            None
        };
        self.open = false;
        self.correction = None;
        self.refresh_preview(session, locked);
        Ok(PlacementOutcome {
            status: if changed {
                "Component placement updated. Undo is available.".into()
            } else {
                "No placement change.".into()
            },
            correction,
        })
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &mut DocumentSession,
        locked: bool,
    ) -> Option<PlacementOutcome> {
        if !self.open {
            return None;
        }
        self.refresh_preview(session, locked);
        let mut open = self.open;
        let mut apply_requested = false;
        egui::Window::new("Edit component placement")
            .open(&mut open)
            .default_width(330.0)
            .show(ctx, |ui| {
                if let Some(draft) = &self.draft {
                    ui.strong(&draft.name);
                    ui.label(format!(
                        "{} occurrence(s) move together.",
                        draft.moved_occurrences
                    ));
                    ui.weak("Absolute parent-relative coordinates, in mm. Scale stays unchanged.");
                    if let Some((_, correction)) = &self.correction {
                        ui.separator();
                        ui.strong("Coworker: reviewed translation");
                        if self.target_mm == correction.target_mm && self.rotation_deg == 0.0 {
                            ui.label(format!("Pair lower bound: {:.3} → {:.3} mm (requested {:.3} mm)", correction.pair_before_mm, correction.pair_after_mm, correction.required_gap_mm));
                            ui.label(format!("{} destination mesh pairs checked; closest lower bound {:.3} mm.", correction.checked_pairs, correction.closest_after_mm));
                            ui.label(format!("Δ X/Y/Z: {:.3} / {:.3} / {:.3} mm", correction.delta_mm[0], correction.delta_mm[1], correction.delta_mm[2]));
                            ui.label(format!("Straight translation: {} swept mesh pairs; no new gap warnings or worsening of already-insufficient disjoint gaps.",correction.sweep.checked_pairs));
                            ui.colored_label(egui::Color32::YELLOW,format!("{} starting bound warning(s) remain unresolved (closest {:.3} mm). Existing overlap depth not checked.",correction.sweep.start_warning_pairs,correction.sweep.closest_swept_gap_mm));
                            ui.weak(format!("{} meshless leaves not evaluated. Swept AABBs are not exact collisions, physical motion, mating or wiring checks.", correction.meshless_leaves));
                        } else {
                            ui.colored_label(egui::Color32::YELLOW, "Draft edited: coworker clearance review no longer applies. Rerun checks after applying.");
                        }
                    }

                    let current = draft.is_current(session);
                    if !current {
                        ui.colored_label(
                            egui::Color32::YELLOW,
                            "Document changed. Close and reopen to edit.",
                        );
                    }
                    ui.add_enabled_ui(current && !locked, |ui| {
                        for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                            ui.horizontal(|ui| {
                                ui.label(axis);
                                ui.add(
                                    egui::DragValue::new(&mut self.target_mm[i])
                                        .speed(0.1)
                                        .max_decimals(9)
                                        .suffix(" mm"),
                                );
                            });
                        }
                        ui.separator();
                        ui.label("Rotate around component origin");
                        if let Some(reason) = &draft.rotation_block_reason {
                            ui.weak(reason);
                        }
                        ui.add_enabled_ui(draft.rotation_block_reason.is_none(), |ui| {
                            ui.horizontal(|ui| {
                                for (axis, label) in [
                                    (RotationAxis::X, "Parent X"),
                                    (RotationAxis::Y, "Parent Y"),
                                    (RotationAxis::Z, "Parent Z"),
                                ] {
                                    ui.selectable_value(&mut self.rotation_axis, axis, label);
                                }
                            });
                            ui.add(
                                egui::DragValue::new(&mut self.rotation_deg)
                                    .range(-360.0..=360.0)
                                    .speed(0.5)
                                    .suffix("°"),
                            );
                            ui.weak("Signed incremental angle, right-hand rule.");
                        });
                        if ui.button("Reset draft").clicked() {
                            self.target_mm = draft.original_mm;
                            self.rotation_axis = RotationAxis::Z;
                            self.rotation_deg = 0.0;
                        }
                        if ui
                            .add_enabled(
                                self.target_mm != draft.original_mm
                                    || (self.rotation_deg != 0.0
                                        && self.rotation_deg.abs() != 360.0),
                                egui::Button::new("Apply placement"),
                            )
                            .clicked()
                        {
                            apply_requested=true;
                        }
                    });
                    if let Some(result) = &self.preview_result {
                        match result {
                            Ok(preview) => if let Some(root) = preview.occurrences.first() {
                                ui.separator();
                                ui.label("World origin before → proposed (mm)");
                                for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                                    ui.monospace(format!("{axis}: {:.3} → {:.3}", root.original_origin_m[i] * 1000.0, root.origin_m[i] * 1000.0));
                                }
                                ui.weak(format!("Preview: {} of {} occurrences. Cyan mesh bounds, not exact surfaces.", preview.occurrences.len(), preview.total_occurrences));
                            },
                            Err(error) => { ui.colored_label(egui::Color32::YELLOW, error); }
                        }
                    }
                    ui.weak(
                        "No collision or fit calculation. Review clearance before fabrication.",
                    );
                }
                if let Some(message) = &self.message {
                    ui.label(message);
                }
            });
        self.open = open;
        let outcome = if apply_requested {
            match self.apply_current(session, locked) {
                Ok(outcome) => Some(outcome),
                Err(error) => {
                    self.message = Some(error);
                    None
                }
            }
        } else {
            None
        };
        let prior_key = self.preview_key;
        self.refresh_preview(session, locked);
        if prior_key != self.preview_key {
            ctx.request_repaint();
        }
        outcome
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Component, ProjectDocument};

    #[test]
    fn opening_and_rendering_editor_does_not_edit_document() {
        let mut doc = ProjectDocument::new("Placement");
        let part = Component::placeholder("Bracket");
        let id = part.id;
        doc.components.push(part);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut editor = PlacementEditor::default();
        editor.open(&session, id);
        assert!(editor.draft.is_some());
        editor.target_mm = [1.0, 2.0, 3.0];
        editor.rotation_deg = 90.0;
        let preview = editor.viewport_preview(&session, false).unwrap();
        assert_eq!(preview.occurrences[0].origin_m, [0.001, 0.002, 0.003]);
        assert!(editor.viewport_preview(&session, true).is_none());
        assert!(editor.viewport_preview(&session, false).is_some());
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(editor.draw(ui.ctx(), &mut session, false).is_none());
        });
        output.textures_delta.clear();
        assert_eq!(session.document(), &doc);
        assert!(!session.is_dirty());
        assert_eq!(editor.target_mm, [1.0, 2.0, 3.0]);
        assert_eq!(editor.rotation_deg, 90.0);
        editor.open = false;
        assert!(editor.viewport_preview(&session, false).is_none());
    }

    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn saved_jointed_cad_is_not_translated_by_free_placement_editor() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let doc = mecha_project::load_project(&std::path::Path::new(&root).join("assembly.json"))
            .unwrap();
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut editor = PlacementEditor::default();
        for body in &doc.bodies {
            editor.open(&session, body.component_id);
            assert!(editor.draft.is_none());
            assert!(editor.message.is_some());
        }
        assert_eq!(session.document(), &doc);
        assert!(!session.is_dirty());
    }
}
