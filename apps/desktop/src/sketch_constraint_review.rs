//! Revision-bound authored sketch entity markers and reviewed constraint choices.
use eframe::egui;
use mecha_application::{
    DocumentSession, SketchSolveSettings,
    sketch_solver::{
        ExistingConstraintReview, SketchConstraintGroupReview, SketchConstraintState,
        SketchConstraintSuggestion, diagnose_sketch_constraints, suggest_sketch_constraints,
        suggest_sketch_pair_constraints,
    },
};
use std::collections::HashMap;
use uuid::Uuid;

#[derive(Clone, Copy, PartialEq, Eq)]
struct Key {
    session: Uuid,
    revision: u64,
    sketch: Uuid,
}
#[derive(Default)]
pub(crate) struct ConstraintReview {
    key: Option<Key>,
    groups: Option<Result<Vec<SketchConstraintGroupReview>, String>>,
    suggestions: Option<(Uuid, Result<Vec<SketchConstraintSuggestion>, String>)>,
    pair_suggestions: Option<(
        [mecha_domain::SketchPointReference; 2],
        Result<Vec<SketchConstraintSuggestion>, String>,
    )>,
}
#[derive(Clone, Debug)]
pub(crate) struct Mark {
    pub label: String,
    pub color: egui::Color32,
}
impl ConstraintReview {
    fn key(session: &DocumentSession, sketch: Uuid) -> Key {
        Key {
            session: session.session_id(),
            revision: session.revision(),
            sketch,
        }
    }
    pub(crate) fn refresh(&mut self, session: &DocumentSession, sketch: Uuid) {
        let key = Self::key(session, sketch);
        if self.key == Some(key) {
            return;
        }
        self.key = Some(key);
        self.suggestions = None;
        self.pair_suggestions = None;
        self.groups = Some(
            session
                .document()
                .sketches
                .iter()
                .find(|s| s.id == sketch)
                .ok_or("Sketch missing.".into())
                .and_then(|s| {
                    diagnose_sketch_constraints(s, SketchSolveSettings::default())
                        .map_err(|e| e.to_string())
                }),
        );
    }
    fn group(
        &self,
        session: &DocumentSession,
        sketch: Uuid,
        entity: Uuid,
    ) -> Option<&SketchConstraintGroupReview> {
        if self.key != Some(Self::key(session, sketch)) {
            return None;
        }
        self.groups
            .as_ref()?
            .as_ref()
            .ok()?
            .iter()
            .find(|g| g.entity_ids.contains(&entity))
    }
    fn mark(g: &SketchConstraintGroupReview, entity: Uuid) -> Mark {
        let (label, color) = match g.state {
            SketchConstraintState::Unconstrained => (
                format!("FREE {}", g.remaining_dof),
                egui::Color32::from_rgb(103, 190, 255),
            ),
            SketchConstraintState::Underconstrained => match g.local_dof(entity) {
                Some(0) => ("LOCKED".into(), egui::Color32::from_rgb(91, 224, 143)),
                Some(dof) => (format!("DOF {dof}"), egui::Color32::from_rgb(255, 194, 80)),
                None => (
                    format!("GROUP DOF {}", g.remaining_dof),
                    egui::Color32::from_rgb(255, 194, 80),
                ),
            },
            SketchConstraintState::FullyConstrained => {
                ("FULL".into(), egui::Color32::from_rgb(91, 224, 143))
            }
            SketchConstraintState::Violated => {
                ("VIOLATED".into(), egui::Color32::from_rgb(255, 99, 108))
            }
        };
        Mark { label, color }
    }
    pub(crate) fn entity_mark(
        &self,
        session: &DocumentSession,
        sketch: Uuid,
        entity: Uuid,
    ) -> Option<Mark> {
        self.group(session, sketch, entity)
            .map(|g| Self::mark(g, entity))
    }
    pub(crate) fn marks(&self, session: &DocumentSession, sketch: Uuid) -> HashMap<Uuid, Mark> {
        if self.key != Some(Self::key(session, sketch)) {
            return HashMap::new();
        }
        self.groups
            .as_ref()
            .and_then(|r| r.as_ref().ok())
            .map(|groups| {
                groups
                    .iter()
                    .flat_map(|g| g.entity_ids.iter().map(|&id| (id, Self::mark(g, id))))
                    .collect()
            })
            .unwrap_or_default()
    }
    fn existing_constraint(
        &self,
        session: &DocumentSession,
        sketch: Uuid,
        constraint: Uuid,
    ) -> Option<&ExistingConstraintReview> {
        if self.key != Some(Self::key(session, sketch)) {
            return None;
        }
        self.groups
            .as_ref()?
            .as_ref()
            .ok()?
            .iter()
            .flat_map(|group| &group.constraint_reviews)
            .find(|r| r.constraint_id == constraint)
    }

    pub(crate) fn draw_existing_constraint(
        &self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        sketch: Uuid,
        constraint: Uuid,
    ) {
        let Some(review) = self.existing_constraint(session, sketch, constraint) else {
            ui.weak("Not evaluated");
            return;
        };
        let violated = review.residuals.iter().filter(|r| !r.satisfied).count();
        let (label, color) = if review.incompatible_with.is_some() {
            ("CONFLICT", egui::Color32::LIGHT_RED)
        } else if violated > 0 {
            ("VIOLATED", egui::Color32::LIGHT_RED)
        } else if review.duplicate_of.is_some() {
            ("DUPLICATE", egui::Color32::YELLOW)
        } else if review.locally_rank_neutral == Some(true) {
            ("RANK-NEUTRAL", egui::Color32::YELLOW)
        } else {
            ("SATISFIED", egui::Color32::LIGHT_GREEN)
        };
        let sketch = session.document().sketches.iter().find(|s| s.id == sketch);
        let row_name = |id: Uuid| {
            sketch
                .and_then(|s| s.constraints.iter().position(|c| c.id == id))
                .map(|i| format!("#{} ({id})", i + 1))
                .unwrap_or_else(|| id.to_string())
        };
        let mut details = vec![format!(
            "{violated}/{} equations violated at the authored pose.",
            review.residuals.len()
        )];
        if let Some(other) = review.incompatible_with {
            details.push(format!("Incompatible targets of the same measurement with {}. Choose the intended dimension, not whichever is currently satisfied.", row_name(other)));
        }
        if let Some(other) = review.duplicate_of {
            details.push(format!("Equivalent relation to {}. Review removal of this later copy; no automatic deletion.", row_name(other)));
        }
        if review.locally_rank_neutral == Some(true) && review.duplicate_of.is_none() {
            details.push("Removing this relation preserves estimated rank at this pose. This is not proof of global redundancy; keep design intent unless independently reviewed.".into());
        }
        if violated > 0 && review.incompatible_with.is_none() {
            details.push("Preview solve or edit the intended target. A violated residual alone is not a conflict proof.".into());
        }
        for r in &review.residuals {
            details.push(format!(
                "Equation {}: {:+.6e} {:?} ({})",
                r.component_index + 1,
                r.value,
                r.unit,
                if r.satisfied { "satisfied" } else { "violated" }
            ));
        }
        ui.colored_label(color, label)
            .on_hover_text(details.join("\n"));
    }

    fn pair_choices(
        &self,
        session: &DocumentSession,
        sketch: Uuid,
        refs: [mecha_domain::SketchPointReference; 2],
    ) -> Option<&Result<Vec<SketchConstraintSuggestion>, String>> {
        if self.key != Some(Self::key(session, sketch)) {
            return None;
        }
        self.pair_suggestions
            .as_ref()
            .filter(|(r, _)| *r == refs)
            .map(|(_, choices)| choices)
    }
    fn prepare_pair(
        &mut self,
        session: &DocumentSession,
        sketch: Uuid,
        refs: [mecha_domain::SketchPointReference; 2],
    ) {
        self.refresh(session, sketch);
        self.pair_suggestions = Some((
            refs,
            session
                .document()
                .sketches
                .iter()
                .find(|s| s.id == sketch)
                .ok_or("Sketch missing.".into())
                .and_then(|s| {
                    suggest_sketch_pair_constraints(
                        s,
                        refs[0],
                        refs[1],
                        SketchSolveSettings::default(),
                    )
                    .map_err(|e| e.to_string())
                }),
        ));
    }

    pub(crate) fn draw_pair(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        sketch: Uuid,
        refs: [mecha_domain::SketchPointReference; 2],
        locked: bool,
    ) -> Option<mecha_domain::SketchConstraint> {
        self.refresh(session, sketch);
        ui.collapsing("Constraint coworker • pair suggestions",|ui|{
            ui.weak("Use the selected A/B entities and anchors. Suggestions preserve current geometry; group DOF is summed when two groups join.");
            if refs[0].entity_id==refs[1].entity_id{ui.weak("Choose two distinct entities.");return None;}
            let groups=self.group(session,sketch,refs[0].entity_id).zip(self.group(session,sketch,refs[1].entity_id));
            let blocked=groups.is_none_or(|(a,b)|a.state==SketchConstraintState::Violated||b.state==SketchConstraintState::Violated||(a.remaining_dof==0&&b.remaining_dof==0));
            if blocked{ui.weak("Pair is not evaluated, violated, or already locally fully constrained. Inspect the existing groups first.");return None;}
            if ui.add_enabled(!locked,egui::Button::new("Preview pair constraints")).clicked(){self.prepare_pair(session,sketch,refs);}
            let mut output=None;
            if let Some(result)=self.pair_choices(session,sketch,refs){
                match result{
                    Ok(choices)=>{
                        if choices.is_empty(){ui.weak("No compatible independent pair constraint. Choose different anchors or inspect existing relations.");}
                        for(i,choice)in choices.iter().enumerate(){
                            ui.push_id(i,|ui|{ui.horizontal_wrapped(|ui|{
                                ui.label(format!("{} · affected DOF {} → {}",choice.label,choice.before_dof,choice.after_dof));
                                if ui.add_enabled(!locked,egui::Button::new("Add pair constraint")).clicked(){output=Some(choice.constraint.clone());}
                            });});
                        }
                    },
                    Err(e)=>{ui.colored_label(egui::Color32::YELLOW,e);}
                }
            }
            ui.weak("Anchor changes expire displayed choices; choose valid anchors for distance/coincidence. Existing line orientation can be reviewed even without compatible point anchors.");
            output
        }).body_returned.flatten()
    }

    pub(crate) fn draw(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        sketch: Uuid,
        selected: Option<Uuid>,
        locked: bool,
    ) -> Option<mecha_domain::SketchConstraint> {
        self.refresh(session, sketch);
        ui.strong("Constraint coworker • authored geometry");
        ui.weak("Markers estimate individual local freedom: FREE (blue), DOF (amber), LOCKED/FULL (green), VIOLATED (red). GROUP DOF means individual mobility is unknown. Coupled entity counts do not add up to group DOF.");
        if let Some(Err(error)) = &self.groups {
            ui.colored_label(egui::Color32::YELLOW, format!("Not evaluated: {error}"));
            return None;
        }
        let Some(entity) = selected else {
            ui.weak("Select a sketch entity to review group freedom and suggestions.");
            return None;
        };
        let Some(group) = self.group(session, sketch, entity) else {
            return None;
        };
        let mark = Self::mark(group, entity);
        ui.colored_label(
            mark.color,
            format!(
                "{} · {} entity group · {} estimated DOF",
                mark.label,
                group.entity_ids.len(),
                group.remaining_dof
            ),
        );
        if group.dependent_equations > 0 {
            ui.weak(format!(
                "{} dependent equations; not proof of redundant or conflicting constraints.",
                group.dependent_equations
            ));
        }
        if group.state == SketchConstraintState::Violated {
            ui.weak("Existing residuals are violated. Review CONFLICT/VIOLATED badges in the Constraints list; a violation alone is not proof of conflict.");
            return None;
        }
        if group.remaining_dof == 0 {
            ui.weak("Group is locally fully constrained at the current pose.");
            return None;
        }
        if group.local_dof(entity) == Some(0) {
            ui.weak("This entity has no estimated local motion, but other members can still move. Select a moving member for suggestions.");
            return None;
        }
        if ui
            .add_enabled(!locked, egui::Button::new("Preview useful constraints"))
            .clicked()
        {
            self.suggestions = Some((
                entity,
                session
                    .document()
                    .sketches
                    .iter()
                    .find(|s| s.id == sketch)
                    .ok_or("Sketch missing.".into())
                    .and_then(|s| {
                        suggest_sketch_constraints(s, entity, SketchSolveSettings::default())
                            .map_err(|e| e.to_string())
                    }),
            ));
        }
        let mut result = None;
        if let Some((id, choices)) = &self.suggestions
            && *id == entity
        {
            match choices {
                Ok(choices) => {
                    if choices.is_empty() {
                        ui.weak("No compatible independent single-entity suggestion. Review pair constraints manually.");
                    }
                    for choice in choices {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(format!(
                                "{} · group DOF {} → {}",
                                choice.label, choice.before_dof, choice.after_dof
                            ));
                            if ui.add_enabled(!locked, egui::Button::new("Add")).clicked() {
                                result = Some(choice.constraint.clone());
                            }
                        });
                    }
                }
                Err(error) => {
                    ui.colored_label(egui::Color32::YELLOW, error);
                }
            }
            ui.weak("Suggestions preserve current measured geometry. Add one explicitly; subsequent edits invalidate the preview. Fixed is not a substitute for design dimensions.");
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{ProjectDocument, Sketch, SketchEntity, SketchGeometry};
    #[test]
    fn pair_preview_is_bound_to_both_anchors_and_reversible_edit() {
        use mecha_domain::{SketchConstraintKind, SketchPointAnchor, SketchPointReference};
        let mut doc = ProjectDocument::new("Pair marks");
        let mut sketch = Sketch::new("Lines", None);
        let a = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.02, 0.],
        });
        let b = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0.02, 0.],
            end_m: [0.04, 0.],
        });
        let refs = [
            SketchPointReference {
                entity_id: a.id,
                anchor: SketchPointAnchor::End,
            },
            SketchPointReference {
                entity_id: b.id,
                anchor: SketchPointAnchor::Start,
            },
        ];
        let id = sketch.id;
        sketch.entities = vec![a, b];
        doc.sketches.push(sketch);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut review = ConstraintReview::default();
        review.prepare_pair(&session, id, refs);
        let constraint = review
            .pair_choices(&session, id, refs)
            .unwrap()
            .as_ref()
            .unwrap()
            .iter()
            .find(|s| {
                matches!(
                    s.constraint.definition,
                    SketchConstraintKind::Coincident { .. }
                )
            })
            .unwrap()
            .constraint
            .clone();
        assert_eq!(session.document(), &doc);
        let changed = [
            SketchPointReference {
                anchor: SketchPointAnchor::Start,
                ..refs[0]
            },
            refs[1],
        ];
        assert!(review.pair_choices(&session, id, changed).is_none());
        assert!(
            review
                .pair_choices(&DocumentSession::new_clean(doc.clone()).unwrap(), id, refs)
                .is_none()
        );
        session
            .execute(
                mecha_application::DocumentCommand::AddSketchConstraint {
                    sketch_id: id,
                    constraint: Box::new(constraint),
                    index: None,
                },
                session.revision(),
            )
            .unwrap();
        assert!(review.pair_choices(&session, id, refs).is_none());
        review.refresh(&session, id);
        assert_eq!(
            review.marks(&session, id)[&refs[0].entity_id].label,
            "DOF 4"
        );
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(review.pair_choices(&session, id, refs).is_none());
    }

    #[test]
    fn relation_review_expires_and_reappears_after_undo() {
        use mecha_domain::{SketchConstraint, SketchConstraintKind};
        let mut doc = ProjectDocument::new("Conflicting radii");
        let mut sketch = Sketch::new("Ring", None);
        let entity = SketchEntity::new(SketchGeometry::Circle {
            center_m: [0., 0.],
            radius_m: 0.02,
        });
        let sid = sketch.id;
        let first = SketchConstraint::new(SketchConstraintKind::Radius {
            entity_id: entity.id,
            radius_m: 0.02,
        });
        let second = SketchConstraint::new(SketchConstraintKind::Radius {
            entity_id: entity.id,
            radius_m: 0.03,
        });
        let (a, b) = (first.id, second.id);
        sketch.entities.push(entity);
        sketch.constraints = vec![first, second];
        doc.sketches.push(sketch);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut review = ConstraintReview::default();
        review.refresh(&session, sid);
        assert_eq!(
            review
                .existing_constraint(&session, sid, a)
                .unwrap()
                .incompatible_with,
            Some(b)
        );
        assert!(
            !review
                .existing_constraint(&session, sid, b)
                .unwrap()
                .residuals[0]
                .satisfied
        );
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(400., 300.),
                )),
                ..Default::default()
            },
            |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    review.draw_existing_constraint(ui, &session, sid, a);
                });
            },
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        output.textures_delta.clear();
        assert!(
            primitives.iter().any(|p| match &p.primitive {
                egui::epaint::Primitive::Mesh(mesh) => mesh
                    .vertices
                    .iter()
                    .any(|v| v.color == egui::Color32::LIGHT_RED),
                _ => false,
            }),
            "conflict badge was not rendered"
        );
        session
            .execute(
                mecha_application::DocumentCommand::RemoveSketchConstraint {
                    sketch_id: sid,
                    constraint_id: b,
                },
                session.revision(),
            )
            .unwrap();
        assert!(review.existing_constraint(&session, sid, a).is_none());
        review.refresh(&session, sid);
        assert_eq!(
            review
                .existing_constraint(&session, sid, a)
                .unwrap()
                .incompatible_with,
            None
        );
        assert!(review.existing_constraint(&session, sid, b).is_none());
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(review.existing_constraint(&session, sid, a).is_none());
        review.refresh(&session, sid);
        assert_eq!(
            review
                .existing_constraint(&session, sid, a)
                .unwrap()
                .incompatible_with,
            Some(b)
        );
        assert!(
            review
                .existing_constraint(&DocumentSession::new_clean(doc).unwrap(), sid, a)
                .is_none()
        );
    }
    #[test]
    fn mixed_group_marks_locked_and_moving_entities_separately() {
        use mecha_domain::{
            SketchConstraint, SketchConstraintKind, SketchPointAnchor, SketchPointReference,
        };
        let mut doc = ProjectDocument::new("Local marks");
        let mut sketch = Sketch::new("Mixed", None);
        let a = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let b = SketchEntity::new(SketchGeometry::LineSegment {
            start_m: [0., 0.],
            end_m: [0.02, 0.],
        });
        let sid = sketch.id;
        let (aid, bid) = (a.id, b.id);
        sketch
            .constraints
            .push(SketchConstraint::new(SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: aid,
                    anchor: SketchPointAnchor::Point,
                },
                second: SketchPointReference {
                    entity_id: bid,
                    anchor: SketchPointAnchor::Start,
                },
            }));
        let fixed = SketchConstraint::new(SketchConstraintKind::Fixed {
            entity_id: aid,
            reference_geometry: a.geometry.clone(),
        });
        sketch.entities = vec![a, b];
        doc.sketches.push(sketch);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut review = ConstraintReview::default();
        review.refresh(&session, sid);
        assert_eq!(review.marks(&session, sid)[&aid].label, "DOF 2");
        assert_eq!(review.marks(&session, sid)[&bid].label, "DOF 4");
        session
            .execute(
                mecha_application::DocumentCommand::AddSketchConstraint {
                    sketch_id: sid,
                    constraint: Box::new(fixed),
                    index: None,
                },
                session.revision(),
            )
            .unwrap();
        assert!(review.marks(&session, sid).is_empty());
        review.refresh(&session, sid);
        assert_eq!(review.marks(&session, sid)[&aid].label, "LOCKED");
        assert_eq!(review.marks(&session, sid)[&bid].label, "DOF 2");
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        assert!(review.marks(&session, sid).is_empty());
        review.refresh(&session, sid);
        assert_eq!(review.marks(&session, sid)[&bid].label, "DOF 4");
    }

    #[test]
    fn markers_are_revision_and_session_bound() {
        let mut doc = ProjectDocument::new("Marks");
        let mut sketch = Sketch::new("Drawing", None);
        let point = SketchEntity::new(SketchGeometry::Point {
            position_m: [0., 0.],
        });
        let id = point.id;
        let sketch_id = sketch.id;
        sketch.entities.push(point);
        doc.sketches.push(sketch);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut review = ConstraintReview::default();
        review.refresh(&session, sketch_id);
        assert_eq!(review.marks(&session, sketch_id)[&id].label, "FREE 2");
        let ctx = egui::Context::default();
        let mut camera = crate::viewport::ViewportCamera::default();
        camera.sketch_editing = true;
        camera.set_preset(crate::viewport::CameraPreset::Top);
        let mut scratch = crate::viewport::ViewportScratch::default();
        scratch.selected_sketch = Some(sketch_id);
        scratch.sketch_constraint_marks = review.marks(&session, sketch_id);
        let mut selected = None;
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
                    crate::viewport::draw_with_scratch(
                        ui,
                        session.document(),
                        &HashMap::new(),
                        &mut camera,
                        &mut selected,
                        &mut scratch,
                    );
                });
            },
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        output.textures_delta.clear();
        let color = egui::Color32::from_rgb(103, 190, 255);
        assert!(
            primitives.iter().any(|p| match &p.primitive {
                egui::epaint::Primitive::Mesh(mesh) =>
                    mesh.vertices.iter().any(|v| v.color == color),
                _ => false,
            }),
            "free group marker not rendered"
        );
        assert_eq!(session.document(), &doc);
        let constraint =
            mecha_domain::SketchConstraint::new(mecha_domain::SketchConstraintKind::Fixed {
                entity_id: id,
                reference_geometry: SketchGeometry::Point {
                    position_m: [0., 0.],
                },
            });
        session
            .execute(
                mecha_application::DocumentCommand::AddSketchConstraint {
                    sketch_id,
                    constraint: Box::new(constraint),
                    index: None,
                },
                session.revision(),
            )
            .unwrap();
        assert!(review.marks(&session, sketch_id).is_empty());
        review.refresh(&session, sketch_id);
        assert_eq!(review.marks(&session, sketch_id)[&id].label, "FULL");
        session.undo(session.revision()).unwrap();
        assert!(review.marks(&session, sketch_id).is_empty());
        review.refresh(&session, sketch_id);
        assert_eq!(review.marks(&session, sketch_id)[&id].label, "FREE 2");
        assert!(
            review
                .marks(&DocumentSession::new_clean(doc).unwrap(), sketch_id)
                .is_empty()
        );
    }
}
