//! Revision-bound, read-only component completion for existing workbenches.
use crate::coworker_completion::{Command, Context};
use eframe::egui;
use mecha_application::DocumentSession;
use mecha_domain::Component;
use uuid::Uuid;

const MAX_MATCHES: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PairDraft {
    pub command: Command,
    pub session: Uuid,
    pub revision: u64,
    pub parts: [Option<Uuid>; 2],
    pub gap_mm: Option<f64>,
}
impl PairDraft {
    fn new(command: Command, session: &DocumentSession) -> Self {
        Self {
            command,
            session: session.session_id(),
            revision: session.revision(),
            parts: [None; 2],
            gap_mm: None,
        }
    }

    fn current(self, session: &DocumentSession) -> bool {
        self.session == session.session_id() && self.revision == session.revision()
    }

    pub fn valid(self, session: &DocumentSession, context: Context, saved_clean: bool) -> bool {
        self.current(session)
            && self.command.eligible(context)
            && matches!(self.command, Command::Measure | Command::Clearance)
            && self.parts[0].is_some()
            && self.parts[0] != self.parts[1]
            && self
                .parts
                .iter()
                .flatten()
                .all(|id| session.document().components.iter().any(|c| c.id == *id))
            && self.gap_mm.is_none_or(|gap| {
                self.command == Command::Clearance && (0.0..=10_000.0).contains(&gap)
            })
            && (self.command != Command::Clearance
                || (saved_clean && !session.is_dirty() && self.parts[1].is_some()))
    }
}

fn matches<'a>(
    components: &'a [Component],
    query: &str,
    exclude: Option<Uuid>,
) -> Vec<&'a Component> {
    let q = query.trim().to_lowercase();
    if q.is_empty() {
        return Vec::new();
    }
    let mut candidates = components
        .iter()
        .filter_map(|c| {
            if Some(c.id) == exclude {
                return None;
            }
            let name = c.name.to_lowercase();
            let id = c.id.to_string();
            let rank = if name == q || id == q {
                0
            } else if name.starts_with(&q) || id.starts_with(&q) {
                1
            } else if name.contains(&q) {
                2
            } else {
                return None;
            };
            Some((rank, c))
        })
        .collect::<Vec<_>>();
    candidates
        .sort_by(|(ra, a), (rb, b)| ra.cmp(rb).then(a.name.cmp(&b.name)).then(a.id.cmp(&b.id)));
    candidates
        .into_iter()
        .take(MAX_MATCHES)
        .map(|(_, c)| c)
        .collect()
}

#[derive(Default)]
pub(crate) struct ParameterPanel {
    draft: Option<PairDraft>,
    queries: [String; 2],
}

impl ParameterPanel {
    pub fn begin(&mut self, command: Command, session: &DocumentSession) {
        self.draft = Some(PairDraft::new(command, session));
        self.queries = Default::default();
    }

    pub fn clear(&mut self) {
        self.draft = None;
        self.queries = Default::default();
    }

    pub fn draw(
        &mut self,
        ui: &mut egui::Ui,
        session: &DocumentSession,
        context: Context,
        selected: Option<Uuid>,
        saved_clean: bool,
    ) -> Option<PairDraft> {
        let mut draft = self.draft?;
        if !draft.current(session) || context.locked {
            self.clear();
            ui.weak("Project changed. Choose the command again to review current parts.");
            return None;
        }
        let components = &session.document().components;
        ui.separator();
        ui.strong(format!("{} • choose parameters", draft.command.label()));
        ui.weak("Pick actual occurrences; matches are suggestions, not automatic selections.");
        for i in 0..2 {
            ui.push_id(i, |ui| {
                ui.label(if i == 0 {
                    "Part A"
                } else if draft.command == Command::Measure {
                    "Part B (optional)"
                } else {
                    "Part B"
                });
                if ui
                    .add(
                        egui::TextEdit::singleline(&mut self.queries[i])
                            .hint_text("Type part name or UUID…")
                            .char_limit(128),
                    )
                    .changed()
                {
                    draft.parts[i] = None;
                }
                let exclude = draft.parts[1 - i];
                if let Some(id) = selected.filter(|id| Some(*id) != exclude)
                    && let Some(c) = components.iter().find(|c| c.id == id)
                    && ui
                        .small_button(format!("Use selected: {}", c.name))
                        .on_hover_text(id.to_string())
                        .clicked()
                {
                    draft.parts[i] = Some(id);
                    self.queries[i] = c.name.clone();
                }
                if let Some(c) =
                    draft.parts[i].and_then(|id| components.iter().find(|c| c.id == id))
                {
                    ui.strong(format!("Chosen: {} • {}", c.name, c.id));
                    if ui.small_button("Clear choice").clicked() {
                        draft.parts[i] = None;
                        self.queries[i].clear();
                    }
                } else {
                    for c in matches(components, &self.queries[i], exclude) {
                        if ui.small_button(format!("{} • {}", c.name, c.id)).clicked() {
                            draft.parts[i] = Some(c.id);
                            self.queries[i] = c.name.clone();
                        }
                    }
                }
            });
        }
        if draft.command == Command::Clearance {
            ui.weak("Clearance needs two distinct parts and a saved, unchanged project. Review the required gap in the workbench.");
        }
        let mut result = None;
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    draft.valid(session, context, saved_clean),
                    egui::Button::new("Open with these parts"),
                )
                .clicked()
            {
                result = Some(draft);
            }
            if ui.small_button("Cancel").clicked() {
                self.clear();
            }
        });
        if result.is_some() {
            self.clear();
        } else if self.draft.is_some() {
            self.draft = Some(draft);
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::ProjectDocument;

    #[test]
    fn actual_names_rank_exact_prefix_then_contains_without_guessing() {
        let a = Component::placeholder("Body");
        let b = Component::placeholder("Body");
        let c = Component::placeholder("Body panel");
        let d = Component::placeholder("Rear body");
        let parts = [d.clone(), c.clone(), b.clone(), a.clone()];
        let r = matches(&parts, " BODY ", None);
        assert_eq!(r.len(), 4);
        assert_eq!(r[0].name, "Body");
        assert_eq!(r[1].name, "Body");
        assert_ne!(r[0].id, r[1].id);
        assert_eq!(r[2].id, c.id);
        assert_eq!(r[3].id, d.id);
        assert_eq!(matches(&parts, &a.id.to_string(), None)[0].id, a.id);
        assert!(matches(&parts, "", None).is_empty());
        assert!(matches(&parts, "not in project", None).is_empty());
        assert!(
            !matches(&parts, "body", Some(a.id))
                .iter()
                .any(|c| c.id == a.id)
        );
        let many = (0..20)
            .map(|i| Component::placeholder(format!("Bolt {i}")))
            .collect::<Vec<_>>();
        assert_eq!(matches(&many, "bolt", None).len(), MAX_MATCHES);
    }

    #[test]
    fn draft_requires_explicit_ids_and_current_session_revision() {
        let mut doc = ProjectDocument::new("Pair");
        doc.components = vec![Component::placeholder("A"), Component::placeholder("B")];
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut pair = PairDraft::new(Command::Clearance, &session);
        let context = Context {
            locked: false,
            saved: true,
            components: true,
            sketches: false,
            physics: false,
        };
        assert!(!pair.valid(&session, context, true));
        pair.parts = [Some(doc.components[0].id), Some(doc.components[1].id)];
        assert!(pair.valid(&session, context, true));
        assert!(!pair.valid(&session, context, false));
        let other = DocumentSession::new_clean(doc.clone()).unwrap();
        assert!(!pair.valid(&other, context, true));
        let duplicate = PairDraft {
            parts: [pair.parts[0], pair.parts[0]],
            ..pair
        };
        assert!(!duplicate.valid(&session, context, true));
        let missing = PairDraft {
            parts: [pair.parts[0], Some(Uuid::new_v4())],
            ..pair
        };
        assert!(!missing.valid(&session, context, true));
        let mut transform = mecha_domain::Transform::identity();
        transform.position_m[0] = 0.1;
        session
            .execute(
                mecha_application::DocumentCommand::SetComponentTransform {
                    component_id: doc.components[0].id,
                    transform,
                },
                session.revision(),
            )
            .unwrap();
        assert!(!pair.valid(&session, context, true));
        let measure = PairDraft {
            command: Command::Measure,
            parts: [pair.parts[0], None],
            ..PairDraft::new(Command::Measure, &session)
        };
        assert!(measure.valid(&session, context, false));
    }
}
