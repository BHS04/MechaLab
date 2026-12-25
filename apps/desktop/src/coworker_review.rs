//! Result-backed review acknowledgements, not engineering certification.
use crate::coworker_completion::Command;
use mecha_application::DocumentSession;
use uuid::Uuid;

#[derive(Clone, Debug)]
pub(crate) struct Evidence {
    pub token: Uuid,
    pub summary: String,
}

#[derive(Default)]
pub(crate) struct Snapshot {
    pub measure: Option<Evidence>,
    pub clearance: Option<Evidence>,
    pub validation: Option<Evidence>,
}
impl Snapshot {
    pub fn evidence(&self, command: Command) -> Option<&Evidence> {
        match command {
            Command::Measure => self.measure.as_ref(),
            Command::Clearance => self.clearance.as_ref(),
            Command::Validation => self.validation.as_ref(),
            _ => None,
        }
    }

    pub fn requires_report(command: Command) -> bool {
        matches!(
            command,
            Command::Measure | Command::Clearance | Command::Validation
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mark {
    Manual,
    Report(Uuid),
}

#[derive(Default)]
pub(crate) struct Progress {
    stamp: Option<(Uuid, u64)>,
    commands: Option<[Command; 3]>,
    marks: [Option<Mark>; 3],
}
impl Progress {
    pub fn synchronize(
        &mut self,
        session: &DocumentSession,
        commands: [Command; 3],
        snapshot: &Snapshot,
    ) -> bool {
        let stamp = (session.session_id(), session.revision());
        let changed = self.stamp.is_some_and(|old| old != stamp);
        if self.stamp != Some(stamp) || self.commands != Some(commands) {
            self.stamp = Some(stamp);
            self.commands = Some(commands);
            self.marks = [None; 3];
        }
        for (i, command) in commands.into_iter().enumerate() {
            if let Some(Mark::Report(token)) = self.marks[i]
                && snapshot.evidence(command).map(|v| v.token) != Some(token)
            {
                self.marks[i] = None;
            }
        }
        changed
    }

    pub fn reset(&mut self) {
        self.marks = [None; 3];
        self.stamp = None;
        self.commands = None;
    }

    pub fn mark(
        &mut self,
        index: usize,
        command: Command,
        snapshot: &Snapshot,
        available: bool,
    ) -> bool {
        if !available
            || index >= self.marks.len()
            || self.stamp.is_none()
            || self
                .commands
                .and_then(|commands| commands.get(index).copied())
                != Some(command)
        {
            return false;
        }
        let mark = if Snapshot::requires_report(command) {
            let Some(report) = snapshot.evidence(command) else {
                return false;
            };
            Mark::Report(report.token)
        } else {
            Mark::Manual
        };
        self.marks[index] = Some(mark);
        true
    }

    pub fn clear(&mut self, index: usize) {
        if let Some(mark) = self.marks.get_mut(index) {
            *mark = None;
        }
    }

    pub fn reviewed(&self, index: usize) -> bool {
        self.marks.get(index).is_some_and(Option::is_some)
    }

    pub fn count(&self) -> usize {
        self.marks.iter().flatten().count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::DocumentCommand;
    use mecha_domain::{Component, ProjectDocument, Transform};

    #[test]
    fn review_needs_current_report_explicit_confirmation_and_invalidates_on_change() {
        use Command as C;
        let commands = [C::Measure, C::Clearance, C::Validation];
        let mut doc = ProjectDocument::new("Review");
        let part = Component::placeholder("Part");
        let id = part.id;
        doc.components.push(part);
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut progress = Progress::default();
        let mut snapshot = Snapshot::default();
        progress.synchronize(&session, commands, &snapshot);
        assert!(!progress.mark(0, C::Measure, &snapshot, true));
        assert!(!progress.mark(0, C::Sketch, &snapshot, true));
        snapshot.measure = Some(Evidence {
            token: Uuid::new_v4(),
            summary: "Partial report".into(),
        });
        assert_eq!(progress.count(), 0);
        assert!(!progress.mark(0, C::Measure, &snapshot, false));
        assert!(progress.mark(0, C::Measure, &snapshot, true));
        assert!(progress.reviewed(0));
        snapshot.measure.as_mut().unwrap().token = Uuid::new_v4();
        progress.synchronize(&session, commands, &snapshot);
        assert_eq!(progress.count(), 0);
        assert!(progress.mark(0, C::Measure, &snapshot, true));
        snapshot.measure = None;
        progress.synchronize(&session, commands, &snapshot);
        assert_eq!(progress.count(), 0);
        snapshot.validation = Some(Evidence {
            token: Uuid::new_v4(),
            summary: "Findings not evaluated".into(),
        });
        assert!(progress.mark(2, C::Validation, &snapshot, true));
        let mut transform = Transform::identity();
        transform.position_m[0] = 0.1;
        session
            .execute(
                DocumentCommand::SetComponentTransform {
                    component_id: id,
                    transform,
                },
                session.revision(),
            )
            .unwrap();
        assert!(progress.synchronize(&session, commands, &snapshot));
        assert_eq!(progress.count(), 0);
        let other = DocumentSession::new_clean(doc).unwrap();
        assert!(progress.synchronize(&other, commands, &snapshot));
        assert_eq!(progress.count(), 0);
    }

    #[test]
    fn manual_review_explicit_and_resettable() {
        use Command as C;
        let session = DocumentSession::new_clean(ProjectDocument::new("Manual")).unwrap();
        let commands = [C::Sketch, C::Extrude, C::Measure];
        let snapshot = Snapshot::default();
        let mut progress = Progress::default();
        assert!(!progress.mark(0, C::Sketch, &snapshot, true));
        progress.synchronize(&session, commands, &snapshot);
        assert!(progress.mark(0, C::Sketch, &snapshot, true));
        assert!(!progress.mark(1, C::Extrude, &snapshot, false));
        assert_eq!(progress.count(), 1);
        progress.clear(0);
        assert_eq!(progress.count(), 0);
        assert!(progress.mark(0, C::Sketch, &snapshot, true));
        progress.reset();
        assert_eq!(progress.count(), 0);
    }
}
