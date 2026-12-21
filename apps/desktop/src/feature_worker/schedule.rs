//! Coalesce document edits into one evaluation per affected feature tree.

use super::feature_roots;
use mecha_application::DocumentSession;
use mecha_domain::{ExtrudeFeature, ExtrudeFeatureState};
use std::collections::{HashSet, VecDeque};
use std::time::{Duration, Instant};
use uuid::Uuid;

const EDIT_DEBOUNCE: Duration = Duration::from_millis(150);

#[derive(Default)]
pub struct AutoRecompute {
    observed: Option<(Uuid, u64)>,
    deadline: Option<Instant>,
    queued: VecDeque<Uuid>,
}

impl AutoRecompute {
    fn position(session: &DocumentSession) -> (Uuid, u64) {
        (session.session_id(), session.revision())
    }

    pub fn clear_at(&mut self, session: &DocumentSession) {
        self.record_publication(session);
        self.deadline = None;
        self.queued.clear();
    }

    pub fn record_publication(&mut self, session: &DocumentSession) {
        self.observed = Some(Self::position(session));
    }

    pub fn observe(&mut self, session: &DocumentSession, now: Instant) {
        let (id, revision) = Self::position(session);
        match self.observed {
            Some((previous_id, previous_revision)) if id == previous_id => {
                if revision != previous_revision {
                    self.record_publication(session);
                    self.deadline = Some(now + EDIT_DEBOUNCE);
                    self.queued.clear();
                }
            }
            // Loading a document is not an edit, even if it contains stale results.
            _ => self.clear_at(session),
        }
    }

    pub fn repaint_after(&self, now: Instant) -> Option<Duration> {
        self.deadline
            .map(|deadline| deadline.saturating_duration_since(now))
            .or_else(|| (!self.queued.is_empty()).then_some(Duration::ZERO))
    }

    pub fn next(
        &mut self,
        session: &DocumentSession,
        now: Instant,
    ) -> Result<Option<Uuid>, String> {
        if let Some(deadline) = self.deadline {
            if now < deadline {
                return Ok(None);
            }
            self.deadline = None;
            self.queued = dirty_roots(&session.document().extrude_features)?;
        }
        Ok(self.queued.pop_front())
    }
}

fn dirty_roots(features: &[ExtrudeFeature]) -> Result<VecDeque<Uuid>, String> {
    if !features.iter().any(|item| {
        matches!(
            item.state,
            ExtrudeFeatureState::NeedsRecompute | ExtrudeFeatureState::Stale
        )
    }) {
        return Ok(VecDeque::new());
    }

    let (order, roots) = feature_roots(features)?;
    let blocked: HashSet<_> = features
        .iter()
        .filter(|item| {
            item.state == ExtrudeFeatureState::Failed
                || (!cfg!(feature = "truck-boolean") && roots[&item.id] != item.id)
        })
        .map(|item| roots[&item.id])
        .collect();
    let dirty: HashSet<_> = features
        .iter()
        .filter(|item| {
            matches!(
                item.state,
                ExtrudeFeatureState::NeedsRecompute | ExtrudeFeatureState::Stale
            )
        })
        .map(|item| roots[&item.id])
        .collect();
    Ok(order
        .into_iter()
        .filter(|id| roots[id] == *id && dirty.contains(id) && !blocked.contains(id))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::{DocumentCommand, create_extrude_feature};
    use mecha_domain::{ProjectDocument, Sketch, SketchEntity, SketchGeometry};

    fn sketch() -> Sketch {
        let mut sketch = Sketch::new("Square", None);
        let points = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.1], [0.0, 0.1], [0.0, 0.0]];
        sketch.entities.extend(points.windows(2).map(|p| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: p[0],
                end_m: p[1],
            })
        }));
        sketch
    }

    #[test]
    fn auto_recompute_debounces_and_does_not_repeat_without_an_edit() {
        let sketch = sketch();
        let feature = create_extrude_feature(&sketch, "Solid", 0.1, Default::default()).unwrap();
        let id = feature.id;
        let mut project = ProjectDocument::new("Scheduler test");
        project.sketches.push(sketch);
        let mut session = DocumentSession::new_clean(project).unwrap();
        let mut schedule = AutoRecompute::default();
        let now = Instant::now();
        schedule.observe(&session, now);
        session
            .execute(
                DocumentCommand::AddExtrudeFeature {
                    feature: Box::new(feature.clone()),
                    index: None,
                },
                session.revision(),
            )
            .unwrap();
        schedule.observe(&session, now);

        let later = now + Duration::from_millis(100);
        let mut feature = feature;
        feature.distance_m *= 2.0;
        session
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(feature),
                },
                session.revision(),
            )
            .unwrap();
        schedule.observe(&session, later);
        assert_eq!(schedule.next(&session, now + EDIT_DEBOUNCE).unwrap(), None);
        assert_eq!(
            schedule.next(&session, later + EDIT_DEBOUNCE).unwrap(),
            Some(id)
        );
        assert_eq!(
            schedule.next(&session, later + EDIT_DEBOUNCE).unwrap(),
            None
        );

        session.undo(session.revision()).unwrap();
        schedule.clear_at(&session);
        assert_eq!(
            schedule.next(&session, later + EDIT_DEBOUNCE).unwrap(),
            None
        );

        let reopened = DocumentSession::new_clean(session.document().clone()).unwrap();
        schedule.observe(&reopened, now);
        assert_eq!(schedule.next(&reopened, now + EDIT_DEBOUNCE).unwrap(), None);
    }

    #[test]
    fn only_dirty_supported_trees_are_queued() {
        use mecha_domain::ExtrudeOperation;

        let profile = sketch();
        let mut clean = create_extrude_feature(&profile, "Clean", 0.1, Default::default()).unwrap();
        clean.state = ExtrudeFeatureState::UpToDate;
        let mut cut = create_extrude_feature(&profile, "Cut", 0.1, Default::default()).unwrap();
        cut.operation = ExtrudeOperation::Pocket {
            target_feature_id: clean.id,
        };
        let independent =
            create_extrude_feature(&profile, "Separate", 0.1, Default::default()).unwrap();
        let queued = dirty_roots(&[clean.clone(), cut.clone(), independent.clone()]).unwrap();
        if cfg!(feature = "truck-boolean") {
            assert_eq!(queued.len(), 2);
            assert!(queued.contains(&clean.id));
        } else {
            assert_eq!(queued.len(), 1);
        }
        assert!(queued.contains(&independent.id));

        cut.state = ExtrudeFeatureState::Failed;
        clean.state = ExtrudeFeatureState::Stale;
        let queued = dirty_roots(&[clean, cut, independent.clone()]).unwrap();
        assert_eq!(queued, VecDeque::from([independent.id]));
    }
}
