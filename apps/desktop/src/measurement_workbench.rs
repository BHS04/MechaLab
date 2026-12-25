use crate::viewport::ViewportMesh;
use eframe::egui;
use mecha_application::{
    DocumentSession,
    clearance::WorldAabb,
    live_measurement::{LiveMeasurement, MeasuredOccurrence, measure_live},
};
use std::collections::HashMap;
use uuid::Uuid;

#[derive(Default)]
pub struct MeasurementWorkbench {
    pub open: bool,
    session_id: Option<Uuid>,
    selections: [Option<Uuid>; 2],
    result: Option<(u64, [Option<Uuid>; 2], Result<LiveMeasurement, String>)>,
    review_token: Option<Uuid>,
}

impl MeasurementWorkbench {
    pub(crate) fn fit_token(&self) -> Option<Uuid> {
        self.review_token
    }
    pub(crate) fn fit_result(
        &self,
        session: &DocumentSession,
        token: Uuid,
    ) -> Option<&Result<LiveMeasurement, String>> {
        let (revision, selections, result) = self.result.as_ref()?;
        (self.review_token == Some(token)
            && self.session_id == Some(session.session_id())
            && *revision == session.revision()
            && *selections == self.selections)
            .then_some(result)
    }

    pub(crate) fn review_evidence(
        &self,
        session: &DocumentSession,
    ) -> Option<crate::coworker_review::Evidence> {
        let (revision, selections, Ok(report)) = self.result.as_ref()? else {
            return None;
        };
        if self.session_id != Some(session.session_id())
            || *revision != session.revision()
            || *selections != self.selections
        {
            return None;
        }
        let complete = report.a.world_envelope.is_ok()
            && report.b.as_ref().is_none_or(|b| b.world_envelope.is_ok());
        Some(crate::coworker_review::Evidence {
            token: self.review_token?,
            summary: format!(
                "Measurement report: {}{} — {}",
                report.a.name,
                report
                    .b
                    .as_ref()
                    .map(|b| format!(" / {}", b.name))
                    .unwrap_or_default(),
                if complete {
                    "conservative envelopes available"
                } else {
                    "incomplete mesh envelopes; review limitations"
                }
            ),
        })
    }

    pub(crate) fn prefill(&mut self, session: &DocumentSession, parts: [Option<Uuid>; 2]) {
        self.synchronize(session);
        self.selections = parts;
        self.result = None;
        self.open = true;
    }

    #[cfg(test)]
    pub(crate) fn completed_report(&self) -> Option<&LiveMeasurement> {
        self.result.as_ref().and_then(|(_, _, r)| r.as_ref().ok())
    }

    #[cfg(test)]
    pub(crate) fn draft_parts(&self) -> [Option<Uuid>; 2] {
        self.selections
    }

    fn synchronize(&mut self, session: &DocumentSession) {
        if self.session_id != Some(session.session_id()) {
            self.session_id = Some(session.session_id());
            self.selections = [None; 2];
            self.result = None;
        }
        for slot in &mut self.selections {
            if slot.is_some_and(|id| !session.document().components.iter().any(|c| c.id == id)) {
                *slot = None;
            }
        }
        if self
            .result
            .as_ref()
            .is_some_and(|(revision, selections, _)| {
                *revision != session.revision() || *selections != self.selections
            })
        {
            self.result = None;
        }
    }

    pub(crate) fn measure(
        &mut self,
        session: &DocumentSession,
        meshes: &HashMap<Uuid, ViewportMesh>,
    ) {
        self.synchronize(session);
        if let Some(a) = self.selections[0] {
            self.review_token = Some(Uuid::new_v4());
            self.result = Some((
                session.revision(),
                self.selections,
                measure_live(session, a, self.selections[1], |id| {
                    meshes.get(&id).map(ViewportMesh::measurement_bounds)
                }),
            ));
        }
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &DocumentSession,
        selected: Option<Uuid>,
        meshes: &HashMap<Uuid, ViewportMesh>,
    ) {
        self.synchronize(session);
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("Measure CAD").open(&mut open).default_width(420.0).show(ctx, |ui| {
            ui.weak("Select a component in the project or viewport, then assign it to A or B. Measures current authored placement, including unsaved edits.");
            for (i, label) in ["A", "B (optional)"].into_iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(label);
                    if ui.add_enabled(selected.is_some(), egui::Button::new("Use selected")).clicked() {
                        self.selections[i] = selected;
                        self.result = None;
                    }
                    if ui.small_button("Clear").clicked() {
                        self.selections[i] = None;
                        self.result = None;
                    }
                });
                if let Some(id) = self.selections[i] {
                    if let Some(c) = session.document().components.iter().find(|c| c.id == id) {
                        ui.strong(&c.name).on_hover_text(id.to_string());
                    }
                } else { ui.weak("Not assigned"); }
            }
            if ui.add_enabled(self.selections[0].is_some() && self.selections[0] != self.selections[1], egui::Button::new("Measure / refresh")).clicked() {
                self.measure(session, meshes);
            }
            ui.separator();
            match &self.result {
                Some((_,_,Ok(report))) => {
                    draw_occurrence(ui, "A", &report.a);
                    if let Some(b) = &report.b {
                        ui.separator();
                        draw_occurrence(ui, "B", b);
                    }
                    if let Some(distance) = &report.origin_distance {
                        ui.separator();
                        ui.strong(format!("Origin distance: {:.3} mm", distance.distance_m * 1000.0));
                        vector(ui, "B − A", distance.delta_m);
                        ui.weak("Origin distance is not surface clearance.");
                    }
                }
                Some((_, _, Err(error))) => { ui.label(error); }
                None => { ui.weak("Measure to review the current revision."); }
            }
            ui.weak("Envelopes are conservative full-source mesh boxes, not exact CAD dimensions or clearance certification.");
        });
        self.open = open;
    }
}

fn vector(ui: &mut egui::Ui, label: &str, value: [f64; 3]) {
    ui.label(label);
    ui.monospace(format!(
        "X {:.3}  Y {:.3}  Z {:.3} mm",
        value[0] * 1000.0,
        value[1] * 1000.0,
        value[2] * 1000.0
    ));
}
fn dimensions(bounds: WorldAabb) -> [f64; 3] {
    std::array::from_fn(|i| bounds.max_m()[i] - bounds.min_m()[i])
}
fn draw_occurrence(ui: &mut egui::Ui, label: &str, report: &MeasuredOccurrence) {
    ui.strong(format!("{label}: {}", report.name));
    vector(ui, "World origin", report.origin_m);
    if let Some(local) = &report.local_bounds {
        match local {
            Ok(bounds) => vector(ui, "Definition bounds (unscaled)", dimensions(*bounds)),
            Err(error) => {
                ui.weak(error);
            }
        }
    }
    match &report.world_envelope {
        Ok((bounds, count)) => {
            vector(
                ui,
                &format!("World envelope ({count} mesh occurrence(s))"),
                dimensions(*bounds),
            );
            vector(ui, "World minimum", bounds.min_m());
            vector(ui, "World maximum", bounds.max_m());
        }
        Err(error) => {
            ui.weak(format!("Complete world envelope unavailable: {error}"));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::DocumentCommand;
    use mecha_domain::{Component, ProjectDocument, Transform};

    #[test]
    fn coworker_evidence_tracks_real_measurement_and_does_not_hide_partial_bounds() {
        let mut doc = ProjectDocument::new("Review");
        let a = Component::placeholder("A");
        let id = a.id;
        doc.components.push(a);
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut workbench = MeasurementWorkbench::default();
        workbench.prefill(&session, [Some(id), None]);
        assert!(workbench.review_evidence(&session).is_none());
        workbench.measure(&session, &HashMap::new());
        let first = workbench.review_evidence(&session).unwrap();
        assert!(first.summary.contains("incomplete mesh envelopes"));
        workbench.measure(&session, &HashMap::new());
        assert_ne!(
            first.token,
            workbench.review_evidence(&session).unwrap().token
        );
        let other = DocumentSession::new_clean(doc).unwrap();
        assert!(workbench.review_evidence(&other).is_none());
        workbench.prefill(&session, [Some(id), None]);
        assert!(workbench.review_evidence(&session).is_none());
    }

    #[test]
    fn revision_and_session_changes_clear_review() {
        let mut doc = ProjectDocument::new("Measurement");
        let a = Component::placeholder("A");
        let id = a.id;
        doc.components.push(a);
        let mut session = DocumentSession::new_clean(doc).unwrap();
        let mut workbench = MeasurementWorkbench::default();
        workbench.synchronize(&session);
        workbench.selections[0] = Some(id);
        workbench.measure(&session, &HashMap::new());
        assert!(workbench.result.is_some());
        let mut transform = Transform::identity();
        transform.position_m = [1.0, 0.0, 0.0];
        session
            .execute(
                DocumentCommand::SetComponentTransform {
                    component_id: id,
                    transform,
                },
                session.revision(),
            )
            .unwrap();
        workbench.synchronize(&session);
        assert!(workbench.result.is_none());
        workbench.measure(&session, &HashMap::new());
        let (_, _, Ok(report)) = workbench.result.as_ref().unwrap() else {
            panic!("missing review")
        };
        assert_eq!(report.a.origin_m, [1.0, 0.0, 0.0]);
        let other = DocumentSession::new_clean(session.document().clone()).unwrap();
        workbench.synchronize(&other);
        assert_eq!(workbench.selections, [None; 2]);
        assert!(workbench.result.is_none());
    }

    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn verified_saved_mesh_envelopes_and_digest_mismatch() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let doc = mecha_project::load_project(&path).unwrap();
        let mut meshes = HashMap::new();
        for asset in &doc.geometry_assets {
            let (metadata, object) =
                mecha_project::load_project_geometry_mesh(&path, asset.id).unwrap();
            meshes.insert(
                asset.id,
                ViewportMesh::decode_with_budget(&metadata, &object.bytes, 1).unwrap(),
            );
        }
        let mut ids = doc
            .components
            .iter()
            .filter(|c| c.geometry_asset_id.is_some())
            .map(|c| c.id);
        let (a, b) = (ids.next().unwrap(), ids.next().unwrap());
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let report = measure_live(&session, a, Some(b), |id| {
            meshes.get(&id).map(ViewportMesh::measurement_bounds)
        })
        .unwrap();
        assert!(report.a.world_envelope.is_ok());
        assert!(report.b.as_ref().unwrap().world_envelope.is_ok());
        assert!(report.origin_distance.as_ref().unwrap().distance_m > 0.0);
        let id = doc
            .components
            .iter()
            .find(|c| c.id == a)
            .unwrap()
            .geometry_asset_id
            .unwrap();
        // Repeated instances of one source mesh under a rotated, scaled parent.
        // The source assembly remains untouched; use a small independent document.
        let asset = doc
            .geometry_assets
            .iter()
            .find(|asset| asset.id == id)
            .unwrap()
            .clone();
        let mut miniature = ProjectDocument::new("Measured instances");
        miniature.geometry_assets.push(asset);
        let mut group = Component::assembly("Group", Transform::identity());
        group.transform.position_m = [0.1, 0.2, 0.3];
        group.transform.scale = [2.0, 3.0, 1.0];
        let s = std::f64::consts::FRAC_1_SQRT_2;
        group.transform.rotation_xyzw = [0.0, 0.0, s, s];
        let mut first = Component::imported_part("First", id, Transform::identity());
        first.parent_component_id = Some(group.id);
        let mut second = Component::imported_part("Second", id, Transform::identity());
        second.parent_component_id = Some(group.id);
        second.transform.position_m = [0.1, 0.0, 0.0];
        let group_id = group.id;
        miniature.components = vec![group, first, second];
        let miniature_session = DocumentSession::new_clean(miniature.clone()).unwrap();
        let group_report = measure_live(&miniature_session, group_id, None, |id| {
            meshes.get(&id).map(ViewportMesh::measurement_bounds)
        })
        .unwrap();
        let (envelope, count) = group_report.a.world_envelope.unwrap();
        assert_eq!(count, 2);
        let bounds = meshes[&id].measurement_bounds();
        let source_size: [f64; 3] = std::array::from_fn(|i| bounds.max_m[i] - bounds.min_m[i]);
        let expected = [
            3.0 * source_size[1],
            2.0 * (source_size[0] + 0.1),
            source_size[2],
        ];
        assert!(
            dimensions(envelope)
                .into_iter()
                .zip(expected)
                .all(|(a, b)| (a - b).abs() < 1e-12)
        );
        let missing = measure_live(&miniature_session, group_id, None, |_| None).unwrap();
        assert!(missing.a.world_envelope.is_err());
        assert_eq!(miniature_session.document(), &miniature);
        meshes.get_mut(&id).unwrap().source_sha256 = "not-current".into();
        let invalid = measure_live(&session, a, Some(b), |id| {
            meshes.get(&id).map(ViewportMesh::measurement_bounds)
        })
        .unwrap();
        assert!(invalid.a.world_envelope.is_err());
        assert!(invalid.a.local_bounds.unwrap().is_err());
        assert!(invalid.origin_distance.is_some());
        assert_eq!(session.document(), &doc);
        assert!(!session.is_dirty());
    }
}
