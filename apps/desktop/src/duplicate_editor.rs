use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_duplicate::{
        DuplicateDraft, MAX_PATTERN_COPIES, begin_duplicate, duplicate_linear_pattern,
    },
};
use uuid::Uuid;

#[derive(Default)]
pub struct DuplicateEditor {
    open: bool,
    draft: Option<DuplicateDraft>,
    name: String,
    offset_mm: [f64; 3],
    count: usize,
    error: Option<String>,
}

impl DuplicateEditor {
    pub fn open(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.error = None;
        self.offset_mm = [50.0, 0.0, 0.0];
        self.count = 1;
        self.draft = match begin_duplicate(session, id) {
            Ok(draft) => {
                self.name = draft.suggested_name.clone();
                Some(draft)
            }
            Err(error) => {
                self.error = Some(error);
                None
            }
        };
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &mut DocumentSession,
        locked: bool,
    ) -> Option<Uuid> {
        if !self.open {
            return None;
        }
        let mut open = self.open;
        let mut added = None;
        egui::Window::new("Duplicate / linear pattern").open(&mut open).default_width(340.0).show(ctx, |ui| {
            if let Some(draft) = &self.draft {
                ui.strong(&draft.source_name);
                ui.label(format!("Parent: {}", draft.parent_name.as_deref().unwrap_or("Project root")));
                ui.weak("New occurrences share the original geometry, rotation, scale and appearance. Bodies, joints, frames and import mappings are not copied.");
                ui.weak("Step is along parent axes, not global axes. Clearance is not guaranteed. Copies are independent, not a linked parametric feature.");
                let current = draft.is_current(session);
                if !current { ui.colored_label(egui::Color32::YELLOW, "Document changed. Reopen to duplicate."); }
                ui.add_enabled_ui(current && !locked, |ui| {
                    ui.horizontal(|ui| {
                        ui.label("New copies (excludes original)");
                        ui.add(egui::DragValue::new(&mut self.count).range(1..=MAX_PATTERN_COPIES));
                    });
                    ui.label(if self.count == 1 { "New part name" } else { "Name prefix (numbered automatically)" });
                    ui.text_edit_singleline(&mut self.name);
                    ui.label("Step per copy");
                    for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(axis);
                            ui.add(egui::DragValue::new(&mut self.offset_mm[i]).speed(0.5).max_decimals(6).suffix(" mm"));
                        });
                    }
                    if self.count > 1 {
                        let last = self.offset_mm.map(|v| v * self.count as f64);
                        ui.label(format!("Last copy offset: {:.3}, {:.3}, {:.3} mm", last[0], last[1], last[2]));
                    }
                    if ui.button(if self.count == 1 { "Create occurrence" } else { "Create linear pattern" }).clicked() {
                        match duplicate_linear_pattern(session, draft, &self.name, self.offset_mm, self.count) {
                            Ok(ids) => added = ids.last().copied(),
                            Err(error) => self.error = Some(error),
                        }
                    }
                });
            }
            if let Some(error) = &self.error { ui.colored_label(egui::Color32::YELLOW, error); }
        });
        self.open = open && added.is_none();
        added
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn pattern_saved_import_and_reopen_shared_asset() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let doc = mecha_project::load_project(&path).unwrap();
        let source = doc
            .components
            .iter()
            .find(|c| {
                c.geometry_asset_id
                    .is_some_and(|id| doc.geometry_assets.iter().any(|a| a.id == id))
            })
            .unwrap();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut editor = DuplicateEditor::default();
        editor.open(&session, source.id);
        assert!(editor.draft.is_some());
        editor.count = 6;
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(editor.draw(ui.ctx(), &mut session, false).is_none());
        });
        output.textures_delta.clear();
        assert_eq!(session.document(), &doc);
        let draft = begin_duplicate(&session, source.id).unwrap();
        let ids = duplicate_linear_pattern(
            &mut session,
            &draft,
            &draft.suggested_name,
            [50.0, -15.0, 0.0],
            6,
        )
        .unwrap();
        let mut expected = doc.clone();
        for new_id in ids {
            let copy = session
                .document()
                .components
                .iter()
                .find(|c| c.id == new_id)
                .unwrap();
            expected.components.push(copy.clone());
        }
        assert_eq!(session.document(), &expected);
        let dir = std::env::temp_dir().join(format!("mecha-duplicate-{}", Uuid::new_v4()));
        let target = dir.join("copy.json");
        mecha_project::save_project_with_assets_from(&target, session.document(), &[], Some(&path))
            .unwrap();
        let loaded = mecha_project::load_project(&target).unwrap();
        assert_eq!(loaded, expected);
        let (_, original) =
            mecha_project::load_project_geometry_mesh(&path, draft.asset_id).unwrap();
        let (_, saved) =
            mecha_project::load_project_geometry_mesh(&target, draft.asset_id).unwrap();
        assert_eq!(original.sha256, saved.sha256);
        assert_eq!(original.bytes, saved.bytes);
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
