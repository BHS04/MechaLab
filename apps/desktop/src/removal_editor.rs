use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_removal::{RemovalDraft, apply_removal, review_removal},
};
use uuid::Uuid;

#[derive(Default)]
pub struct RemovalEditor {
    open: bool,
    draft: Option<RemovalDraft>,
    error: Option<String>,
}

pub struct RemovalOutcome {
    pub removed_id: Uuid,
    pub parent_id: Option<Uuid>,
}

impl RemovalEditor {
    pub fn open(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.error = None;
        self.draft = match review_removal(session, id) {
            Ok(draft) => Some(draft),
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
    ) -> Option<RemovalOutcome> {
        if !self.open {
            return None;
        }
        let mut open = self.open;
        let mut cancel = false;
        let mut outcome = None;
        egui::Window::new("Remove component occurrence").open(&mut open).default_width(360.0).vscroll(true).show(ctx,|ui|{
            if let Some(draft)=&self.draft {
                ui.strong(&draft.name);
                ui.label(format!("{:?} · Parent: {}",draft.kind,draft.parent_name.as_deref().unwrap_or("Project root")));
                ui.monospace(draft.component_id.to_string());
                if let Some(asset)=&draft.asset_name {
                    ui.label(format!("Geometry: {asset}"));
                    ui.label(format!("{} other occurrence(s) use this asset.",draft.other_asset_occurrences));
                }
                ui.weak("Only this occurrence will be removed. Geometry assets and sidecar files are kept. Last imported instances are protected. Undo restores the occurrence.");
                for blocker in &draft.blockers {ui.colored_label(egui::Color32::YELLOW,blocker);}
                if !draft.is_current(session) {ui.colored_label(egui::Color32::YELLOW,"Document changed. Close and reopen this review.");}
                ui.horizontal(|ui|{
                    if ui.add_enabled(draft.can_remove() && draft.is_current(session) && !locked,egui::Button::new("Remove occurrence")).clicked() {
                        match apply_removal(session,draft){
                            Ok(())=>outcome=Some(RemovalOutcome{removed_id:draft.component_id,parent_id:draft.parent_id}),
                            Err(error)=>self.error=Some(error),
                        }
                    }
                    if ui.button("Cancel").clicked(){cancel=true;}
                });
            }
            if let Some(error)=&self.error{ui.colored_label(egui::Color32::YELLOW,error);}
        });
        self.open = open && !cancel && outcome.is_none();
        outcome
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::component_duplicate::{begin_duplicate, duplicate_part};

    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn safe_removal_from_saved_assembly_keeps_geometry_and_mechanical_records() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let doc = mecha_project::load_project(&path).unwrap();
        let source = doc
            .components
            .iter()
            .find(|c| {
                c.geometry_asset_id.is_some() && doc.bodies.iter().any(|b| b.component_id == c.id)
            })
            .unwrap();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut editor = RemovalEditor::default();
        editor.open(&session, source.id);
        assert!(!editor.draft.as_ref().unwrap().can_remove());
        let draft = begin_duplicate(&session, source.id).unwrap();
        let copy =
            duplicate_part(&mut session, &draft, &draft.suggested_name, [60., 0., 0.]).unwrap();
        editor.open(&session, copy);
        assert!(editor.draft.as_ref().unwrap().can_remove());
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(editor.draw(ui.ctx(), &mut session, false).is_none());
        });
        output.textures_delta.clear();
        assert!(session.document().components.iter().any(|c| c.id == copy));
        apply_removal(&mut session, editor.draft.as_ref().unwrap()).unwrap();
        assert_eq!(session.document(), &doc);
        let dir = std::env::temp_dir().join(format!("mecha-remove-{}", Uuid::new_v4()));
        let target = dir.join("copy.json");
        mecha_project::save_project_with_assets_from(&target, session.document(), &[], Some(&path))
            .unwrap();
        assert_eq!(mecha_project::load_project(&target).unwrap(), doc);
        for asset in &doc.geometry_assets {
            let (_, a) = mecha_project::load_project_geometry_mesh(&path, asset.id).unwrap();
            let (_, b) = mecha_project::load_project_geometry_mesh(&target, asset.id).unwrap();
            assert_eq!(a.sha256, b.sha256);
        }
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
