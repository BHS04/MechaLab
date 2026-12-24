use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_grouping::{GroupDraft, MAX_GROUP_MEMBERS, apply_group, begin_group},
};
use std::collections::HashSet;
use uuid::Uuid;

#[derive(Default)]
pub struct GroupingEditor {
    open: bool,
    draft: Option<GroupDraft>,
    name: String,
    selected: HashSet<Uuid>,
    error: Option<String>,
}
impl GroupingEditor {
    pub fn open(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.error = None;
        self.name = "Subassembly".into();
        self.selected.clear();
        self.draft = match begin_group(session, id) {
            Ok(d) => {
                if d.choices.iter().any(|c| c.id == id && c.blocker.is_none()) {
                    self.selected.insert(id);
                }
                Some(d)
            }
            Err(e) => {
                self.error = Some(e);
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
        let mut created = None;
        egui::Window::new("Group loose siblings").open(&mut open).default_width(420.).vscroll(true).show(ctx,|ui|{
            if let Some(draft)=&self.draft {
                ui.label(format!("Parent: {}",draft.parent_name.as_deref().unwrap_or("Project root")));
                ui.weak("Select loose sibling leaves. The new subassembly uses an identity frame, so the parts retain their exact positions, rotations and scales. Body-linked, managed and generated occurrences are protected.");
                let current=draft.is_current(session);
                if !current {ui.colored_label(egui::Color32::YELLOW,"Document changed. Reopen grouping review.");}
                ui.add_enabled_ui(current&&!locked,|ui|{
                    ui.label("Subassembly name");
                    ui.text_edit_singleline(&mut self.name);
                    ui.label(format!("{} selected (2–{MAX_GROUP_MEMBERS})",self.selected.len()));
                    egui::ScrollArea::vertical().max_height(230.).id_salt("group_members").show(ui,|ui|{
                        for choice in &draft.choices {
                            ui.push_id(choice.id,|ui|{
                                let mut checked=self.selected.contains(&choice.id);
                                let enabled=choice.blocker.is_none() && (checked || self.selected.len()<MAX_GROUP_MEMBERS);
                                let response=ui.add_enabled(enabled,egui::Checkbox::new(&mut checked,&choice.name));
                                if let Some(reason)=&choice.blocker {response.on_hover_text(reason);}
                                if checked && enabled {self.selected.insert(choice.id);}else{self.selected.remove(&choice.id);}
                            });
                        }
                    });
                    if ui.add_enabled((2..=MAX_GROUP_MEMBERS).contains(&self.selected.len()),egui::Button::new("Create subassembly")).clicked(){
                        let ids:Vec<_>=self.selected.iter().copied().collect();
                        match apply_group(session,draft,&self.name,&ids) {
                            Ok(id)=>created=Some(id),
                            Err(error)=>self.error=Some(error),
                        }
                    }
                });
            }
            if let Some(error)=&self.error{ui.colored_label(egui::Color32::YELLOW,error);}
        });
        self.open = open && created.is_none();
        created
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::component_duplicate::{begin_duplicate, duplicate_linear_pattern};
    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn group_saved_mesh_copies_and_reopen() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let doc = mecha_project::load_project(&path).unwrap();
        let source = doc
            .components
            .iter()
            .find(|c| c.geometry_asset_id.is_some())
            .unwrap();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let draft = begin_duplicate(&session, source.id).unwrap();
        let copies =
            duplicate_linear_pattern(&mut session, &draft, "Group copy", [60., 0., 0.], 3).unwrap();
        let mut editor = GroupingEditor::default();
        editor.open(&session, copies[0]);
        editor.selected.extend(copies.iter().copied());
        let before = session.document().clone();
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(editor.draw(ui.ctx(), &mut session, false).is_none());
        });
        output.textures_delta.clear();
        assert_eq!(session.document(), &before);
        let group = apply_group(
            &mut session,
            editor.draft.as_ref().unwrap(),
            "Mounts",
            &copies,
        )
        .unwrap();
        let grouped = session.document().clone();
        for id in copies {
            let original = before.components.iter().find(|c| c.id == id).unwrap();
            let new = grouped.components.iter().find(|c| c.id == id).unwrap();
            assert_eq!(original.transform, new.transform);
            assert_eq!(original.geometry_asset_id, new.geometry_asset_id);
            assert_eq!(new.parent_component_id, Some(group));
        }
        assert_eq!(grouped.bodies, doc.bodies);
        assert_eq!(grouped.joints, doc.joints);
        assert_eq!(grouped.geometry_assets, doc.geometry_assets);
        let dir = std::env::temp_dir().join(format!("mecha-group-{}", Uuid::new_v4()));
        let target = dir.join("group.json");
        mecha_project::save_project_with_assets_from(&target, &grouped, &[], Some(&path)).unwrap();
        assert_eq!(mecha_project::load_project(&target).unwrap(), grouped);
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &before);
        session.redo(session.revision()).unwrap();
        assert_eq!(session.document(), &grouped);
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
