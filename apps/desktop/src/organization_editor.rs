use eframe::egui;
use mecha_application::{
    DocumentSession,
    component_grouping::{
        RenameDraft, UngroupDraft, apply_rename, apply_ungroup, review_rename, review_ungroup,
    },
};
use uuid::Uuid;

enum Draft {
    Rename(RenameDraft),
    Ungroup(UngroupDraft),
}
pub enum OrganizationOutcome {
    Renamed { id: Uuid },
    Ungrouped { group_id: Uuid, first_member: Uuid },
}

#[derive(Default)]
pub struct OrganizationEditor {
    open: bool,
    draft: Option<Draft>,
    name: String,
    error: Option<String>,
}
impl OrganizationEditor {
    pub fn open_rename(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.error = None;
        self.draft = match review_rename(session, id) {
            Ok(d) => {
                self.name = d.name.clone();
                Some(Draft::Rename(d))
            }
            Err(e) => {
                self.error = Some(e);
                None
            }
        };
    }
    pub fn open_ungroup(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.error = None;
        self.draft = match review_ungroup(session, id) {
            Ok(d) => Some(Draft::Ungroup(d)),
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
    ) -> Option<OrganizationOutcome> {
        if !self.open {
            return None;
        }
        let mut open = self.open;
        let mut cancel = false;
        let mut result = None;
        let title = match self.draft {
            Some(Draft::Rename(_)) => "Rename occurrence",
            Some(Draft::Ungroup(_)) => "Dissolve subassembly",
            None => "Assembly organization",
        };
        egui::Window::new(title).open(&mut open).default_width(390.).vscroll(true).show(ctx,|ui|{
            match &self.draft {
                Some(Draft::Rename(d))=>{
                    ui.strong(&d.name);
                    ui.monospace(d.id.to_string());
                    ui.weak("Change only the occurrence label. Geometry, placement, body names and IDs are retained.");
                    if let Some(reason)=&d.blocker{ui.colored_label(egui::Color32::YELLOW,reason);}
                    if !d.is_current(session){ui.colored_label(egui::Color32::YELLOW,"Document changed. Reopen rename.");}
                    ui.add_enabled_ui(d.is_current(session)&&d.blocker.is_none()&&!locked,|ui|{
                        ui.label("New name");
                        ui.text_edit_singleline(&mut self.name);
                        if ui.button("Rename occurrence").clicked(){
                            match apply_rename(session,d,&self.name){Ok(true)=>result=Some(OrganizationOutcome::Renamed{id:d.id}),Ok(false)=>cancel=true,Err(e)=>self.error=Some(e)}
                        }
                    });
                }
                Some(Draft::Ungroup(d))=>{
                    ui.strong(&d.group_name);
                    ui.label(format!("Destination: {}",d.parent_name.as_deref().unwrap_or("Project root")));
                    ui.weak("Move all loose leaf members to the former parent and remove only this empty identity group. Positions and geometry are unchanged. Undo restores the group.");
                    for blocker in &d.blockers{ui.colored_label(egui::Color32::YELLOW,blocker);}
                    ui.label(format!("{} reviewed member(s)",d.members.len()));
                    egui::ScrollArea::vertical().max_height(200.).id_salt("ungroup_members").show(ui,|ui|{
                        for m in &d.members{ui.label(&m.name);if let Some(reason)=&m.blocker{ui.colored_label(egui::Color32::YELLOW,reason);}}
                    });
                    if d.destination_name_conflicts>0{ui.colored_label(egui::Color32::YELLOW,format!("{} member(s) share names with destination siblings. Names and IDs will be preserved.",d.destination_name_conflicts));}
                    if !d.is_current(session){ui.colored_label(egui::Color32::YELLOW,"Document changed. Reopen ungroup review.");}
                    if ui.add_enabled(d.can_ungroup()&&d.is_current(session)&&!locked,egui::Button::new("Dissolve group")).clicked(){
                        match apply_ungroup(session,d){
                            Ok(ids)=>result=Some(OrganizationOutcome::Ungrouped{group_id:d.group_id,first_member:ids[0]}),
                            Err(e)=>self.error=Some(e),
                        }
                    }
                }
                None=>{}
            }
            if let Some(error)=&self.error{ui.colored_label(egui::Color32::YELLOW,error);}
            if ui.button("Cancel").clicked(){cancel=true;}
        });
        self.open = open && !cancel && result.is_none();
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::{
        component_duplicate::{begin_duplicate, duplicate_linear_pattern},
        component_grouping::{apply_group, begin_group},
    };
    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn rename_and_ungroup_saved_occurrences_preserve_assets_and_reopen() {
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
            duplicate_linear_pattern(&mut session, &draft, "Loose", [60., 0., 0.], 3).unwrap();
        let before = session.document().clone();
        let group = apply_group(
            &mut session,
            &begin_group(
                &DocumentSession::new_clean(before.clone()).unwrap(),
                copies[0],
            )
            .unwrap(),
            "Unwanted",
            &copies,
        );
        // Foreign draft must never mutate the current session.
        assert!(group.is_err());
        let draft = begin_group(&session, copies[0]).unwrap();
        let group = apply_group(&mut session, &draft, "Mounts", &copies).unwrap();
        let mut editor = OrganizationEditor::default();
        editor.open_rename(&session, copies[0]);
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(editor.draw(ui.ctx(), &mut session, false).is_none());
        });
        output.textures_delta.clear();
        let draft = review_rename(&session, copies[0]).unwrap();
        assert!(apply_rename(&mut session, &draft, "New mount").unwrap());
        editor.open_ungroup(&session, group);
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(editor.draw(ui.ctx(), &mut session, false).is_none());
        });
        output.textures_delta.clear();
        let draft = review_ungroup(&session, group).unwrap();
        assert_eq!(apply_ungroup(&mut session, &draft).unwrap(), copies);
        let mut expected = before;
        expected
            .components
            .iter_mut()
            .find(|c| c.id == copies[0])
            .unwrap()
            .name = "New mount".into();
        assert_eq!(session.document(), &expected);
        let dir = std::env::temp_dir().join(format!("mecha-ungroup-{}", Uuid::new_v4()));
        let target = dir.join("copy.json");
        mecha_project::save_project_with_assets_from(&target, &expected, &[], Some(&path)).unwrap();
        assert_eq!(mecha_project::load_project(&target).unwrap(), expected);
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
