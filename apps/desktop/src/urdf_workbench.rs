use eframe::egui;
use mecha_application::{
    DocumentSession,
    urdf_export::{KinematicUrdf, UrdfMotionLimits, export_kinematic_urdf, write_new_urdf},
};
use uuid::Uuid;
#[derive(Default)]
pub struct UrdfWorkbench {
    pub open: bool,
    limits: UrdfMotionLimits,
    review: Option<((Uuid, u64), Result<KinematicUrdf, String>)>,
    status: Option<String>,
}
impl UrdfWorkbench {
    pub fn draw(&mut self, ctx: &egui::Context, session: &DocumentSession, locked: bool) {
        if !self.open {
            return;
        }
        let key = (session.session_id(), session.revision());
        if self.review.as_ref().is_some_and(|(k, _)| *k != key) || locked {
            self.review = None;
            self.status = None;
        }
        let mut open = self.open;
        egui::Window::new("Export kinematic URDF").open(&mut open).default_width(420.).vscroll(true).show(ctx,|ui|{
            ui.weak("Export the grounded rigid-body joint tree at its authored zero pose. No mesh, collision, inertia or controller data. Intended for offline kinematic interchange, not hardware control.");
            ui.label("Explicit simulation metadata (not physical motor ratings)");
            let mut changed=false;
            for (label,value) in [("Rotary effort (N·m)",&mut self.limits.rotary_effort_nm),("Rotary speed (rad/s)",&mut self.limits.rotary_velocity_rad_s),("Linear effort (N)",&mut self.limits.linear_effort_n),("Linear speed (m/s)",&mut self.limits.linear_velocity_m_s)]{
                ui.horizontal(|ui|{ui.label(label);changed|=ui.add(egui::DragValue::new(value).range(0.0..=1.0e9).speed(0.1)).changed();});
            }
            if changed{self.review=None;self.status=None;}
            ui.weak("Only metadata for joint types actually present is required. Zero is not accepted for moving joints. Existing travel limits are retained.");
            if ui.add_enabled(!locked,egui::Button::new("Review export")).clicked(){
                self.review=Some((key,export_kinematic_urdf(session.document(),self.limits)));self.status=None;
            }
            match self.review.as_ref().map(|(_,r)|r){
                Some(Ok(export))=>{
                    ui.label(format!("{} bodies, {} joints, {} reversed edges.",export.body_count,export.joint_count,export.reversed_joint_count));
                    ui.label(format!("Grounded body ID: {}",export.root_body_id));
                    if ui.add_enabled(!locked,egui::Button::new("Save new URDF")).clicked()
                        && let Some(path)=rfd::FileDialog::new().add_filter("URDF",&["urdf"]).set_file_name("mechalab-kinematics.urdf").save_file(){
                            self.status=Some(match write_new_urdf(&path,export){Ok(())=>"Kinematic URDF saved.".into(),Err(e)=>format!("Cannot create export: {e}")});
                        }
                }
                Some(Err(error))=>{ui.colored_label(egui::Color32::YELLOW,error);}
                None=>{}
            }
            if let Some(status)=&self.status{ui.label(status);}
        });
        self.open = open;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn review_saved_urdf_and_prevent_overwrite() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let doc = mecha_project::load_project(&path).unwrap();
        let session = DocumentSession::new_clean(doc.clone()).unwrap();
        let limits = UrdfMotionLimits {
            rotary_effort_nm: 1.,
            rotary_velocity_rad_s: 2.,
            linear_effort_n: 3.,
            linear_velocity_m_s: 0.1,
        };
        let report = export_kinematic_urdf(session.document(), limits).unwrap();
        let mut workbench = UrdfWorkbench {
            open: true,
            limits,
            review: Some((
                (session.session_id(), session.revision()),
                Ok(report.clone()),
            )),
            status: None,
        };
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            workbench.draw(ui.ctx(), &session, false)
        });
        output.textures_delta.clear();
        assert_eq!(session.document(), &doc);
        let output = std::env::temp_dir().join(format!("mecha-urdf-{}.urdf", Uuid::new_v4()));
        write_new_urdf(&output, &report).unwrap();
        let saved = std::fs::read(&output).unwrap();
        assert!(write_new_urdf(&output, &report).is_err());
        assert_eq!(std::fs::read(&output).unwrap(), saved);
        std::fs::remove_file(output).unwrap();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            workbench.draw(ui.ctx(), &session, true)
        });
        output.textures_delta.clear();
        assert!(workbench.review.is_none());
    }
}
