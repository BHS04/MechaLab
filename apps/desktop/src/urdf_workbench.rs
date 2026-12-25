use eframe::egui;
use mecha_application::{
    DocumentSession,
    urdf_export::{KinematicUrdf, UrdfMotionLimits, export_kinematic_urdf, write_new_urdf},
    urdf_visuals::{VisualUrdfBundle, review_saved_visual_urdf},
};
use std::path::{Path, PathBuf};
use uuid::Uuid;
#[derive(Default)]
pub struct UrdfWorkbench {
    pub open: bool,
    limits: UrdfMotionLimits,
    review: Option<((Uuid, u64), Result<KinematicUrdf, String>)>,
    status: Option<String>,
    visual_review: Option<((Uuid, u64), PathBuf, Result<VisualUrdfBundle, String>)>,
}
impl UrdfWorkbench {
    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &DocumentSession,
        locked: bool,
        saved: Option<&Path>,
    ) {
        if !self.open {
            return;
        }
        let key = (session.session_id(), session.revision());
        if self.review.as_ref().is_some_and(|(k, _)| *k != key) || locked {
            self.review = None;
            self.status = None;
        }
        if self
            .visual_review
            .as_ref()
            .is_some_and(|(k, path, _)| *k != key || Some(path.as_path()) != saved)
            || locked
            || session.is_dirty()
        {
            self.visual_review = None;
        }
        let mut open = self.open;
        egui::Window::new("Export URDF").open(&mut open).default_width(420.).vscroll(true).show(ctx,|ui|{
            ui.weak("Export the grounded rigid-body joint tree at its authored zero pose. Choose frames, saved CAD visuals, or explicit simulation box physics. No hardware controllers.");
            ui.label("Explicit simulation metadata (not physical motor ratings)");
            let mut changed=false;
            for (label,value) in [("Rotary effort (N·m)",&mut self.limits.rotary_effort_nm),("Rotary speed (rad/s)",&mut self.limits.rotary_velocity_rad_s),("Linear effort (N)",&mut self.limits.linear_effort_n),("Linear speed (m/s)",&mut self.limits.linear_velocity_m_s)]{
                ui.horizontal(|ui|{ui.label(label);changed|=ui.add(egui::DragValue::new(value).range(0.0..=1.0e9).speed(0.1)).changed();});
            }
            if changed{self.review=None;self.visual_review=None;self.status=None;}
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
            ui.separator();
            ui.label("Saved CAD visual bundle");
            ui.weak("Exports complete body-local display triangles and colors with a relocatable resource folder. Save CAD first; this is not a collision model or ROS installation.");
            if ui.add_enabled(!locked && !session.is_dirty() && saved.is_some(), egui::Button::new("Review visual bundle")).clicked()
                && let Some(source) = saved {
                    self.visual_review = Some((key, source.to_path_buf(), review_saved_visual_urdf(source, Some(session.document()), self.limits)));
                    self.status = None;
            }
            #[cfg(feature = "physics-3d")]
            {
                ui.weak("Optional box physics: imports your saved simulation settings, with explicit mass for every moving body. Uniform box inertia, not calibrated physical properties. Other collision modes are rejected.");
                if ui.add_enabled(!locked && !session.is_dirty() && saved.is_some(), egui::Button::new("Review box physics from settings")).clicked()
                    && let Some(source) = saved
                    && let Some(settings_path) = rfd::FileDialog::new().add_filter("Saved simulation settings", &["json"]).pick_file() {
                        let result = mecha_application::native_assembly::AssemblySettings::load(&settings_path).and_then(|settings|
                            mecha_application::urdf_visuals::review_saved_box_physics_urdf(source, Some(session.document()), self.limits, &settings));
                        self.visual_review = Some((key, source.to_path_buf(), result));
                        self.status = None;
                }
            }
            if let Some((_, source, result)) = &self.visual_review {
                match result {
                    Ok(bundle) => {
                        ui.label(format!("{} body visuals, {} unique OBJ meshes, {} triangles.", bundle.visual_count, bundle.unique_mesh_count, bundle.triangle_count));
                        if bundle.collision_count > 0 {
                            ui.colored_label(egui::Color32::YELLOW,format!("Simulation-only: {} box colliders, {} moving-body inertias.", bundle.collision_count, bundle.inertial_count));
                        }
                        ui.weak("Select an existing parent directory. A new uniquely named export folder is created; existing data is never overwritten.");
                        if ui.add_enabled(!locked, egui::Button::new("Save new visual folder")).clicked()
                            && let Some(parent) = rfd::FileDialog::new().pick_folder() {
                                let kind = if bundle.collision_count > 0 { "physics" } else { "visual" };
                                let output = parent.join(format!("mechalab-{kind}-{}", &bundle.revision()[..16]));
                                self.status = Some(match bundle.write_new_directory(source, &output) {
                                    Ok(path) => format!("URDF bundle saved: {}", path.display()),
                                    Err(e) => e,
                                });
                        }
                    }
                    Err(error) => { ui.colored_label(egui::Color32::YELLOW,error); }
                }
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
            visual_review: None,
        };
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            workbench.draw(ui.ctx(), &session, false, Some(&path))
        });
        output.textures_delta.clear();
        assert_eq!(session.document(), &doc);
        let output = std::env::temp_dir().join(format!("mecha-urdf-{}.urdf", Uuid::new_v4()));
        write_new_urdf(&output, &report).unwrap();
        let saved = std::fs::read(&output).unwrap();
        assert!(write_new_urdf(&output, &report).is_err());
        assert_eq!(std::fs::read(&output).unwrap(), saved);
        std::fs::remove_file(output).unwrap();
        let bundle = review_saved_visual_urdf(&path, Some(&doc), limits).unwrap();
        assert_eq!(bundle.visual_count, 3);
        let folder = std::env::temp_dir().join(format!("mecha-visual-{}", Uuid::new_v4()));
        let urdf = bundle.write_new_directory(&path, &folder).unwrap();
        let saved_visual = std::fs::read(&urdf).unwrap();
        assert!(bundle.write_new_directory(&path, &folder).is_err());
        assert_eq!(std::fs::read(&urdf).unwrap(), saved_visual);
        std::fs::remove_dir_all(&folder).unwrap();
        workbench.visual_review = Some((
            (session.session_id(), session.revision()),
            path.clone(),
            Ok(bundle),
        ));
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            workbench.draw(ui.ctx(), &session, false, Some(&path))
        });
        output.textures_delta.clear();
        assert!(workbench.visual_review.is_some());
        #[cfg(feature = "physics-3d")]
        {
            use mecha_application::{
                native_assembly::{AssemblySettings, read_saved},
                urdf_visuals::review_saved_box_physics_urdf,
            };
            let snapshot = read_saved(&path, Some(&doc), 0.2).unwrap();
            let settings = AssemblySettings::from_snapshot(&snapshot, false, 0.4).unwrap();
            let physics =
                review_saved_box_physics_urdf(&path, Some(&doc), limits, &settings).unwrap();
            assert_eq!(physics.collision_count, 3);
            assert_eq!(physics.inertial_count, 2);
            let folder = std::env::temp_dir().join(format!("mecha-physics-{}", Uuid::new_v4()));
            let urdf = physics.write_new_directory(&path, &folder).unwrap();
            assert!(
                std::fs::read_to_string(&urdf)
                    .unwrap()
                    .contains("<inertial>")
            );
            std::fs::remove_dir_all(&folder).unwrap();
            workbench.visual_review = Some((
                (session.session_id(), session.revision()),
                path.clone(),
                Ok(physics),
            ));
            let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
                workbench.draw(ui.ctx(), &session, false, Some(&path))
            });
            output.textures_delta.clear();
            assert!(workbench.visual_review.is_some());
        }
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            workbench.draw(ui.ctx(), &session, true, Some(&path))
        });
        output.textures_delta.clear();
        assert!(workbench.review.is_none());
        assert!(workbench.visual_review.is_none());
    }
}
