//! Desktop V2 training on a worker. No files are written by training itself.
use crate::training_baseline::{
    ArticulatedCase, ArticulatedInputs, ArticulatedSetupInfo, ArticulatedTrainingResult,
    TrainingControl, inspect_articulated_setup, load_articulated_plan, train_articulated_cases,
};
use eframe::egui::{self, Color32};
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        mpsc::{self, Receiver, TryRecvError},
    },
};

enum Outcome {
    Setup(Result<ArticulatedSetupInfo, String>),
    Training(Result<ArticulatedTrainingResult, String>),
}
struct Job {
    receiver: Receiver<Outcome>,
    control: Arc<TrainingControl>,
    setup: bool,
}
#[derive(Default)]
pub(crate) struct ArticulatedTrainingPanel {
    project: Option<PathBuf>,
    settings: Option<PathBuf>,
    sensors: Option<PathBuf>,
    setup: Option<ArticulatedSetupInfo>,
    target: usize,
    cases: Vec<ArticulatedCase>,
    plan_sha: Option<String>,
    next_id: usize,
    job: Option<Job>,
    result: Option<ArticulatedTrainingResult>,
    status: Option<(bool, String)>,
}
impl Drop for ArticulatedTrainingPanel {
    fn drop(&mut self) {
        if let Some(job) = &self.job {
            job.control.cancel();
        }
    }
}
impl ArticulatedTrainingPanel {
    pub(crate) fn busy(&self) -> bool {
        self.job.is_some()
    }
    fn inputs(&self) -> Result<ArticulatedInputs, String> {
        Ok(ArticulatedInputs {
            project: self
                .project
                .clone()
                .ok_or("Choose the saved CAD assembly.")?,
            settings: self
                .settings
                .clone()
                .ok_or("Choose articulated solver settings.")?,
            sensors: self
                .sensors
                .clone()
                .ok_or("Choose the saved sensor setup.")?,
        })
    }
    fn inspect(&mut self) -> Result<(), String> {
        if self.busy() {
            return Err("A worker is already active.".into());
        }
        let paths = self.inputs()?;
        let control = Arc::new(TrainingControl::default());
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("mechalab-articulated-setup".into())
            .spawn(move || {
                let _ = tx.send(Outcome::Setup(inspect_articulated_setup(&paths)));
            })
            .map_err(|e| e.to_string())?;
        self.setup = None;
        self.job = Some(Job {
            receiver: rx,
            control,
            setup: true,
        });
        self.status = Some((
            true,
            "Checking saved CAD, solver and sensor compatibility.".into(),
        ));
        Ok(())
    }
    fn load_plan(&mut self, path: &Path) -> Result<(), String> {
        let (cases, sha) = load_articulated_plan(path)?;
        self.cases = cases;
        self.plan_sha = Some(sha);
        self.next_id = self.cases.len();
        self.status = Some((
            true,
            "Loaded plan. Recipes will be revalidated before training.".into(),
        ));
        Ok(())
    }
    fn save_plan(&mut self, path: &Path) -> Result<(), String> {
        use std::io::Write;
        let directory = std::fs::canonicalize(path.parent().unwrap_or(Path::new(".")))
            .map_err(|e| e.to_string())?;
        let mut cases = Vec::new();
        for c in &self.cases {
            let parent = std::fs::canonicalize(c.timeline.parent().unwrap_or(Path::new(".")))
                .map_err(|e| e.to_string())?;
            if parent != directory {
                return Err("Save the reusable plan alongside its timeline files (all in one folder); you may train directly from different folders.".into());
            }
            let name = c
                .timeline
                .file_name()
                .and_then(|v| v.to_str())
                .ok_or("Timeline name must be UTF-8.")?;
            if !name.strip_suffix(".json").is_some_and(|s| {
                !s.is_empty()
                    && s.len() <= 64
                    && s.bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
            }) {
                return Err(
                    "Reusable plan filenames need simple letters, numbers, hyphens or underscores."
                        .into(),
                );
            }
            cases.push(
                serde_json::json!({"id":c.id,"family":c.family,"split":c.split,"timeline":name}),
            );
        }
        if !(3..=32).contains(&cases.len()) {
            return Err("A reusable plan needs 3–32 cases.".into());
        }
        let bytes = serde_json::to_vec_pretty(&serde_json::json!({"version":1,"episodes":cases}))
            .map_err(|e| e.to_string())?;
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)
            .map_err(|e| e.to_string())?;
        file.write_all(&bytes)
            .and_then(|_| file.sync_all())
            .map_err(|e| e.to_string())?;
        use sha2::{Digest, Sha256};
        self.plan_sha = Some(format!("{:x}", Sha256::digest(&bytes)));
        self.status = Some((
            true,
            "Saved reusable plan; model training has not started.".into(),
        ));
        Ok(())
    }
    fn add_timeline(&mut self, path: PathBuf) -> Result<(), String> {
        if self.cases.len() >= 32 {
            return Err("At most 32 motion cases.".into());
        }
        if self.cases.iter().any(|c| c.timeline == path) {
            return Err("Timeline is already in the plan.".into());
        }
        loop {
            self.next_id += 1;
            let id = format!("motion_{:02}", self.next_id);
            if self.cases.iter().any(|c| c.id == id) {
                continue;
            }
            self.cases.push(ArticulatedCase {
                id: id.clone(),
                family: id,
                split: "train".into(),
                timeline: path,
            });
            break;
        }
        self.plan_sha = None;
        Ok(())
    }
    fn can_train(&self) -> bool {
        self.setup
            .as_ref()
            .is_some_and(|s| s.choices.iter().any(|c| c.index == self.target))
            && (3..=32).contains(&self.cases.len())
            && ["train", "validation", "test"]
                .iter()
                .all(|split| self.cases.iter().any(|c| c.split == *split))
            && self.cases.iter().all(|c| !c.family.is_empty())
    }
    fn start(&mut self) -> Result<(), String> {
        if self.busy() {
            return Err("A worker is already active.".into());
        }
        if !self.can_train() {
            return Err("Review the setup, select a joint, and assign separate train, validation and test families.".into());
        }
        let paths = self.inputs()?;
        let cases = self.cases.clone();
        let joint = self.target;
        let setup = self.setup.clone().unwrap();
        let plan = self.plan_sha.clone();
        let control = Arc::new(TrainingControl::default());
        let worker_control = control.clone();
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("mechalab-articulated-training".into())
            .spawn(move || {
                let result = train_articulated_cases(
                    &paths,
                    cases,
                    joint,
                    Some(&setup),
                    plan,
                    &worker_control,
                );
                let _ = tx.send(Outcome::Training(result));
            })
            .map_err(|e| format!("Could not start training: {e}"))?;
        self.job = Some(Job {
            receiver: rx,
            control,
            setup: false,
        });
        self.status = Some((
            true,
            "Training started. No model or report is written until saved.".into(),
        ));
        Ok(())
    }
    fn cancel(&mut self) {
        if let Some(job) = &self.job {
            job.control.cancel();
            self.status = Some((
                true,
                "Cancelling at the next simulation checkpoint or completed fitting phase. Previous result retained.".into(),
            ));
        }
    }
    pub(crate) fn poll(&mut self) {
        let Some(job) = &self.job else {
            return;
        };
        let received = match job.receiver.try_recv() {
            Ok(value) => Some(value),
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => None,
        };
        let cancelled = job.control.is_cancelled();
        self.job = None;
        if cancelled {
            self.status = Some((
                true,
                "Cancelled. No files written; previous completed result retained.".into(),
            ));
            return;
        }
        match received {
            Some(Outcome::Setup(Ok(info))) => {
                self.target = info.choices[0].index;
                self.setup = Some(info);
                self.status = Some((
                    true,
                    "Setup checked. Choose the encoder joint and motion families.".into(),
                ));
            }
            Some(Outcome::Training(Ok(result))) => {
                self.result = Some(result);
                self.status = Some((
                    true,
                    "Training and held-out evaluation complete. Save model and report.".into(),
                ));
            }
            Some(Outcome::Setup(Err(error))) | Some(Outcome::Training(Err(error))) => {
                self.status = Some((
                    false,
                    format!("{error}. Previous completed result retained."),
                ));
            }
            None => {
                self.status = Some((
                    false,
                    "Worker stopped unexpectedly; previous result retained.".into(),
                ))
            }
        }
    }
    fn save(&mut self, path: &Path, model: bool) -> Result<(), String> {
        let result = self.result.as_ref().ok_or("Complete training first.")?;
        let saved = if model {
            result.save_model(path)
        } else {
            result.save_report(path)
        };
        self.status = Some(match &saved {
            Ok(()) => (
                true,
                if model {
                    "V2 model saved. Load it in Assembly Physics → Movement prediction.".into()
                } else {
                    "Evaluation report saved.".into()
                },
            ),
            Err(e) => (false, format!("Nothing overwritten: {e}")),
        });
        saved
    }
    fn pick_file(ui: &mut egui::Ui, label: &str, path: &mut Option<PathBuf>) -> bool {
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            if ui.button(label).clicked()
                && let Some(p) = rfd::FileDialog::new()
                    .add_filter("JSON", &["json"])
                    .pick_file()
            {
                *path = Some(p);
                changed = true;
            }
            if let Some(p) = path.as_ref() {
                ui.label(p.display().to_string());
            }
        });
        changed
    }
    pub(crate) fn draw(&mut self, ui: &mut egui::Ui, other_idle: bool) {
        egui::CollapsingHeader::new("Articulated training (V2)")
            .default_open(true).show(ui,|ui|{
                ui.weak("Train a one-step linear or rotary movement predictor from saved motion timelines, with genuinely separate held-out families. Use the two articulated motor solver profiles. No hardware commands.");
                let editable=other_idle&&!self.busy();
                ui.add_enabled_ui(editable,|ui|{
                    let changed=Self::pick_file(ui,"1. Choose saved CAD…",&mut self.project)
                        | Self::pick_file(ui,"Choose solver settings…",&mut self.settings)
                        | Self::pick_file(ui,"Choose episode sensors…",&mut self.sensors);
                    if changed {self.setup=None;self.status=None;}
                    if ui.add_enabled(self.inputs().is_ok(),egui::Button::new("Check setup")).clicked(){
                        if let Err(e)=self.inspect(){self.status=Some((false,e));}
                    }
                    if let Some(s)=&self.setup{
                        ui.label(format!("Solver: {} • CAD {}",s.engine,&s.source[..12]));
                        let label=s.choices.iter().find(|c|c.index==self.target).map_or("Choose encoder joint".into(),|c|format!("{}: {} ({})",c.index,c.name,c.coordinate.unit()));
                        egui::ComboBox::from_id_salt("articulated_training_target").selected_text(label).show_ui(ui,|ui|{
                            for c in &s.choices{ui.selectable_value(&mut self.target,c.index,format!("{}: {} ({})",c.index,c.name,c.coordinate.unit()));}
                        });
                    }
                    ui.separator();
                    ui.label("2. Motion families");
                    ui.horizontal_wrapped(|ui|{
                        if ui.button("Add timeline files…").clicked() && let Some(files)=rfd::FileDialog::new().add_filter("MechaLab timeline",&["json"]).pick_files(){
                            for path in files{if let Err(e)=self.add_timeline(path){self.status=Some((false,e));break;}}
                        }
                        if ui.button("Open existing training plan…").clicked() && let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).pick_file(){
                            if let Err(e)=self.load_plan(&path){self.status=Some((false,e));}
                        }
                        if ui.add_enabled(self.cases.len()>=3,egui::Button::new("Save plan…")).clicked(){
                            let mut dialog=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("articulated-plan.json");
                            if let Some(parent)=self.cases.first().and_then(|c|c.timeline.parent()){dialog=dialog.set_directory(parent);}
                            if let Some(path)=dialog.save_file(){if let Err(e)=self.save_plan(&path){self.status=Some((false,e));}}
                        }
                        if ui.button("Clear cases").clicked(){self.cases.clear();self.plan_sha=None;}
                    });
                    ui.weak("Use distinct captured motions. Related targets with different tempo or gains must use the same family name and split.");
                    let mut remove=None;
                    let mut changed=false;
                    egui::ScrollArea::vertical().max_height(235.).show(ui,|ui|{
                        egui::Grid::new("articulated_case_grid").striped(true).show(ui,|ui|{
                            for label in ["Timeline","Family","Split",""]{ui.strong(label);}ui.end_row();
                            for (i,c) in self.cases.iter_mut().enumerate(){
                                ui.label(c.timeline.file_name().unwrap_or_default().to_string_lossy()).on_hover_text(c.timeline.display().to_string());
                                changed|=ui.add(egui::TextEdit::singleline(&mut c.family).desired_width(125.)).changed();
                                let previous=c.split.clone();
                                egui::ComboBox::from_id_salt(("art_split",i)).selected_text(&c.split).show_ui(ui,|ui|{
                                    for s in ["train","validation","test"]{ui.selectable_value(&mut c.split,s.into(),s);}
                                });
                                changed|=previous!=c.split;
                                if ui.small_button("Remove").clicked(){remove=Some(i);}
                                ui.end_row();
                            }
                        });
                    });
                    if let Some(i)=remove{self.cases.remove(i);changed=true;}
                    if changed{self.plan_sha=None;}
                    let n=|s:&str|self.cases.iter().filter(|c|c.split==s).count();
                    ui.label(format!("{} train • {} validation • {} test",n("train"),n("validation"),n("test")));
                    if ui.add_enabled(self.can_train(),egui::Button::new("3. Train & evaluate on CPU")).clicked(){
                        if let Err(e)=self.start(){self.status=Some((false,e));}
                    }
                });
                if let Some(job)=&self.job{
                    let (stage,done,total)=job.control.progress();
                    ui.horizontal(|ui|{ui.spinner();ui.label(if job.setup{"Checking setup"}else{stage});});
                    if total>0{ui.add(egui::ProgressBar::new((done as f32/total as f32).clamp(0.,1.)).text(format!("{done}/{total}")));}
                    ui.weak("Closing the window keeps the worker running. Simulation checks cancellation every 16 ticks; fitting and validation finish their current bounded phase.");
                    if ui.add_enabled(!job.control.is_cancelled(),egui::Button::new("Cancel articulated worker")).clicked(){self.cancel();}
                }
                if let Some((ok,msg))=&self.status{ui.colored_label(if *ok{Color32::LIGHT_GREEN}else{Color32::LIGHT_RED},msg);}
                if self.result.is_some(){
                    ui.separator();self.draw_result(ui);
                    ui.horizontal_wrapped(|ui|{
                        if ui.button("Save V2 model…").clicked()&&let Some(p)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("articulated-model.json").save_file(){let _=self.save(&p,true);}
                        if ui.button("Save evaluation report…").clicked()&&let Some(p)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("articulated-report.json").save_file(){let _=self.save(&p,false);}
                    });
                }
            });
    }
    fn draw_result(&self, ui: &mut egui::Ui) {
        let Some(result) = &self.result else {
            return;
        };
        let r = &result.report;
        let (factor, unit, key) = if r["position_unit"] == "rad" {
            (180. / std::f64::consts::PI, "°", "rad")
        } else {
            (1000., " mm", "m")
        };
        let score = |v: &serde_json::Value, k: &str| {
            v[format!("{k}_rmse_{key}")]
                .as_f64()
                .map_or("—".into(), |x| format!("{:.4}{unit}", x * factor))
        };
        ui.strong(format!(
            "Latest completed V2 model • joint {} • 4.17 ms",
            r["joint_index"]
        ));
        ui.weak(format!(
            "{} • CAD {}",
            r["engine"].as_str().unwrap_or("?"),
            r["source_sha256"].as_str().unwrap_or("?")
        ));
        egui::Grid::new("articulated_scores")
            .striped(true)
            .show(ui, |ui| {
                for h in [
                    "Split",
                    "Families",
                    "Moving samples",
                    "Guarded",
                    "Velocity",
                    "Hold",
                    "Fallbacks",
                ] {
                    ui.strong(h);
                }
                ui.end_row();
                for split in ["train", "validation", "test"] {
                    let v = &r["scores"][split]["moving"];
                    ui.label(split);
                    ui.label(r["families"][split].to_string());
                    ui.label(v["samples"].to_string());
                    ui.label(score(v, "guarded"));
                    ui.label(score(v, "constant_velocity"));
                    ui.label(score(v, "carry_last"));
                    ui.label(v["fallback_samples"].to_string());
                    ui.end_row();
                }
            });
        ui.collapsing("Per-family held-out results", |ui| {
            for f in r["per_family"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|f| f["split"] == "test")
            {
                ui.label(format!(
                    "{}: {} model / {} constant velocity",
                    f["family"],
                    score(&f["metrics"]["moving"], "guarded"),
                    score(&f["metrics"]["moving"], "constant_velocity")
                ));
            }
        });
        ui.weak("Errors are simulated one-step movement forecasts, not physical motor accuracy.");
    }
}

#[cfg(test)]
pub(crate) fn check_articulated_desktop_training(
    project: &Path,
    settings: &Path,
    sensors: &Path,
    plan: &Path,
    joint: usize,
    cli: &Path,
    temp: &Path,
) {
    let mut panel = ArticulatedTrainingPanel::default();
    panel.project = Some(project.into());
    panel.settings = Some(settings.into());
    panel.sensors = Some(sensors.into());
    panel.load_plan(plan).unwrap();
    let reusable = temp.join("ui-saved-plan.json");
    panel.save_plan(&reusable).unwrap();
    assert!(panel.save_plan(&reusable).is_err());
    let (saved, _) = load_articulated_plan(&reusable).unwrap();
    assert_eq!(saved.len(), panel.cases.len());
    // Restore exact CLI plan bytes for report parity.
    panel.load_plan(plan).unwrap();
    panel.inspect().unwrap();
    let ctx = egui::Context::default();
    fn wait(panel: &mut ArticulatedTrainingPanel, ctx: &egui::Context) {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(120);
        while panel.busy() {
            panel.poll();
            let mut frame = ctx.run_ui(egui::RawInput::default(), |ui| {
                egui::CentralPanel::default().show(ui, |ui| panel.draw(ui, true));
            });
            frame.textures_delta.clear();
            assert!(
                std::time::Instant::now() < deadline,
                "articulated training worker timeout"
            );
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }
    wait(&mut panel, &ctx);
    assert!(panel.setup.is_some());
    panel.target = joint;
    assert!(panel.can_train());
    panel.start().unwrap();
    assert!(panel.start().is_err());
    wait(&mut panel, &ctx);
    assert!(panel.status.as_ref().unwrap().0, "{:?}", panel.status);
    let model = temp.join("desktop-v2-model.json");
    let report = temp.join("desktop-v2-report.json");
    assert!(!model.exists() && !report.exists());
    panel.save(&model, true).unwrap();
    panel.save(&report, false).unwrap();
    assert_eq!(
        std::fs::read(&model).unwrap(),
        std::fs::read(cli.join("model.json")).unwrap()
    );
    assert_eq!(
        std::fs::read(&report).unwrap(),
        std::fs::read(cli.join("report.json")).unwrap()
    );
    assert!(panel.save(&model, true).is_err());
    assert!(crate::training_baseline::SavedArticulatedForecast::load(&model).is_ok());
    let previous = panel.result.as_ref().unwrap().report.clone();
    panel.add_timeline(temp.join("different.json")).unwrap();
    assert!(panel.plan_sha.is_none());
    panel.cases.pop();
    panel.load_plan(plan).unwrap();
    // Changed reviewed settings must fail before episodes execute.
    let paths = panel.inputs().unwrap();
    let mut wrong_setup = panel.setup.clone().unwrap();
    wrong_setup.settings_sha = "0".repeat(64);
    assert!(
        train_articulated_cases(
            &paths,
            panel.cases.clone(),
            joint,
            Some(&wrong_setup),
            None,
            &TrainingControl::default()
        )
        .is_err()
    );
    panel.start().unwrap();
    panel.cancel();
    wait(&mut panel, &ctx);
    assert_eq!(panel.result.as_ref().unwrap().report, previous);
}
