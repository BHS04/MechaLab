//! Build homogeneous simulation training batches from saved desktop inputs.
use eframe::egui::{self, Color32};
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        mpsc::{self, Receiver, TryRecvError},
    },
};

use crate::training_batch::{self, BatchControl, Case, MassVariant, Plan, Split, identifier};

struct Job {
    output: PathBuf,
    control: Arc<BatchControl>,
    receiver: Receiver<Result<(usize, usize), String>>,
}

pub(crate) struct BatchDesigner {
    plan: Plan,
    parent: Option<PathBuf>,
    moving_bodies: Vec<(uuid::Uuid, String)>,
    folder_name: String,
    job: Option<Job>,
    completed: Option<(PathBuf, usize, usize)>,
    status: Option<(bool, String)>,
}
impl Default for BatchDesigner {
    fn default() -> Self {
        Self {
            plan: Plan {
                version: 1,
                project: PathBuf::new(),
                sensors: PathBuf::new(),
                episodes: Vec::new(),
            },
            parent: None,
            moving_bodies: Vec::new(),
            folder_name: "training-dataset".into(),
            job: None,
            completed: None,
            status: None,
        }
    }
}
impl Drop for BatchDesigner {
    fn drop(&mut self) {
        if let Some(job) = &self.job {
            job.control.cancel();
        }
    }
}
impl BatchDesigner {
    pub(crate) fn busy(&self) -> bool {
        self.job.is_some()
    }
    fn load(&mut self, path: &Path) -> Result<(), String> {
        if self.busy() {
            return Err("Wait for the batch worker.".into());
        }
        match Plan::load_absolute(path) {
            Ok(plan) => {
                self.plan = plan;
                self.moving_bodies.clear();
                self.status = Some((
                    true,
                    "Plan loaded. Review cases and select a new output folder.".into(),
                ));
                Ok(())
            }
            Err(e) => {
                self.status = Some((false, format!("Plan not loaded: {e}")));
                Err(e)
            }
        }
    }
    fn output(&self) -> Result<PathBuf, String> {
        self.plan.validate()?;
        if !self.plan.episodes.iter().any(|c| c.split == Split::Train)
            || !self.plan.episodes.iter().any(|c| c.split == Split::Test)
        {
            return Err(
                "For a training batch, assign at least one train and one held-out test case."
                    .into(),
            );
        }
        let parent = self
            .parent
            .as_ref()
            .ok_or("Choose the output parent folder.")?;
        if !identifier(&self.folder_name) {
            return Err("Use a new folder name containing letters, digits, _ or -.".into());
        }
        if !parent.is_dir() {
            return Err("Output parent is not a folder.".into());
        }
        let output = parent.join(&self.folder_name);
        if output.exists() {
            return Err("Choose a new output folder name.".into());
        }
        Ok(output)
    }
    fn next_id(&self) -> String {
        (1..=64)
            .map(|i| format!("case-{i:02}"))
            .find(|id| !self.plan.episodes.iter().any(|c| &c.id == id))
            .unwrap_or_else(|| "new-case".into())
    }
    fn add_case(&mut self, copy: Option<usize>) {
        if self.plan.episodes.len() >= 32 {
            return;
        }
        let id = self.next_id();
        let row = copy.and_then(|i| self.plan.episodes.get(i)).cloned();
        self.plan.episodes.push(match row {
            Some(mut row) => {
                row.id = id;
                row
            }
            None => Case {
                id: id.clone(),
                family: id,
                split: Split::Train,
                settings: PathBuf::new(),
                timeline: PathBuf::new(),
                tempo_percent: 100,
                mass_variant: None,
            },
        });
    }

    /// Add the standard slower/faster variants of this authored motion,
    /// preserving its family, split, physics settings and input paths.
    fn add_tempos(&mut self, index: usize) {
        let Some(base) = self.plan.episodes.get(index).cloned() else {
            return;
        };
        for tempo in [75, 125] {
            let already = self.plan.episodes.iter().any(|c| {
                c.timeline == base.timeline
                    && c.settings == base.settings
                    && c.family == base.family
                    && c.split == base.split
                    && c.mass_variant == base.mass_variant
                    && c.tempo_percent == tempo
            });
            if already || self.plan.episodes.len() >= 32 {
                continue;
            }
            let mut variant = base.clone();
            variant.id = self.next_id();
            variant.tempo_percent = tempo;
            self.plan.episodes.push(variant);
        }
    }

    fn read_moving_bodies(&mut self) -> Result<(), String> {
        self.moving_bodies.clear();
        let snapshot =
            mecha_application::native_assembly::read_saved(&self.plan.project, None, 1.0)?;
        self.moving_bodies = snapshot
            .bodies
            .into_iter()
            .filter_map(|body| {
                if body.input.mass_kg.is_some() {
                    body.id.map(|id| (id, format!("{} ({})", body.name, id)))
                } else {
                    None
                }
            })
            .collect();
        if self.moving_bodies.is_empty() {
            return Err("Saved assembly contains no movable bodies.".into());
        }
        Ok(())
    }

    /// Generate variants relative to the saved settings, not relative to
    /// another scaled variant. Preserve the authored timeline and tempo.
    fn add_mass_presets(&mut self, index: usize) {
        let Some(base) = self.plan.episodes.get(index).cloned() else {
            return;
        };
        let Some(mass) = base.mass_variant else {
            return;
        };
        for percent in [75, 125] {
            let variant = MassVariant { percent, ..mass };
            let already = self.plan.episodes.iter().any(|c| {
                c.timeline == base.timeline
                    && c.settings == base.settings
                    && c.family == base.family
                    && c.split == base.split
                    && c.tempo_percent == base.tempo_percent
                    && c.mass_variant == Some(variant)
            });
            if already || self.plan.episodes.len() >= 32 {
                continue;
            }
            let mut copy = base.clone();
            copy.id = self.next_id();
            copy.mass_variant = Some(variant);
            self.plan.episodes.push(copy);
        }
    }

    fn start(&mut self) -> Result<(), String> {
        if self.busy() {
            return Err("A dataset worker is already active.".into());
        }
        let output = self.output()?;
        let worker_output = output.clone();
        let plan = self.plan.clone();
        let control = Arc::new(BatchControl::default());
        let worker_control = control.clone();
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("mechalab-batch-generator".into())
            .spawn(move || {
                let result = training_batch::run_plan(
                    &plan,
                    Path::new("."),
                    &worker_output,
                    &worker_control,
                );
                let _ = tx.send(result);
            })
            .map_err(|e| format!("Could not start dataset worker: {e}"))?;
        self.job = Some(Job {
            output,
            control,
            receiver: rx,
        });
        self.status = Some((
            true,
            "Dataset generation started; cases run sequentially.".into(),
        ));
        Ok(())
    }
    pub(crate) fn poll(&mut self) {
        let Some(job) = &self.job else { return };
        let result = match job.receiver.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => Err("Dataset worker stopped.".into()),
        };
        let output = job.output.clone();
        self.job = None;
        match result {
            Ok((total, unique)) => {
                self.status = Some((
                    true,
                    format!(
                        "Generated {unique} unique datasets from {total} cases. Ready to select for training."
                    ),
                ));
                self.completed = Some((output, total, unique));
            }
            Err(e) => {
                self.status = Some((
                    false,
                    format!(
                        "{e} Output not eligible for training; if created, partial files remain in {}. Previous completed batch retained.",
                        output.display()
                    ),
                ));
            }
        }
    }

    /// Return a completed batch only on an explicit user click.
    pub(crate) fn draw(&mut self, ui: &mut egui::Ui, training_idle: bool) -> Option<PathBuf> {
        let mut use_batch = None;
        egui::CollapsingHeader::new("1. Design & generate training dataset").default_open(true).show(ui,|ui|{
            ui.weak("One saved CAD, one sensor setup, up to 32 simulated episodes. Assign all variants of one motion family to the same split. No hardware commands.");
            let editable=training_idle && !self.busy();
            ui.add_enabled_ui(editable,|ui|{
                ui.horizontal_wrapped(|ui|{
                    if ui.button("Load batch plan…").clicked() && let Some(path)=pick_json(){let _=self.load(&path);}
                    if ui.add_enabled(self.plan.validate().is_ok(),egui::Button::new("Save batch plan…")).clicked()
                        && let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"]).set_file_name("training-plan.json").save_file(){
                        self.status=Some(match self.plan.save_new(&path){Ok(())=>(true,"Saved reusable plan.".into()),Err(e)=>(false,e)});
                    }
                });
                let previous_project = self.plan.project.clone();
                file_row(ui,"Saved CAD project",&mut self.plan.project);
                if previous_project != self.plan.project { self.moving_bodies.clear(); }
                file_row(ui,"Saved sensor setup",&mut self.plan.sensors);
                if ui.button("Read moving bodies for mass variants").clicked() {
                    self.status = Some(match self.read_moving_bodies() {
                        Ok(()) => (true, format!("Loaded {} moving bodies from saved CAD.",self.moving_bodies.len())),
                        Err(e) => (false,e),
                    });
                }
                ui.weak("Mass variants scale an existing body at fixed geometry; they do not add or reposition payload geometry.");
                ui.separator();
                let mut remove=None;
                let mut copy=None;
                let mut tempo_pair=None;
                let mut mass_pair=None;
                for (i,c) in self.plan.episodes.iter_mut().enumerate(){
                    ui.push_id(i,|ui| {
                        ui.group(|ui|{
                            ui.horizontal_wrapped(|ui|{
                                ui.label("Case ID");ui.add(egui::TextEdit::singleline(&mut c.id).desired_width(110.));
                                ui.label("Family");ui.add(egui::TextEdit::singleline(&mut c.family).desired_width(115.));
                                egui::ComboBox::from_id_salt("split").selected_text(split_name(c.split)).show_ui(ui,|ui|{
                                    for s in [Split::Train,Split::Validation,Split::Test]{
                                        ui.selectable_value(&mut c.split,s,split_name(s));
                                    }
                                });
                            });
                            file_row(ui,"Physics settings",&mut c.settings);
                            file_row(ui,"Motion timeline",&mut c.timeline);
                            ui.horizontal_wrapped(|ui|{
                                ui.label("Playback tempo");
                                ui.add(egui::DragValue::new(&mut c.tempo_percent).range(50..=200).suffix("%"));
                                ui.weak("100% = original; targets and gains unchanged");
                            });
                            ui.horizontal_wrapped(|ui|{
                                let mut selected = c.mass_variant.map(|v|v.body_id);
                                let previous = selected;
                                let label = selected.map(|id|self.moving_bodies.iter()
                                    .find(|(uid,_)|*uid==id).map(|(_,name)|name.clone())
                                    .unwrap_or_else(||id.to_string())).unwrap_or_else(||"Original masses".into());
                                egui::ComboBox::from_id_salt("mass_body").selected_text(label).show_ui(ui,|ui|{
                                    ui.selectable_value(&mut selected,None,"Original masses");
                                    for (id,name) in &self.moving_bodies {
                                        ui.selectable_value(&mut selected,Some(*id),name);
                                    }
                                });
                                if selected != previous {
                                    c.mass_variant=selected.map(|body_id|MassVariant{body_id,percent:100});
                                }
                                if let Some(v)=&mut c.mass_variant {
                                    ui.label("Mass scale");
                                    ui.add(egui::DragValue::new(&mut v.percent).range(50..=200).suffix("%"));
                                    ui.weak("of saved body mass");
                                }
                            });
                            ui.horizontal_wrapped(|ui|{
                                if ui.button("Duplicate variant").clicked(){copy=Some(i);}
                                if ui.button("Add 75% + 125% tempos").clicked(){tempo_pair=Some(i);}
                                if ui.add_enabled(c.mass_variant.is_some(),egui::Button::new("Add 75% + 125% masses")).clicked(){mass_pair=Some(i);}
                                if ui.button("Remove").clicked(){remove=Some(i);}
                            });
                        });
                    });
                }
                if let Some(i)=remove{self.plan.episodes.remove(i);}
                else if let Some(i)=copy{self.add_case(Some(i));}
                else if let Some(i)=tempo_pair{self.add_tempos(i);}
                else if let Some(i)=mass_pair{self.add_mass_presets(i);}
                if ui.add_enabled(self.plan.episodes.len()<32,egui::Button::new("Add motion case")).clicked(){self.add_case(None);}
                let count=|s|self.plan.episodes.iter().filter(|e|e.split==s).count();
                ui.label(format!("{} train · {} validation · {} held-out test cases",
                    count(Split::Train),count(Split::Validation),count(Split::Test)));
                ui.separator();
                if ui.button("Choose output parent folder…").clicked(){self.parent=rfd::FileDialog::new().pick_folder();}
                if let Some(parent)=&self.parent{ui.label(parent.display().to_string());}
                ui.horizontal(|ui|{ui.label("New dataset folder");ui.text_edit_singleline(&mut self.folder_name);});
                let valid=self.output();
                if let Err(e)=&valid{ui.weak(e);}
                if ui.add_enabled(valid.is_ok(),egui::Button::new("Generate dataset on CPU")).clicked(){
                    if let Err(e)=self.start(){self.status=Some((false,e));}
                }
            });
            if let Some(job)=&self.job{
                let (stage,done,total)=job.control.progress();
                ui.horizontal(|ui|{ui.spinner();ui.label(stage);});
                if total>0{ui.add(egui::ProgressBar::new((done as f32/total as f32).clamp(0.,1.)).text(format!("{} / {total}",done.min(total))));}
                ui.weak("Cancel stops after the current episode; partial output is not trainable. Closing the window leaves the worker running.");
                if ui.add_enabled(!job.control.is_cancelled(),egui::Button::new("Cancel dataset generation")).clicked(){job.control.cancel();}
            }
            if let Some((ok,msg))=&self.status{ui.colored_label(if *ok{Color32::LIGHT_GREEN}else{Color32::LIGHT_RED},msg);}
            if let Some((path,total,unique))=&self.completed{
                ui.label(format!("Latest completed batch: {unique}/{total} distinct datasets"));
                ui.label(path.display().to_string());
                if ui.add_enabled(training_idle && !self.busy(),egui::Button::new("Use completed batch for training")).clicked(){
                    use_batch=Some(path.clone());
                }
            }
        });
        use_batch
    }
}
fn split_name(s: Split) -> &'static str {
    match s {
        Split::Train => "Train",
        Split::Validation => "Validation",
        Split::Test => "Held-out test",
    }
}
fn pick_json() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("JSON", &["json"])
        .pick_file()
}
fn file_row(ui: &mut egui::Ui, label: &str, path: &mut PathBuf) {
    ui.horizontal_wrapped(|ui| {
        if ui.button(format!("{label}…")).clicked()
            && let Some(p) = pick_json()
        {
            *path = p;
        }
        ui.label(if path.as_os_str().is_empty() {
            "Not selected".into()
        } else {
            path.display().to_string()
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    #[test]
    fn tempo_preset_copies_family_and_split_without_duplicate_rows() {
        let mut d = BatchDesigner::default();
        d.add_case(None);
        d.plan.episodes[0].split = Split::Test;
        d.plan.episodes[0].timeline = "authored.json".into();
        d.plan.episodes[0].settings = "settings.json".into();
        d.add_tempos(0);
        d.add_tempos(0);
        assert_eq!(d.plan.episodes.len(), 3);
        assert_eq!(
            d.plan
                .episodes
                .iter()
                .map(|c| c.tempo_percent)
                .collect::<Vec<_>>(),
            vec![100, 75, 125]
        );
        for c in &d.plan.episodes {
            assert_eq!(c.family, d.plan.episodes[0].family);
            assert_eq!(c.split, Split::Test);
            assert_eq!(c.timeline, d.plan.episodes[0].timeline);
            assert_eq!(c.settings, d.plan.episodes[0].settings);
        }
        while d.plan.episodes.len() < 32 {
            d.add_case(None);
        }
        d.add_tempos(3);
        assert_eq!(d.plan.episodes.len(), 32);
    }

    #[test]
    fn mass_preset_preserves_tempo_and_split_and_does_not_duplicate() {
        let mut d = BatchDesigner::default();
        d.add_case(None);
        let id = uuid::Uuid::new_v4();
        let c = &mut d.plan.episodes[0];
        c.split = Split::Test;
        c.tempo_percent = 75;
        c.mass_variant = Some(MassVariant {
            body_id: id,
            percent: 100,
        });
        d.add_mass_presets(0);
        d.add_mass_presets(0);
        assert_eq!(d.plan.episodes.len(), 3);
        for (c, percent) in d.plan.episodes.iter().zip([100, 75, 125]) {
            assert_eq!(
                c.mass_variant,
                Some(MassVariant {
                    body_id: id,
                    percent
                })
            );
            assert_eq!(c.tempo_percent, 75);
            assert_eq!(c.family, d.plan.episodes[0].family);
            assert_eq!(c.split, Split::Test);
        }
        d.add_tempos(1);
        assert_eq!(d.plan.episodes.len(), 4);
        assert_eq!(d.plan.episodes[3].tempo_percent, 125);
        assert_eq!(
            d.plan.episodes[3].mass_variant,
            d.plan.episodes[1].mass_variant
        );
    }

    #[test]
    #[ignore = "requires generated coupled load benchmark"]
    fn desktop_mass_variants_generate_saved_cad_datasets() {
        use crate::training_baseline::{Coordinate, TrainingControl, TrainingSpec, train};
        use mecha_application::native_assembly::read_saved;
        let root = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_BATCH_ROOT")
                .expect("Set generated benchmark directory"),
        );
        let tmp =
            std::env::temp_dir().join(format!("mecha-mass-variants-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&tmp).unwrap();
        let mut d = BatchDesigner::default();
        d.load(&root.join("plan.json")).unwrap();
        let mut train_case = d
            .plan
            .episodes
            .iter()
            .find(|c| c.id == "train-sweep-light")
            .unwrap()
            .clone();
        let test_case = d
            .plan
            .episodes
            .iter()
            .find(|c| c.id == "test-weave-middle")
            .unwrap()
            .clone();
        train_case.id = "train-sweep-middle".into();
        train_case.settings = test_case.settings.clone();
        d.plan.episodes = vec![train_case, test_case];
        let input = read_saved(&d.plan.project, None, 1.0).unwrap();
        let id = input.bodies[2].id.unwrap();
        let fixed = input.bodies[0].id.unwrap();
        d.read_moving_bodies().unwrap();
        assert_eq!(d.moving_bodies.len(), 2);
        assert!(d.moving_bodies.iter().any(|(body, _)| *body == id));
        assert!(!d.moving_bodies.iter().any(|(body, _)| *body == fixed));
        let base_files = [
            d.plan.project.clone(),
            d.plan.sensors.clone(),
            d.plan.episodes[0].settings.clone(),
            d.plan.episodes[0].timeline.clone(),
            d.plan.episodes[1].timeline.clone(),
        ];
        let originals = base_files
            .iter()
            .map(std::fs::read)
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        for i in 0..2 {
            d.plan.episodes[i].mass_variant = Some(MassVariant {
                body_id: id,
                percent: 100,
            });
            d.add_mass_presets(i);
        }
        assert_eq!(d.plan.episodes.len(), 6);
        d.parent = Some(tmp.clone());
        d.folder_name = "mass-batch".into();
        let planfile = tmp.join("mass-plan.json");
        d.plan.save_new(&planfile).unwrap();
        let mut loaded = BatchDesigner::default();
        loaded.load(&planfile).unwrap();
        assert_eq!(
            loaded
                .plan
                .episodes
                .iter()
                .map(|c| c.mass_variant.unwrap().percent)
                .collect::<Vec<_>>(),
            vec![100, 100, 75, 125, 75, 125]
        );
        d.start().unwrap();
        let ctx = egui::Context::default();
        finish(&mut d, &ctx);
        assert!(d.status.as_ref().unwrap().0, "{:?}", d.status);
        let (dataset, total, unique) = d.completed.as_ref().unwrap();
        assert_eq!((*total, *unique), (6, 6));
        let manifest: serde_json::Value =
            serde_json::from_slice(&std::fs::read(dataset.join("manifest.json")).unwrap()).unwrap();
        let entries = manifest["episodes"].as_array().unwrap();
        let mut by_family = std::collections::BTreeMap::new();
        for c in &d.plan.episodes {
            let e = entries.iter().find(|e| e["id"] == c.id).unwrap();
            let percent = c.mass_variant.unwrap().percent;
            assert_eq!(e["mass_variant"]["percent"], percent);
            assert_eq!(e["mass_variant"]["body_id"], id.to_string());
            assert_eq!(e["actual_transitions"], 479);
            assert_eq!(e["outcome"], "complete");
            let base = entries
                .iter()
                .find(|b| b["family"] == c.family && b["mass_variant"]["percent"] == 100)
                .unwrap();
            assert_eq!(e["authored_settings_sha256"], base["settings_sha256"]);
            assert_eq!(e["timeline_sha256"], base["timeline_sha256"]);
            let csv = std::fs::read_to_string(dataset.join(e["output"].as_str().unwrap())).unwrap();
            if percent != 100 || c.family == "test-weave" {
                let suffix = match percent {
                    75 => "light",
                    100 => "middle",
                    125 => "heavy",
                    _ => unreachable!(),
                };
                let expected = std::fs::read_to_string(
                    root.join("dataset")
                        .join(format!("{}-{suffix}.csv", c.family)),
                )
                .unwrap();
                assert_eq!(
                    csv, expected,
                    "{} mass variant differs from independently authored settings",
                    c.id
                );
            }
            let header = csv.lines().next().unwrap().split(',').collect::<Vec<_>>();
            let q = header
                .iter()
                .position(|v| *v == "obs_encoder_01_position")
                .unwrap();
            let mass = header
                .iter()
                .position(|v| *v == "meta_body_03_mass_kg")
                .unwrap();
            let values = csv
                .lines()
                .skip(1)
                .map(|row| {
                    let cols = row.split(',').collect::<Vec<_>>();
                    assert!(
                        (cols[mass].parse::<f64>().unwrap() - 0.1 * f64::from(percent) / 100.0)
                            .abs()
                            < 1e-10
                    );
                    cols[q].parse::<f64>().unwrap()
                })
                .collect::<Vec<_>>();
            by_family.insert((c.family.clone(), percent), values);
        }
        for family in ["train-sweep", "test-weave"] {
            let light = &by_family[&(family.into(), 75)];
            let heavy = &by_family[&(family.into(), 125)];
            let difference = light
                .iter()
                .zip(heavy)
                .map(|(a, b)| {
                    ((a - b + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                        - std::f64::consts::PI)
                        .abs()
                })
                .fold(0_f64, f64::max);
            assert!(difference > std::f64::consts::TAU / 4096.);
            println!(
                "{family}: 75g vs 125g, proximal response differs {:.3} degrees",
                difference.to_degrees()
            );
        }
        let result = train(
            dataset,
            TrainingSpec {
                joint: 1,
                coordinate: Coordinate::Rotary,
                companion: Some(2),
                horizon_ticks: 6,
            },
            None,
            &TrainingControl::default(),
        )
        .unwrap();
        assert!(result.scores.3 > 0);
        // Explicitly saved equivalent mass is deduped, even with a different label.
        let mut duplicate = d.plan.clone();
        let mut alias = duplicate.episodes[0].clone();
        alias.id = "same-light".into();
        alias.settings = root.join("settings-light.json");
        alias.mass_variant = None;
        duplicate.episodes.push(alias);
        assert_eq!(
            training_batch::run_plan(
                &duplicate,
                Path::new("."),
                &tmp.join("duplicates"),
                &BatchControl::default()
            )
            .unwrap(),
            (7, 6)
        );
        // Same authored motion cannot cross splits after changing the mass.
        let mut bad = d.plan.clone();
        bad.episodes[2].family = "renamed".into();
        bad.episodes[2].split = Split::Test;
        let output = tmp.join("leak");
        assert!(
            training_batch::run_plan(&bad, Path::new("."), &output, &BatchControl::default())
                .unwrap_err()
                .contains("Identical authored timeline")
        );
        assert!(!output.exists());
        let mut bad = d.plan.clone();
        bad.episodes[2].mass_variant = Some(MassVariant {
            body_id: fixed,
            percent: 75,
        });
        assert!(
            training_batch::run_plan(&bad, Path::new("."), &output, &BatchControl::default())
                .unwrap_err()
                .contains("grounded")
        );
        assert!(!output.exists());
        for (path, original) in base_files.iter().zip(originals) {
            assert_eq!(std::fs::read(path).unwrap(), original);
        }
        std::fs::remove_dir_all(tmp).unwrap();
    }

    #[test]
    #[ignore = "requires generated coupled load benchmark"]
    fn desktop_tempo_variants_generate_and_guard_real_saved_motion() {
        use crate::training_baseline::{Coordinate, TrainingControl, TrainingSpec, train};
        use mecha_application::{native_assembly::read_saved, position_timeline::PositionTimeline};
        let root = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_BATCH_ROOT")
                .expect("Set generated benchmark directory"),
        );
        let tmp =
            std::env::temp_dir().join(format!("mecha-tempo-variants-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&tmp).unwrap();
        let mut d = BatchDesigner::default();
        d.load(&root.join("plan.json")).unwrap();
        let train_case = d
            .plan
            .episodes
            .iter()
            .find(|c| c.id == "train-sweep-light")
            .unwrap()
            .clone();
        let test_case = d
            .plan
            .episodes
            .iter()
            .find(|c| c.id == "test-weave-middle")
            .unwrap()
            .clone();
        d.plan.episodes = vec![train_case, test_case];
        d.add_tempos(0);
        d.add_tempos(1);
        assert_eq!(d.plan.episodes.len(), 6);
        d.parent = Some(tmp.clone());
        d.folder_name = "tempo-batch".into();
        let planfile = tmp.join("tempo-plan.json");
        d.plan.save_new(&planfile).unwrap();
        let mut loaded = BatchDesigner::default();
        loaded.load(&planfile).unwrap();
        assert_eq!(
            loaded
                .plan
                .episodes
                .iter()
                .map(|c| c.tempo_percent)
                .collect::<Vec<_>>(),
            vec![100, 100, 75, 125, 75, 125]
        );
        d.start().unwrap();
        let ctx = egui::Context::default();
        finish(&mut d, &ctx);
        assert!(d.status.as_ref().unwrap().0, "{:?}", d.status);
        let (dataset, total, unique) = d.completed.as_ref().unwrap();
        assert_eq!((*total, *unique), (6, 6));
        let dataset = dataset.clone();
        let manifest: serde_json::Value =
            serde_json::from_slice(&std::fs::read(dataset.join("manifest.json")).unwrap()).unwrap();
        let entries = manifest["episodes"].as_array().unwrap();
        for c in &d.plan.episodes {
            let entry = entries.iter().find(|e| e["id"] == c.id).unwrap();
            let expected = (480 * 100 / c.tempo_percent - 1) as u64;
            assert_eq!(entry["actual_transitions"].as_u64(), Some(expected));
            assert_eq!(entry["outcome"], "complete");
            let csv =
                std::fs::read_to_string(dataset.join(entry["output"].as_str().unwrap())).unwrap();
            assert_eq!(csv.lines().count(), expected as usize + 1);
            let base = d
                .plan
                .episodes
                .iter()
                .find(|b| b.family == c.family && b.tempo_percent == 100)
                .unwrap();
            let base_entry = entries.iter().find(|e| e["id"] == base.id).unwrap();
            let base_csv =
                std::fs::read_to_string(dataset.join(base_entry["output"].as_str().unwrap()))
                    .unwrap();
            if c.tempo_percent == 100 {
                assert!(entry.get("tempo_percent").is_none());
                assert_eq!(
                    csv,
                    std::fs::read_to_string(
                        root.join("dataset").join(entry["output"].as_str().unwrap())
                    )
                    .unwrap()
                );
            } else {
                assert_eq!(entry["tempo_percent"], c.tempo_percent);
                assert_eq!(
                    entry["authored_timeline_sha256"],
                    base_entry["timeline_sha256"]
                );
                assert_ne!(entry["timeline_sha256"], base_entry["timeline_sha256"]);
                let cols = csv.lines().next().unwrap().split(',').collect::<Vec<_>>();
                let index = |n: &str| cols.iter().position(|x| *x == n).unwrap();
                let last = csv.lines().last().unwrap().split(',').collect::<Vec<_>>();
                let base_last = base_csv
                    .lines()
                    .last()
                    .unwrap()
                    .split(',')
                    .collect::<Vec<_>>();
                for j in ["01", "02"] {
                    let k = index(&format!("action_position_joint_{j}_target_rad"));
                    assert_eq!(last[k], base_last[k]);
                }
                let q = index("obs_encoder_01_position");
                let rows = csv.lines().skip(1).collect::<Vec<_>>();
                let base_rows = base_csv.lines().skip(1).collect::<Vec<_>>();
                let max_difference = (15..=450)
                    .step_by(15)
                    .map(|t| {
                        let p = base_rows[t - 1]
                            .split(',')
                            .nth(q)
                            .unwrap()
                            .parse::<f64>()
                            .unwrap();
                        let mapped = t * 100 / c.tempo_percent as usize;
                        let v = rows[mapped - 1]
                            .split(',')
                            .nth(q)
                            .unwrap()
                            .parse::<f64>()
                            .unwrap();
                        ((p - v + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                            - std::f64::consts::PI)
                            .abs()
                    })
                    .fold(0_f64, f64::max);
                assert!(
                    max_difference > std::f64::consts::TAU / 4096.,
                    "No measurable motion change for {}",
                    c.id
                );
                println!(
                    "{} {}%: {} transitions, matched-phase response differs {:.3} deg",
                    c.id,
                    c.tempo_percent,
                    expected,
                    max_difference.to_degrees()
                );
            }
        }
        let result = train(
            &dataset,
            TrainingSpec {
                joint: 1,
                coordinate: Coordinate::Rotary,
                companion: Some(2),
                horizon_ticks: 6,
            },
            None,
            &TrainingControl::default(),
        )
        .unwrap();
        result.save_model(&tmp.join("tempo-model.json")).unwrap();
        assert!(result.scores.3 > 0);
        // A renamed variant of the same original timeline may not cross split.
        let mut bad = d.plan.clone();
        bad.episodes[2].family = "renamed".into();
        bad.episodes[2].split = Split::Test;
        let output = tmp.join("leak");
        let error =
            training_batch::run_plan(&bad, Path::new("."), &output, &BatchControl::default())
                .unwrap_err();
        assert!(error.contains("Identical authored timeline"), "{error}");
        assert!(!output.exists());
        // Even a separately saved pre-scaled copy matching an effective
        // training trajectory cannot enter the held-out split.
        let input = read_saved(&d.plan.project, None, 0.1).unwrap();
        let authored = PositionTimeline::load(&input, &d.plan.episodes[0].timeline).unwrap();
        let retimed = authored.retimed(&input, 75).unwrap();
        let alias = tmp.join("pre-scaled.json");
        retimed.save_new(&input, &alias).unwrap();
        let mut bad = d.plan.clone();
        let mut alias_case = bad.episodes[0].clone();
        alias_case.id = "alias".into();
        alias_case.family = "renamed-alias".into();
        alias_case.split = Split::Test;
        alias_case.timeline = alias;
        alias_case.tempo_percent = 100;
        bad.episodes.push(alias_case);
        let output = tmp.join("alias-leak");
        let error =
            training_batch::run_plan(&bad, Path::new("."), &output, &BatchControl::default())
                .unwrap_err();
        assert!(error.contains("Identical authored timeline"), "{error}");
        assert!(!output.exists());
        std::fs::remove_dir_all(tmp).unwrap();
    }

    #[test]
    fn draft_duplicate_keeps_family_split_and_requires_new_trainable_output() {
        let dir = std::env::temp_dir().join(format!("mecha-batch-draft-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let mut d = BatchDesigner::default();
        assert!(d.output().is_err());
        d.parent = Some(dir.clone());
        d.plan.project = dir.join("assembly.json");
        d.plan.sensors = dir.join("sensors.json");
        d.add_case(None);
        d.plan.episodes[0].settings = dir.join("settings.json");
        d.plan.episodes[0].timeline = dir.join("timeline.json");
        d.add_case(Some(0));
        assert_ne!(d.plan.episodes[0].id, d.plan.episodes[1].id);
        assert_eq!(d.plan.episodes[0].family, d.plan.episodes[1].family);
        assert_eq!(d.plan.episodes[0].split, d.plan.episodes[1].split);
        assert_eq!(d.plan.episodes[0].timeline, d.plan.episodes[1].timeline);
        d.plan.episodes[1].split = Split::Test;
        assert!(d.output().is_err());
        d.plan.episodes[1].family = "held-out".into();
        assert!(d.output().is_ok()); // full normalized timeline check is worker-side
        std::fs::create_dir(d.output().unwrap()).unwrap();
        assert!(d.output().is_err());
        d.folder_name = "../escape".into();
        assert!(d.output().is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }

    fn finish(d: &mut BatchDesigner, ctx: &egui::Context) {
        let deadline = Instant::now() + Duration::from_secs(90);
        loop {
            d.poll();
            let mut frame = ctx.run_ui(egui::RawInput::default(), |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    let _ = d.draw(ui, true);
                });
            });
            frame.textures_delta.clear();
            if !d.busy() {
                break;
            }
            assert!(Instant::now() < deadline, "batch generation timed out");
            std::thread::sleep(Duration::from_millis(15));
        }
    }

    #[test]
    #[ignore = "requires the generated 16-episode saved coupled load benchmark"]
    fn desktop_designer_generates_real_training_batch() {
        let root = PathBuf::from(
            std::env::var_os("MECHALAB_DESKTOP_TRAINING_BATCH_ROOT")
                .expect("Set generated benchmark directory"),
        );
        let tmp =
            std::env::temp_dir().join(format!("mecha-batch-designer-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&tmp).unwrap();
        let mut d = BatchDesigner::default();
        d.load(&root.join("plan.json")).unwrap();
        assert_eq!(d.plan.episodes.len(), 16);
        d.parent = Some(tmp.clone());
        d.folder_name = "desktop-dataset".into();
        let saved = tmp.join("reusable-plan.json");
        d.plan.save_new(&saved).unwrap();
        assert!(d.plan.save_new(&saved).is_err());
        let mut regenerated = BatchDesigner::default();
        regenerated.load(&saved).unwrap();
        assert_eq!(regenerated.plan.project, d.plan.project);
        assert_eq!(regenerated.plan.episodes.len(), 16);
        d.start().unwrap();
        assert!(d.start().is_err());
        let ctx = egui::Context::default();
        finish(&mut d, &ctx);
        assert!(d.status.as_ref().unwrap().0, "{:?}", d.status);
        let (dataset, total, unique) = d.completed.as_ref().unwrap();
        assert_eq!((*total, *unique), (16, 16));
        let dataset = dataset.clone();
        let old: serde_json::Value =
            serde_json::from_slice(&std::fs::read(root.join("dataset/manifest.json")).unwrap())
                .unwrap();
        let new: serde_json::Value =
            serde_json::from_slice(&std::fs::read(dataset.join("manifest.json")).unwrap()).unwrap();
        assert_eq!(new["source_sha256"], old["source_sha256"]);
        assert_eq!(new["sensor_sha256"], old["sensor_sha256"]);
        for (a, b) in old["episodes"]
            .as_array()
            .unwrap()
            .iter()
            .zip(new["episodes"].as_array().unwrap())
        {
            for key in [
                "id",
                "family",
                "split",
                "source_sha256",
                "settings_sha256",
                "timeline_sha256",
                "input_identity_sha256",
                "dataset_sha256",
                "output",
                "actual_transitions",
            ] {
                assert_eq!(a[key], b[key], "{key}");
            }
            let file = b["output"].as_str().unwrap();
            assert_eq!(
                std::fs::read(root.join("dataset").join(file)).unwrap(),
                std::fs::read(dataset.join(file)).unwrap()
            );
        }
        assert!(d.start().is_err()); // completed data is not overwritten
        // Same normalized timeline, different settings and a different family
        // still cannot cross splits; fail before creating an output directory.
        let mut bad = d.plan.clone();
        bad.episodes[1].family = "renamed-motion".into();
        bad.episodes[1].split = Split::Test;
        let invalid = tmp.join("invalid");
        let error =
            training_batch::run_plan(&bad, Path::new("."), &invalid, &BatchControl::default())
                .unwrap_err();
        assert!(error.contains("Identical authored timeline"), "{error}");
        assert!(!invalid.exists());
        d.folder_name = "cancelled-dataset".into();
        d.start().unwrap();
        d.job.as_ref().unwrap().control.cancel();
        finish(&mut d, &ctx);
        assert!(!tmp.join("cancelled-dataset/manifest.json").exists());
        assert_eq!(d.completed.as_ref().unwrap().0, dataset);
        let verification = tmp.join("trained");
        std::fs::create_dir(&verification).unwrap();
        let report = crate::training_workbench::check_fixture_training(&dataset, &verification);
        let reference: serde_json::Value =
            serde_json::from_slice(&std::fs::read(root.join("coupled-1-6.json")).unwrap()).unwrap();
        // Path provenance differs; the actual training inputs and metrics do not.
        assert_eq!(report["model"], reference["model"]);
        assert_eq!(report["test"], reference["test"]);
        assert_eq!(report["per_family"], reference["per_family"]);
        println!(
            "Desktop designer generated 16 byte-identical native datasets, and desktop training reproduced previous coefficients and scores"
        );
        std::fs::remove_dir_all(tmp).unwrap();
    }
}
