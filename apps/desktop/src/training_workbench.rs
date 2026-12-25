//! Desktop interface to the same bounded native CPU forecaster as the CLI.
use eframe::egui::{self, Color32};
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        mpsc::{self, Receiver, TryRecvError},
    },
    time::Duration,
};

use crate::training_baseline::{
    BatchInfo, Coordinate, TrainingControl, TrainingResult, TrainingSpec, inspect_batch, train,
};

struct Job {
    receiver: Receiver<Result<TrainingResult, String>>,
    control: Arc<TrainingControl>,
}

#[derive(Default)]
pub(crate) struct TrainingWorkbench {
    pub open: bool,
    batch: Option<(PathBuf, BatchInfo)>,
    target: usize,
    companion: Option<usize>,
    horizon: usize,
    job: Option<Job>,
    result: Option<TrainingResult>,
    status: Option<(bool, String)>,
    designer: crate::batch_designer::BatchDesigner,
    articulated: crate::articulated_training_panel::ArticulatedTrainingPanel,
}
impl Drop for TrainingWorkbench {
    fn drop(&mut self) {
        if let Some(job) = &self.job {
            job.control.cancel();
        }
    }
}
impl TrainingWorkbench {
    fn select(&mut self, path: PathBuf) -> Result<(), String> {
        if self.job.is_some() {
            return Err("Wait for the current training worker.".into());
        }
        match inspect_batch(&path) {
            Ok(info) => {
                self.target = info.choices[0].index;
                self.companion = None;
                self.horizon = 6;
                self.batch = Some((path, info));
                self.status = Some((
                    true,
                    "Batch selected. All CSVs will be validated when training starts.".into(),
                ));
                Ok(())
            }
            Err(e) => {
                self.batch = None;
                self.status = Some((false, format!("Batch not selected: {e}")));
                Err(e)
            }
        }
    }
    fn spec(&self) -> Result<TrainingSpec, String> {
        let (_, info) = self
            .batch
            .as_ref()
            .ok_or("Choose a completed batch folder.")?;
        let target = info
            .choices
            .iter()
            .find(|c| c.index == self.target)
            .ok_or("Select an encoder joint.")?;
        if self.companion.is_some_and(|other| {
            target.coordinate != Coordinate::Rotary
                || other == target.index
                || !info
                    .choices
                    .iter()
                    .any(|c| c.index == other && c.coordinate == Coordinate::Rotary)
        }) {
            return Err("Companion must be a different rotary encoder.".into());
        }
        if ![1, 6, 24].contains(&self.horizon) {
            return Err("Choose a supported forecast horizon.".into());
        }
        Ok(TrainingSpec {
            joint: target.index,
            coordinate: target.coordinate,
            companion: self.companion,
            horizon_ticks: self.horizon,
        })
    }
    fn start(&mut self) -> Result<(), String> {
        if self.job.is_some() || self.designer.busy() || self.articulated.busy() {
            return Err("A training or dataset worker is already active.".into());
        }
        let spec = self.spec()?;
        let (dir, info) = self.batch.as_ref().unwrap();
        let dir = dir.clone();
        let sha = info.manifest_sha256.clone();
        let control = Arc::new(TrainingControl::default());
        let worker_control = control.clone();
        let (tx, rx) = mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("mechalab-movement-trainer".into())
            .spawn(move || {
                let result = train(&dir, spec, Some(&sha), &worker_control);
                let _ = tx.send(result);
            })
            .map_err(|e| format!("Could not start training worker: {e}"))?;
        self.job = Some(Job {
            receiver: rx,
            control,
        });
        self.status = Some((
            true,
            "CPU training started. No files are written until you save.".into(),
        ));
        Ok(())
    }
    fn cancel(&mut self) {
        if let Some(job) = &self.job {
            job.control.cancel();
            self.status = Some((
                true,
                "Cancelling after the current phase; previous result retained.".into(),
            ));
        }
    }
    fn poll(&mut self) {
        let Some(job) = &self.job else { return };
        let result = match job.receiver.try_recv() {
            Ok(result) => result,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => {
                Err("Training worker stopped before producing a result.".into())
            }
        };
        let cancelled = job.control.is_cancelled();
        self.job = None;
        if cancelled {
            self.status = Some((
                true,
                "Training cancelled. No files written; previous result retained.".into(),
            ));
            return;
        }
        match result {
            Ok(result) => {
                self.result = Some(result);
                self.status = Some((
                    true,
                    "Training and held-out evaluation complete. Save report and/or frozen model."
                        .into(),
                ));
            }
            Err(e) => {
                self.status = Some((
                    false,
                    format!("Training failed: {e}. Previous result retained."),
                ))
            }
        }
    }
    fn save(&mut self, path: &Path, model: bool) -> Result<(), String> {
        let result = self.result.as_ref().ok_or("Train a model first.")?;
        let saved = if model {
            result.save_model(path)
        } else {
            result.save_report(path)
        };
        self.status = Some(match &saved {
            Ok(()) => (
                true,
                if model {
                    "Saved frozen model. Load it in Assembly Physics → Movement prediction.".into()
                } else {
                    "Saved full training and held-out evaluation report.".into()
                },
            ),
            Err(e) => (false, format!("Nothing overwritten: {e}")),
        });
        saved
    }
    pub fn draw(&mut self, ctx: &egui::Context) {
        self.poll();
        self.designer.poll();
        self.articulated.poll();
        if self.job.is_some() || self.designer.busy() || self.articulated.busy() {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
        if !self.open {
            return;
        }
        let mut open = self.open;
        egui::Window::new("Movement Training")
            .open(&mut open)
            .default_width(560.)
            .vscroll(true)
            .show(ctx, |ui| {
                self.draw_content(ui);
            });
        self.open = open;
    }
    fn draw_content(&mut self, ui: &mut egui::Ui) {
        ui.heading("Train movement forecasts");
        ui.weak("CPU-only simulated sensor readouts. Use a completed MechaLab episode batch with separate training and held-out families. Predictions are not motor commands.");
        self.articulated.draw(ui, self.job.is_none() && !self.designer.busy());
        ui.separator();
        ui.heading("Original solver training (V1)");
        if let Some(path) = self.designer.draw(ui, self.job.is_none() && !self.articulated.busy()) {
            let _ = self.select(path);
        }
        ui.separator();
        ui.heading("2. Select batch & train");
        let busy = self.job.is_some() || self.designer.busy() || self.articulated.busy();
        ui.add_enabled_ui(!busy, |ui| {
            if ui.button("Choose completed batch folder…").clicked()
                && let Some(path) = rfd::FileDialog::new().pick_folder()
            {
                let _ = self.select(path);
            }
            if let Some((path, info)) = &self.batch {
                ui.label(path.display().to_string());
                ui.weak(format!("Saved CAD SHA-256: {}", info.source));
                ui.label(format!(
                    "{} training · {} validation · {} held-out test episodes",
                    info.split_counts[0], info.split_counts[1], info.split_counts[2]
                ));
                let selected = info.choices.iter().find(|c| c.index == self.target);
                let label = selected.map_or("Select joint".into(), |c| {
                    format!("{}: {} ({})", c.index, c.name, c.coordinate.unit())
                });
                let previous = self.target;
                egui::ComboBox::from_id_salt("training_target_joint")
                    .selected_text(label)
                    .show_ui(ui, |ui| {
                        for c in &info.choices {
                            ui.selectable_value(
                                &mut self.target,
                                c.index,
                                format!("{}: {} ({})", c.index, c.name, c.coordinate.unit()),
                            );
                        }
                    });
                if previous != self.target {
                    self.companion = None;
                }
                if info
                    .choices
                    .iter()
                    .any(|c| c.index == self.target && c.coordinate == Coordinate::Rotary)
                {
                    egui::ComboBox::from_id_salt("training_companion_joint")
                        .selected_text(self.companion.map_or("Independent model".into(), |j| {
                            format!("Coupled context: joint {j}")
                        }))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.companion, None, "Independent model");
                            for c in info.choices.iter().filter(|c| {
                                c.index != self.target && c.coordinate == Coordinate::Rotary
                            }) {
                                ui.selectable_value(
                                    &mut self.companion,
                                    Some(c.index),
                                    format!("{}: {}", c.index, c.name),
                                );
                            }
                        });
                }
                ui.horizontal(|ui| {
                    ui.label("Forecast horizon");
                    for (h, label) in [(1, "4.17 ms"), (6, "25 ms"), (24, "100 ms")] {
                        ui.selectable_value(&mut self.horizon, h, label);
                    }
                });
            }
            if ui
                .add_enabled(
                    self.spec().is_ok(),
                    egui::Button::new("Train & evaluate on CPU"),
                )
                .clicked()
            {
                if let Err(e) = self.start() {
                    self.status = Some((false, e));
                }
            }
        });
        if let Some(job) = &self.job {
            let (stage, done, total) = job.control.progress();
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(stage);
            });
            if total > 0 {
                ui.add(
                    egui::ProgressBar::new((done as f32 / total as f32).clamp(0., 1.))
                        .text(format!("{} / {}", done.min(total), total)),
                );
            }
            ui.weak("Closing this panel keeps the worker running. Cancel discards its result after the current phase.");
            if ui
                .add_enabled(
                    !job.control.is_cancelled(),
                    egui::Button::new("Cancel training"),
                )
                .clicked()
            {
                self.cancel();
            }
        }
        if let Some((ok, msg)) = &self.status {
            ui.colored_label(
                if *ok {
                    Color32::LIGHT_GREEN
                } else {
                    Color32::LIGHT_RED
                },
                msg,
            );
        }
        if self.result.is_some() {
            ui.separator();
            self.draw_result(ui);
            ui.horizontal_wrapped(|ui| {
                if ui.button("Save evaluation report…").clicked()
                    && let Some(path) = rfd::FileDialog::new()
                        .add_filter("JSON", &["json"])
                        .set_file_name("movement-report.json")
                        .save_file()
                {
                    let _ = self.save(&path, false);
                }
                if ui.button("Save frozen model…").clicked()
                    && let Some(path) = rfd::FileDialog::new()
                        .add_filter("JSON", &["json"])
                        .set_file_name("movement-model.json")
                        .save_file()
                {
                    let _ = self.save(&path, true);
                }
            });
            ui.weak("Save the previous result before replacing it with a successful new fit.");
        }
    }
    fn draw_result(&self, ui: &mut egui::Ui) {
        let Some(result) = &self.result else { return };
        let r = &result.report;
        let (factor, unit, key) = if r["position_unit"] == "rad" {
            (180. / std::f64::consts::PI, "°", "rad")
        } else {
            (1000., " mm", "m")
        };
        let score = |v: &serde_json::Value, name: &str| {
            v[format!("{name}_rmse_{key}")]
                .as_f64()
                .map_or("—".into(), |x| format!("{:.3}{unit}", x * factor))
        };
        ui.strong(format!(
            "Latest completed model: joint {} · {:.1} ms · {}",
            r["joint_index"],
            r["horizon_seconds"].as_f64().unwrap_or(0.) * 1000.,
            if r.get("companion_joint_index").is_some() {
                format!("context joint {}", r["companion_joint_index"])
            } else {
                "independent".into()
            }
        ));
        ui.weak(format!(
            "CAD SHA-256: {}",
            r["source_sha256"].as_str().unwrap_or("unknown")
        ));
        ui.weak("Moving endpoint RMSE. Lower is better. Held-out windows are correlated simulation measurements, not physical trials.");
        egui::Grid::new("movement_training_results")
            .striped(true)
            .show(ui, |ui| {
                for title in [
                    "Split",
                    "Windows",
                    "Guarded",
                    "Raw",
                    "Velocity",
                    "Carry last",
                    "Fallbacks",
                ] {
                    ui.strong(title);
                }
                ui.end_row();
                for split in ["training", "validation", "test"] {
                    let v = &r[split]["moving"];
                    ui.label(split);
                    ui.label(v["samples"].to_string());
                    ui.label(score(v, "guarded"));
                    ui.label(score(v, "model"));
                    ui.label(score(v, "constant_velocity"));
                    ui.label(score(v, "carry_last"));
                    ui.label(v["fallback_samples"].to_string());
                    ui.end_row();
                }
            });
        ui.collapsing("Per-family results", |ui| {
            egui::Grid::new("movement_training_families")
                .striped(true)
                .show(ui, |ui| {
                    for title in ["Family", "Split", "Guarded", "Velocity", "Fallbacks"] {
                        ui.strong(title);
                    }
                    ui.end_row();
                    if let Some(families) = r["per_family"].as_array() {
                        for f in families {
                            let v = &f["metrics"]["moving"];
                            ui.label(f["family"].as_str().unwrap_or("?"));
                            ui.label(f["split"].as_str().unwrap_or("?"));
                            ui.label(score(v, "guarded"));
                            ui.label(score(v, "constant_velocity"));
                            ui.label(v["fallback_samples"].to_string());
                            ui.end_row();
                        }
                    }
                });
        });
    }
}

#[cfg(test)]
pub(crate) fn check_fixture_training(batch: &Path, output: &Path) -> serde_json::Value {
    use crate::training_baseline::run_coupled;
    let mut panel = TrainingWorkbench::default();
    panel.open = true;
    panel.select(batch.to_path_buf()).unwrap();
    assert_eq!(panel.batch.as_ref().unwrap().1.split_counts, [8, 2, 6]);
    panel.target = 1;
    panel.companion = Some(2);
    panel.horizon = 6;
    panel.start().unwrap();
    assert!(panel.start().is_err());
    let ctx = egui::Context::default();
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    loop {
        let mut frame = ctx.run_ui(egui::RawInput::default(), |ui| panel.draw(ui.ctx()));
        frame.textures_delta.clear();
        if panel.job.is_none() {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "training worker timed out"
        );
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(panel.status.as_ref().unwrap().0, "{:?}", panel.status);
    let report = output.join("desktop-report.json");
    let model = output.join("desktop-model.json");
    panel.save(&report, false).unwrap();
    panel.save(&model, true).unwrap();
    assert!(panel.save(&report, false).is_err());
    assert!(panel.save(&model, true).is_err());
    let cli_report = output.join("cli-report.json");
    run_coupled(batch, 1, 2, 6, &cli_report).unwrap();
    assert_eq!(
        std::fs::read(&report).unwrap(),
        std::fs::read(cli_report).unwrap()
    );
    let cli_model = output.join("cli-model.json");
    crate::training_baseline::freeze(&report, &cli_model).unwrap();
    assert_eq!(
        std::fs::read(&model).unwrap(),
        std::fs::read(cli_model).unwrap()
    );
    let previous = panel.result.as_ref().unwrap().report.clone();
    // Even if a fast worker finishes before the UI polls it, cancellation
    // discards that result. The last completed result is still saveable.
    panel.start().unwrap();
    panel.cancel();
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    while panel.job.is_some() {
        panel.poll();
        assert!(std::time::Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(panel.result.as_ref().unwrap().report, previous);
    // Editing a manifest between selection and training must not silently
    // train against different data. No episode read is needed for rejection.
    let changed = output.join("changed");
    std::fs::create_dir(&changed).unwrap();
    let mut manifest = std::fs::read(batch.join("manifest.json")).unwrap();
    std::fs::write(changed.join("manifest.json"), &manifest).unwrap();
    panel.select(changed.clone()).unwrap();
    manifest.push(b'\n');
    std::fs::write(changed.join("manifest.json"), &manifest).unwrap();
    panel.start().unwrap();
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    while panel.job.is_some() {
        panel.poll();
        assert!(std::time::Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(!panel.status.as_ref().unwrap().0);
    assert!(
        panel
            .status
            .as_ref()
            .unwrap()
            .1
            .contains("manifest changed")
    );
    assert_eq!(panel.result.as_ref().unwrap().report, previous);
    previous
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn selection_rejects_missing_incomplete_batch_and_cancelled_control() {
        let dir =
            std::env::temp_dir().join(format!("mecha-training-selection-{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&dir).unwrap();
        let mut panel = TrainingWorkbench::default();
        assert!(panel.select(dir.clone()).is_err());
        assert!(panel.start().is_err());
        let manifest = serde_json::json!({"version":1,"schema_version":1,"sample_rate_hz":240,
            "status":"complete","source_sha256":"a".repeat(64),"sensor_sha256":"b".repeat(64),
            "unique_dataset_count":0,"joint_contract":[],"episodes":[]});
        std::fs::write(
            dir.join("manifest.json"),
            serde_json::to_vec(&manifest).unwrap(),
        )
        .unwrap();
        assert!(panel.select(dir.clone()).is_err());
        assert!(panel.job.is_none() && panel.result.is_none());
        let control = TrainingControl::default();
        control.cancel();
        let err = train(
            &dir,
            TrainingSpec {
                joint: 1,
                coordinate: Coordinate::Rotary,
                companion: None,
                horizon_ticks: 6,
            },
            None,
            &control,
        )
        .err()
        .unwrap();
        assert!(err.contains("cancelled"));
        std::fs::remove_dir_all(dir).unwrap();
    }
}
