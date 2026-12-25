//! Retrospective, read-only desktop preview of frozen movement forecasts.
use eframe::egui::{self, Color32, Pos2, Rect, Stroke, Vec2};
use std::path::Path;

use crate::training_baseline::{
    ForecastReview, SavedArticulatedForecast, SavedForecast, SavedSharedForecast,
    SharedReplayContext, SavedImuForecast, ImuReviewProfile,
};

#[derive(Default)]
pub(crate) struct PredictionPanel {
    model: Option<LoadedForecast>,
    name: String,
    pub(crate) review: Option<ForecastReview>,
    selected: usize,
    context_selected: usize,
    imu_profile: Option<ImuReviewProfile>,
    status: Option<(bool, String)>,
}

enum LoadedForecast {
    Original(SavedForecast),
    Articulated(SavedArticulatedForecast),
    Shared(SavedSharedForecast),
    ImuAugmented(SavedImuForecast),
}
impl LoadedForecast {
    fn load(path: &Path) -> Result<Self, String> {
        match SavedForecast::load(path) {
            Ok(model) => Ok(Self::Original(model)),
            Err(original) => SavedArticulatedForecast::load(path)
                .map(Self::Articulated)
                .or_else(|articulated| {
                    SavedSharedForecast::load(path)
                        .map(Self::Shared)
                        .or_else(|shared| SavedImuForecast::load(path).map(Self::ImuAugmented)
                            .map_err(|imu| format!("Original: {original}; articulated: {articulated}; shared: {shared}; IMU augmented: {imu}")))
                }),
        }
    }
    fn source(&self) -> &str {
        match self {
            Self::Original(m) => m.source(),
            Self::Articulated(m) => m.source(),
            Self::Shared(m) => m.source(),
            Self::ImuAugmented(m) => m.source(),
        }
    }
    fn engine(&self) -> Option<&str> {
        match self {
            Self::Original(_) => None,
            Self::Articulated(m) => Some(m.engine()),
            Self::Shared(m) => Some(m.engine()),
            Self::ImuAugmented(m) => Some(m.engine()),
        }
    }
    fn describe(&self) -> String {
        match self {
            Self::Original(m) => m.describe(),
            Self::Articulated(m) => m.describe(),
            Self::Shared(m) => m.describe(),
            Self::ImuAugmented(m) => m.describe(),
        }
    }
    fn review(&self, trace: &str, profile: Option<&ImuReviewProfile>) -> Result<ForecastReview, String> {
        match self {
            Self::Original(m) => m.review(trace),
            Self::Articulated(m) => m.review(trace),
            Self::Shared(m) => m.review(trace),
            Self::ImuAugmented(m) => m.review(trace,profile),
        }
    }
}

pub(crate) enum Action {
    None,
    Load,
    ExportShared,
    ExportImu,
    LoadImuProfile,
    ApplyShared(SharedReplayContext, bool),
    SaveContext(SharedReplayContext),
    Evaluate,
    EvaluateMeasured,
}
impl PredictionPanel {
    pub(crate) fn invalidate(&mut self) {
        if self.review.take().is_some() {
            self.status = Some((true, "Recorded trace changed. Evaluate it again.".into()));
        }
        self.selected = 0;
    }
    pub(crate) fn load(&mut self, path: &Path) -> Result<(), String> {
        self.invalidate();
        self.model = None;
        self.context_selected = 0;
        self.imu_profile = None;
        self.name.clear();
        let result = LoadedForecast::load(path);
        match result {
            Ok(model) => {
                self.name = path
                    .file_name()
                    .map_or("Saved model".into(), |s| s.to_string_lossy().into_owned());
                self.model = Some(model);
                self.status = Some((
                    true,
                    "Model loaded. Evaluate a compatible recorded trace.".into(),
                ));
                Ok(())
            }
            Err(e) => {
                self.status = Some((false, format!("Model not loaded: {e}")));
                Err(e)
            }
        }
    }
    pub(crate) fn export_shared_from_study(
        &mut self,
        study: &Path,
        output: &Path,
    ) -> Result<(), String> {
        match crate::training_baseline::export_shared_forecast(study, output) {
            Ok(()) => self.load(output),
            Err(error) => {
                self.status = Some((false, format!("Shared model not exported: {error}")));
                Err(error)
            }
        }
    }

    pub(crate) fn export_imu_from_study(&mut self, study: &Path, output: &Path) -> Result<(), String> {
        match crate::training_baseline::export_imu_model(study, output) {
            Ok(()) => self.load(output),
            Err(e) => {
                self.status = Some((false, format!("Noise-trained model not exported: {e}")));
                Err(e)
            }
        }
    }

    pub(crate) fn load_imu_profile(&mut self, path: &Path) -> Result<(), String> {
        let result = ImuReviewProfile::load(path).and_then(|p| {
            match self.model.as_ref() {
                Some(LoadedForecast::ImuAugmented(m)) => m.validate_profile(&p)?,
                _ => return Err("Load a noise-trained forecast first.".into()),
            }
            Ok(p)
        });
        match result {
            Ok(p) => {
                self.invalidate();
                self.status = Some((true, format!("{}; evaluate again.", p.label())));
                self.imu_profile = Some(p);
                Ok(())
            }
            Err(e) => {
                self.status = Some((false, format!("Noise profile not changed: {e}")));
                Err(e)
            }
        }
    }

    pub(crate) fn evaluate(&mut self, trace: Result<&str, String>) -> Result<(), String> {
        self.invalidate();
        let result = trace.and_then(|s| {
            let model = self
                .model
                .as_ref()
                .ok_or("Load a saved forecast model first.")?;
            let description = match model {
                LoadedForecast::Shared(m) => Some(m.context_description(s)?),
                LoadedForecast::ImuAugmented(m) => Some(format!("{}; {}",m.context_description(s)?,self.imu_profile.as_ref().map_or("Ideal recorded IMU".into(),|p|p.label()))),
                _ => None,
            };
            Ok((model.review(s,self.imu_profile.as_ref())?, description))
        });
        match result {
            Ok((review, description)) => {
                self.selected = review.scored.saturating_sub(1);
                self.review = Some(review);
                self.status = Some((
                    true,
                    description.map_or(
                        "Recorded movement evaluated; simulation unchanged.".into(),
                        |d| format!("{d}. Simulation unchanged."),
                    ),
                ));
                Ok(())
            }
            Err(e) => {
                self.status = Some((false, format!("Preview unavailable: {e}")));
                Err(e)
            }
        }
    }

    pub(crate) fn evaluate_measured(&mut self, input: Result<(&str,&str),String>) -> Result<(),String> {
        self.invalidate();
        let result=input.and_then(|(labeled,measured)|{
            let Some(LoadedForecast::ImuAugmented(m))=self.model.as_ref() else {
                return Err("Load a noise-trained forecast first.".into());
            };
            let context=m.context_description(labeled)?;
            let (review,label)=m.review_measured(labeled,measured)?;
            Ok((review,format!("{context}; {label}; no second error injection.")))
        });
        match result {
            Ok((review,description))=>{
                self.selected=review.scored.saturating_sub(1);
                self.review=Some(review);
                self.status=Some((true,description));
                Ok(())
            }
            Err(e)=>{
                self.status=Some((false,format!("Measured review unavailable: {e}")));
                Err(e)
            }
        }
    }

    pub(crate) fn shared_context(&self, index: usize) -> Option<SharedReplayContext> {
        match self.model.as_ref() {
            Some(LoadedForecast::Shared(m)) => m.replay_context(index),
            Some(LoadedForecast::ImuAugmented(m)) => m.replay_context(index),
            _ => None,
        }
    }

    pub(crate) fn draw(
        &mut self,
        ui: &mut egui::Ui,
        can_evaluate: bool,
        source: Option<&str>,
        engine: Option<&str>,
        can_apply_context: bool,
        has_sensors: bool,
        has_measurements: bool,
    ) -> Action {
        let mut action = Action::None;
        ui.collapsing("Movement prediction (saved model)", |ui| {
            ui.weak("Read-only review of a paused simulation recording. Predictions never drive motors. Attach the model's IMU and encoders before replay. Shared models accept only their four exact trained settings.");
            let compatible = self.model.as_ref().is_some_and(|m| Some(m.source()) == source && m.engine()==engine);
            ui.horizontal_wrapped(|ui| {
                if ui.button("Load forecast model…").clicked() { action = Action::Load; }
                if ui.button("Export shared study model…").clicked() { action = Action::ExportShared; }
                if ui.button("Export noise-trained model…").clicked() { action = Action::ExportImu; }
                if ui.add_enabled(self.model.is_some(), egui::Button::new("Unload")).clicked() {
                    *self = Self::default();
                    action = Action::None;
                }
                if ui.add_enabled(can_evaluate && compatible, egui::Button::new("Evaluate recorded trace")).clicked() {
                    action = Action::Evaluate;
                }
            });
            if let Some(model) = &self.model {
                ui.strong(&self.name);
                ui.label(model.describe());
                if !compatible { ui.colored_label(Color32::YELLOW, "Load the exact saved CAD and solver profile used to train this model."); }
                else if !can_evaluate { ui.weak("Pause and record a complete compatible sensor trace from reset."); }
            }
            if matches!(self.model,Some(LoadedForecast::ImuAugmented(_))) {
                ui.weak("Noise-trained model: review ideal recordings or apply explicit synthetic errors in memory. The original recording never changes.");
                ui.horizontal_wrapped(|ui|{
                    if ui.button("Load synthetic IMU profile…").clicked(){action=Action::LoadImuProfile;}
                    if ui.add_enabled(self.imu_profile.is_some(),egui::Button::new("Use ideal IMU")).clicked(){
                        self.imu_profile=None;
                        self.invalidate();
                    }
                });
                ui.label(self.imu_profile.as_ref().map_or("Ideal recorded IMU (no synthetic error)".into(),|p|p.label()));
                if ui.add_enabled(can_evaluate&&compatible&&has_measurements,egui::Button::new("Evaluate measured recording")).clicked(){action=Action::EvaluateMeasured;}
                ui.weak("Measured review uses the recorded IMU values; any selected synthetic preview profile is ignored. No errors are applied twice.");
            }
            if matches!(self.model,Some(LoadedForecast::Shared(_)|LoadedForecast::ImuAugmented(_))) {
                let context=self.shared_context(self.context_selected);
                let label=context.as_ref().map_or("Select trained settings".into(),|c|c.label());
                egui::ComboBox::from_id_salt("shared_replay_context").selected_text(label).show_ui(ui,|ui|{
                    for i in 0..4 {
                        if let Some(c)=self.shared_context(i) {ui.selectable_value(&mut self.context_selected,i,c.label());}
                    }
                });
                if let Some(c)=self.shared_context(self.context_selected){
                    let same_cad=self.model.as_ref().is_some_and(|m|Some(m.source())==source);
                    ui.horizontal_wrapped(|ui|{
                        if ui.add_enabled(can_apply_context&&same_cad&&has_sensors,egui::Button::new("Apply context & keep sensors")).clicked(){action=Action::ApplyShared(c.clone(),false);}
                        if ui.add_enabled(can_apply_context&&same_cad,egui::Button::new("Apply context with sensor file…")).clicked(){action=Action::ApplyShared(c.clone(),true);}
                        if ui.button("Save context settings…").clicked(){action=Action::SaveContext(c);}
                    });
                    ui.weak("Applying resets the paused run to tick 0, disconnects drives, and retains a valid captured timeline. Export the current recording first. Exact matching sensors are required. Play explicitly to start.");
                }
            }
            if let Some((ok,msg)) = &self.status {
                ui.colored_label(if *ok { Color32::LIGHT_GREEN } else { Color32::LIGHT_RED }, msg);
            }
            if compatible && can_evaluate { self.draw_review(ui); }
        });
        action
    }

    pub(crate) fn draw_review(&mut self, ui: &mut egui::Ui) {
        let Some(review) = &self.review else { return };
        let (factor, unit) = if review.position_unit == "rad" {
            (180. / std::f64::consts::PI, "°")
        } else {
            (1000., " mm")
        };
        ui.label(format!(
            "Joint {}{} • {:.1} ms ahead",
            review.target_joint,
            review
                .companion_joint
                .map_or(String::new(), |j| format!(" (context joint {j})")),
            review.horizon_ticks as f64 / 240. * 1e3
        ));
        ui.horizontal_wrapped(|ui| {
            ui.strong(format!("{} predictions", review.points.len()));
            ui.label(format!(
                "{} measured endpoints · {} not yet measured",
                review.scored,
                review.points.len() - review.scored
            ));
            ui.label(format!("{} range fallbacks", review.fallback_count));
        });
        if let Some(rmse) = review.moving_rmse {
            ui.label(format!(
                "Recorded moving-window RMSE: {:.3}{unit} ({} windows)",
                rmse * factor,
                review.moving_scored
            ));
        } else {
            ui.weak("No measured moving endpoint yet.");
        }
        ui.weak(format!(
            "Displacement from each origin ({unit}); rotary values are shortest arcs, not turns."
        ));
        draw_chart(ui, review, factor, self.selected);
        if !review.points.is_empty() {
            ui.add(
                egui::Slider::new(&mut self.selected, 0..=review.points.len() - 1)
                    .text("Inspect origin #"),
            );
            let p = &review.points[self.selected];
            let measured = p.actual_delta.map_or("Not recorded".into(), |v| {
                format!("{:.3}{unit}", v * factor)
            });
            let error = p
                .error
                .map_or("Not scored".into(), |v| format!("{:.3}{unit}", v * factor));
            egui::Grid::new("prediction_selected_origin")
                .num_columns(2)
                .show(ui, |ui| {
                    for (label, value) in [
                        (
                            "Origin → endpoint tick",
                            format!("{} → {}", p.origin_tick, p.endpoint_tick),
                        ),
                        ("Origin position", format!("{:.3}{unit}", p.origin * factor)),
                        (
                            "Raw prediction",
                            format!("{:.3}{unit}", p.raw_delta * factor),
                        ),
                        (
                            "Guarded prediction",
                            format!("{:.3}{unit}", p.guarded_delta * factor),
                        ),
                        ("Measured displacement", measured),
                        ("Signed endpoint error", error),
                        (
                            "Prediction source",
                            if p.fallback {
                                "Constant velocity (outside training range)".into()
                            } else {
                                "Saved model".into()
                            },
                        ),
                    ] {
                        ui.label(label);
                        ui.label(value);
                        ui.end_row();
                    }
                });
        }
    }
}

fn draw_chart(ui: &mut egui::Ui, review: &ForecastReview, factor: f64, selected: usize) {
    let (rect, _) = ui.allocate_exact_size(
        Vec2::new(ui.available_width().max(100.), 160.),
        egui::Sense::hover(),
    );
    let plot = rect.shrink(8.);
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4., ui.visuals().extreme_bg_color);
    let Some(first) = review.points.first() else {
        return;
    };
    let Some(last) = review.points.last() else {
        return;
    };
    let limit = review.points.iter().fold(0.001f64, |max, p| {
        max.max((p.guarded_delta * factor).abs())
            .max((p.actual_delta.unwrap_or(0.) * factor).abs())
    });
    let project = |tick: usize, value: f64| -> Pos2 {
        let x = (tick - first.endpoint_tick) as f32
            / (last.endpoint_tick - first.endpoint_tick).max(1) as f32;
        Pos2::new(
            plot.left() + plot.width() * x,
            plot.center().y - (value * factor / limit) as f32 * plot.height() * 0.45,
        )
    };
    painter.line_segment(
        [
            Pos2::new(plot.left(), plot.center().y),
            Pos2::new(plot.right(), plot.center().y),
        ],
        Stroke::new(1., Color32::GRAY),
    );
    let stride = (review.points.len() / 600).max(1);
    let pred = review
        .points
        .iter()
        .step_by(stride)
        .map(|p| project(p.endpoint_tick, p.guarded_delta))
        .collect::<Vec<_>>();
    let actual = review
        .points
        .iter()
        .filter(|p| p.actual_delta.is_some())
        .step_by(stride)
        .map(|p| project(p.endpoint_tick, p.actual_delta.unwrap()))
        .collect::<Vec<_>>();
    let teal = Color32::from_rgb(71, 190, 215);
    let amber = Color32::from_rgb(240, 180, 85);
    if pred.len() > 1 {
        painter.add(egui::Shape::line(pred, Stroke::new(1.5, teal)));
    }
    if actual.len() > 1 {
        painter.add(egui::Shape::line(actual, Stroke::new(1.5, amber)));
    }
    if let Some(p) = review.points.get(selected) {
        let pos = project(p.endpoint_tick, p.guarded_delta);
        painter.line_segment(
            [
                Pos2::new(pos.x, plot.top()),
                Pos2::new(pos.x, plot.bottom()),
            ],
            Stroke::new(1., Color32::GRAY),
        );
        painter.circle_filled(pos, 3., teal);
        if let Some(a) = p.actual_delta {
            painter.circle_filled(project(p.endpoint_tick, a), 3., amber);
        }
    }
    let label = Rect::from_min_max(plot.left_top(), plot.right_top() + Vec2::new(0., 16.));
    painter.text(
        label.left_top(),
        egui::Align2::LEFT_TOP,
        format!("±{limit:.3}"),
        egui::FontId::monospace(11.),
        ui.visuals().text_color(),
    );
    ui.horizontal(|ui| {
        ui.colored_label(teal, "Guarded prediction");
        ui.colored_label(amber, "Measured endpoint");
        ui.weak(format!(
            "Endpoint ticks {}–{}",
            first.endpoint_tick, last.endpoint_tick
        ));
    });
}
