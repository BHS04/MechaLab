use eframe::egui::{self, Align2, Color32, FontId, Stroke, Vec2};
use mecha_domain::{Component, ProjectDocument};
use mecha_project::{load_project, save_project};
use std::{
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, Sender, TryRecvError},
    thread,
    time::Duration,
};
use uuid::Uuid;

enum ProjectTaskResult {
    Saved {
        path: PathBuf,
        result: Result<(), String>,
    },
    Opened {
        path: PathBuf,
        result: Result<ProjectDocument, String>,
    },
}

struct MechaLabApp {
    project: ProjectDocument,
    project_name_input: String,
    project_path_input: String,
    selected_component: Option<Uuid>,
    status: String,
    dirty: bool,
    busy: bool,
    task_tx: Sender<ProjectTaskResult>,
    task_rx: Receiver<ProjectTaskResult>,
}

impl Default for MechaLabApp {
    fn default() -> Self {
        let project = ProjectDocument::new("Untitled Project");
        let (task_tx, task_rx) = mpsc::channel();

        Self {
            project_name_input: project.name.clone(),
            project,
            project_path_input: "./projects/untitled/project.json".to_owned(),
            selected_component: None,
            status: "Ready. Create a project or open an existing project.json file.".to_owned(),
            dirty: false,
            busy: false,
            task_tx,
            task_rx,
        }
    }
}

impl MechaLabApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.set_visuals(egui::Visuals::dark());
        Self::default()
    }

    fn new_project(&mut self) {
        self.project = ProjectDocument::new(self.project_name_input.clone());
        self.selected_component = None;
        self.dirty = true;
        self.status = format!("Created new project: {}", self.project.name);
    }

    fn add_placeholder(&mut self) {
        let next_number = self.project.components.len() + 1;
        let component = Component::placeholder(format!("Component {next_number}"));
        self.selected_component = Some(component.id);
        self.project.components.push(component);
        self.dirty = true;
        self.status = "Added a placeholder component. No CAD geometry is attached yet.".to_owned();
    }

    fn save_current_project(&mut self) {
        if self.busy {
            return;
        }

        let path = PathBuf::from(self.project_path_input.trim());
        let display_path = path.display().to_string();
        let project_snapshot = self.project.clone();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-project-save".to_owned())
            .spawn(move || {
                let result = save_project(&path, &project_snapshot)
                    .map_err(|error| error.to_string());
                let _ = task_tx.send(ProjectTaskResult::Saved { path, result });
            });

        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.status = format!("Saving project to {display_path}...");
            }
            Err(error) => {
                self.status = format!("Could not start project save worker: {error}");
            }
        }
    }

    fn open_project(&mut self) {
        if self.busy {
            return;
        }

        let path = PathBuf::from(self.project_path_input.trim());
        let display_path = path.display().to_string();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-project-open".to_owned())
            .spawn(move || {
                let result = load_project(&path).map_err(|error| error.to_string());
                let _ = task_tx.send(ProjectTaskResult::Opened { path, result });
            });

        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.status = format!("Opening project from {display_path}...");
            }
            Err(error) => {
                self.status = format!("Could not start project open worker: {error}");
            }
        }
    }

    fn collect_task_results(&mut self) {
        loop {
            match self.task_rx.try_recv() {
                Ok(ProjectTaskResult::Saved { path, result }) => {
                    self.busy = false;
                    match result {
                        Ok(()) => {
                            self.dirty = false;
                            self.status = format!("Saved project to {}", path.display());
                        }
                        Err(error) => {
                            self.status = format!("Save failed: {error}");
                        }
                    }
                }
                Ok(ProjectTaskResult::Opened { path, result }) => {
                    self.busy = false;
                    match result {
                        Ok(project) => {
                            self.project_name_input = project.name.clone();
                            self.selected_component = None;
                            self.project = project;
                            self.dirty = false;
                            self.status = format!("Opened project from {}", path.display());
                        }
                        Err(error) => {
                            self.status = format!("Open failed: {error}");
                        }
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    self.busy = false;
                    self.status = "Project worker channel disconnected.".to_owned();
                    break;
                }
            }
        }
    }

    fn draw_viewport(&self, ui: &mut egui::Ui) {
        let available = ui.available_size();
        let (rect, _) = ui.allocate_exact_size(available, egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, egui::CornerRadius::ZERO, Color32::from_gray(22));

        let grid_spacing = 32.0;
        let grid_stroke = Stroke::new(1.0, Color32::from_gray(38));

        let mut x = rect.left();
        while x <= rect.right() {
            painter.line_segment(
                [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
                grid_stroke,
            );
            x += grid_spacing;
        }

        let mut y = rect.top();
        while y <= rect.bottom() {
            painter.line_segment(
                [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
                grid_stroke,
            );
            y += grid_spacing;
        }

        let center = rect.center();
        painter.line_segment(
            [
                egui::pos2(rect.left(), center.y),
                egui::pos2(rect.right(), center.y),
            ],
            Stroke::new(1.5, Color32::from_rgb(65, 105, 145)),
        );
        painter.line_segment(
            [
                egui::pos2(center.x, rect.top()),
                egui::pos2(center.x, rect.bottom()),
            ],
            Stroke::new(1.5, Color32::from_rgb(145, 85, 65)),
        );

        painter.text(
            rect.left_top() + Vec2::new(14.0, 14.0),
            Align2::LEFT_TOP,
            "3D VIEWPORT",
            FontId::proportional(13.0),
            Color32::from_gray(190),
        );

        painter.text(
            center + Vec2::new(0.0, 22.0),
            Align2::CENTER_TOP,
            "Geometry renderer not connected yet",
            FontId::proportional(15.0),
            Color32::from_gray(150),
        );
        painter.text(
            center + Vec2::new(0.0, 44.0),
            Align2::CENTER_TOP,
            "This workspace currently manages project data and components.",
            FontId::proportional(12.0),
            Color32::from_gray(110),
        );
    }
}

impl eframe::App for MechaLabApp {
    fn ui(&mut self, root: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.collect_task_results();

        if self.busy {
            root.ctx().request_repaint_after(Duration::from_millis(50));
        }

        egui::Panel::top("main_toolbar").show(root, |ui| {
            ui.horizontal(|ui| {
                ui.heading("MechaLab");
                ui.separator();

                ui.label("Project");
                ui.add_enabled(
                    !self.busy,
                    egui::TextEdit::singleline(&mut self.project_name_input)
                        .desired_width(150.0),
                );

                if ui
                    .add_enabled(!self.busy, egui::Button::new("New"))
                    .clicked()
                {
                    self.new_project();
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Add component"))
                    .clicked()
                {
                    self.add_placeholder();
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Save"))
                    .clicked()
                {
                    self.save_current_project();
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Open"))
                    .clicked()
                {
                    self.open_project();
                }

                if self.busy {
                    ui.spinner();
                }
            });

            ui.horizontal(|ui| {
                ui.label("Project file");
                ui.add_enabled(
                    !self.busy,
                    egui::TextEdit::singleline(&mut self.project_path_input)
                        .desired_width(430.0),
                );
                ui.label("Path to project.json");
            });
        });

        egui::Panel::left("project_panel")
            .default_size(230.0)
            .resizable(true)
            .show(root, |ui| {
                ui.heading("Project");
                ui.label(self.project.name.as_str());
                ui.small(format!("ID: {}", self.project.project_id));
                ui.separator();
                ui.heading("Components");

                if self.project.components.is_empty() {
                    ui.weak("No components yet.");
                }

                for component in &self.project.components {
                    let selected = self.selected_component == Some(component.id);
                    if ui
                        .selectable_label(selected, component.name.as_str())
                        .clicked()
                    {
                        self.selected_component = Some(component.id);
                    }
                    ui.small(format!("{:?}", component.kind));
                }
            });

        egui::Panel::right("properties_panel")
            .default_size(245.0)
            .resizable(true)
            .show(root, |ui| {
                ui.heading("Properties");
                ui.separator();

                if let Some(selected_id) = self.selected_component {
                    if let Some(component) = self
                        .project
                        .components
                        .iter()
                        .find(|component| component.id == selected_id)
                    {
                        ui.label("Component");
                        ui.strong(component.name.as_str());
                        ui.separator();
                        ui.label("Identity");
                        ui.small(component.id.to_string());
                        ui.separator();
                        ui.label("Transform");
                        ui.monospace(format!(
                            "Position (m): [{:.3}, {:.3}, {:.3}]",
                            component.transform.position_m[0],
                            component.transform.position_m[1],
                            component.transform.position_m[2]
                        ));
                        ui.monospace(format!(
                            "Scale: [{:.2}, {:.2}, {:.2}]",
                            component.transform.scale[0],
                            component.transform.scale[1],
                            component.transform.scale[2]
                        ));
                        ui.separator();
                        ui.weak(
                            "Geometry and joint properties will be added in later workstreams.",
                        );
                    }
                } else {
                    ui.weak("Select a component to inspect its properties.");
                }
            });

        egui::Panel::bottom("status_bar").show(root, |ui| {
            ui.horizontal(|ui| {
                if self.busy {
                    ui.colored_label(Color32::YELLOW, "● Working");
                } else if self.dirty {
                    ui.colored_label(Color32::YELLOW, "● Unsaved changes");
                } else {
                    ui.colored_label(Color32::LIGHT_GREEN, "● Saved");
                }
                ui.separator();
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.small(format!("{} component(s)", self.project.components.len()));
                });
            });
        });

        egui::CentralPanel::default().show(root, |ui| {
            self.draw_viewport(ui);
        });
    }
}

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("MechaLab")
            .with_inner_size([1280.0, 800.0])
            .with_min_inner_size([900.0, 600.0]),
        ..Default::default()
    };

    eframe::run_native(
        "MechaLab",
        options,
        Box::new(|cc| Ok(Box::new(MechaLabApp::new(cc)))),
    )
}
