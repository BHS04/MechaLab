use eframe::egui::{self, Align2, Color32, FontId, Stroke, Vec2};
use mecha_application::{DocumentCommand, DocumentSession, DocumentSnapshot};
use mecha_domain::{Component, ProjectDocument};
use mecha_project::{load_project, normalize_project_path, save_project};
use rfd::FileDialog;
use std::{
    path::PathBuf,
    sync::mpsc::{self, Receiver, Sender, TryRecvError},
    thread,
    time::Duration,
};
use uuid::Uuid;

enum ProjectTaskResult {
    OpenPathSelected(Option<PathBuf>),
    SavePathSelected(Option<PathBuf>),
    Saved {
        path: PathBuf,
        snapshot: DocumentSnapshot,
        result: Result<(), String>,
    },
    Opened {
        path: PathBuf,
        result: Result<ProjectDocument, String>,
    },
}

#[derive(Clone, Copy)]
enum PendingDocumentAction {
    NewProject,
    OpenProject,
}

#[derive(Clone, Copy)]
enum UnsavedDialogChoice {
    Save,
    Discard,
    Cancel,
}

struct MechaLabApp {
    session: DocumentSession,
    project_name_input: String,
    current_file: Option<PathBuf>,
    selected_component: Option<Uuid>,
    status: String,
    busy: bool,
    show_unsaved_dialog: bool,
    pending_document_action: Option<PendingDocumentAction>,
    task_tx: Sender<ProjectTaskResult>,
    task_rx: Receiver<ProjectTaskResult>,
}

impl Default for MechaLabApp {
    fn default() -> Self {
        let project = ProjectDocument::new("Untitled Project");
        let session = DocumentSession::new_clean(project.clone())
            .expect("a new empty project must satisfy the project schema");
        let (task_tx, task_rx) = mpsc::channel();

        Self {
            project_name_input: project.name.clone(),
            session,
            current_file: None,
            selected_component: None,
            status: "Ready. Create a project or open an existing project.".to_owned(),
            busy: false,
            show_unsaved_dialog: false,
            pending_document_action: None,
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

    fn request_document_action(&mut self, action: PendingDocumentAction) {
        if self.busy {
            return;
        }

        if self.session.is_dirty() {
            self.pending_document_action = Some(action);
            self.show_unsaved_dialog = true;
            return;
        }

        self.execute_document_action(action);
    }

    fn execute_document_action(&mut self, action: PendingDocumentAction) {
        match action {
            PendingDocumentAction::NewProject => self.create_new_project(),
            PendingDocumentAction::OpenProject => self.choose_open_file(),
        }
    }

    fn create_new_project(&mut self) {
        let project = ProjectDocument::new(self.session.document()_name_input.clone());
        match DocumentSession::new_unsaved(project) {
            Ok(session) => {
                self.session = session;
                self.current_file = None;
                self.selected_component = None;
                self.status = format!(
                    "Created new project: {}",
                    self.session.document().name
                );
            }
            Err(error) => {
                self.status = format!("Could not create project session: {error}");
            }
        }
    }

    fn add_placeholder(&mut self) {
        let next_number = self.session.document().components.len() + 1;
        let component = Component::placeholder(format!("Component {next_number}"));
        let result = self.session.execute(
            DocumentCommand::AddComponent {
                component: component.clone(),
                index: None,
            },
            self.session.revision(),
        );

        match result {
            Ok(receipt) if receipt.changed => {
                self.selected_component = Some(component.id);
                self.status = format!(
                    "{}. No CAD geometry is attached yet.",
                    receipt.command
                );
            }
            Ok(_) => {
                self.status = "The component command made no document change.".to_owned();
            }
            Err(error) => {
                self.status = format!("Could not add component: {error}");
            }
        }
    }

    fn undo_document_command(&mut self) {
        if self.busy {
            return;
        }

        match self.session.undo(self.session.revision()) {
            Ok(receipt) => {
                self.retain_valid_selection();
                self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
            }
            Err(error) => self.status = format!("Undo failed: {error}"),
        }
    }

    fn redo_document_command(&mut self) {
        if self.busy {
            return;
        }

        match self.session.redo(self.session.revision()) {
            Ok(receipt) => {
                self.retain_valid_selection();
                self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
            }
            Err(error) => self.status = format!("Redo failed: {error}"),
        }
    }

    fn retain_valid_selection(&mut self) {
        if self.selected_component.is_some_and(|selected_id| {
            !self
                .session
                .document()
                .components
                .iter()
                .any(|component| component.id == selected_id)
        }) {
            self.selected_component = None;
        }
    }

    fn save_current_project(&mut self) {
        if self.busy {
            return;
        }

        if let Some(path) = self.current_file.clone() {
            self.start_save_worker(path);
        } else {
            self.choose_save_file();
        }
    }

    fn choose_save_as_file(&mut self) {
        if !self.busy {
            self.choose_save_file();
        }
    }

    fn choose_save_file(&mut self) {
        let current_file = self.current_file.clone();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-save-dialog".to_owned())
            .spawn(move || {
                let mut dialog = FileDialog::new()
                    .set_title("Save MechaLab Project")
                    .add_filter("MechaLab project (*.json)", &["json"]);

                if let Some(directory) = current_file
                    .as_ref()
                    .and_then(|path| path.parent())
                    .filter(|directory| directory.is_dir())
                {
                    dialog = dialog.set_directory(directory);
                }

                let suggested_name = current_file
                    .as_ref()
                    .and_then(|path| path.file_name())
                    .map(|name| name.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "project.json".to_owned());

                let selected = dialog.set_file_name(suggested_name).save_file();
                let _ = task_tx.send(ProjectTaskResult::SavePathSelected(selected));
            });

        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.show_unsaved_dialog = false;
                self.status = "Waiting for save location...".to_owned();
            }
            Err(error) => {
                self.status = format!("Could not start save dialog: {error}");
                self.restore_unsaved_prompt_if_needed();
            }
        }
    }

    fn choose_open_file(&mut self) {
        let current_file = self.current_file.clone();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-open-dialog".to_owned())
            .spawn(move || {
                let mut dialog = FileDialog::new()
                    .set_title("Open MechaLab Project")
                    .add_filter("MechaLab project (*.json)", &["json"]);

                if let Some(directory) = current_file
                    .as_ref()
                    .and_then(|path| path.parent())
                    .filter(|directory| directory.is_dir())
                {
                    dialog = dialog.set_directory(directory);
                }

                let selected = dialog.pick_file();
                let _ = task_tx.send(ProjectTaskResult::OpenPathSelected(selected));
            });

        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.status = "Waiting for project selection...".to_owned();
            }
            Err(error) => {
                self.status = format!("Could not start open dialog: {error}");
            }
        }
    }

    fn start_save_worker(&mut self, path: PathBuf) {
        let path = match normalize_project_path(path) {
            Ok(path) => path,
            Err(error) => {
                self.status = error.to_string();
                self.restore_unsaved_prompt_if_needed();
                return;
            }
        };

        let display_path = path.display().to_string();
        let snapshot = self.session.snapshot();
        let project_snapshot = snapshot.document().clone();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-project-save".to_owned())
            .spawn(move || {
                let result =
                    save_project(&path, &project_snapshot).map_err(|error| error.to_string());
                let _ = task_tx.send(ProjectTaskResult::Saved {
                    path,
                    snapshot,
                    result,
                });
            });

        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.show_unsaved_dialog = false;
                self.status = format!("Saving project to {display_path}...");
            }
            Err(error) => {
                self.status = format!("Could not start project save worker: {error}");
                self.restore_unsaved_prompt_if_needed();
            }
        }
    }

    fn start_open_worker(&mut self, path: PathBuf) {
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
                self.busy = false;
                self.status = format!("Could not start project open worker: {error}");
            }
        }
    }

    fn restore_unsaved_prompt_if_needed(&mut self) {
        if self.pending_document_action.is_some() {
            self.show_unsaved_dialog = true;
        }
    }

    fn resolve_unsaved_dialog(&mut self, choice: UnsavedDialogChoice) {
        match choice {
            UnsavedDialogChoice::Save => {
                // Keep the pending action until the save worker succeeds.
                self.save_current_project();
            }
            UnsavedDialogChoice::Discard => {
                let action = self.pending_document_action.take();
                self.show_unsaved_dialog = false;
                if let Some(action) = action {
                    self.execute_document_action(action);
                }
            }
            UnsavedDialogChoice::Cancel => {
                self.pending_document_action = None;
                self.show_unsaved_dialog = false;
                self.status = "Document action cancelled.".to_owned();
            }
        }
    }

    fn collect_task_results(&mut self) {
        loop {
            match self.task_rx.try_recv() {
                Ok(ProjectTaskResult::OpenPathSelected(selected)) => {
                    self.busy = false;
                    match selected {
                        Some(path) => self.start_open_worker(path),
                        None => self.status = "Open cancelled.".to_owned(),
                    }
                }
                Ok(ProjectTaskResult::SavePathSelected(selected)) => {
                    self.busy = false;
                    match selected {
                        Some(path) => self.start_save_worker(path),
                        None => {
                            self.status = "Save cancelled.".to_owned();
                            self.restore_unsaved_prompt_if_needed();
                        }
                    }
                }
                Ok(ProjectTaskResult::Saved {
                    path,
                    snapshot,
                    result,
                }) => {
                    self.busy = false;
                    match result {
                        Ok(()) => {
                            match self.session.mark_saved(&snapshot) {
                                Ok(()) => {
                                    self.current_file = Some(path.clone());
                                    self.status = format!("Saved project to {}", path.display());

                                    if let Some(action) = self.pending_document_action.take() {
                                        self.show_unsaved_dialog = false;
                                        self.execute_document_action(action);
                                    }
                                }
                                Err(error) => {
                                    self.status =
                                        format!("Saved file, but could not update savepoint: {error}");
                                    self.restore_unsaved_prompt_if_needed();
                                }
                            }
                        }
                        Err(error) => {
                            self.status = format!("Save failed: {error}");
                            self.restore_unsaved_prompt_if_needed();
                        }
                    }
                }
                Ok(ProjectTaskResult::Opened { path, result }) => {
                    self.busy = false;
                    match result {
                        Ok(project) => {
                            match DocumentSession::new_clean(project) {
                                Ok(session) => {
                                    self.session.document()_name_input = session.document().name.clone();
                                    self.selected_component = None;
                                    self.session = session;
                                    self.current_file = Some(path.clone());
                                    self.pending_document_action = None;
                                    self.show_unsaved_dialog = false;
                                    self.status =
                                        format!("Opened project from {}", path.display());
                                }
                                Err(error) => {
                                    self.status =
                                        format!("Opened data could not become a session: {error}");
                                }
                            }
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
                    self.restore_unsaved_prompt_if_needed();
                    break;
                }
            }
        }
    }

    fn draw_unsaved_changes_dialog(&mut self, ctx: &egui::Context) {
        if !self.show_unsaved_dialog {
            return;
        }

        let mut choice = None;

        egui::Window::new("Unsaved changes")
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label("The current project has unsaved changes.");
                ui.label("Save before continuing?");

                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(!self.busy, egui::Button::new("Save"))
                        .clicked()
                    {
                        choice = Some(UnsavedDialogChoice::Save);
                    }
                    if ui
                        .add_enabled(!self.busy, egui::Button::new("Discard"))
                        .clicked()
                    {
                        choice = Some(UnsavedDialogChoice::Discard);
                    }
                    if ui
                        .add_enabled(!self.busy, egui::Button::new("Cancel"))
                        .clicked()
                    {
                        choice = Some(UnsavedDialogChoice::Cancel);
                    }
                });
            });

        if let Some(choice) = choice {
            self.resolve_unsaved_dialog(choice);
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

        let ctx = root.ctx().clone();
        if self.busy {
            ctx.request_repaint_after(Duration::from_millis(50));
        }

        egui::Panel::top("main_toolbar").show(root, |ui| {
            ui.horizontal(|ui| {
                ui.heading("MechaLab");
                ui.separator();

                ui.label("New project name");
                ui.add_enabled(
                    !self.busy,
                    egui::TextEdit::singleline(&mut self.session.document()_name_input).desired_width(150.0),
                );

                if ui
                    .add_enabled(!self.busy, egui::Button::new("New"))
                    .clicked()
                {
                    self.request_document_action(PendingDocumentAction::NewProject);
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Open"))
                    .clicked()
                {
                    self.request_document_action(PendingDocumentAction::OpenProject);
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Save"))
                    .clicked()
                {
                    self.save_current_project();
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Save As"))
                    .clicked()
                {
                    self.choose_save_as_file();
                }
                if ui
                    .add_enabled(!self.busy && self.session.can_undo(), egui::Button::new("Undo"))
                    .clicked()
                {
                    self.undo_document_command();
                }
                if ui
                    .add_enabled(!self.busy && self.session.can_redo(), egui::Button::new("Redo"))
                    .clicked()
                {
                    self.redo_document_command();
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Add component"))
                    .clicked()
                {
                    self.add_placeholder();
                }

                if self.busy {
                    ui.spinner();
                }
            });

            ui.horizontal(|ui| {
                ui.label("Project file");
                if let Some(path) = &self.current_file {
                    ui.monospace(path.display().to_string());
                } else {
                    ui.weak("Not saved yet");
                }
            });
        });

        egui::Panel::left("project_panel")
            .default_size(230.0)
            .resizable(true)
            .show(root, |ui| {
                ui.heading("Project");
                ui.label(self.session.document().name.as_str());
                ui.small(format!("ID: {}", self.session.document().project_id));
                ui.separator();
                ui.heading("Components");

                if self.session.document().components.is_empty() {
                    ui.weak("No components yet.");
                }

                for component in &self.session.document().components {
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
                } else if self.session.is_dirty() {
                    ui.colored_label(Color32::YELLOW, "● Unsaved changes");
                } else if self.current_file.is_some() {
                    ui.colored_label(Color32::LIGHT_GREEN, "● Saved");
                } else {
                    ui.colored_label(Color32::GRAY, "● New project");
                }
                ui.separator();
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.small(format!("{} component(s)", self.session.document().components.len()));
                });
            });
        });

        egui::CentralPanel::default().show(root, |ui| {
            self.draw_viewport(ui);
        });

        self.draw_unsaved_changes_dialog(&ctx);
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
