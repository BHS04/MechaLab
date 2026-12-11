use eframe::egui::{self, Align2, Color32, FontId, Stroke, Vec2};
use mecha_application::{DocumentCommand, DocumentSession, DocumentSnapshot};
use mecha_domain::{
    AssemblyBody, Component, GeometryAsset, LengthUnit, ProjectDocument, ReferenceFrame, Transform,
    UpAxis,
};
use mecha_import::{ImportOptions, ImportResult, import_file};
use mecha_kinematics::{
    AssemblyBranch, AssemblyModel, Body, FourBarDimensions, FourBarSolution, FourBarSolver, Joint,
    JointKind, KinematicMode, analyze_mobility,
};
use mecha_project::{
    AssetObject, load_project, normalize_project_path, save_project_with_assets_from,
};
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
    ImportPathSelected(Option<PathBuf>),
    Imported {
        path: PathBuf,
        result: Result<ImportResult, String>,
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
    show_kinematics_workbench: bool,
    four_bar_lengths_mm: [f64; 4],
    four_bar_input_angle_deg: f64,
    four_bar_branch: AssemblyBranch,
    staged_asset_objects: Vec<AssetObject>,
    show_import_settings: bool,
    pending_import_path: Option<PathBuf>,
    import_unit: LengthUnit,
    import_up_axis: UpAxis,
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
            show_kinematics_workbench: false,
            four_bar_lengths_mm: [100.0, 40.0, 90.0, 80.0],
            four_bar_input_angle_deg: 60.0,
            four_bar_branch: AssemblyBranch::PositiveNormal,
            staged_asset_objects: Vec::new(),
            show_import_settings: false,
            pending_import_path: None,
            import_unit: LengthUnit::Unknown,
            import_up_axis: UpAxis::Z,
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
        let project = ProjectDocument::new(self.project_name_input.clone());
        match DocumentSession::new_unsaved(project) {
            Ok(session) => {
                self.session = session;
                self.current_file = None;
                self.selected_component = None;
                self.staged_asset_objects.clear();
                self.status = format!("Created new project: {}", self.session.document().name);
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
                self.status = format!("{}. No CAD geometry is attached yet.", receipt.command);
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
        let staged_asset_objects = self.staged_asset_objects.clone();
        let source_project_path = self.current_file.clone();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-project-save".to_owned())
            .spawn(move || {
                let result = save_project_with_assets_from(
                    &path,
                    &project_snapshot,
                    &staged_asset_objects,
                    source_project_path.as_deref(),
                )
                .map_err(|error| error.to_string());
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

    fn choose_import_file(&mut self) {
        if self.busy {
            return;
        }
        let current_file = self.current_file.clone();
        let task_tx = self.task_tx.clone();
        let spawn_result = thread::Builder::new()
            .name("mechalab-import-dialog".to_owned())
            .spawn(move || {
                let mut dialog = FileDialog::new()
                    .set_title("Import 3D Geometry")
                    .add_filter(
                        "Supported 3D models",
                        &["step", "stp", "obj", "stl", "gltf", "glb"],
                    );
                if let Some(directory) = current_file
                    .as_ref()
                    .and_then(|path| path.parent())
                    .filter(|directory| directory.is_dir())
                {
                    dialog = dialog.set_directory(directory);
                }
                let selected = dialog.pick_file();
                let _ = task_tx.send(ProjectTaskResult::ImportPathSelected(selected));
            });

        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.status = "Waiting for model selection...".to_owned();
            }
            Err(error) => {
                self.status = format!("Could not start import dialog: {error}");
            }
        }
    }

    fn start_import_worker(&mut self) {
        let Some(path) = self.pending_import_path.take() else {
            self.status = "No model file is selected.".to_owned();
            self.show_import_settings = false;
            return;
        };
        let options = ImportOptions {
            source_unit: self.import_unit,
            source_up_axis: self.import_up_axis,
        };
        let display_path = path.display().to_string();
        let task_tx = self.task_tx.clone();
        let spawn_result = thread::Builder::new()
            .name("mechalab-model-import".to_owned())
            .spawn(move || {
                let result = import_file(&path, options).map_err(|error| error.to_string());
                let _ = task_tx.send(ProjectTaskResult::Imported { path, result });
            });
        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.show_import_settings = false;
                self.status = format!("Importing geometry from {display_path}...");
            }
            Err(error) => {
                self.status = format!("Could not start geometry import worker: {error}");
            }
        }
    }

    fn apply_import_result(&mut self, path: PathBuf, result: ImportResult) {
        if result.parts.is_empty() {
            self.status = "The importer returned no usable geometry.".to_owned();
            return;
        }

        let part_count = result.parts.len();
        let source_object = AssetObject::from_bytes(result.source_bytes.clone());
        if source_object.sha256 != result.source_sha256 {
            self.status = "Import rejected: source digest did not match the imported bytes.".to_owned();
            return;
        }

        let mut pending_objects = vec![source_object.clone()];
        let mut commands = Vec::with_capacity(result.parts.len());
        let source_file_name = path.file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_else(|| "imported-model".to_owned());
        let mut grounded_available = !self.session.document().bodies.iter().any(|body| body.grounded);
        let mut first_component_id = None;

        for part in result.parts {
            let mesh_object = AssetObject::from_bytes(part.mesh_bytes.clone());
            let mut warnings = result.warnings.clone();
            warnings.extend(part.warnings.clone());
            let asset = GeometryAsset {
                id: Uuid::new_v4(),
                name: part.name.clone(),
                source_file_name: source_file_name.clone(),
                source_format: result.format,
                source_sha256: source_object.sha256.clone(),
                source_byte_length: source_object.bytes.len() as u64,
                mesh_sha256: mesh_object.sha256.clone(),
                mesh_byte_length: mesh_object.bytes.len() as u64,
                vertex_count: part.vertex_count,
                index_count: part.index_count,
                source_unit: result.source_unit,
                source_up_axis: result.source_up_axis,
                importer: result.importer.clone(),
                importer_version: result.importer_version.clone(),
                warnings,
            };
            let component = Component::imported_part(
                part.name.clone(),
                asset.id,
                part.transform,
            );
            let body = AssemblyBody::new(
                format!("{} body", part.name),
                component.id,
                grounded_available,
            );
            grounded_available = false;
            let reference_frame = ReferenceFrame::new(
                "Origin",
                body.id,
                Transform::identity(),
            );
            first_component_id.get_or_insert(component.id);
            commands.push(DocumentCommand::ImportGeometry {
                component,
                asset: Some(asset),
                body,
                reference_frame,
                index: None,
            });
            pending_objects.push(mesh_object);
        }

        let expected_revision = self.session.revision();
        match self.session.execute_batch(commands, expected_revision) {
            Ok(receipt) => {
                self.staged_asset_objects.extend(pending_objects);
                self.selected_component = first_component_id;
                self.status = format!(
                    "Imported {} geometry part(s) from {}. Source file and normalized mesh assets are staged; save the project to persist them.",
                    part_count,
                    source_file_name,
                );
                if !receipt.changed {
                    self.status = "The import did not change the active project.".to_owned();
                }
            }
            Err(error) => {
                self.status = format!("Import transaction rejected; project unchanged: {error}");
            }
        }
    }

    fn draw_import_settings(&mut self, ctx: &egui::Context) {
        if !self.show_import_settings {
            return;
        }
        let mut start_import = false;
        let mut cancel = false;
        egui::Window::new("Import model settings")
            .open(&mut self.show_import_settings)
            .collapsible(false)
            .resizable(false)
            .default_width(390.0)
            .show(ctx, |ui| {
                if let Some(path) = &self.pending_import_path {
                    ui.label(format!("File: {}", path.file_name().unwrap_or_default().to_string_lossy()));
                }
                let extension = self.pending_import_path.as_ref()
                    .and_then(|path| path.extension())
                    .and_then(|extension| extension.to_str())
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if extension == "gltf" || extension == "glb" {
                    ui.label("glTF/GLB specify meters and Y-up; MechaLab converts this to +Z-up.");
                } else {
                    ui.label("Select source units and the source up axis. MechaLab will not guess.");
                    egui::ComboBox::from_label("Length unit")
                        .selected_text(match self.import_unit {
                            LengthUnit::Unknown => "Choose a unit",
                            LengthUnit::Meter => "Meters",
                            LengthUnit::Millimeter => "Millimeters",
                            LengthUnit::Centimeter => "Centimeters",
                            LengthUnit::Inch => "Inches",
                            LengthUnit::Foot => "Feet",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.import_unit, LengthUnit::Millimeter, "Millimeters");
                            ui.selectable_value(&mut self.import_unit, LengthUnit::Meter, "Meters");
                            ui.selectable_value(&mut self.import_unit, LengthUnit::Centimeter, "Centimeters");
                            ui.selectable_value(&mut self.import_unit, LengthUnit::Inch, "Inches");
                            ui.selectable_value(&mut self.import_unit, LengthUnit::Foot, "Feet");
                        });
                    egui::ComboBox::from_label("Source up axis")
                        .selected_text(match self.import_up_axis {
                            UpAxis::X => "X up",
                            UpAxis::Y => "Y up",
                            UpAxis::Z => "Z up",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.import_up_axis, UpAxis::X, "X up");
                            ui.selectable_value(&mut self.import_up_axis, UpAxis::Y, "Y up");
                            ui.selectable_value(&mut self.import_up_axis, UpAxis::Z, "Z up");
                        });
                }
                ui.separator();
                ui.weak("Imported source files are preserved. The initial viewport payload is a triangle mesh; editable B-rep and parametric feature history are not yet created.");
                ui.horizontal(|ui| {
                    let unit_ready = extension == "gltf" || extension == "glb" || self.import_unit != LengthUnit::Unknown;
                    if ui.add_enabled(unit_ready, egui::Button::new("Import")).clicked() {
                        start_import = true;
                    }
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                });
            });
        if cancel {
            self.pending_import_path = None;
            self.show_import_settings = false;
            self.status = "Geometry import cancelled.".to_owned();
        } else if start_import {
            self.start_import_worker();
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
                        Ok(()) => match self.session.mark_saved(&snapshot) {
                            Ok(()) => {
                                self.current_file = Some(path.clone());
                                self.staged_asset_objects.clear();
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
                        },
                        Err(error) => {
                            self.status = format!("Save failed: {error}");
                            self.restore_unsaved_prompt_if_needed();
                        }
                    }
                }
                Ok(ProjectTaskResult::ImportPathSelected(selected)) => {
                    self.busy = false;
                    match selected {
                        Some(path) => {
                            self.pending_import_path = Some(path);
                            self.import_unit = LengthUnit::Unknown;
                            self.import_up_axis = UpAxis::Z;
                            self.show_import_settings = true;
                            self.status = "Choose units and coordinate metadata before importing.".to_owned();
                        }
                        None => self.status = "Geometry import cancelled.".to_owned(),
                    }
                }
                Ok(ProjectTaskResult::Imported { path, result }) => {
                    self.busy = false;
                    match result {
                        Ok(imported) => self.apply_import_result(path, imported),
                        Err(error) => self.status = format!("Geometry import failed: {error}"),
                    }
                }
                Ok(ProjectTaskResult::Opened { path, result }) => {
                    self.busy = false;
                    match result {
                        Ok(project) => match DocumentSession::new_clean(project) {
                            Ok(session) => {
                                self.project_name_input = session.document().name.clone();
                                self.selected_component = None;
                                self.session = session;
                                self.current_file = Some(path.clone());
                                self.staged_asset_objects.clear();
                                self.pending_document_action = None;
                                self.show_unsaved_dialog = false;
                                self.status = format!("Opened project from {}", path.display());
                            }
                            Err(error) => {
                                self.status =
                                    format!("Opened data could not become a session: {error}");
                            }
                        },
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

    fn draw_kinematics_workbench(&mut self, ctx: &egui::Context) {
        if !self.show_kinematics_workbench {
            return;
        }

        egui::Window::new("Kinematics Workbench")
            .open(&mut self.show_kinematics_workbench)
            .default_width(480.0)
            .show(ctx, |ui| {
                ui.label("Planar four-bar position analysis");
                ui.small("Enter link lengths in millimeters and the input crank angle in degrees.");
                ui.separator();

                for (label, index) in [
                    ("Ground", 0),
                    ("Input crank", 1),
                    ("Coupler", 2),
                    ("Output rocker", 3),
                ] {
                    ui.horizontal(|ui| {
                        ui.label(label);
                        ui.add(
                            egui::DragValue::new(&mut self.four_bar_lengths_mm[index])
                                .speed(0.5)
                                .suffix(" mm"),
                        );
                    });
                }

                ui.horizontal(|ui| {
                    ui.label("Input angle");
                    ui.add(
                        egui::DragValue::new(&mut self.four_bar_input_angle_deg)
                            .speed(0.5)
                            .suffix(" deg"),
                    );
                });

                egui::ComboBox::from_label("Assembly branch")
                    .selected_text(match self.four_bar_branch {
                        AssemblyBranch::PositiveNormal => "Positive normal",
                        AssemblyBranch::NegativeNormal => "Negative normal",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut self.four_bar_branch,
                            AssemblyBranch::PositiveNormal,
                            "Positive normal",
                        );
                        ui.selectable_value(
                            &mut self.four_bar_branch,
                            AssemblyBranch::NegativeNormal,
                            "Negative normal",
                        );
                    });

                let ground = Body::new("Ground", true);
                let crank = Body::new("Crank", false);
                let coupler = Body::new("Coupler", false);
                let rocker = Body::new("Rocker", false);
                let assembly = AssemblyModel::new(
                    KinematicMode::Planar,
                    vec![
                        ground.clone(),
                        crank.clone(),
                        coupler.clone(),
                        rocker.clone(),
                    ],
                    vec![
                        Joint::new("Ground-crank", ground.id, crank.id, JointKind::Revolute),
                        Joint::new("Crank-coupler", crank.id, coupler.id, JointKind::Revolute),
                        Joint::new("Coupler-rocker", coupler.id, rocker.id, JointKind::Revolute),
                        Joint::new("Rocker-ground", rocker.id, ground.id, JointKind::Revolute),
                    ],
                );

                match analyze_mobility(&assembly) {
                    Ok(report) => {
                        ui.horizontal(|ui| {
                            ui.strong(format!(
                                "Nominal mobility: {} DOF",
                                report.nominal_mobility
                            ));
                            ui.weak("(4 ideal revolute joints, one grounded link)");
                        });
                    }
                    Err(error) => {
                        ui.colored_label(Color32::LIGHT_RED, error.to_string());
                    }
                }

                let dimensions = FourBarDimensions::new(
                    self.four_bar_lengths_mm[0] * 0.001,
                    self.four_bar_lengths_mm[1] * 0.001,
                    self.four_bar_lengths_mm[2] * 0.001,
                    self.four_bar_lengths_mm[3] * 0.001,
                );

                match FourBarSolver::new(dimensions) {
                    Ok(solver) => match solver.solve(
                        self.four_bar_input_angle_deg.to_radians(),
                        self.four_bar_branch,
                    ) {
                        Ok(solution) => {
                            ui.separator();
                            ui.strong("Solved position");
                            ui.label(format!(
                                "Coupler angle: {:.3} deg",
                                solution.coupler_angle_rad.to_degrees()
                            ));
                            ui.label(format!(
                                "Rocker angle: {:.3} deg",
                                solution.rocker_angle_rad.to_degrees()
                            ));
                            ui.label(format!(
                                "Rocker pin: [{:.3}, {:.3}] mm",
                                solution.rocker_pin_m[0] * 1000.0,
                                solution.rocker_pin_m[1] * 1000.0
                            ));
                            ui.label(format!(
                                "Maximum link-closure error: {:.6} mm",
                                solution.closure_error_m * 1000.0
                            ));
                            if solution.is_singular {
                                ui.colored_label(
                                    Color32::YELLOW,
                                    "Toggle configuration: the two assembly branches merge.",
                                );
                            }
                            draw_four_bar_preview(ui, dimensions, &solution);
                        }
                        Err(error) => {
                            ui.separator();
                            ui.colored_label(Color32::LIGHT_RED, error.to_string());
                            ui.weak("No nearby pose is substituted when loop closure fails.");
                        }
                    },
                    Err(error) => {
                        ui.separator();
                        ui.colored_label(Color32::LIGHT_RED, error.to_string());
                    }
                }

                ui.separator();
                ui.weak(
                    "This is a standalone planar analysis tool. It does not yet read or modify saved CAD components or assemblies.",
                );
            });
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
                    egui::TextEdit::singleline(&mut self.project_name_input).desired_width(150.0),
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
                    .add_enabled(
                        !self.busy && self.session.can_undo(),
                        egui::Button::new("Undo"),
                    )
                    .clicked()
                {
                    self.undo_document_command();
                }
                if ui
                    .add_enabled(
                        !self.busy && self.session.can_redo(),
                        egui::Button::new("Redo"),
                    )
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
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Import model"))
                    .clicked()
                {
                    self.choose_import_file();
                }
                if ui
                    .add_enabled(!self.busy, egui::Button::new("Kinematics"))
                    .clicked()
                {
                    self.show_kinematics_workbench = true;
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
                        .session
                        .document()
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
                    ui.small(format!(
                        "{} component(s)",
                        self.session.document().components.len()
                    ));
                });
            });
        });

        egui::CentralPanel::default().show(root, |ui| {
            self.draw_viewport(ui);
        });

        self.draw_unsaved_changes_dialog(&ctx);
        self.draw_import_settings(&ctx);
        self.draw_kinematics_workbench(&ctx);
    }
}

fn draw_four_bar_preview(
    ui: &mut egui::Ui,
    dimensions: FourBarDimensions,
    solution: &FourBarSolution,
) {
    let width = ui.available_width().max(280.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, 220.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(4), Color32::from_gray(24));

    let ground_left = [0.0, 0.0];
    let ground_right = [dimensions.ground_m, 0.0];
    let points = [
        ground_left,
        solution.crank_pin_m,
        solution.rocker_pin_m,
        ground_right,
    ];
    let min_x = points
        .iter()
        .map(|point| point[0])
        .fold(f64::INFINITY, f64::min);
    let max_x = points
        .iter()
        .map(|point| point[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let min_y = points
        .iter()
        .map(|point| point[1])
        .fold(f64::INFINITY, f64::min);
    let max_y = points
        .iter()
        .map(|point| point[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let extent_x = (max_x - min_x).max(dimensions.ground_m * 0.2);
    let extent_y = (max_y - min_y).max(extent_x * 0.25);
    let scale =
        ((rect.width() - 48.0) / extent_x as f32).min((rect.height() - 48.0) / extent_y as f32);
    let center_x = (min_x + max_x) * 0.5;
    let center_y = (min_y + max_y) * 0.5;

    let map_point = |point: [f64; 2]| {
        egui::pos2(
            rect.center().x + ((point[0] - center_x) as f32 * scale),
            rect.center().y - ((point[1] - center_y) as f32 * scale),
        )
    };
    let a = map_point(ground_left);
    let b = map_point(solution.crank_pin_m);
    let c = map_point(solution.rocker_pin_m);
    let d = map_point(ground_right);

    painter.line_segment([a, d], Stroke::new(4.0, Color32::from_gray(125)));
    painter.line_segment([a, b], Stroke::new(4.0, Color32::from_rgb(65, 155, 235)));
    painter.line_segment([b, c], Stroke::new(4.0, Color32::from_rgb(90, 195, 130)));
    painter.line_segment([c, d], Stroke::new(4.0, Color32::from_rgb(220, 155, 65)));
    for point in [a, b, c, d] {
        painter.circle_filled(point, 5.0, Color32::WHITE);
        painter.circle_stroke(point, 5.0, Stroke::new(1.0, Color32::BLACK));
    }
    painter.text(
        a + Vec2::new(0.0, 10.0),
        Align2::CENTER_TOP,
        "Ground pivot",
        FontId::proportional(10.0),
        Color32::LIGHT_GRAY,
    );
    painter.text(
        d + Vec2::new(0.0, 10.0),
        Align2::CENTER_TOP,
        "Output pivot",
        FontId::proportional(10.0),
        Color32::LIGHT_GRAY,
    );
    painter.text(
        rect.left_top() + Vec2::new(8.0, 8.0),
        Align2::LEFT_TOP,
        "Planar linkage preview — not a CAD solid",
        FontId::proportional(10.0),
        Color32::GRAY,
    );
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
