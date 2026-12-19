use eframe::egui::{self, Align2, Color32, FontId, Stroke, Vec2};
#[cfg(feature = "truck-kernel")]
mod feature_asset_staging;
#[cfg(feature = "truck-kernel")]
pub mod feature_worker;
pub mod geometry_snap;
mod viewport;
mod viewport_gpu;
use mecha_application::{
    DocumentCommand, DocumentSession, DocumentSnapshot, ImportLineageApproval,
    MatingFrameCorrectionProposal, OccurrenceDecision, ReconciliationAction,
    ReconciliationDisposition, ReconciliationPreview, ReconciliationTarget,
    ReconciliationTolerance, SketchProfileAnalysis, SketchProfileDiagnostic,
    SketchProfileTolerance, SketchSolvePreview, SketchSolveSettings, analyze_project_mobility,
    analyze_sketch_profiles, apply_mating_frame_correction,
    apply_reconciliation_preview_with_lineage, apply_session_sketch_solve,
    build_import_detachment_preview, build_reconciliation_preview, create_extrude_feature,
    create_pocket_feature, hit_test_sketch_entities, preview_mating_frame_correction,
    preview_session_sketch_solve, preview_sketch_translation, preview_sketch_translation_geometry,
    snap_workplane_coordinates, validate_project_mating_frames,
};
#[cfg(feature = "truck-kernel")]
use mecha_application::{
    FeatureEvaluationSnapshot, FeatureFingerprintContext, compute_feature_fingerprint,
    resolve_feature_plane,
};
use mecha_domain::{
    AssemblyBody, Component, ExtrudeFeatureState, ExtrudeOperation, GeometryAsset,
    ImportEntityKind, ImportIdentityStability, JointType, LengthUnit, ProjectDocument,
    ReferenceFrame, Sketch, SketchConstraint, SketchConstraintKind, SketchEntity, SketchGeometry,
    SketchPointAnchor, SketchPointReference, Transform, UpAxis,
};
use mecha_import::{
    ImportOptions, ImportResult, ImportedAssembly, ImportedDefinition, ImportedOccurrence,
};
use mecha_kinematics::{
    AssemblyBranch, FourBarDimensions, FourBarSolution, FourBarSolver, KinematicMode,
    MatingFrameTolerance,
};
use mecha_project::{
    AssetObject, ManifestExpectation, load_project_with_fingerprint, manifest_expectation,
    normalize_project_path, save_project_with_assets_from_checked,
};
use rfd::FileDialog;
use std::{
    collections::{HashMap, HashSet},
    path::PathBuf,
    sync::{
        Arc,
        mpsc::{self, Receiver, Sender, TryRecvError},
    },
    thread,
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use uuid::Uuid;

fn update_import_journal_stage(
    journal: &Option<(PathBuf, Uuid)>,
    stage: mecha_project::ImportTransactionStage,
    detail: Option<String>,
) -> Result<(), String> {
    if let Some((project_path, transaction_id)) = journal {
        mecha_project::update_import_transaction(project_path, *transaction_id, stage, detail)
            .map(|_| ())
            .map_err(|error| error.to_string())?;
    }
    Ok(())
}

fn discard_import_journal(journal: &Option<(PathBuf, Uuid)>) {
    if let Some((project_path, transaction_id)) = journal {
        let _ = mecha_project::update_import_transaction(
            project_path,
            *transaction_id,
            mecha_project::ImportTransactionStage::Cancelled,
            Some("The user cancelled import review.".to_owned()),
        );
        let _ = mecha_project::remove_import_transaction(project_path, *transaction_id);
    }
}

const MAX_CONCURRENT_VIEWPORT_MESH_DECODERS: usize = 1;

fn decode_viewport_mesh_asset(
    asset: GeometryAsset,
    object: Arc<AssetObject>,
    triangle_budget: usize,
) -> Result<(GeometryAsset, viewport::ViewportMesh), String> {
    if object.sha256 != asset.mesh_sha256 {
        return Err("viewport mesh object digest does not match its manifest asset".to_owned());
    }
    let mesh = viewport::ViewportMesh::decode_with_budget(&asset, &object.bytes, triangle_budget)?;
    Ok((asset, mesh))
}

enum ProjectTaskResult {
    OpenPathSelected(Option<PathBuf>),
    SavePathSelected(Result<Option<(PathBuf, ManifestExpectation)>, String>),
    Saved {
        path: PathBuf,
        snapshot: DocumentSnapshot,
        result: Result<String, String>,
    },
    Opened {
        path: PathBuf,
        result: Result<(ProjectDocument, String), String>,
        import_recovery: Result<Vec<mecha_project::ImportTransactionRecord>, String>,
    },
    ImportPathSelected(Option<PathBuf>),
    Imported {
        path: PathBuf,
        result: Result<(ImportResult, Option<ImportedAssembly>), String>,
        import_journal: Option<(PathBuf, Uuid)>,
    },
    GeometryDecoded {
        asset_id: Uuid,
        requested_mesh_sha256: String,
        result: Box<Result<(GeometryAsset, viewport::ViewportMesh), String>>,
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

struct PendingReconciliationReview {
    path: PathBuf,
    import: ImportResult,
    import_journal: Option<(PathBuf, Uuid)>,
    /// None creates a new lineage; Some updates only the selected lineage.
    lineage_id: Option<Uuid>,
    lineage_name: String,
    /// Explicitly detach source ownership while retaining the native components.
    detached_component_ids: Vec<Uuid>,
    identity_namespace: String,
    identity_contract_version: String,
    assembly: ImportedAssembly,
    decisions: Vec<OccurrenceDecision>,
    preview: ReconciliationPreview,
    error: Option<String>,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
enum SketchViewportTool {
    #[default]
    Select,
    Point,
    Line,
    Circle,
    Arc,
}

struct MechaLabApp {
    session: DocumentSession,
    #[cfg(feature = "truck-kernel")]
    feature_recompute_service: Option<crate::feature_worker::FeatureRecomputeService>,
    #[cfg(feature = "truck-kernel")]
    feature_recompute_ticket: Option<mecha_application::FeatureRecomputeTicket>,
    #[cfg(feature = "truck-kernel")]
    auto_recompute_revision: Option<u64>,
    project_name_input: String,
    current_file: Option<PathBuf>,
    current_file_sha256: Option<String>,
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
    staged_asset_objects: Vec<Arc<AssetObject>>,
    viewport_mesh_cache: HashMap<Uuid, viewport::ViewportMesh>,
    viewport_mesh_requested: HashMap<Uuid, String>,
    viewport_mesh_reserved_triangles: HashMap<Uuid, usize>,
    viewport_mesh_last_used: HashMap<Uuid, u64>,
    viewport_frame_index: u64,
    viewport_mesh_inflight: HashSet<Uuid>,
    viewport_referenced_asset_ids: HashSet<Uuid>,
    viewport_required_asset_indices: Vec<usize>,
    viewport_render_components: Vec<Component>,
    viewport_render_revision: Option<u64>,
    viewport_scratch: viewport::ViewportScratch,
    viewport_camera: viewport::ViewportCamera,
    viewport_gpu: Option<viewport_gpu::GpuViewportRenderer>,
    show_import_settings: bool,
    pending_import_path: Option<PathBuf>,
    import_unit: LengthUnit,
    import_up_axis: UpAxis,
    pending_reconciliation: Option<PendingReconciliationReview>,
    import_transactions: Vec<mecha_project::ImportTransactionRecord>,
    show_import_recovery: bool,
    show_sketch_workbench: bool,
    show_extrude_workbench: bool,
    extrude_source_sketch_id: Option<Uuid>,
    pocket_target_feature_id: Option<Uuid>,
    extrude_feature_name: String,
    extrude_distance_mm: f64,
    sketch_name_input: String,
    sketch_reference_frame_id: Option<Uuid>,
    sketch_selected_id: Option<Uuid>,
    sketch_selected_entity_id: Option<Uuid>,
    sketch_secondary_entity_id: Option<Uuid>,
    sketch_first_anchor: SketchPointAnchor,
    sketch_second_anchor: SketchPointAnchor,
    sketch_distance_mm: f64,
    sketch_angle_deg: f64,
    sketch_radius_constraint_mm: f64,
    sketch_point_mm: [f64; 2],
    sketch_line_start_mm: [f64; 2],
    sketch_line_end_mm: [f64; 2],
    sketch_circle_center_mm: [f64; 2],
    sketch_circle_radius_mm: f64,
    sketch_arc_center_mm: [f64; 2],
    sketch_arc_radius_mm: f64,
    sketch_arc_start_deg: f64,
    sketch_arc_sweep_deg: f64,
    sketch_construction: bool,
    show_sketch_constraint_annotations: bool,
    sketch_viewport_tool: SketchViewportTool,
    sketch_pending_viewport_point_m: Option<[f64; 2]>,
    sketch_pending_arc_start_m: Option<[f64; 2]>,
    pending_sketch_solve_preview: Option<SketchSolvePreview>,
    /// Read-only profile result, bound to the sketch ID and document revision.
    sketch_profile_analysis: Option<(Uuid, u64, SketchProfileAnalysis)>,
    show_assembly_workbench: bool,
    assembly_component_id: Option<Uuid>,
    assembly_frame_body_id: Option<Uuid>,
    assembly_frame_name: String,
    assembly_frame_offset_mm: [f64; 3],
    assembly_joint_name: String,
    assembly_joint_body_a: Option<Uuid>,
    assembly_joint_body_b: Option<Uuid>,
    assembly_joint_frame_a: Option<Uuid>,
    assembly_joint_frame_b: Option<Uuid>,
    assembly_joint_type: JointType,
    assembly_mode: KinematicMode,
    assembly_frame_translation_tolerance_mm: f64,
    assembly_frame_angle_tolerance_deg: f64,
    mating_correction_joint_id: Option<Uuid>,
    mating_correction_moving_body_id: Option<Uuid>,
    pending_mating_correction: Option<MatingFrameCorrectionProposal>,
    confirm_mating_correction_apply: bool,
    mating_correction_apply_acknowledged: bool,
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
            #[cfg(feature = "truck-kernel")]
            feature_recompute_service: None,
            #[cfg(feature = "truck-kernel")]
            feature_recompute_ticket: None,
            #[cfg(feature = "truck-kernel")]
            auto_recompute_revision: None,
            current_file: None,
            current_file_sha256: None,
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
            viewport_mesh_cache: HashMap::new(),
            viewport_mesh_requested: HashMap::new(),
            viewport_mesh_reserved_triangles: HashMap::new(),
            viewport_mesh_last_used: HashMap::new(),
            viewport_frame_index: 0,
            viewport_mesh_inflight: HashSet::new(),
            viewport_referenced_asset_ids: HashSet::new(),
            viewport_required_asset_indices: Vec::new(),
            viewport_render_components: Vec::new(),
            viewport_render_revision: None,
            viewport_scratch: viewport::ViewportScratch::default(),
            viewport_camera: viewport::ViewportCamera::default(),
            viewport_gpu: None,
            show_import_settings: false,
            pending_import_path: None,
            import_unit: LengthUnit::Unknown,
            import_up_axis: UpAxis::Z,
            pending_reconciliation: None,
            import_transactions: Vec::new(),
            show_import_recovery: false,
            show_sketch_workbench: false,
            show_extrude_workbench: false,
            extrude_source_sketch_id: None,
            pocket_target_feature_id: None,
            extrude_feature_name: "Extrusion".to_owned(),
            extrude_distance_mm: 10.0,
            sketch_name_input: "Sketch".to_owned(),
            sketch_reference_frame_id: None,
            sketch_selected_id: None,
            sketch_selected_entity_id: None,
            sketch_secondary_entity_id: None,
            sketch_first_anchor: SketchPointAnchor::Point,
            sketch_second_anchor: SketchPointAnchor::Point,
            sketch_distance_mm: 20.0,
            sketch_angle_deg: 90.0,
            sketch_radius_constraint_mm: 10.0,
            sketch_point_mm: [0.0, 0.0],
            sketch_line_start_mm: [0.0, 0.0],
            sketch_line_end_mm: [50.0, 0.0],
            sketch_circle_center_mm: [0.0, 0.0],
            sketch_circle_radius_mm: 10.0,
            sketch_arc_center_mm: [0.0, 0.0],
            sketch_arc_radius_mm: 10.0,
            sketch_arc_start_deg: 0.0,
            sketch_arc_sweep_deg: 90.0,
            sketch_construction: false,
            show_sketch_constraint_annotations: true,
            sketch_viewport_tool: SketchViewportTool::Select,
            sketch_pending_viewport_point_m: None,
            sketch_pending_arc_start_m: None,
            pending_sketch_solve_preview: None,
            sketch_profile_analysis: None,
            show_assembly_workbench: false,
            assembly_component_id: None,
            assembly_frame_body_id: None,
            assembly_frame_name: "Mating frame".to_owned(),
            assembly_frame_offset_mm: [0.0, 0.0, 0.0],
            assembly_joint_name: "Joint".to_owned(),
            assembly_joint_body_a: None,
            assembly_joint_body_b: None,
            assembly_joint_frame_a: None,
            assembly_joint_frame_b: None,
            assembly_joint_type: JointType::Revolute,
            assembly_mode: KinematicMode::Spatial,
            assembly_frame_translation_tolerance_mm: 0.1,
            assembly_frame_angle_tolerance_deg: 1.0,
            mating_correction_joint_id: None,
            mating_correction_moving_body_id: None,
            pending_mating_correction: None,
            confirm_mating_correction_apply: false,
            mating_correction_apply_acknowledged: false,
        }
    }
}

impl MechaLabApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.set_visuals(egui::Visuals::dark());
        let has_wgpu_render_state = cc.wgpu_render_state.is_some();
        let viewport_gpu = cc
            .wgpu_render_state
            .as_ref()
            .and_then(viewport_gpu::GpuViewportRenderer::new);
        let status = if viewport_gpu.is_some() {
            "Ready. Depth-buffered WGPU viewport initialized; mesh uploads remain frame-local."
                .to_owned()
        } else if has_wgpu_render_state {
            "Ready. Software WGPU adapter detected; using the bounded CPU inspection preview."
                .to_owned()
        } else {
            "Ready. WGPU is unavailable; using the bounded CPU inspection preview.".to_owned()
        };
        Self {
            viewport_gpu,
            status,
            ..Self::default()
        }
    }

    fn request_document_action(&mut self, action: PendingDocumentAction) {
        if self.busy || self.pending_reconciliation.is_some() {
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
                self.viewport_render_revision = None;
                self.viewport_render_components.clear();
                self.current_file = None;
                self.current_file_sha256 = None;
                self.selected_component = None;
                self.staged_asset_objects.clear();
                self.viewport_mesh_cache.clear();
                self.viewport_mesh_last_used.clear();
                self.viewport_mesh_requested
                    .retain(|asset_id, _| self.viewport_mesh_inflight.contains(asset_id));
                self.viewport_mesh_reserved_triangles
                    .retain(|asset_id, _| self.viewport_mesh_inflight.contains(asset_id));
                self.viewport_camera = viewport::ViewportCamera::default();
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
            let is_component = self
                .session
                .document()
                .components
                .iter()
                .any(|component| component.id == selected_id);
            let is_feature_result =
                self.session
                    .document()
                    .extrude_features
                    .iter()
                    .any(|feature| {
                        feature.result_geometry_asset_id.is_some()
                            && feature.state != ExtrudeFeatureState::NeedsRecompute
                            && viewport::feature_render_instance_id(feature.id) == selected_id
                    });
            !is_component && !is_feature_result
        }) {
            self.selected_component = None;
        }
    }

    fn save_current_project(&mut self) {
        if self.busy {
            return;
        }

        if let Some(path) = self.current_file.clone() {
            let Some(fingerprint) = self.current_file_sha256.clone() else {
                self.status =
                    "This project has no verified manifest fingerprint. Reopen it before saving to protect against overwriting external changes."
                        .to_owned();
                self.restore_unsaved_prompt_if_needed();
                return;
            };
            self.start_save_worker(path, ManifestExpectation::Sha256(fingerprint));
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
        let current_file_sha256 = self.current_file_sha256.clone();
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
                let result = selected
                    .map(|selected_path| {
                        let path = normalize_project_path(selected_path)
                            .map_err(|error| error.to_string())?;
                        let expectation = if current_file.as_ref() == Some(&path) {
                            match current_file_sha256 {
                                Some(fingerprint) => ManifestExpectation::Sha256(fingerprint),
                                None => {
                                    return Err(
                                        "The current project has no verified manifest fingerprint. Reopen it before overwriting."
                                            .to_owned(),
                                    );
                                }
                            }
                        } else {
                            manifest_expectation(&path).map_err(|error| error.to_string())?
                        };
                        Ok((path, expectation))
                    })
                    .transpose();
                let _ = task_tx.send(ProjectTaskResult::SavePathSelected(
                    result.map_err(|error| error.to_string()),
                ));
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

    fn start_save_worker(&mut self, path: PathBuf, expected_manifest: ManifestExpectation) {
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
        let staged_asset_objects: Vec<AssetObject> = self
            .staged_asset_objects
            .iter()
            .map(|object| object.as_ref().clone())
            .collect();
        let source_project_path = self.current_file.clone();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-project-save".to_owned())
            .spawn(move || {
                let result = save_project_with_assets_from_checked(
                    &path,
                    &project_snapshot,
                    &staged_asset_objects,
                    source_project_path.as_deref(),
                    expected_manifest,
                )
                .map_err(|error| error.to_string());
                if result.is_ok()
                    && let Ok(records) =
                        mecha_project::finalize_committed_import_transactions(&path)
                {
                    for record in records {
                        if record.stage == mecha_project::ImportTransactionStage::Committed {
                            let _ = mecha_project::remove_import_transaction(
                                &path,
                                record.transaction_id,
                            );
                        }
                    }
                }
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
                        &[
                            "step", "stp", "igs", "iges", "3mf", "obj", "stl", "gltf", "glb",
                        ],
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
        let project_path = self.current_file.clone();
        let task_tx = self.task_tx.clone();
        let spawn_result = thread::Builder::new()
            .name("mechalab-model-import".to_owned())
            .spawn(move || {
                let mut import_journal: Option<(PathBuf, Uuid)> = None;
                let mut staged_source_sha256 = None;
                let staging_result: Result<(), String> = if let Some(journal_path) =
                    project_path.as_ref()
                {
                    match mecha_import::read_import_source_snapshot(&path) {
                        Ok(source_bytes) => {
                            let source_object = AssetObject::from_bytes(source_bytes);
                            staged_source_sha256 = Some(source_object.sha256.clone());
                            let source_file_name = path
                                .file_name()
                                .map(|name| name.to_string_lossy().into_owned())
                                .unwrap_or_else(|| "imported-model".to_owned());
                            match mecha_project::begin_import_transaction(
                                journal_path,
                                &source_file_name,
                                &source_object,
                            ) {
                                Ok(record) => {
                                    import_journal = Some((
                                        journal_path.clone(),
                                        record.transaction_id,
                                    ));
                                    Ok(())
                                }
                                Err(error) => Err(format!(
                                    "Could not persist import recovery snapshot: {error}"
                                )),
                            }
                        }
                        Err(error) => {
                            Err(format!("Could not stage import source snapshot: {error}"))
                        }
                    }
                } else {
                    // An unsaved project has no durable sidecar yet. Parsing
                    // may proceed, but crash recovery becomes available after
                    // the first project save.
                    Ok(())
                };

                let mut result: Result<(ImportResult, Option<ImportedAssembly>), String> =
                    match staging_result {
                        Ok(()) => mecha_import::import_file_with_assembly(&path, options)
                            .map_err(|error| error.to_string()),
                        Err(error) => Err(error),
                    };

                if let Some((journal_path, transaction_id)) = import_journal.as_ref() {
                    if let Ok((import, _)) = &result {
                        if staged_source_sha256.as_deref() == Some(import.source_sha256.as_str()) {
                            if let Err(error) = mecha_project::update_import_transaction(
                                journal_path,
                                *transaction_id,
                                mecha_project::ImportTransactionStage::AwaitingApproval,
                                None,
                            ) {
                                result = Err(format!(
                                    "Import parsed, but its recovery journal could not be advanced: {error}"
                                ));
                            }
                        } else {
                            let detail =
                                "source file changed between journal staging and parser read";
                            let _ = mecha_project::update_import_transaction(
                                journal_path,
                                *transaction_id,
                                mecha_project::ImportTransactionStage::Failed,
                                Some(detail.to_owned()),
                            );
                            result = Err(detail.to_owned());
                        }
                    } else if let Err(error) = &result {
                        let _ = mecha_project::update_import_transaction(
                            journal_path,
                            *transaction_id,
                            mecha_project::ImportTransactionStage::Failed,
                            Some(error.chars().take(4000).collect()),
                        );
                    }
                }

                let _ = task_tx.send(ProjectTaskResult::Imported {
                    path,
                    result,
                    import_journal,
                });
            });
        match spawn_result {
            Ok(_worker) => {
                self.busy = true;
                self.show_import_settings = false;
                self.status = if self.current_file.is_some() {
                    format!("Staging and importing geometry from {display_path}...")
                } else {
                    format!(
                        "Importing geometry from {display_path}... Save the project to enable durable parser recovery."
                    )
                };
            }
            Err(error) => {
                self.status = format!("Could not start geometry import worker: {error}");
            }
        }
    }

    fn apply_import_result(
        &mut self,
        path: PathBuf,
        result: ImportResult,
        source_assembly: Option<ImportedAssembly>,
        import_journal: Option<(PathBuf, Uuid)>,
    ) {
        if result.parts.is_empty() {
            let detail = "The importer returned no usable geometry.".to_owned();
            let _ = update_import_journal_stage(
                &import_journal,
                mecha_project::ImportTransactionStage::Failed,
                Some(detail.clone()),
            );
            self.status = detail;
            return;
        }

        // Interchange formats without a source assembly graph are represented
        // as flat roots. Preserve the native source-ID namespace for each
        // hierarchy-aware adapter; never label 3MF IDs as OCCT XCAF identities.
        let has_source_assembly_identity = source_assembly.is_some();
        let identity_namespace = if !has_source_assembly_identity {
            "mechalab-flat-import-index"
        } else {
            match result.format {
                mecha_domain::GeometryFormat::Step | mecha_domain::GeometryFormat::Iges => {
                    "occt-xcaf-label-entry-path"
                }
                mecha_domain::GeometryFormat::ThreeMf => "3mf-object-and-build-component-path",
                _ => "mechalab-interchange-source-id",
            }
        }
        .to_owned();
        let identity_contract_version = "1".to_owned();
        let assembly = source_assembly.unwrap_or_else(|| {
            let definitions: Vec<_> = result
                .parts
                .iter()
                .enumerate()
                .map(|(index, part)| ImportedDefinition {
                    source_id: format!("flat-part:{index}"),
                    name: part.name.clone(),
                    kind: mecha_import::ImportedDefinitionKind::Part,
                    geometry_part_index: Some(index),
                    appearance: None,
                    cylindrical_features: Vec::new(),
                })
                .collect();
            let occurrences: Vec<_> = result
                .parts
                .iter()
                .enumerate()
                .map(|(index, part)| ImportedOccurrence {
                    source_id: format!("flat-occurrence:{index}"),
                    definition_id: format!("flat-part:{index}"),
                    name: part.name.clone(),
                    parent_occurrence_id: None,
                    transform: part.transform.clone(),
                })
                .collect();
            ImportedAssembly {
                source_document_id: Some(format!("flat:{}", result.source_sha256)),
                definitions,
                occurrences,
            }
        });
        let decisions: Vec<_> = assembly
            .occurrences
            .iter()
            .map(|occurrence| OccurrenceDecision {
                occurrence_id: occurrence.source_id.clone(),
                target: ReconciliationTarget::AddAsNew,
            })
            .collect();

        let reviewed = match build_reconciliation_preview(
            self.session.document(),
            &result,
            &assembly,
            &decisions,
            ReconciliationTolerance::default(),
        ) {
            Ok(preview) => preview,
            Err(error) => {
                let detail = format!("Import preview rejected; project unchanged: {error}");
                let _ = update_import_journal_stage(
                    &import_journal,
                    mecha_project::ImportTransactionStage::Failed,
                    Some(detail.clone()),
                );
                self.status = detail;
                return;
            }
        };

        let part_count = result.parts.len();
        let assembly_has_hierarchy = assembly
            .occurrences
            .iter()
            .any(|occurrence| occurrence.parent_occurrence_id.is_some());
        self.show_assembly_workbench = false;
        self.show_kinematics_workbench = false;
        let lineage_name = path
            .file_stem()
            .map(|name| name.to_string_lossy().trim().to_owned())
            .filter(|name| !name.is_empty())
            .unwrap_or_else(|| "Imported source".to_owned());
        self.pending_reconciliation = Some(PendingReconciliationReview {
            path,
            import: result,
            import_journal,
            lineage_id: None,
            lineage_name,
            detached_component_ids: Vec::new(),
            identity_namespace,
            identity_contract_version,
            assembly,
            decisions,
            preview: reviewed,
            error: None,
        });
        self.status = if assembly_has_hierarchy {
            format!(
                "Review {} native STEP occurrence(s) across {} definition(s). Nothing has been changed yet.",
                self.pending_reconciliation
                    .as_ref()
                    .map_or(0, |pending| pending.assembly.occurrences.len()),
                self.pending_reconciliation
                    .as_ref()
                    .map_or(0, |pending| pending.assembly.definitions.len())
            )
        } else {
            format!("Review {part_count} flat geometry part(s). Nothing has been changed yet.")
        };
    }

    fn refresh_reconciliation_preview(&mut self) {
        let Some(pending) = self.pending_reconciliation.as_mut() else {
            return;
        };
        match build_reconciliation_preview(
            self.session.document(),
            &pending.import,
            &pending.assembly,
            &pending.decisions,
            pending.preview.tolerance,
        ) {
            Ok(preview) => {
                pending.preview = preview;
                pending.error = None;
            }
            Err(error) => pending.error = Some(error.to_string()),
        }
    }

    fn apply_pending_reconciliation(&mut self) {
        let Some(mut pending) = self.pending_reconciliation.take() else {
            return;
        };
        let source_file_name = pending
            .path
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_else(|| "imported-model".to_owned());
        let expected_revision = self.session.revision();

        let approved_at_unix_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_millis()
            .min(u128::from(u64::MAX)) as u64;
        let approval = ImportLineageApproval {
            lineage_id: pending.lineage_id.unwrap_or_else(Uuid::new_v4),
            name: pending.lineage_name.trim().to_owned(),
            identity_namespace: pending.identity_namespace.clone(),
            identity_contract_version: pending.identity_contract_version.clone(),
            identity_stability: ImportIdentityStability::SnapshotScoped,
            source_file_length_units: pending.import.source_file_length_units.clone(),
            detached_component_ids: pending.detached_component_ids.clone(),
            // XCAF hierarchy and definition reuse are retained, but the helper
            // has not yet proven every source product/occurrence is represented.
            // Missing records therefore remain non-destructive by default.
            snapshot_complete: false,
            approved_at_unix_ms,
        };
        match apply_reconciliation_preview_with_lineage(
            &mut self.session,
            expected_revision,
            &pending.import,
            &pending.assembly,
            &pending.preview,
            &source_file_name,
            approval,
        ) {
            Ok(applied) => {
                let journal_update = update_import_journal_stage(
                    &pending.import_journal,
                    mecha_project::ImportTransactionStage::AppliedUnsaved,
                    None,
                );
                self.staged_asset_objects
                    .extend(applied.staged_asset_objects.into_iter().map(Arc::new));
                self.selected_component = applied
                    .added_component_ids
                    .first()
                    .or_else(|| applied.updated_component_ids.first())
                    .copied()
                    .or(self.selected_component);
                let warning_count = pending.import.warnings.len()
                    + pending
                        .import
                        .parts
                        .iter()
                        .map(|part| part.warnings.len())
                        .sum::<usize>();
                self.status = format!(
                    "Approved import lineage: {}. Applied {} added, {} updated, {} warning(s). Save the project to persist geometry assets and source snapshot.{}",
                    pending.lineage_name,
                    applied.added_component_ids.len(),
                    applied.updated_component_ids.len(),
                    warning_count,
                    journal_update
                        .err()
                        .map(|error| format!(" Import recovery journal update failed: {error}"))
                        .unwrap_or_default(),
                );
                if !applied.receipt.changed {
                    self.status =
                        "The reviewed import did not change the active project.".to_owned();
                }
            }
            Err(error) => {
                pending.error = Some(error.to_string());
                self.status = format!("Import review not applied: {error}");
                self.pending_reconciliation = Some(pending);
            }
        }
    }

    fn draw_reconciliation_review(&mut self, ctx: &egui::Context) {
        if self.pending_reconciliation.is_none() {
            return;
        }

        let document = self.session.document().clone();
        let components = document.components.clone();
        let mut open = true;
        let mut decisions_changed = false;
        let mut request_apply = false;
        let mut cancel = false;

        egui::Window::new("Review imported geometry")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .default_width(760.0)
            .show(ctx, |ui| {
                let Some(pending) = self.pending_reconciliation.as_mut() else {
                    return;
                };
                ui.label(format!(
                    "Source: {}",
                    pending
                        .path
                        .file_name()
                        .unwrap_or_default()
                        .to_string_lossy()
                ));
                ui.weak(format!(
                    "{} occurrence(s). The preview is read-only until Apply is pressed.",
                    pending.preview.entries.len()
                ));

                let existing_lineages = document.import_lineages.clone();
                let compatible_lineages: Vec<_> = existing_lineages
                    .iter()
                    .filter(|lineage| {
                        lineage.identity_namespace == pending.identity_namespace
                            && lineage.identity_contract_version
                                == pending.identity_contract_version
                            && lineage.identity_stability == ImportIdentityStability::SnapshotScoped
                    })
                    .collect();
                ui.group(|ui| {
                    ui.strong("Source lineage");
                    let selected_text = pending
                        .lineage_id
                        .and_then(|id| existing_lineages.iter().find(|lineage| lineage.id == id))
                        .map(|lineage| format!("Update: {}", lineage.name))
                        .unwrap_or_else(|| "Create a new import lineage".to_owned());
                    egui::ComboBox::from_id_salt("import-lineage-target")
                        .selected_text(selected_text)
                        .show_ui(ui, |ui| {
                            if ui
                                .selectable_value(
                                    &mut pending.lineage_id,
                                    None,
                                    "Create a new import lineage",
                                )
                                .changed()
                            {
                                pending.detached_component_ids.clear();
                                pending.lineage_name = pending
                                    .path
                                    .file_stem()
                                    .map(|name| name.to_string_lossy().trim().to_owned())
                                    .filter(|name| !name.is_empty())
                                    .unwrap_or_else(|| "Imported source".to_owned());
                                pending.error = None;
                            }
                            for lineage in &compatible_lineages {
                                if ui
                                    .selectable_value(
                                        &mut pending.lineage_id,
                                        Some(lineage.id),
                                        format!(
                                            "Update: {} (revision {})",
                                            lineage.name, lineage.approved_revision
                                        ),
                                    )
                                    .changed()
                                {
                                    pending.lineage_name = lineage.name.clone();
                                    pending.detached_component_ids.clear();
                                    pending.error = None;
                                }
                            }
                        });
                    ui.horizontal(|ui| {
                        ui.label("Lineage name");
                        if ui.text_edit_singleline(&mut pending.lineage_name).changed() {
                            pending.error = None;
                        }
                    });
                    if pending.lineage_name.trim().is_empty() {
                        ui.colored_label(Color32::LIGHT_RED, "A lineage name is required.");
                    }
                    ui.small(format!(
                        "Identity namespace: {} (contract {}). Snapshot-scoped IDs; cross-revision stability is not guaranteed.",
                        pending.identity_namespace, pending.identity_contract_version
                    ));
                    if !existing_lineages.is_empty() && compatible_lineages.is_empty() {
                        ui.small("Existing lineages use a different source identity scheme. Create a new lineage rather than mixing identities.");
                    }
                    ui.small("Snapshot completeness: incomplete. Missing source records are candidates for detachment only; they are never deleted automatically.");
                });

                let selected_component_ids: Vec<Uuid> = pending
                    .decisions
                    .iter()
                    .filter_map(|decision| match decision.target {
                        ReconciliationTarget::ExistingComponent(component_id) => Some(component_id),
                        ReconciliationTarget::AddAsNew => None,
                    })
                    .collect();
                let detachment_candidates = pending
                    .lineage_id
                    .map(|lineage_id| {
                        build_import_detachment_preview(
                            &document,
                            lineage_id,
                            &selected_component_ids,
                        )
                    })
                    .unwrap_or_default();

                if !detachment_candidates.is_empty() {
                    ui.group(|ui| {
                        ui.strong("Previously managed components absent from this mapping");
                        ui.label("This flat preview is incomplete: an absent occurrence is not proof that the CAD source deleted it. Inspect the source before approving a detachment.");
                        ui.label("Detachment removes only source ownership; it keeps the component, geometry, rigid body, frames, joints, and user edits.");
                        for candidate in &detachment_candidates {
                            let mut checked = pending
                                .detached_component_ids
                                .contains(&candidate.component_id);
                            let label = format!(
                                "Detach {} [{}] — {} body, {} frame, {} joint(s)",
                                candidate.component_name,
                                &candidate.component_id.to_string()[..8],
                                candidate.body_count,
                                candidate.frame_count,
                                candidate.joint_count
                            );
                            if ui.checkbox(&mut checked, label).changed() {
                                if checked {
                                    if !pending
                                        .detached_component_ids
                                        .contains(&candidate.component_id)
                                    {
                                        pending
                                            .detached_component_ids
                                            .push(candidate.component_id);
                                    }
                                } else {
                                    pending
                                        .detached_component_ids
                                        .retain(|id| *id != candidate.component_id);
                                }
                                pending.error = None;
                            }
                            ui.small(format!(
                                "Source occurrence: {}",
                                candidate.source_occurrence_id
                            ));
                        }
                        let all_detachments_approved = detachment_candidates.iter().all(
                            |candidate| {
                                pending
                                    .detached_component_ids
                                    .contains(&candidate.component_id)
                            },
                        );
                        if all_detachments_approved {
                            ui.colored_label(
                                Color32::LIGHT_GREEN,
                                "All listed ownership detachments are explicitly approved.",
                            );
                        } else {
                            ui.colored_label(
                                Color32::YELLOW,
                                "Select every detachment you approve before applying this source update.",
                            );
                        }
                    });
                } else if pending.lineage_id.is_some() {
                    ui.weak("No previously managed component needs detachment for this mapping.");
                }
                ui.separator();

                egui::ScrollArea::vertical()
                    .max_height(420.0)
                    .show(ui, |ui| {
                        for (index, decision) in pending.decisions.iter_mut().enumerate() {
                            let Some(entry) = pending.preview.entries.get(index) else {
                                continue;
                            };
                            ui.group(|ui| {
                                ui.horizontal(|ui| {
                                    ui.strong(&entry.display_name);
                                    ui.weak(format!(
                                        "Geometry part {}",
                                        entry
                                            .geometry_part_index
                                            .map(|part| (part + 1).to_string())
                                            .unwrap_or_else(|| "none".to_owned())
                                    ));
                                });
                                let selected_text = match decision.target {
                                    ReconciliationTarget::AddAsNew => "Add as new".to_owned(),
                                    ReconciliationTarget::ExistingComponent(component_id) => {
                                        components
                                            .iter()
                                            .find(|component| component.id == component_id)
                                            .map(|component| format!("Map to: {}", component.name))
                                            .unwrap_or_else(|| {
                                                "Mapped component no longer exists".to_owned()
                                            })
                                    }
                                };
                                egui::ComboBox::from_id_salt((
                                    "reconciliation-target",
                                    decision.occurrence_id.as_str(),
                                ))
                                .selected_text(selected_text)
                                .show_ui(ui, |ui| {
                                    if ui
                                        .selectable_value(
                                            &mut decision.target,
                                            ReconciliationTarget::AddAsNew,
                                            "Add as new component",
                                        )
                                        .changed()
                                    {
                                        decisions_changed = true;
                                    }
                                    for component in &components {
                                        let label = format!(
                                            "Map to: {} ({})",
                                            component.name,
                                            component
                                                .id
                                                .to_string()
                                                .chars()
                                                .take(8)
                                                .collect::<String>()
                                        );
                                        if ui
                                            .selectable_value(
                                                &mut decision.target,
                                                ReconciliationTarget::ExistingComponent(
                                                    component.id,
                                                ),
                                                label,
                                            )
                                            .changed()
                                        {
                                            decisions_changed = true;
                                        }
                                    }
                                });

                                let disposition = match &entry.disposition {
                                    ReconciliationDisposition::Unresolved(reason) => {
                                        format!("Unresolved: {reason:?}")
                                    }
                                    ReconciliationDisposition::Planned(
                                        ReconciliationAction::Keep { .. },
                                    ) => "No change (same geometry and placement)".to_owned(),
                                    ReconciliationDisposition::Planned(
                                        ReconciliationAction::UpdatePlacement { .. },
                                    ) => "Update placement only".to_owned(),
                                    ReconciliationDisposition::Planned(
                                        ReconciliationAction::ReplaceGeometry { .. },
                                    ) => "Replace geometry".to_owned(),
                                    ReconciliationDisposition::Planned(
                                        ReconciliationAction::AddComponent { .. },
                                    ) => "Add new component".to_owned(),
                                };
                                ui.small(format!(
                                    "Proposed action: {disposition}. Exact mesh candidates: {}.",
                                    entry.exact_geometry_candidates.len()
                                ));
                            });
                        }
                    });

                if let Some(error) = &pending.error {
                    ui.colored_label(Color32::LIGHT_RED, error);
                } else if pending.preview.has_unresolved_entries() {
                    ui.colored_label(
                        Color32::YELLOW,
                        "Resolve every unresolved occurrence before applying this import.",
                    );
                } else {
                    ui.weak("Applying will create one undoable document transaction.");
                }

                ui.separator();
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(
                            pending.error.is_none()
                                && !pending.preview.has_unresolved_entries()
                                && !pending.lineage_name.trim().is_empty()
                                && detachment_candidates.iter().all(|candidate| {
                                    pending
                                        .detached_component_ids
                                        .contains(&candidate.component_id)
                                }),
                            egui::Button::new("Apply reviewed import"),
                        )
                        .clicked()
                    {
                        request_apply = true;
                    }
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                });
            });

        if decisions_changed {
            self.refresh_reconciliation_preview();
            if let Some(pending) = self.pending_reconciliation.as_mut()
                && let Some(lineage_id) = pending.lineage_id
                && let Some(lineage) = self
                    .session
                    .document()
                    .import_lineages
                    .iter()
                    .find(|lineage| lineage.id == lineage_id)
            {
                let selected_component_ids: Vec<Uuid> = pending
                    .decisions
                    .iter()
                    .filter_map(|decision| match decision.target {
                        ReconciliationTarget::ExistingComponent(component_id) => Some(component_id),
                        ReconciliationTarget::AddAsNew => None,
                    })
                    .collect();
                let previously_owned_ids: Vec<Uuid> = lineage
                    .mappings
                    .iter()
                    .filter(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence)
                    .filter_map(|mapping| mapping.component_id)
                    .collect();
                pending.detached_component_ids.retain(|component_id| {
                    previously_owned_ids.contains(component_id)
                        && !selected_component_ids.contains(component_id)
                });
            }
        }
        if cancel || !open {
            if let Some(pending) = self.pending_reconciliation.as_ref() {
                discard_import_journal(&pending.import_journal);
            }
            self.pending_reconciliation = None;
            self.status = "Import review cancelled. The project was not changed.".to_owned();
        } else if request_apply {
            self.apply_pending_reconciliation();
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
                let native_xcaf = cfg!(all(
                    feature = "step-xcaf-native-helper",
                    target_os = "linux"
                )) && matches!(extension.as_str(), "step" | "stp" | "igs" | "iges");
                let embedded_unit_format = extension == "3mf";
                if extension == "gltf" || extension == "glb" {
                    ui.label("glTF/GLB specify meters and Y-up; MechaLab converts this to +Z-up.");
                } else if native_xcaf {
                    ui.label("Native OCCT/XCAF reads the transferred document unit and preserves source-file unit metadata.");
                    ui.label("Current coordinate contract: right-handed +Z-up. Other source-up conventions are not converted yet.");
                } else if embedded_unit_format {
                    ui.label("3MF supplies its own model unit, component resources and build placements. MechaLab preserves the reusable object graph.");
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
                    let unit_ready = native_xcaf
                        || embedded_unit_format
                        || extension == "gltf"
                        || extension == "glb"
                        || self.import_unit != LengthUnit::Unknown;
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
        let path = match normalize_project_path(path) {
            Ok(path) => path,
            Err(error) => {
                self.status = format!("Could not open project: {error}");
                return;
            }
        };
        let display_path = path.display().to_string();
        let task_tx = self.task_tx.clone();

        let spawn_result = thread::Builder::new()
            .name("mechalab-project-open".to_owned())
            .spawn(move || {
                let result =
                    load_project_with_fingerprint(&path).map_err(|error| error.to_string());
                let mut import_recovery = if result.is_ok() {
                    mecha_project::recover_import_transactions(&path)
                        .map_err(|error| error.to_string())
                } else {
                    Ok(Vec::new())
                };
                if let Ok(records) = &mut import_recovery {
                    let committed_ids: Vec<Uuid> = records
                        .iter()
                        .filter(|record| {
                            record.stage == mecha_project::ImportTransactionStage::Committed
                        })
                        .map(|record| record.transaction_id)
                        .collect();
                    for transaction_id in committed_ids {
                        let _ = mecha_project::remove_import_transaction(&path, transaction_id);
                    }
                    records.retain(|record| {
                        record.stage != mecha_project::ImportTransactionStage::Committed
                    });
                }
                let _ = task_tx.send(ProjectTaskResult::Opened {
                    path,
                    result,
                    import_recovery,
                });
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
                Ok(ProjectTaskResult::SavePathSelected(result)) => {
                    self.busy = false;
                    match result {
                        Ok(Some((path, expectation))) => {
                            self.start_save_worker(path, expectation);
                        }
                        Ok(None) => {
                            self.status = "Save cancelled.".to_owned();
                            self.restore_unsaved_prompt_if_needed();
                        }
                        Err(error) => {
                            self.status = format!("Could not prepare save: {error}");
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
                        Ok(manifest_sha256) => match self.session.mark_saved(&snapshot) {
                            Ok(()) => {
                                self.current_file = Some(path.clone());
                                self.current_file_sha256 = Some(manifest_sha256);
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
                            self.status =
                                "Choose units and coordinate metadata before importing.".to_owned();
                        }
                        None => self.status = "Geometry import cancelled.".to_owned(),
                    }
                }
                Ok(ProjectTaskResult::Imported {
                    path,
                    result,
                    import_journal,
                }) => {
                    self.busy = false;
                    match result {
                        Ok((imported, assembly)) => {
                            self.apply_import_result(path, imported, assembly, import_journal);
                        }
                        Err(error) => self.status = format!("Geometry import failed: {error}"),
                    }
                }
                Ok(ProjectTaskResult::GeometryDecoded {
                    asset_id,
                    requested_mesh_sha256,
                    result,
                }) => {
                    self.viewport_mesh_inflight.remove(&asset_id);
                    let request_is_current = self
                        .viewport_mesh_requested
                        .get(&asset_id)
                        .is_some_and(|digest| digest == &requested_mesh_sha256);
                    let reserved_budget = if request_is_current {
                        self.viewport_mesh_requested.remove(&asset_id);
                        self.viewport_mesh_reserved_triangles
                            .remove(&asset_id)
                            .unwrap_or(0)
                    } else {
                        0
                    };

                    match *result {
                        Ok((asset, mesh)) => {
                            let referenced_by_component = self
                                .viewport_render_components
                                .iter()
                                .any(|component| component.geometry_asset_id == Some(asset_id));
                            let still_current = request_is_current
                                && referenced_by_component
                                && asset.mesh_sha256 == requested_mesh_sha256
                                && self
                                    .session
                                    .document()
                                    .geometry_assets
                                    .iter()
                                    .find(|current| current.id == asset_id)
                                    .is_some_and(|current| {
                                        current.mesh_sha256 == requested_mesh_sha256
                                            && current.mesh_byte_length == asset.mesh_byte_length
                                    });
                            if still_current {
                                let cached_triangles: usize = self
                                    .viewport_mesh_cache
                                    .values()
                                    .map(|cached| cached.triangle_count())
                                    .sum();
                                let other_reserved_triangles: usize = self
                                    .viewport_mesh_reserved_triangles
                                    .values()
                                    .copied()
                                    .sum();
                                let mesh_triangles = mesh.triangle_count();
                                let fits_reserved_cache = mesh_triangles <= reserved_budget
                                    && cached_triangles
                                        .saturating_add(other_reserved_triangles)
                                        .saturating_add(mesh_triangles)
                                        <= viewport::MAX_VIEWPORT_CACHED_TRIANGLES;
                                if fits_reserved_cache {
                                    self.viewport_mesh_cache.insert(asset_id, mesh);
                                    self.viewport_mesh_last_used
                                        .insert(asset_id, self.viewport_frame_index);
                                } else {
                                    self.status = "Viewport preview cache reservation changed; geometry remains available in the project but was not retained in memory.".to_owned();
                                }
                            }
                        }
                        Err(error) => {
                            if request_is_current {
                                self.viewport_mesh_requested
                                    .insert(asset_id, requested_mesh_sha256);
                                self.status =
                                    format!("Viewport geometry load/decode failed: {error}");
                            }
                        }
                    }
                }
                Ok(ProjectTaskResult::Opened {
                    path,
                    result,
                    import_recovery,
                }) => {
                    self.busy = false;
                    match result {
                        Ok((project, manifest_sha256)) => match DocumentSession::new_clean(project)
                        {
                            Ok(session) => {
                                self.project_name_input = session.document().name.clone();
                                self.selected_component = None;
                                self.session = session;
                                self.viewport_render_revision = None;
                                self.viewport_render_components.clear();
                                self.current_file = Some(path.clone());
                                self.current_file_sha256 = Some(manifest_sha256);
                                self.staged_asset_objects.clear();
                                self.viewport_mesh_cache.clear();
                                self.viewport_mesh_last_used.clear();
                                self.viewport_mesh_requested.retain(|asset_id, _| {
                                    self.viewport_mesh_inflight.contains(asset_id)
                                });
                                self.viewport_mesh_reserved_triangles.retain(|asset_id, _| {
                                    self.viewport_mesh_inflight.contains(asset_id)
                                });
                                self.viewport_camera = viewport::ViewportCamera::default();
                                self.pending_document_action = None;
                                self.show_unsaved_dialog = false;
                                let (import_records, import_recovery_error) = match import_recovery
                                {
                                    Ok(records) => (records, None),
                                    Err(error) => (Vec::new(), Some(error)),
                                };
                                self.import_transactions = import_records;
                                self.show_import_recovery = !self.import_transactions.is_empty();
                                let interrupted_count = self
                                    .import_transactions
                                    .iter()
                                    .filter(|record| {
                                        record.stage
                                            == mecha_project::ImportTransactionStage::Interrupted
                                    })
                                    .count();
                                self.status = if interrupted_count > 0 {
                                    format!(
                                        "Opened project from {}. Recovered {interrupted_count} interrupted import(s); source snapshots are preserved.",
                                        path.display()
                                    )
                                } else {
                                    format!("Opened project from {}", path.display())
                                };
                                if let Some(error) = import_recovery_error {
                                    self.status.push_str(&format!(
                                        " Import recovery scan failed: {error}"
                                    ));
                                }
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

    fn draw_import_recovery(&mut self, ctx: &egui::Context) {
        if !self.show_import_recovery {
            return;
        }

        let mut open = true;
        let mut discard_ids = Vec::new();
        egui::Window::new("Import recovery")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .default_width(560.0)
            .show(ctx, |ui| {
                ui.label(
                    "These records describe parser work that did not reach a saved project state.",
                );
                ui.weak(
                    "Exact source snapshots are preserved in the project sidecar. Automatic parser replay is not performed; use Import model to re-run the original source, then discard obsolete records.",
                );
                ui.separator();

                if self.import_transactions.is_empty() {
                    ui.weak("No outstanding import records.");
                }

                for record in &self.import_transactions {
                    ui.group(|ui| {
                        ui.horizontal(|ui| {
                            ui.strong(&record.source_file_name);
                            ui.label(format!("{:?}", record.stage));
                        });
                        ui.small(format!(
                            "{} bytes · SHA-256 {}",
                            record.source_byte_length,
                            record.source_sha256
                        ));
                        if let Some(detail) = &record.detail {
                            ui.label(detail);
                        }
                        if ui.button("Discard recovery record").clicked() {
                            discard_ids.push(record.transaction_id);
                        }
                    });
                }
            });

        self.show_import_recovery = open && !self.import_transactions.is_empty();
        if discard_ids.is_empty() {
            return;
        }

        let Some(project_path) = self.current_file.as_ref() else {
            self.status = "Cannot discard import records without an open project path.".to_owned();
            return;
        };
        let mut removed = 0;
        for transaction_id in discard_ids {
            match mecha_project::remove_import_transaction(project_path, transaction_id) {
                Ok(()) => {
                    removed += 1;
                    self.import_transactions
                        .retain(|record| record.transaction_id != transaction_id);
                }
                Err(error) => {
                    self.status = format!("Could not discard import record: {error}");
                }
            }
        }
        if removed > 0 {
            self.status = format!("Discarded {removed} import recovery record(s).");
        }
        self.show_import_recovery = !self.import_transactions.is_empty();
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

                // A planar four-bar has four links including ground and four
                // one-DOF revolute pairs. Grübler–Kutzbach gives
                // M = 3(4 - 1) - 2(4) = 1 nominal degree of freedom.
                ui.horizontal(|ui| {
                    ui.strong("Nominal mobility: 1 DOF");
                    ui.weak("(planar Grübler–Kutzbach estimate for a 4R loop)");
                });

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

    fn create_body_for_component(&mut self, component_id: Uuid) {
        let Some(component) = self
            .session
            .document()
            .components
            .iter()
            .find(|component| component.id == component_id)
            .cloned()
        else {
            self.status = "Selected component no longer exists.".to_owned();
            return;
        };
        if self
            .session
            .document()
            .bodies
            .iter()
            .any(|body| body.component_id == component_id)
        {
            self.status = "This component already has a rigid body.".to_owned();
            return;
        }
        let grounded = self.session.document().bodies.is_empty();
        let body = AssemblyBody::new(component.name.clone(), component.id, grounded);
        let frame = ReferenceFrame::new("Origin", body.id, Transform::identity());
        let body_id = body.id;
        match self.session.execute_batch(
            vec![
                DocumentCommand::AddAssemblyBody { body },
                DocumentCommand::AddReferenceFrame { frame },
            ],
            self.session.revision(),
        ) {
            Ok(_) => {
                self.assembly_frame_body_id = Some(body_id);
                self.status = format!("Created rigid body for {}.", component.name);
            }
            Err(error) => self.status = format!("Could not create rigid body: {error}"),
        }
    }

    fn set_grounded_body(&mut self, body_id: Uuid) {
        let commands = self
            .session
            .document()
            .bodies
            .iter()
            .filter(|body| body.grounded != (body.id == body_id))
            .map(|body| DocumentCommand::SetAssemblyBodyGrounded {
                body_id: body.id,
                grounded: body.id == body_id,
            })
            .collect::<Vec<_>>();
        match self
            .session
            .execute_batch(commands, self.session.revision())
        {
            Ok(_) => self.status = "Grounded body updated.".to_owned(),
            Err(error) => self.status = format!("Could not change grounded body: {error}"),
        }
    }

    fn add_reference_frame(&mut self, body_id: Uuid) {
        let name = self.assembly_frame_name.trim().to_owned();
        if name.is_empty() {
            self.status = "Reference frame name cannot be empty.".to_owned();
            return;
        }
        let mut transform = Transform::identity();
        transform.position_m = self.assembly_frame_offset_mm.map(|value| value * 0.001);
        let frame = ReferenceFrame::new(name, body_id, transform);
        let frame_id = frame.id;
        match self.session.execute(
            DocumentCommand::AddReferenceFrame { frame },
            self.session.revision(),
        ) {
            Ok(_) => {
                self.status = "Reference frame added.".to_owned();
                if self.assembly_joint_body_a == Some(body_id) {
                    self.assembly_joint_frame_a = Some(frame_id);
                } else if self.assembly_joint_body_b == Some(body_id) {
                    self.assembly_joint_frame_b = Some(frame_id);
                }
            }
            Err(error) => self.status = format!("Could not add reference frame: {error}"),
        }
    }

    fn add_assembly_joint(
        &mut self,
        name: String,
        kind: JointType,
        body_a_id: Uuid,
        body_b_id: Uuid,
        frame_a_id: Uuid,
        frame_b_id: Uuid,
    ) {
        let name = name.trim();
        if name.is_empty() {
            self.status = "Joint name cannot be empty.".to_owned();
            return;
        }
        if body_a_id == body_b_id {
            self.status = "A joint must connect two different bodies.".to_owned();
            return;
        }
        let joint = mecha_domain::AssemblyJoint::new(
            name.to_owned(),
            kind,
            body_a_id,
            body_b_id,
            frame_a_id,
            frame_b_id,
        );
        match self.session.execute(
            DocumentCommand::AddAssemblyJoint { joint },
            self.session.revision(),
        ) {
            Ok(_) => self.status = "Assembly joint added.".to_owned(),
            Err(error) => self.status = format!("Could not add assembly joint: {error}"),
        }
    }

    fn sketch_drag_translation_delta(
        &self,
        start_m: [f64; 2],
        end_m: [f64; 2],
    ) -> ([f64; 2], bool) {
        let raw_delta = [end_m[0] - start_m[0], end_m[1] - start_m[1]];
        let snap_interval_m = self
            .viewport_camera
            .snap_enabled
            .then_some(self.viewport_camera.snap_interval_mm / 1_000.0);
        mecha_application::sketch_drag_translation_delta(start_m, end_m, snap_interval_m)
            .map_or((raw_delta, false), |delta| {
                (delta, snap_interval_m.is_some())
            })
    }

    fn handle_sketch_viewport_click(
        &mut self,
        raw_coordinates_m: [f64; 2],
        geometry_snap: Option<viewport::WorkplaneSnapClick>,
    ) {
        let Some(sketch_id) = self.sketch_selected_id else {
            self.status = "Create or select a sketch before drawing in the viewport.".to_owned();
            return;
        };
        let snap_note = geometry_snap
            .map(|snap| {
                format!(
                    " · snapped to {} ({:.1} px)",
                    snap.feature_label, snap.distance_pixels
                )
            })
            .unwrap_or_default();
        let coordinates_m = if let Some(snap) = geometry_snap {
            snap.coordinates_m
        } else if self.viewport_camera.snap_enabled {
            let interval_m = self.viewport_camera.snap_interval_mm / 1_000.0;
            snap_workplane_coordinates(raw_coordinates_m, interval_m).unwrap_or(raw_coordinates_m)
        } else {
            raw_coordinates_m
        };
        let command = match self.sketch_viewport_tool {
            SketchViewportTool::Select => return,
            SketchViewportTool::Point => {
                let mut entity = SketchEntity::new(SketchGeometry::Point {
                    position_m: coordinates_m,
                });
                entity.construction = self.sketch_construction;
                Some(entity)
            }
            SketchViewportTool::Line => {
                if let Some(start_m) = self.sketch_pending_viewport_point_m.take() {
                    if (coordinates_m[0] - start_m[0]).hypot(coordinates_m[1] - start_m[1])
                        <= 1.0e-12
                    {
                        self.status = "Line endpoints must be distinct.".to_owned();
                        return;
                    }
                    let mut entity = SketchEntity::new(SketchGeometry::LineSegment {
                        start_m,
                        end_m: coordinates_m,
                    });
                    entity.construction = self.sketch_construction;
                    Some(entity)
                } else {
                    self.sketch_pending_viewport_point_m = Some(coordinates_m);
                    self.status = format!(
                        "Line start set at ({:.3}, {:.3}) mm. Click the end point.{}",
                        coordinates_m[0] * 1_000.0,
                        coordinates_m[1] * 1_000.0,
                        snap_note
                    );
                    return;
                }
            }
            SketchViewportTool::Circle => {
                if let Some(center_m) = self.sketch_pending_viewport_point_m.take() {
                    let radius_m =
                        (coordinates_m[0] - center_m[0]).hypot(coordinates_m[1] - center_m[1]);
                    if radius_m <= 1.0e-12 {
                        self.status = "Circle radius must be greater than zero.".to_owned();
                        return;
                    }
                    let mut entity =
                        SketchEntity::new(SketchGeometry::Circle { center_m, radius_m });
                    entity.construction = self.sketch_construction;
                    Some(entity)
                } else {
                    self.sketch_pending_viewport_point_m = Some(coordinates_m);
                    self.status = format!(
                        "Circle center set at ({:.3}, {:.3}) mm. Click a point on the circumference.{}",
                        coordinates_m[0] * 1_000.0,
                        coordinates_m[1] * 1_000.0,
                        snap_note
                    );
                    return;
                }
            }
            SketchViewportTool::Arc => {
                if let Some(center_m) = self.sketch_pending_viewport_point_m {
                    if let Some(start_m) = self.sketch_pending_arc_start_m.take() {
                        let radius_m = (start_m[0] - center_m[0]).hypot(start_m[1] - center_m[1]);
                        let end_radius_m =
                            (coordinates_m[0] - center_m[0]).hypot(coordinates_m[1] - center_m[1]);
                        if radius_m <= 1.0e-12 || end_radius_m <= 1.0e-12 {
                            self.sketch_pending_viewport_point_m = None;
                            self.status =
                                "Arc start and end must be away from the center.".to_owned();
                            return;
                        }
                        let start_angle_rad =
                            (start_m[1] - center_m[1]).atan2(start_m[0] - center_m[0]);
                        let end_angle_rad =
                            (coordinates_m[1] - center_m[1]).atan2(coordinates_m[0] - center_m[0]);
                        let sweep_angle_rad =
                            (end_angle_rad - start_angle_rad).rem_euclid(std::f64::consts::TAU);
                        if sweep_angle_rad <= 1.0e-12 {
                            self.sketch_pending_viewport_point_m = None;
                            self.status = "Arc sweep must be greater than zero.".to_owned();
                            return;
                        }
                        let mut entity = SketchEntity::new(SketchGeometry::Arc {
                            center_m,
                            radius_m,
                            start_angle_rad,
                            sweep_angle_rad,
                        });
                        entity.construction = self.sketch_construction;
                        self.sketch_pending_viewport_point_m = None;
                        Some(entity)
                    } else {
                        self.sketch_pending_arc_start_m = Some(coordinates_m);
                        self.status =
                            format!("Arc start set. Click the arc end point.{}", snap_note);
                        return;
                    }
                } else {
                    self.sketch_pending_viewport_point_m = Some(coordinates_m);
                    self.status =
                        format!("Arc center set. Click the arc start point.{}", snap_note);
                    return;
                }
            }
        };

        if let Some(entity) = command {
            let entity_id = entity.id;
            match self.session.execute(
                DocumentCommand::AddSketchEntity {
                    sketch_id,
                    entity: Box::new(entity),
                    index: None,
                },
                self.session.revision(),
            ) {
                Ok(receipt) => {
                    self.sketch_selected_entity_id = Some(entity_id);
                    self.pending_sketch_solve_preview = None;
                    self.status = format!(
                        "{}{} (revision {}).",
                        receipt.command, snap_note, receipt.revision
                    );
                }
                Err(error) => {
                    self.status = format!("Could not create viewport sketch geometry: {error}");
                }
            }
        }
    }

    fn draw_sketch_workbench(&mut self, ctx: &egui::Context) {
        if !self.show_sketch_workbench {
            return;
        }

        if self
            .pending_sketch_solve_preview
            .as_ref()
            .is_some_and(|preview| preview.base_revision != self.session.revision())
        {
            self.pending_sketch_solve_preview = None;
            self.status = "Sketch solve preview cleared because the document changed.".to_owned();
        }

        let document = self.session.document().clone();
        let mut create_sketch = false;
        let mut add_entity: Option<(Uuid, SketchEntity)> = None;
        let mut add_constraint: Option<(Uuid, SketchConstraint)> = None;
        let mut remove_entity: Option<(Uuid, Uuid)> = None;
        let mut remove_constraint: Option<(Uuid, Uuid)> = None;
        let mut request_solve = false;
        let mut accept_solve = false;
        let mut analyze_profile_sketch_id = None;

        egui::Window::new("Sketch Workbench")
            .open(&mut self.show_sketch_workbench)
            .default_width(560.0)
            .default_height(700.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.heading("Native planar sketch");
                ui.small("Coordinates and dimensions are entered in millimetres; the document stores SI metres.");
                ui.separator();

                ui.horizontal(|ui| {
                    ui.label("Name");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.sketch_name_input)
                            .desired_width(170.0),
                    );
                    if ui.button("Create sketch").clicked() {
                        create_sketch = true;
                    }
                });

                egui::ComboBox::from_label("Attach workplane")
                    .selected_text(
                        self.sketch_reference_frame_id
                            .and_then(|id| {
                                document.reference_frames.iter().find(|frame| frame.id == id)
                            })
                            .map(|frame| frame.name.clone())
                            .unwrap_or_else(|| "Global XY".to_owned()),
                    )
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut self.sketch_reference_frame_id,
                            None,
                            "Global XY",
                        );
                        for frame in &document.reference_frames {
                            ui.selectable_value(
                                &mut self.sketch_reference_frame_id,
                                Some(frame.id),
                                format!("{} (body-local)", frame.name),
                            );
                        }
                    });

                ui.separator();
                if document.sketches.is_empty() {
                    ui.weak("No sketches in this project yet.");
                } else {
                    if self
                        .sketch_selected_id
                        .is_none_or(|id| !document.sketches.iter().any(|sketch| sketch.id == id))
                    {
                        self.sketch_selected_id = document.sketches.first().map(|sketch| sketch.id);
                    }
                    let selected_name = self
                        .sketch_selected_id
                        .and_then(|id| document.sketches.iter().find(|sketch| sketch.id == id))
                        .map(|sketch| sketch.name.clone())
                        .unwrap_or_else(|| "Select sketch".to_owned());
                    egui::ComboBox::from_label("Active sketch")
                        .selected_text(selected_name)
                        .show_ui(ui, |ui| {
                            for sketch in &document.sketches {
                                ui.selectable_value(
                                    &mut self.sketch_selected_id,
                                    Some(sketch.id),
                                    &sketch.name,
                                );
                            }
                        });
                }

                let active_sketch = self
                    .sketch_selected_id
                    .and_then(|id| document.sketches.iter().find(|sketch| sketch.id == id));

                if let Some(sketch) = active_sketch {
                    ui.horizontal(|ui| {
                        ui.label(format!("{} entities", sketch.entities.len()));
                        ui.separator();
                        ui.label(format!("{} constraints", sketch.constraints.len()));
                        ui.separator();
                        ui.weak(if sketch.reference_frame_id.is_some() {
                            "Body-local plane"
                        } else {
                            "Global XY"
                        });
                        if ui.button("Analyze profile").clicked() {
                            analyze_profile_sketch_id = Some(sketch.id);
                        }
                    });
                    ui.weak("Profile analysis is read-only and uses an endpoint tolerance of 0.0001 mm. It does not create or validate a solid.");
                    ui.weak("Viewport: press Q for the cursor tool wheel; Esc or click outside to close.");

                    let current_profile_analysis = self.sketch_profile_analysis.as_ref().and_then(
                        |(analysis_sketch_id, analysis_revision, analysis)| {
                            (*analysis_sketch_id == sketch.id
                                && *analysis_revision == self.session.revision())
                            .then_some(analysis)
                        },
                    );
                    if let Some(analysis) = current_profile_analysis {
                        ui.collapsing("Profile preflight result", |ui| {
                            ui.label(format!("{} closed wire(s)", analysis.closed_wire_count()));
                            for (index, profile_loop) in analysis.loops.iter().enumerate() {
                                let parent = profile_loop
                                    .parent_loop_index
                                    .map(|parent_index| format!(" · parent loop {}", parent_index + 1))
                                    .unwrap_or_default();
                                ui.label(format!(
                                    "Loop {}: {:?} · depth {} · area {:.3} mm²{}",
                                    index + 1,
                                    profile_loop.role,
                                    profile_loop.nesting_depth,
                                    profile_loop.signed_area_m2 * 1_000_000.0,
                                    parent
                                ));
                            }
                            if analysis.has_closed_wires() {
                                ui.colored_label(
                                    Color32::GREEN,
                                    "All inspected boundaries are structurally closed.",
                                );
                                if analysis.has_valid_region_topology() {
                                    ui.weak(format!("{} hole(s) classified; no boundary intersections found.", analysis.hole_count()));
                                } else {
                                    ui.weak("Region topology is not valid; inspect the diagnostics before creating solid features.");
                                }
                                ui.weak("This is not a B-rep face or solid validity check.");
                            } else {
                                ui.colored_label(
                                    Color32::YELLOW,
                                    "Profile preflight found incomplete or invalid boundaries.",
                                );
                            }
                            for diagnostic in &analysis.diagnostics {
                                match diagnostic {
                                    SketchProfileDiagnostic::OpenBoundary {
                                        entity_ids,
                                        dangling_vertex_count,
                                    } => {
                                        ui.label(format!(
                                            "Open boundary: {} entities, {} dangling endpoint(s).",
                                            entity_ids.len(),
                                            dangling_vertex_count
                                        ));
                                    }
                                    SketchProfileDiagnostic::BranchedBoundary {
                                        vertex_m,
                                        degree,
                                        ..
                                    } => {
                                        ui.label(format!(
                                            "Branch: degree {} at ({:.3}, {:.3}) mm.",
                                            degree,
                                            vertex_m[0] * 1_000.0,
                                            vertex_m[1] * 1_000.0
                                        ));
                                    }
                                    SketchProfileDiagnostic::InvalidCurve { reason, .. } => {
                                        ui.label(format!("Invalid curve: {reason}."));
                                    }
                                    SketchProfileDiagnostic::DegenerateLoop { entity_ids } => {
                                        ui.label(format!(
                                            "Degenerate loop involving {} entities.",
                                            entity_ids.len()
                                        ));
                                    }
                                    SketchProfileDiagnostic::SelfIntersection {
                                        loop_index,
                                        point_m,
                                        kind,
                                        ..
                                    } => {
                                        ui.colored_label(
                                            Color32::YELLOW,
                                            format!(
                                                "Self-intersection in loop {} ({kind:?}) at ({:.3}, {:.3}) mm.",
                                                loop_index + 1,
                                                point_m[0] * 1_000.0,
                                                point_m[1] * 1_000.0
                                            ),
                                        );
                                    }
                                    SketchProfileDiagnostic::LoopIntersection {
                                        first_loop_index,
                                        second_loop_index,
                                        point_m,
                                        kind,
                                        ..
                                    } => {
                                        ui.colored_label(
                                            Color32::YELLOW,
                                            format!(
                                                "Loops {} and {} intersect ({kind:?}) at ({:.3}, {:.3}) mm.",
                                                first_loop_index + 1,
                                                second_loop_index + 1,
                                                point_m[0] * 1_000.0,
                                                point_m[1] * 1_000.0
                                            ),
                                        );
                                    }
                                    SketchProfileDiagnostic::UnclassifiableLoop { loop_index } => {
                                        ui.label(format!(
                                            "Could not find a stable interior sample for loop {}.",
                                            loop_index + 1
                                        ));
                                    }
                                }
                            }
                        });
                    }

                    ui.collapsing("Geometry", |ui| {
                        egui::ScrollArea::vertical()
                            .max_height(150.0)
                            .show(ui, |ui| {
                                for entity in &sketch.entities {
                                    let label = match &entity.geometry {
                                        SketchGeometry::Point { position_m } => format!(
                                            "Point ({:.3}, {:.3}) mm",
                                            position_m[0] * 1000.0,
                                            position_m[1] * 1000.0
                                        ),
                                        SketchGeometry::LineSegment { start_m, end_m } => format!(
                                            "Line ({:.3}, {:.3}) → ({:.3}, {:.3}) mm",
                                            start_m[0] * 1000.0,
                                            start_m[1] * 1000.0,
                                            end_m[0] * 1000.0,
                                            end_m[1] * 1000.0
                                        ),
                                        SketchGeometry::Circle { center_m, radius_m } => format!(
                                            "Circle center ({:.3}, {:.3}), r={:.3} mm",
                                            center_m[0] * 1000.0,
                                            center_m[1] * 1000.0,
                                            radius_m * 1000.0
                                        ),
                                        SketchGeometry::Arc {
                                            center_m,
                                            radius_m,
                                            sweep_angle_rad,
                                            ..
                                        } => format!(
                                            "Arc center ({:.3}, {:.3}), r={:.3}, sweep={:.1}°",
                                            center_m[0] * 1000.0,
                                            center_m[1] * 1000.0,
                                            radius_m * 1000.0,
                                            sweep_angle_rad.to_degrees()
                                        ),
                                    };
                                    let construction = if entity.construction {
                                        " [construction]"
                                    } else {
                                        ""
                                    };
                                    ui.horizontal(|ui| {
                                        ui.selectable_value(
                                            &mut self.sketch_selected_entity_id,
                                            Some(entity.id),
                                            format!("A · {label}{construction}"),
                                        );
                                        ui.selectable_value(
                                            &mut self.sketch_secondary_entity_id,
                                            Some(entity.id),
                                            "B",
                                        );
                                    });
                                }
                            });
                    });

                    ui.separator();
                    ui.heading("Create geometry");
                    let selected_tool = match self.sketch_viewport_tool {
                        SketchViewportTool::Select => "Select",
                        SketchViewportTool::Point => "Point",
                        SketchViewportTool::Line => "Line",
                        SketchViewportTool::Circle => "Circle",
                        SketchViewportTool::Arc => "Arc",
                    };
                    let tool_changed = egui::ComboBox::from_label("Viewport tool")
                        .selected_text(selected_tool)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut self.sketch_viewport_tool,
                                SketchViewportTool::Select,
                                "Select / navigate",
                            );
                            ui.selectable_value(
                                &mut self.sketch_viewport_tool,
                                SketchViewportTool::Point,
                                "Point · one click",
                            );
                            ui.selectable_value(
                                &mut self.sketch_viewport_tool,
                                SketchViewportTool::Line,
                                "Line · two clicks",
                            );
                            ui.selectable_value(
                                &mut self.sketch_viewport_tool,
                                SketchViewportTool::Circle,
                                "Circle · center then radius",
                            );
                            ui.selectable_value(
                                &mut self.sketch_viewport_tool,
                                SketchViewportTool::Arc,
                                "Arc · center, start, end",
                            );
                        })
                        .response
                        .changed();
                    if tool_changed {
                        self.sketch_pending_viewport_point_m = None;
                        self.sketch_pending_arc_start_m = None;
                    }
                    if self.sketch_viewport_tool != SketchViewportTool::Select {
                        ui.weak("Click the viewport to place geometry on the active sketch workplane. Physical snapping follows the viewport Snap setting.");
                    }
                    if let Some(point) = self.sketch_pending_viewport_point_m {
                        ui.label(format!(
                            "Pending point: ({:.3}, {:.3}) mm",
                            point[0] * 1_000.0,
                            point[1] * 1_000.0
                        ));
                    }
                    if let Some(point) = self.sketch_pending_arc_start_m {
                        ui.label(format!(
                            "Arc start: ({:.3}, {:.3}) mm",
                            point[0] * 1_000.0,
                            point[1] * 1_000.0
                        ));
                    }
                    if self.sketch_pending_viewport_point_m.is_some()
                        && ui.small_button("Cancel pending placement").clicked()
                    {
                        self.sketch_pending_viewport_point_m = None;
                        self.sketch_pending_arc_start_m = None;
                    }
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut self.viewport_camera.snap_enabled, "Grid snap");
                        ui.label("Step");
                        ui.add(
                            egui::DragValue::new(&mut self.viewport_camera.snap_interval_mm)
                                .range(0.01..=10_000.0)
                                .speed(0.5)
                                .suffix(" mm"),
                        );
                    });
                    ui.weak("Grid snap applies to new geometry and entity drag deltas. Press Q to toggle it from the viewport radial menu.");
                    ui.checkbox(
                        &mut self.show_sketch_constraint_annotations,
                        "Constraint annotations",
                    );
                    ui.weak("Constraint labels show the current residual; green is satisfied and orange is violated. Press Q to toggle visibility.");
                    ui.checkbox(&mut self.sketch_construction, "Construction geometry");
                    ui.collapsing("Point", |ui| {
                        ui.horizontal(|ui| {
                            ui.label("U");
                            ui.add(egui::DragValue::new(&mut self.sketch_point_mm[0]).suffix(" mm"));
                            ui.label("V");
                            ui.add(egui::DragValue::new(&mut self.sketch_point_mm[1]).suffix(" mm"));
                            if ui.button("Add point").clicked() {
                                let mut entity = SketchEntity::new(SketchGeometry::Point {
                                    position_m: [
                                        self.sketch_point_mm[0] * 0.001,
                                        self.sketch_point_mm[1] * 0.001,
                                    ],
                                });
                                entity.construction = self.sketch_construction;
                                add_entity = Some((sketch.id, entity));
                            }
                        });
                    });
                    ui.collapsing("Line segment", |ui| {
                        ui.horizontal(|ui| {
                            ui.label("Start U/V");
                            ui.add(egui::DragValue::new(&mut self.sketch_line_start_mm[0]).suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut self.sketch_line_start_mm[1]).suffix(" mm"));
                        });
                        ui.horizontal(|ui| {
                            ui.label("End U/V");
                            ui.add(egui::DragValue::new(&mut self.sketch_line_end_mm[0]).suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut self.sketch_line_end_mm[1]).suffix(" mm"));
                            if ui.button("Add line").clicked() {
                                let mut entity = SketchEntity::new(SketchGeometry::LineSegment {
                                    start_m: [
                                        self.sketch_line_start_mm[0] * 0.001,
                                        self.sketch_line_start_mm[1] * 0.001,
                                    ],
                                    end_m: [
                                        self.sketch_line_end_mm[0] * 0.001,
                                        self.sketch_line_end_mm[1] * 0.001,
                                    ],
                                });
                                entity.construction = self.sketch_construction;
                                add_entity = Some((sketch.id, entity));
                            }
                        });
                    });
                    ui.collapsing("Circle", |ui| {
                        ui.horizontal(|ui| {
                            ui.label("Center U/V");
                            ui.add(egui::DragValue::new(&mut self.sketch_circle_center_mm[0]).suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut self.sketch_circle_center_mm[1]).suffix(" mm"));
                        });
                        ui.horizontal(|ui| {
                            ui.label("Radius");
                            ui.add(egui::DragValue::new(&mut self.sketch_circle_radius_mm).suffix(" mm"));
                            if ui.button("Add circle").clicked() {
                                let mut entity = SketchEntity::new(SketchGeometry::Circle {
                                    center_m: [
                                        self.sketch_circle_center_mm[0] * 0.001,
                                        self.sketch_circle_center_mm[1] * 0.001,
                                    ],
                                    radius_m: self.sketch_circle_radius_mm * 0.001,
                                });
                                entity.construction = self.sketch_construction;
                                add_entity = Some((sketch.id, entity));
                            }
                        });
                    });
                    ui.collapsing("Circular arc", |ui| {
                        ui.horizontal(|ui| {
                            ui.label("Center U/V");
                            ui.add(egui::DragValue::new(&mut self.sketch_arc_center_mm[0]).suffix(" mm"));
                            ui.add(egui::DragValue::new(&mut self.sketch_arc_center_mm[1]).suffix(" mm"));
                        });
                        ui.horizontal(|ui| {
                            ui.label("Radius");
                            ui.add(egui::DragValue::new(&mut self.sketch_arc_radius_mm).suffix(" mm"));
                            ui.label("Start");
                            ui.add(egui::DragValue::new(&mut self.sketch_arc_start_deg).suffix(" deg"));
                        });
                        ui.horizontal(|ui| {
                            ui.label("Sweep");
                            ui.add(egui::DragValue::new(&mut self.sketch_arc_sweep_deg).suffix(" deg"));
                            if ui.button("Add arc").clicked() {
                                let mut entity = SketchEntity::new(SketchGeometry::Arc {
                                    center_m: [
                                        self.sketch_arc_center_mm[0] * 0.001,
                                        self.sketch_arc_center_mm[1] * 0.001,
                                    ],
                                    radius_m: self.sketch_arc_radius_mm * 0.001,
                                    start_angle_rad: self.sketch_arc_start_deg.to_radians(),
                                    sweep_angle_rad: self.sketch_arc_sweep_deg.to_radians(),
                                });
                                entity.construction = self.sketch_construction;
                                add_entity = Some((sketch.id, entity));
                            }
                        });
                    });

                    ui.separator();
                    ui.heading("Selected entity");
                    ui.weak("Click an entity in the viewport to select it, or drag it directly to move it. Fixed geometry is locked; Undo restores the previous geometry.");
                    let selected_entity = self
                        .sketch_selected_entity_id
                        .and_then(|id| sketch.entities.iter().find(|entity| entity.id == id));
                    if let Some(entity) = selected_entity {
                        ui.label(format!("Entity ID: {}", entity.id));
                        ui.horizontal(|ui| {
                            if matches!(&entity.geometry, SketchGeometry::LineSegment { .. }) {
                                if ui.button("Constrain horizontal").clicked() {
                                    add_constraint = Some((
                                        sketch.id,
                                        SketchConstraint::new(SketchConstraintKind::Horizontal {
                                            entity_id: entity.id,
                                        }),
                                    ));
                                }
                                if ui.button("Constrain vertical").clicked() {
                                    add_constraint = Some((
                                        sketch.id,
                                        SketchConstraint::new(SketchConstraintKind::Vertical {
                                            entity_id: entity.id,
                                        }),
                                    ));
                                }
                            }
                            if ui.button("Fix geometry").clicked() {
                                add_constraint = Some((
                                    sketch.id,
                                    SketchConstraint::new(SketchConstraintKind::Fixed {
                                        entity_id: entity.id,
                                        reference_geometry: entity.geometry.clone(),
                                    }),
                                ));
                            }
                            if ui.button("Delete entity").clicked() {
                                remove_entity = Some((sketch.id, entity.id));
                            }
                        });
                    } else {
                        ui.weak("Select an entity to add a constraint or delete it.");
                    }

                    ui.separator();
                    ui.heading("Constraint tools");
                    let first_entity = self
                        .sketch_selected_entity_id
                        .and_then(|id| sketch.entities.iter().find(|entity| entity.id == id));
                    let second_entity = self
                        .sketch_secondary_entity_id
                        .and_then(|id| sketch.entities.iter().find(|entity| entity.id == id));
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_label("A anchor")
                            .selected_text(format!("{:?}", self.sketch_first_anchor))
                            .show_ui(ui, |ui| {
                                for anchor in [
                                    SketchPointAnchor::Point,
                                    SketchPointAnchor::Start,
                                    SketchPointAnchor::End,
                                    SketchPointAnchor::Center,
                                    SketchPointAnchor::ArcStart,
                                    SketchPointAnchor::ArcEnd,
                                ] {
                                    ui.selectable_value(
                                        &mut self.sketch_first_anchor,
                                        anchor,
                                        format!("{anchor:?}"),
                                    );
                                }
                            });
                        egui::ComboBox::from_label("B anchor")
                            .selected_text(format!("{:?}", self.sketch_second_anchor))
                            .show_ui(ui, |ui| {
                                for anchor in [
                                    SketchPointAnchor::Point,
                                    SketchPointAnchor::Start,
                                    SketchPointAnchor::End,
                                    SketchPointAnchor::Center,
                                    SketchPointAnchor::ArcStart,
                                    SketchPointAnchor::ArcEnd,
                                ] {
                                    ui.selectable_value(
                                        &mut self.sketch_second_anchor,
                                        anchor,
                                        format!("{anchor:?}"),
                                    );
                                }
                            });
                    });
                    ui.horizontal(|ui| {
                        ui.label("Distance");
                        ui.add(egui::DragValue::new(&mut self.sketch_distance_mm).suffix(" mm"));
                        ui.label("Angle");
                        ui.add(egui::DragValue::new(&mut self.sketch_angle_deg).suffix(" deg"));
                    });
                    ui.horizontal(|ui| {
                        ui.label("Radius");
                        ui.add(
                            egui::DragValue::new(&mut self.sketch_radius_constraint_mm)
                                .suffix(" mm"),
                        );
                    });

                    if let (Some(first), Some(second)) = (first_entity, second_entity) {
                        let first_ref = SketchPointReference {
                            entity_id: first.id,
                            anchor: self.sketch_first_anchor,
                        };
                        let second_ref = SketchPointReference {
                            entity_id: second.id,
                            anchor: self.sketch_second_anchor,
                        };
                        ui.horizontal(|ui| {
                            if ui.button("Coincident A/B").clicked() {
                                add_constraint = Some((
                                    sketch.id,
                                    SketchConstraint::new(SketchConstraintKind::Coincident {
                                        first: first_ref,
                                        second: second_ref,
                                    }),
                                ));
                            }
                            if ui.button("Distance A/B").clicked() {
                                add_constraint = Some((
                                    sketch.id,
                                    SketchConstraint::new(SketchConstraintKind::Distance {
                                        first: first_ref,
                                        second: second_ref,
                                        distance_m: self.sketch_distance_mm * 0.001,
                                    }),
                                ));
                            }
                        });
                        if matches!(&first.geometry, SketchGeometry::LineSegment { .. })
                            && matches!(&second.geometry, SketchGeometry::LineSegment { .. })
                        {
                            ui.horizontal(|ui| {
                                for (label, definition) in [
                                    (
                                        "Parallel",
                                        SketchConstraintKind::Parallel {
                                            first_entity_id: first.id,
                                            second_entity_id: second.id,
                                        },
                                    ),
                                    (
                                        "Perpendicular",
                                        SketchConstraintKind::Perpendicular {
                                            first_entity_id: first.id,
                                            second_entity_id: second.id,
                                        },
                                    ),
                                    (
                                        "Equal",
                                        SketchConstraintKind::Equal {
                                            first_entity_id: first.id,
                                            second_entity_id: second.id,
                                        },
                                    ),
                                    (
                                        "Angle",
                                        SketchConstraintKind::Angle {
                                            first_entity_id: first.id,
                                            second_entity_id: second.id,
                                            angle_rad: self.sketch_angle_deg.to_radians(),
                                        },
                                    ),
                                ] {
                                    if ui.button(label).clicked() {
                                        add_constraint = Some((
                                            sketch.id,
                                            SketchConstraint::new(definition),
                                        ));
                                    }
                                }
                            });
                        }
                    } else {
                        ui.weak("Choose entity A and B in the geometry list for pair constraints.");
                    }
                    if let Some(entity) = first_entity
                        && matches!(
                            &entity.geometry,
                            SketchGeometry::Circle { .. } | SketchGeometry::Arc { .. }
                        )
                        && ui.button("Apply radius constraint to A").clicked()
                    {
                        add_constraint = Some((
                            sketch.id,
                            SketchConstraint::new(SketchConstraintKind::Radius {
                                entity_id: entity.id,
                                radius_m: self.sketch_radius_constraint_mm * 0.001,
                            }),
                        ));
                    }

                    ui.separator();
                    ui.heading("Constraints");
                    if sketch.constraints.is_empty() {
                        ui.weak("No constraints. A sketch with no constraints cannot be solved.");
                    } else {
                        for constraint in &sketch.constraints {
                            let description = match &constraint.definition {
                                SketchConstraintKind::Horizontal { .. } => "Horizontal",
                                SketchConstraintKind::Vertical { .. } => "Vertical",
                                SketchConstraintKind::Fixed { .. } => "Fixed geometry",
                                SketchConstraintKind::Coincident { .. } => "Coincident",
                                SketchConstraintKind::Parallel { .. } => "Parallel",
                                SketchConstraintKind::Perpendicular { .. } => "Perpendicular",
                                SketchConstraintKind::Equal { .. } => "Equal",
                                SketchConstraintKind::Angle { .. } => "Angle",
                                SketchConstraintKind::Distance { .. } => "Distance",
                                SketchConstraintKind::HorizontalDistance { .. } => "Horizontal distance",
                                SketchConstraintKind::VerticalDistance { .. } => "Vertical distance",
                                SketchConstraintKind::Radius { .. } => "Radius",
                            };
                            ui.horizontal(|ui| {
                                ui.label(description);
                                ui.small(constraint.id.to_string());
                                if ui.small_button("Remove").clicked() {
                                    remove_constraint = Some((sketch.id, constraint.id));
                                }
                            });
                        }
                    }

                    ui.separator();
                    ui.heading("Constraint solver");
                    ui.horizontal(|ui| {
                        if ui.button("Preview solve").clicked() {
                            request_solve = true;
                        }
                        if self
                            .pending_sketch_solve_preview
                            .as_ref()
                            .is_some_and(|preview| preview.sketch_id == sketch.id)
                            && ui.button("Accept solved geometry").clicked()
                        {
                            accept_solve = true;
                        }
                    });
                    if let Some(preview) = self
                        .pending_sketch_solve_preview
                        .as_ref()
                        .filter(|preview| preview.sketch_id == sketch.id)
                    {
                        ui.label(format!("Status: {:?}", preview.result.status));
                        ui.label(format!(
                            "{} iteration(s), {} residual equation(s), {} satisfied",
                            preview.result.iterations,
                            preview.result.equation_count,
                            preview.result.satisfied_equation_count
                        ));
                        ui.label(format!(
                            "Estimated DOF: {}, Jacobian rank: {}, dependent equations: {}",
                            preview.result.remaining_degrees_of_freedom,
                            preview.result.jacobian_rank,
                            preview.result.redundant_equation_count
                        ));
                        ui.label(format!(
                            "Scaled residual norm: {:.6e}",
                            preview.result.scaled_residual_norm
                        ));
                        ui.label(format!(
                            "Maximum scaled residual: {:.6e}",
                            preview.result.maximum_scaled_residual
                        ));
                        ui.collapsing("Equation diagnostics", |ui| {
                            if preview.result.residuals.is_empty() {
                                ui.weak("No residual equations were generated.");
                            } else {
                                for residual in preview.result.residuals.iter().take(12) {
                                    let constraint_id = residual.constraint_id.to_string();
                                    let state = if residual.satisfied { "Satisfied" } else { "Violated" };
                                    ui.horizontal(|ui| {
                                        ui.label(format!(
                                            "{} · {} · {:.6e} {:?}",
                                            &constraint_id[..8],
                                            state,
                                            residual.value,
                                            residual.unit
                                        ));
                                    });
                                }
                                if preview.result.residuals.len() > 12 {
                                    ui.weak(format!(
                                        "{} more equation(s) hidden.",
                                        preview.result.residuals.len() - 12
                                    ));
                                }
                            }
                        });
                        ui.small("The result is a proposal. Accept commits it as one undoable edit.");
                    }
                }
            });

        if let Some(sketch_id) = analyze_profile_sketch_id
            && let Some(sketch) = document
                .sketches
                .iter()
                .find(|sketch| sketch.id == sketch_id)
        {
            match analyze_sketch_profiles(sketch, SketchProfileTolerance::default()) {
                Ok(analysis) => {
                    let loop_count = analysis.closed_wire_count();
                    let diagnostic_count = analysis.diagnostics.len();
                    self.sketch_profile_analysis =
                        Some((sketch_id, self.session.revision(), analysis));
                    self.status = format!(
                        "Profile analysis: {loop_count} closed wire(s), {diagnostic_count} diagnostic(s)."
                    );
                }
                Err(error) => {
                    self.sketch_profile_analysis = None;
                    self.status = format!("Profile analysis failed: {error}");
                }
            }
        }

        if create_sketch {
            let sketch = Sketch::new(
                self.sketch_name_input.clone(),
                self.sketch_reference_frame_id,
            );
            let sketch_id = sketch.id;
            match self.session.execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch),
                    index: None,
                },
                self.session.revision(),
            ) {
                Ok(receipt) => {
                    self.sketch_selected_id = Some(sketch_id);
                    self.sketch_selected_entity_id = None;
                    self.pending_sketch_solve_preview = None;
                    self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
                }
                Err(error) => self.status = format!("Could not create sketch: {error}"),
            }
        }

        if let Some((sketch_id, entity)) = add_entity {
            let entity_id = entity.id;
            match self.session.execute(
                DocumentCommand::AddSketchEntity {
                    sketch_id,
                    entity: Box::new(entity),
                    index: None,
                },
                self.session.revision(),
            ) {
                Ok(receipt) => {
                    self.sketch_selected_id = Some(sketch_id);
                    self.sketch_selected_entity_id = Some(entity_id);
                    self.pending_sketch_solve_preview = None;
                    self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
                }
                Err(error) => self.status = format!("Could not add sketch entity: {error}"),
            }
        }

        if let Some((sketch_id, constraint)) = add_constraint {
            match self.session.execute(
                DocumentCommand::AddSketchConstraint {
                    sketch_id,
                    constraint: Box::new(constraint),
                    index: None,
                },
                self.session.revision(),
            ) {
                Ok(receipt) => {
                    self.pending_sketch_solve_preview = None;
                    self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
                }
                Err(error) => self.status = format!("Could not add sketch constraint: {error}"),
            }
        }

        if let Some((sketch_id, constraint_id)) = remove_constraint {
            match self.session.execute(
                DocumentCommand::RemoveSketchConstraint {
                    sketch_id,
                    constraint_id,
                },
                self.session.revision(),
            ) {
                Ok(receipt) => {
                    self.pending_sketch_solve_preview = None;
                    self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
                }
                Err(error) => self.status = format!("Could not remove sketch constraint: {error}"),
            }
        }

        if let Some((sketch_id, entity_id)) = remove_entity {
            match self.session.execute(
                DocumentCommand::RemoveSketchEntity {
                    sketch_id,
                    entity_id,
                },
                self.session.revision(),
            ) {
                Ok(receipt) => {
                    self.sketch_selected_entity_id = None;
                    self.pending_sketch_solve_preview = None;
                    self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
                }
                Err(error) => {
                    self.status = format!(
                        "Could not remove entity. Remove its dependent constraints first: {error}"
                    );
                }
            }
        }

        if request_solve && let Some(sketch_id) = self.sketch_selected_id {
            match preview_session_sketch_solve(
                &self.session,
                sketch_id,
                SketchSolveSettings::default(),
            ) {
                Ok(preview) => {
                    self.status = format!("Sketch solve preview: {:?}.", preview.result.status);
                    self.pending_sketch_solve_preview = Some(preview);
                }
                Err(error) => self.status = format!("Could not solve sketch: {error}"),
            }
        }

        if accept_solve && let Some(preview) = self.pending_sketch_solve_preview.take() {
            match apply_session_sketch_solve(&mut self.session, preview) {
                Ok(receipt) => {
                    self.pending_sketch_solve_preview = None;
                    self.status = format!("{} (revision {}).", receipt.command, receipt.revision);
                }
                Err(error) => {
                    self.status = format!("Could not accept solve preview: {error}");
                }
            }
        }
    }

    #[cfg(feature = "truck-kernel")]
    fn request_extrude_recompute(&mut self, feature_id: Uuid) {
        use mecha_application::geometry::{GeometryKernel, SerializedShape};

        self.auto_recompute_revision = Some(self.session.revision());
        let document = self.session.document();
        let Some(feature) = document
            .extrude_features
            .iter()
            .find(|item| item.id == feature_id)
            .cloned()
        else {
            self.status = "Feature no longer exists; recompute was cancelled.".to_owned();
            return;
        };
        let descriptor = mecha_application::TruckKernel::new().descriptor().clone();
        let plane = match resolve_feature_plane(document, feature_id) {
            Ok(plane) => plane,
            Err(error) => {
                self.status = format!("Could not resolve feature sketch placement: {error}");
                return;
            }
        };

        // Pocket evaluation consumes the upstream feature's real, hash-verified
        // native BREP. Prefer the unsaved staging area; otherwise load it from
        // the active project sidecar. Never derive a solid from its display mesh.
        let (target_feature, target_brep) = match &feature.operation {
            ExtrudeOperation::NewSolid => (None, None),
            ExtrudeOperation::Pocket { target_feature_id } => {
                let Some(target) = document
                    .extrude_features
                    .iter()
                    .find(|item| item.id == *target_feature_id)
                    .cloned()
                else {
                    self.status = "Pocket target feature no longer exists.".to_owned();
                    return;
                };
                if target.state != ExtrudeFeatureState::UpToDate
                    || target.input_fingerprint_sha256.is_none()
                {
                    self.status =
                        "Pocket target is not up to date; recompute its upstream feature first."
                            .to_owned();
                    return;
                }
                let Some(asset_id) = target.result_geometry_asset_id else {
                    self.status = "Pocket target has no published solid asset.".to_owned();
                    return;
                };
                let Some(asset) = document
                    .geometry_assets
                    .iter()
                    .find(|asset| asset.id == asset_id)
                else {
                    self.status =
                        "Pocket target geometry asset is missing from the document.".to_owned();
                    return;
                };
                let (
                    Some(expected_sha),
                    Some(expected_length),
                    Some(backend_id),
                    Some(format),
                    Some(backend_version),
                ) = (
                    asset.brep_sha256.as_deref(),
                    asset.brep_byte_length,
                    asset.brep_kernel_id.as_deref(),
                    asset.brep_format.as_deref(),
                    asset.brep_kernel_version.as_deref(),
                )
                else {
                    self.status = "Pocket target has no complete native BREP metadata; mesh fallback is disabled."
                        .to_owned();
                    return;
                };
                if backend_id != descriptor.backend_id.as_str() {
                    self.status =
                        "Pocket target BREP belongs to a different geometry backend.".to_owned();
                    return;
                }
                let staged = self
                    .staged_asset_objects
                    .iter()
                    .find(|object| object.sha256 == expected_sha);
                let object = if let Some(object) = staged {
                    if object.bytes.len() as u64 != expected_length
                        || mecha_project::sha256_hex(&object.bytes) != expected_sha
                    {
                        self.status =
                            "Staged pocket target BREP failed its digest/length check.".to_owned();
                        return;
                    }
                    object.as_ref().clone()
                } else if let Some(path) = self.current_file.as_deref() {
                    match mecha_project::load_project_geometry_brep(path, asset_id) {
                        Ok((loaded_asset, object))
                            if loaded_asset.brep_sha256.as_deref() == Some(expected_sha)
                                && loaded_asset.brep_byte_length == Some(expected_length)
                                && loaded_asset.brep_kernel_id.as_deref() == Some(backend_id)
                                && loaded_asset.brep_format.as_deref() == Some(format)
                                && loaded_asset.brep_kernel_version.as_deref()
                                    == Some(backend_version) =>
                        {
                            object
                        }
                        Ok(_) => {
                            self.status =
                                "Loaded pocket BREP metadata does not match the active document."
                                    .to_owned();
                            return;
                        }
                        Err(error) => {
                            self.status =
                                format!("Could not load verified pocket target BREP: {error}");
                            return;
                        }
                    }
                } else {
                    self.status = "Save the upstream solid first or recompute it in this session before creating a Pocket."
                        .to_owned();
                    return;
                };
                if object.sha256 != expected_sha
                    || object.bytes.len() as u64 != expected_length
                    || mecha_project::sha256_hex(&object.bytes) != expected_sha
                {
                    self.status =
                        "Pocket target BREP failed content-address verification.".to_owned();
                    return;
                }
                (
                    Some(target),
                    Some(SerializedShape {
                        backend_id: descriptor.backend_id.clone(),
                        format: format.to_owned(),
                        backend_version: backend_version.to_owned(),
                        bytes: object.bytes,
                    }),
                )
            }
        };

        let Some(sketch) = document
            .sketches
            .iter()
            .find(|item| item.id == feature.source_sketch_id)
            .cloned()
        else {
            self.status = "Feature source sketch no longer exists.".to_owned();
            return;
        };
        let fingerprint = match compute_feature_fingerprint(
            document,
            feature_id,
            FeatureFingerprintContext {
                plane,
                kernel: &descriptor,
                brep_format: "truck-solid-json-v1",
                linear_tolerance_m: 1.0e-9,
            },
        ) {
            Ok(value) => value,
            Err(error) => {
                self.status = format!("Could not fingerprint feature inputs: {error}");
                return;
            }
        };
        let snapshot = FeatureEvaluationSnapshot {
            document_revision: self.session.revision(),
            input_fingerprint_sha256: fingerprint,
            feature,
            sketch,
            plane,
            target_feature,
            target_brep,
        };
        if self.feature_recompute_service.is_none() {
            match crate::feature_worker::FeatureRecomputeService::start() {
                Ok(service) => self.feature_recompute_service = Some(service),
                Err(error) => {
                    self.status = format!("Could not start CAD geometry worker: {error}");
                    return;
                }
            }
        }
        let is_pocket = matches!(snapshot.feature.operation, ExtrudeOperation::Pocket { .. });
        let result = self
            .feature_recompute_service
            .as_mut()
            .expect("service initialized")
            .request(snapshot);
        match result {
            Ok(ticket) => {
                self.feature_recompute_ticket = Some(ticket);
                self.status = if is_pocket {
                    "Pocket Boolean Difference queued on the CPU geometry worker…".to_owned()
                } else {
                    "Extrude recompute queued on the CPU geometry worker…".to_owned()
                };
            }
            Err(error) => self.status = format!("Could not queue feature recompute: {error}"),
        }
    }

    #[cfg(feature = "truck-kernel")]
    fn collect_feature_recompute(&mut self) {
        use mecha_application::geometry::GeometryKernel;

        let Some(ticket) = self.feature_recompute_ticket.clone() else {
            let revision = self.session.revision();
            if self.auto_recompute_revision == Some(revision) {
                return;
            }
            self.auto_recompute_revision = Some(revision);
            let document = self.session.document();
            let next_feature_id = document.extrude_features.iter().find_map(|feature| {
                if !matches!(
                    feature.state,
                    ExtrudeFeatureState::NeedsRecompute | ExtrudeFeatureState::Stale
                ) {
                    return None;
                }
                let dependency_ready = match &feature.operation {
                    ExtrudeOperation::NewSolid => true,
                    ExtrudeOperation::Pocket { target_feature_id } => {
                        document.extrude_features.iter().any(|target| {
                            target.id == *target_feature_id
                                && target.state == ExtrudeFeatureState::UpToDate
                                && target.result_geometry_asset_id.is_some()
                        })
                    }
                };
                if !dependency_ready {
                    return None;
                }
                document
                    .sketches
                    .iter()
                    .any(|sketch| sketch.id == feature.source_sketch_id)
                    .then_some(feature.id)
            });
            if let Some(feature_id) = next_feature_id {
                self.request_extrude_recompute(feature_id);
            }
            return;
        };
        if ticket.document_revision != self.session.revision() {
            if let Some(service) = self.feature_recompute_service.as_mut() {
                service.cancel();
            }
            self.feature_recompute_ticket = None;
            self.status = "Discarded stale feature result after a document edit.".to_owned();
            return;
        }

        let document = self.session.document();
        let Some(feature) = document
            .extrude_features
            .iter()
            .find(|item| item.id == ticket.feature_id)
        else {
            if let Some(service) = self.feature_recompute_service.as_mut() {
                service.cancel();
            }
            self.feature_recompute_ticket = None;
            return;
        };
        let descriptor = mecha_application::TruckKernel::new().descriptor().clone();
        let fingerprint = match compute_feature_fingerprint(
            document,
            ticket.feature_id,
            FeatureFingerprintContext {
                plane: match resolve_feature_plane(document, ticket.feature_id) {
                    Ok(plane) => plane,
                    Err(error) => {
                        if let Some(service) = self.feature_recompute_service.as_mut() {
                            service.cancel();
                        }
                        self.feature_recompute_ticket = None;
                        self.status = format!("Feature placement changed: {error}");
                        return;
                    }
                },
                kernel: &descriptor,
                brep_format: "truck-solid-json-v1",
                linear_tolerance_m: 1.0e-9,
            },
        ) {
            Ok(value) => value,
            Err(error) => {
                if let Some(service) = self.feature_recompute_service.as_mut() {
                    service.cancel();
                }
                self.feature_recompute_ticket = None;
                self.status = format!("Feature recompute invalidated: {error}");
                return;
            }
        };
        let Some(service) = self.feature_recompute_service.as_mut() else {
            self.feature_recompute_ticket = None;
            return;
        };
        let Some(result) =
            service.try_receive_current(self.session.revision(), feature.id, &fingerprint)
        else {
            return;
        };
        self.feature_recompute_ticket = None;

        match result.result {
            Ok(output) => match crate::feature_asset_staging::build_feature_publication(output) {
                Ok(staged) => match crate::feature_asset_staging::publish_staged_feature(
                    &mut self.session,
                    &result.ticket,
                    &fingerprint,
                    staged,
                ) {
                    Ok((receipt, objects)) => {
                        self.staged_asset_objects
                            .extend(objects.into_iter().map(Arc::new));
                        self.status = format!(
                            "Feature geometry evaluated and published (revision {}). Save the project to persist its BREP and viewport mesh.",
                            receipt.revision
                        );
                    }
                    Err(error) => {
                        self.status = format!("Feature publication rejected: {error}");
                    }
                },
                Err(error) => {
                    self.status = format!("Feature result failed asset validation: {error}");
                }
            },
            Err(error) => {
                self.status = format!("Feature geometry evaluation failed: {error}");
            }
        }
    }

    fn draw_extrude_workbench(&mut self, ctx: &egui::Context) {
        if !self.show_extrude_workbench {
            return;
        }

        if self.extrude_source_sketch_id.is_none()
            || !self
                .session
                .document()
                .sketches
                .iter()
                .any(|sketch| Some(sketch.id) == self.extrude_source_sketch_id)
        {
            self.extrude_source_sketch_id = self
                .session
                .document()
                .sketches
                .first()
                .map(|sketch| sketch.id);
        }

        let mut open = self.show_extrude_workbench;
        let mut recompute_feature_id = None;
        egui::Window::new("Parametric Feature Workbench")
            .open(&mut open)
            .default_width(360.0)
            .show(ctx, |ui| {
                ui.label("Create editable Extrude and Pocket features from closed sketch profiles.");
                ui.separator();

                let selected_name = self
                    .extrude_source_sketch_id
                    .and_then(|id| {
                        self.session
                            .document()
                            .sketches
                            .iter()
                            .find(|sketch| sketch.id == id)
                    })
                    .map_or("Select a sketch", |sketch| sketch.name.as_str());

                egui::ComboBox::from_label("Source sketch")
                    .selected_text(selected_name)
                    .show_ui(ui, |ui| {
                        for sketch in &self.session.document().sketches {
                            ui.selectable_value(
                                &mut self.extrude_source_sketch_id,
                                Some(sketch.id),
                                sketch.name.as_str(),
                            );
                        }
                    });

                ui.horizontal(|ui| {
                    ui.label("Feature name");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.extrude_feature_name)
                            .desired_width(190.0),
                    );
                });
                ui.horizontal(|ui| {
                    ui.label("Distance");
                    ui.add(
                        egui::DragValue::new(&mut self.extrude_distance_mm)
                            .speed(0.5)
                            .suffix(" mm"),
                    );
                });

                let document = self.session.document();
                let selected_source_frame_id = self.extrude_source_sketch_id.and_then(|sketch_id| {
                    document
                        .sketches
                        .iter()
                        .find(|sketch| sketch.id == sketch_id)
                        .and_then(|sketch| sketch.reference_frame_id)
                });
                let selected_source_body_id = selected_source_frame_id.and_then(|frame_id| {
                    document
                        .reference_frames
                        .iter()
                        .find(|frame| frame.id == frame_id)
                        .map(|frame| frame.body_id)
                });
                let ready_targets: Vec<(Uuid, String)> = document
                    .extrude_features
                    .iter()
                    .filter(|feature| {
                        if feature.state != ExtrudeFeatureState::UpToDate
                            || feature.result_geometry_asset_id.is_none()
                            || !matches!(feature.operation, ExtrudeOperation::NewSolid)
                        {
                            return false;
                        }
                        match (selected_source_frame_id, feature.source_reference_frame_id) {
                            (None, None) => true,
                            (Some(_), Some(target_frame_id)) => {
                                let target_body_id = document
                                    .reference_frames
                                    .iter()
                                    .find(|frame| frame.id == target_frame_id)
                                    .map(|frame| frame.body_id);
                                selected_source_body_id.is_some()
                                    && selected_source_body_id == target_body_id
                            }
                            _ => false,
                        }
                    })
                    .map(|feature| (feature.id, feature.name.clone()))
                    .collect();
                if self.pocket_target_feature_id.is_none_or(|selected| {
                    !ready_targets.iter().any(|(id, _)| *id == selected)
                }) {
                    self.pocket_target_feature_id = ready_targets.first().map(|(id, _)| *id);
                }
                let selected_target_name = ready_targets
                    .iter()
                    .find(|(id, _)| Some(*id) == self.pocket_target_feature_id)
                    .map_or("Select an up-to-date solid", |(_, name)| name.as_str());
                egui::ComboBox::from_label("Pocket target solid (same body)")
                    .selected_text(selected_target_name)
                    .show_ui(ui, |ui| {
                        for (id, name) in &ready_targets {
                            ui.selectable_value(
                                &mut self.pocket_target_feature_id,
                                Some(*id),
                                name,
                            );
                        }
                    });

                let can_create = self.extrude_source_sketch_id.is_some()
                    && self.extrude_distance_mm.is_finite()
                    && self.extrude_distance_mm > 0.0
                    && !self.extrude_feature_name.trim().is_empty()
                    && !self.busy
                    && self.pending_reconciliation.is_none();

                if ui
                    .add_enabled(can_create, egui::Button::new("Create parametric extrusion"))
                    .clicked()
                {
                    let source_sketch = self
                        .extrude_source_sketch_id
                        .and_then(|id| {
                            self.session
                                .document()
                                .sketches
                                .iter()
                                .find(|sketch| sketch.id == id)
                        })
                        .cloned();

                    if let Some(sketch) = source_sketch {
                        match create_extrude_feature(
                            &sketch,
                            self.extrude_feature_name.trim(),
                            self.extrude_distance_mm * 0.001,
                            SketchProfileTolerance::default(),
                        ) {
                            Ok(feature) => {
                                #[cfg(feature = "truck-kernel")]
                                #[cfg(feature = "truck-kernel")]
                                let feature_id = feature.id;
                                let feature_name = feature.name.clone();
                                match self.session.execute(
                                    DocumentCommand::AddExtrudeFeature {
                                        feature: Box::new(feature),
                                        index: None,
                                    },
                                    self.session.revision(),
                                ) {
                                    Ok(receipt) => {
                                        self.status = format!("{}: {feature_name}. Starting geometry evaluation…", receipt.command);
                                        #[cfg(feature = "truck-kernel")]
                                        self.request_extrude_recompute(feature_id);
                                    }
                                    Err(error) => {
                                        self.status =
                                            format!("Could not create extrusion feature: {error}");
                                    }
                                }
                            }
                            Err(error) => {
                                self.status =
                                    format!("Sketch cannot produce this extrusion: {error}");
                            }
                        }
                    } else {
                        self.status = "Select an existing source sketch first.".to_owned();
                    }
                }

                let can_create_pocket = self.extrude_source_sketch_id.is_some()
                    && self.pocket_target_feature_id.is_some()
                    && self.extrude_distance_mm.is_finite()
                    && self.extrude_distance_mm > 0.0
                    && !self.extrude_feature_name.trim().is_empty()
                    && !self.busy
                    && self.pending_reconciliation.is_none();
                if ui
                    .add_enabled(
                        can_create_pocket,
                        egui::Button::new("Create parametric Pocket"),
                    )
                    .clicked()
                {
                    let source_sketch = self.extrude_source_sketch_id.and_then(|id| {
                        self.session.document().sketches.iter().find(|sketch| sketch.id == id)
                    }).cloned();
                    if let (Some(sketch), Some(target_id)) =
                        (source_sketch, self.pocket_target_feature_id)
                    {
                        match create_pocket_feature(
                            &sketch,
                            self.extrude_feature_name.trim(),
                            self.extrude_distance_mm * 0.001,
                            target_id,
                            SketchProfileTolerance::default(),
                        ) {
                            Ok(feature) => {
                                #[cfg(feature = "truck-kernel")]
                                let feature_id = feature.id;
                                let feature_name = feature.name.clone();
                                match self.session.execute(
                                    DocumentCommand::AddExtrudeFeature {
                                        feature: Box::new(feature),
                                        index: None,
                                    },
                                    self.session.revision(),
                                ) {
                                    Ok(receipt) => {
                                        self.status = format!(
                                            "{}: {feature_name}. Starting Pocket evaluation…",
                                            receipt.command
                                        );
                                        #[cfg(feature = "truck-kernel")]
                                        self.request_extrude_recompute(feature_id);
                                    }
                                    Err(error) => {
                                        self.status =
                                            format!("Could not create Pocket feature: {error}");
                                    }
                                }
                            }
                            Err(error) => {
                                self.status =
                                    format!("Sketch cannot produce this Pocket: {error}");
                            }
                        }
                    } else {
                        self.status =
                            "Select a source sketch and an up-to-date target solid first."
                                .to_owned();
                    }
                }

                ui.separator();
                ui.heading("Feature history");
                if self.session.document().extrude_features.is_empty() {
                    ui.weak("No parametric features have been created.");
                } else {
                    for feature in &self.session.document().extrude_features {
                        ui.horizontal(|ui| {
                            ui.label(feature.name.as_str());
                            if ui.small_button("Recompute").clicked() {
                                recompute_feature_id = Some(feature.id);
                            }
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    let color = match feature.state {
                                        ExtrudeFeatureState::UpToDate => Color32::LIGHT_GREEN,
                                        ExtrudeFeatureState::Failed => Color32::LIGHT_RED,
                                        ExtrudeFeatureState::Stale => Color32::YELLOW,
                                        ExtrudeFeatureState::NeedsRecompute => Color32::GRAY,
                                    };
                                    ui.colored_label(color, format!("{:?}", feature.state));
                                },
                            );
                        });
                        ui.small(format!(
                            "Depth: {:.3} mm · Source sketch: {}",
                            feature.distance_m * 1000.0,
                            feature.source_sketch_id
                        ));
                    }
                }
                ui.separator();
                ui.weak(
                    "Pocket Boolean Difference requires a build with the truck-boolean feature enabled.",
                );
                ui.weak(
                    "Rigid body-local reference-frame sketches are supported. Pocket targets must belong to the same body; face-attached sketch creation is a separate upcoming workflow.",
                );
            });
        self.show_extrude_workbench = open;
        #[cfg(feature = "truck-kernel")]
        if let Some(feature_id) = recompute_feature_id {
            self.request_extrude_recompute(feature_id);
        }
    }

    fn draw_assembly_workbench(&mut self, ctx: &egui::Context) {
        if !self.show_assembly_workbench {
            return;
        }

        let current_revision = self.session.revision();
        let mating_tolerance = MatingFrameTolerance::new(
            self.assembly_frame_translation_tolerance_mm * 0.001,
            self.assembly_frame_angle_tolerance_deg.to_radians(),
        );
        let mut stale_preview_cleared = false;
        if self
            .pending_mating_correction
            .as_ref()
            .is_some_and(|proposal| {
                proposal.project_revision != current_revision
                    || proposal.tolerance != mating_tolerance
            })
        {
            self.pending_mating_correction = None;
            self.confirm_mating_correction_apply = false;
            self.mating_correction_apply_acknowledged = false;
            stale_preview_cleared = true;
        }

        // Clone the current assembly data so the window can safely update
        // workbench controls and then dispatch commands after drawing.
        let document = self.session.document().clone();
        let components = document.components.clone();
        let bodies = document.bodies.clone();
        let frames = document.reference_frames.clone();
        let joints = document.joints.clone();
        let mut create_body = None;
        let mut set_ground = None;
        let mut create_frame = None;
        let mut delete_frame = None;
        let mut create_joint = None;
        let mut delete_joint = None;
        let mut preview_correction_request = None;
        let mut dismiss_correction_preview = false;
        let mut request_correction_apply_confirmation = false;

        egui::Window::new("Assembly Workbench")
            .open(&mut self.show_assembly_workbench)
            .default_width(640.0)
            .default_height(720.0)
            .show(ctx, |ui| {
                ui.heading("Rigid bodies");
                let unassigned: Vec<_> = components.iter()
                    .filter(|component| !bodies.iter().any(|body| body.component_id == component.id))
                    .collect();
                if unassigned.is_empty() {
                    ui.weak("Every component already has a rigid-body record.");
                } else {
                    let selected = self.assembly_component_id
                        .filter(|id| unassigned.iter().any(|component| component.id == *id))
                        .or_else(|| unassigned.first().map(|component| component.id));
                    self.assembly_component_id = selected;
                    egui::ComboBox::from_label("Component to make rigid")
                        .selected_text(selected
                            .and_then(|id| unassigned.iter().find(|component| component.id == id))
                            .map(|component| component.name.as_str())
                            .unwrap_or("Select component"))
                        .show_ui(ui, |ui| {
                            for component in &unassigned {
                                ui.selectable_value(
                                    &mut self.assembly_component_id,
                                    Some(component.id),
                                    component.name.as_str(),
                                );
                            }
                        });
                    if ui.button("Create body + origin frame").clicked() {
                        create_body = self.assembly_component_id;
                    }
                }

                for body in &bodies {
                    let component_name = components.iter()
                        .find(|component| component.id == body.component_id)
                        .map(|component| component.name.as_str())
                        .unwrap_or("Missing component");
                    ui.horizontal(|ui| {
                        ui.label(format!("{} — {}", body.name, component_name));
                        if body.grounded {
                            ui.colored_label(Color32::LIGHT_GREEN, "Grounded");
                        } else if ui.small_button("Ground").clicked() {
                            set_ground = Some(body.id);
                        }
                    });
                }

                ui.separator();
                ui.heading("Reference frames");
                if bodies.is_empty() {
                    ui.weak("Create at least one rigid body first.");
                } else {
                    let frame_body = self.assembly_frame_body_id
                        .filter(|id| bodies.iter().any(|body| body.id == *id))
                        .or_else(|| bodies.first().map(|body| body.id));
                    self.assembly_frame_body_id = frame_body;
                    egui::ComboBox::from_label("Attach frame to body")
                        .selected_text(frame_body
                            .and_then(|id| bodies.iter().find(|body| body.id == id))
                            .map(|body| body.name.as_str())
                            .unwrap_or("Select body"))
                        .show_ui(ui, |ui| {
                            for body in &bodies {
                                ui.selectable_value(
                                    &mut self.assembly_frame_body_id,
                                    Some(body.id),
                                    body.name.as_str(),
                                );
                            }
                        });
                    ui.horizontal(|ui| {
                        ui.label("Frame name");
                        ui.text_edit_singleline(&mut self.assembly_frame_name);
                    });
                    ui.horizontal(|ui| {
                        ui.label("Offset (mm)");
                        for index in 0..3 {
                            ui.add(
                                egui::DragValue::new(&mut self.assembly_frame_offset_mm[index])
                                    .speed(0.5)
                                    .suffix([" X", " Y", " Z"][index]),
                            );
                        }
                    });
                    if ui.button("Add reference frame").clicked() {
                        create_frame = self.assembly_frame_body_id;
                    }
                }

                for frame in &frames {
                    let body_name = bodies.iter()
                        .find(|body| body.id == frame.body_id)
                        .map(|body| body.name.as_str())
                        .unwrap_or("Missing body");
                    ui.horizontal(|ui| {
                        ui.small(format!(
                            "{} / {} at [{:.1}, {:.1}, {:.1}] mm",
                            body_name,
                            frame.name,
                            frame.transform.position_m[0] * 1000.0,
                            frame.transform.position_m[1] * 1000.0,
                            frame.transform.position_m[2] * 1000.0,
                        ));
                        if ui.small_button("Remove frame").clicked() {
                            delete_frame = Some(frame.id);
                        }
                    });
                }

                ui.separator();
                ui.heading("Joints");
                if bodies.len() < 2 {
                    ui.weak("Two rigid bodies are needed to create a joint.");
                } else {
                    let body_a = self.assembly_joint_body_a
                        .filter(|id| bodies.iter().any(|body| body.id == *id))
                        .or_else(|| bodies.first().map(|body| body.id));
                    let body_b = self.assembly_joint_body_b
                        .filter(|id| bodies.iter().any(|body| body.id == *id) && Some(*id) != body_a)
                        .or_else(|| bodies.iter().find(|body| Some(body.id) != body_a).map(|body| body.id));
                    self.assembly_joint_body_a = body_a;
                    self.assembly_joint_body_b = body_b;

                    egui::ComboBox::from_label("Body A")
                        .selected_text(body_a.and_then(|id| bodies.iter().find(|body| body.id == id))
                            .map(|body| body.name.as_str()).unwrap_or("Select body"))
                        .show_ui(ui, |ui| {
                            for body in &bodies {
                                ui.selectable_value(&mut self.assembly_joint_body_a, Some(body.id), body.name.as_str());
                            }
                        });
                    egui::ComboBox::from_label("Body B")
                        .selected_text(body_b.and_then(|id| bodies.iter().find(|body| body.id == id))
                            .map(|body| body.name.as_str()).unwrap_or("Select body"))
                        .show_ui(ui, |ui| {
                            for body in &bodies {
                                ui.selectable_value(
                                    &mut self.assembly_joint_body_b,
                                    Some(body.id),
                                    body.name.as_str(),
                                );
                            }
                        });

                    let frames_a: Vec<_> = frames.iter()
                        .filter(|frame| Some(frame.body_id) == self.assembly_joint_body_a)
                        .collect();
                    let frames_b: Vec<_> = frames.iter()
                        .filter(|frame| Some(frame.body_id) == self.assembly_joint_body_b)
                        .collect();
                    let frame_a = self.assembly_joint_frame_a
                        .filter(|id| frames_a.iter().any(|frame| frame.id == *id))
                        .or_else(|| frames_a.first().map(|frame| frame.id));
                    let frame_b = self.assembly_joint_frame_b
                        .filter(|id| frames_b.iter().any(|frame| frame.id == *id))
                        .or_else(|| frames_b.first().map(|frame| frame.id));
                    self.assembly_joint_frame_a = frame_a;
                    self.assembly_joint_frame_b = frame_b;

                    egui::ComboBox::from_label("Mating frame A")
                        .selected_text(frame_a.and_then(|id| frames_a.iter().find(|frame| frame.id == id))
                            .map(|frame| frame.name.as_str()).unwrap_or("Add a frame to body A"))
                        .show_ui(ui, |ui| {
                            for frame in &frames_a {
                                ui.selectable_value(&mut self.assembly_joint_frame_a, Some(frame.id), frame.name.as_str());
                            }
                        });
                    egui::ComboBox::from_label("Mating frame B")
                        .selected_text(frame_b.and_then(|id| frames_b.iter().find(|frame| frame.id == id))
                            .map(|frame| frame.name.as_str()).unwrap_or("Add a frame to body B"))
                        .show_ui(ui, |ui| {
                            for frame in &frames_b {
                                ui.selectable_value(&mut self.assembly_joint_frame_b, Some(frame.id), frame.name.as_str());
                            }
                        });

                    egui::ComboBox::from_label("Joint type")
                        .selected_text(format!("{:?}", self.assembly_joint_type))
                        .show_ui(ui, |ui| {
                            for (kind, label) in [
                                (JointType::Fixed, "Fixed"),
                                (JointType::Revolute, "Revolute"),
                                (JointType::Prismatic, "Prismatic"),
                                (JointType::Cylindrical, "Cylindrical"),
                                (JointType::Universal, "Universal"),
                                (JointType::Spherical, "Spherical"),
                            ] {
                                ui.selectable_value(&mut self.assembly_joint_type, kind, label);
                            }
                        });
                    ui.horizontal(|ui| {
                        ui.label("Joint name");
                        ui.text_edit_singleline(&mut self.assembly_joint_name);
                    });
                    if let (Some(body_a_id), Some(body_b_id), Some(frame_a_id), Some(frame_b_id)) =
                        (body_a, body_b, frame_a, frame_b)
                        && body_a_id != body_b_id
                        && ui.button("Create joint").clicked()
                    {
                        create_joint = Some((
                            self.assembly_joint_name.clone(),
                            self.assembly_joint_type,
                            body_a_id,
                            body_b_id,
                            frame_a_id,
                            frame_b_id,
                        ));
                    }
                }

                for joint in &joints {
                    let body_a = bodies.iter().find(|body| body.id == joint.body_a_id)
                        .map(|body| body.name.as_str()).unwrap_or("Missing body A");
                    let body_b = bodies.iter().find(|body| body.id == joint.body_b_id)
                        .map(|body| body.name.as_str()).unwrap_or("Missing body B");
                    ui.horizontal(|ui| {
                        ui.small(format!("{}: {} → {}", joint.name, body_a, body_b));
                        ui.weak(format!("{:?}", joint.kind));
                        if ui.small_button("Remove joint").clicked() {
                            delete_joint = Some(joint.id);
                        }
                    });
                }

                ui.separator();
                ui.heading("Mobility analysis");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.assembly_mode, KinematicMode::Planar, "Planar");
                    ui.selectable_value(&mut self.assembly_mode, KinematicMode::Spatial, "Spatial");
                });
                if bodies.is_empty() {
                    ui.weak("No rigid bodies are defined in this project.");
                } else {
                    match analyze_project_mobility(&document, self.assembly_mode) {
                        Ok(report) => {
                            ui.strong(format!(
                                "Nominal mobility: {} DOF ({:?})",
                                report.nominal_mobility,
                                report.classification
                            ));
                            for id in report.disconnected_body_ids {
                                let name = bodies
                                    .iter()
                                    .find(|body| body.id == id)
                                    .map(|body| body.name.as_str())
                                    .unwrap_or("Unknown body");
                                ui.colored_label(
                                    Color32::YELLOW,
                                    format!("Disconnected from ground: {name}"),
                                );
                            }
                            if report.nominal_mobility > 0 {
                                ui.weak("Remaining nominal mobility may be intentional or may indicate missing constraints.");
                            } else if report.nominal_mobility < 0 {
                                ui.colored_label(Color32::YELLOW, "Negative nominal mobility: check for redundant or dependent constraints.");
                            }
                        }
                        Err(error) => {
                            ui.colored_label(Color32::LIGHT_RED, error.to_string());
                        }
                    }
                }

                ui.separator();
                ui.heading("Mating-frame compatibility");
                ui.horizontal(|ui| {
                    ui.label("Translation tolerance");
                    ui.add(
                        egui::DragValue::new(&mut self.assembly_frame_translation_tolerance_mm)
                            .range(0.0..=1000.0)
                            .speed(0.01)
                            .suffix(" mm"),
                    );
                    ui.label("Angular tolerance");
                    ui.add(
                        egui::DragValue::new(&mut self.assembly_frame_angle_tolerance_deg)
                            .range(0.0..=180.0)
                            .speed(0.1)
                            .suffix("°"),
                    );
                });
                match validate_project_mating_frames(&document, mating_tolerance) {
                    Ok(reports) if reports.is_empty() => {
                        ui.weak("No joints are defined yet. Add mating frames and joints to validate compatibility.");
                    }
                    Ok(reports) => {
                        for item in reports {
                            ui.group(|ui| {
                                ui.horizontal(|ui| {
                                    ui.strong(&item.joint_name);
                                    if item.report.is_compatible() {
                                        ui.colored_label(Color32::LIGHT_GREEN, "Compatible");
                                    } else {
                                        ui.colored_label(Color32::YELLOW, "Needs adjustment");
                                    }
                                });
                                ui.small(format!(
                                    "Origin/allowed-translation residual: {:.4} mm",
                                    item.report.translation_residual_m * 1000.0
                                ));
                                if let Some(angle) = item.report.orientation_residual_rad {
                                    ui.small(format!(
                                        "Orientation residual: {:.4}°",
                                        angle.to_degrees()
                                    ));
                                }
                                if let Some(angle) = item.report.axis_residual_rad {
                                    ui.small(format!(
                                        "Axis residual: {:.4}°",
                                        angle.to_degrees()
                                    ));
                                }
                                if let Some(offset) = item.report.translation_along_axis_m {
                                    ui.small(format!(
                                        "Permitted axial separation: {:.4} mm",
                                        offset * 1000.0
                                    ));
                                }
                            });
                        }
                    }
                    Err(error) => {
                        ui.colored_label(Color32::LIGHT_RED, error.to_string());
                    }
                }
                ui.weak("These are read-only geometric checks. No component or mating frame is automatically moved.");

                ui.separator();
                ui.heading("Preview a mating-frame correction");
                if stale_preview_cleared {
                    ui.colored_label(
                        Color32::YELLOW,
                        "The previous preview was discarded because the project revision or tolerance changed.",
                    );
                }
                if joints.is_empty() {
                    ui.weak("Create a joint before requesting a correction preview.");
                } else {
                    let selected_joint_id = self
                        .mating_correction_joint_id
                        .filter(|id| joints.iter().any(|joint| joint.id == *id))
                        .or_else(|| joints.first().map(|joint| joint.id));
                    self.mating_correction_joint_id = selected_joint_id;

                    egui::ComboBox::from_id_salt("mating-correction-joint")
                        .selected_text(
                            selected_joint_id
                                .and_then(|id| joints.iter().find(|joint| joint.id == id))
                                .map(|joint| joint.name.as_str())
                                .unwrap_or("Select joint"),
                        )
                        .show_ui(ui, |ui| {
                            for joint in &joints {
                                ui.selectable_value(
                                    &mut self.mating_correction_joint_id,
                                    Some(joint.id),
                                    joint.name.as_str(),
                                );
                            }
                        });

                    let selected_joint = selected_joint_id
                        .and_then(|id| joints.iter().find(|joint| joint.id == id));
                    if let Some(joint) = selected_joint {
                        let movable_bodies: Vec<_> = [joint.body_a_id, joint.body_b_id]
                            .into_iter()
                            .filter_map(|id| bodies.iter().find(|body| body.id == id))
                            .filter(|body| !body.grounded)
                            .collect();
                        let selected_moving_body_id = self
                            .mating_correction_moving_body_id
                            .filter(|id| {
                                movable_bodies.iter().any(|body| body.id == *id)
                            })
                            .or_else(|| movable_bodies.first().map(|body| body.id));
                        self.mating_correction_moving_body_id = selected_moving_body_id;

                        if movable_bodies.is_empty() {
                            ui.colored_label(
                                Color32::YELLOW,
                                "Both endpoints are grounded. Choose a non-grounded endpoint before previewing a correction.",
                            );
                        } else {
                            egui::ComboBox::from_id_salt("mating-correction-moving-body")
                                .selected_text(
                                    selected_moving_body_id
                                        .and_then(|id| {
                                            movable_bodies
                                                .iter()
                                                .find(|body| body.id == id)
                                        })
                                        .map(|body| body.name.as_str())
                                        .unwrap_or("Select moving body"),
                                )
                                .show_ui(ui, |ui| {
                                    for body in &movable_bodies {
                                        let component_name = components
                                            .iter()
                                            .find(|component| component.id == body.component_id)
                                            .map(|component| component.name.as_str())
                                            .unwrap_or("Missing component");
                                        ui.selectable_value(
                                            &mut self.mating_correction_moving_body_id,
                                            Some(body.id),
                                            format!("{} — {}", body.name, component_name),
                                        );
                                    }
                                });
                            if ui.button("Preview alignment (no changes)").clicked()
                                && let Some(moving_body_id) = selected_moving_body_id
                            {
                                preview_correction_request = Some((
                                    joint.id,
                                    moving_body_id,
                                    current_revision,
                                    mating_tolerance,
                                ));
                            }
                        }
                    }
                }

                if let Some(proposal) = self.pending_mating_correction.as_ref() {
                    ui.group(|ui| {
                        ui.horizontal(|ui| {
                            ui.strong(format!("Correction preview — {}", proposal.joint_name));
                            if proposal.proposed_report.is_compatible() {
                                ui.colored_label(Color32::LIGHT_GREEN, "Target joint compatible");
                            } else {
                                ui.colored_label(Color32::YELLOW, "Residual remains");
                            }
                        });
                        let moving_component_name = components
                            .iter()
                            .find(|component| component.id == proposal.moving_component_id)
                            .map_or("unknown component", |component| component.name.as_str());
                        ui.small(format!(
                            "Project revision: {}. Moving body {} by repositioning component '{}' while holding body {} fixed.",
                            proposal.project_revision,
                            &proposal.moving_body_id.to_string()[..8],
                            moving_component_name,
                            &proposal.stationary_body_id.to_string()[..8]
                        ));
                        ui.weak(
                            "The selected component and its descendants move as one rigid subassembly; child-local placements are preserved.",
                        );
                        ui.small(format!(
                            "Translation residual: {:.4} mm → {:.4} mm",
                            proposal.original_report.translation_residual_m * 1000.0,
                            proposal.proposed_report.translation_residual_m * 1000.0
                        ));
                        if let (Some(before), Some(after)) = (
                            proposal.original_report.orientation_residual_rad,
                            proposal.proposed_report.orientation_residual_rad,
                        ) {
                            ui.small(format!(
                                "Orientation residual: {:.4}° → {:.4}°",
                                before.to_degrees(),
                                after.to_degrees()
                            ));
                        }
                        if let (Some(before), Some(after)) = (
                            proposal.original_report.axis_residual_rad,
                            proposal.proposed_report.axis_residual_rad,
                        ) {
                            ui.small(format!(
                                "Axis residual: {:.4}° → {:.4}°",
                                before.to_degrees(),
                                after.to_degrees()
                            ));
                        }
                        ui.small(format!(
                            "Proposed component-local position: [{:.3}, {:.3}, {:.3}] mm",
                            proposal.proposed_component_transform.position_m[0] * 1000.0,
                            proposal.proposed_component_transform.position_m[1] * 1000.0,
                            proposal.proposed_component_transform.position_m[2] * 1000.0
                        ));
                        let affected_components = proposal
                            .affected_component_ids
                            .iter()
                            .filter_map(|id| {
                                components
                                    .iter()
                                    .find(|component| component.id == *id)
                                    .map(|component| component.name.as_str())
                            })
                            .collect::<Vec<_>>()
                            .join(", ");
                        ui.small(format!("Affected components: {affected_components}"));
                        ui.strong("Connected-joint impact");
                        for impact in &proposal.affected_joint_impacts {
                            ui.group(|ui| {
                                ui.horizontal(|ui| {
                                    ui.label(&impact.joint_name);
                                    if impact.proposed_report.is_compatible() {
                                        ui.colored_label(Color32::LIGHT_GREEN, "Compatible after preview");
                                    } else {
                                        ui.colored_label(Color32::YELLOW, "Still incompatible");
                                    }
                                });
                                ui.small(format!(
                                    "Constrained translation residual: {:.4} → {:.4} mm",
                                    impact.original_report.translation_residual_m * 1000.0,
                                    impact.proposed_report.translation_residual_m * 1000.0
                                ));
                                if let (Some(before), Some(after)) = (
                                    impact.original_report.orientation_residual_rad,
                                    impact.proposed_report.orientation_residual_rad,
                                ) {
                                    ui.small(format!(
                                        "Orientation residual: {:.4}° → {:.4}°",
                                        before.to_degrees(),
                                        after.to_degrees()
                                    ));
                                }
                                if let (Some(before), Some(after)) = (
                                    impact.original_report.axis_residual_rad,
                                    impact.proposed_report.axis_residual_rad,
                                ) {
                                    ui.small(format!(
                                        "Axis residual: {:.4}° → {:.4}°",
                                        before.to_degrees(),
                                        after.to_degrees()
                                    ));
                                }
                            });
                        }
                        ui.weak("Preview only. The project has not been modified or saved.");
                        if proposal.proposed_report.is_compatible() {
                            if ui.button("Review apply confirmation").clicked() {
                                request_correction_apply_confirmation = true;
                            }
                        } else {
                            ui.weak("The selected joint remains outside tolerance; this proposal cannot be applied.");
                        }
                        if ui.button("Discard preview").clicked() {
                            dismiss_correction_preview = true;
                        }
                    });
                }
            });

        if let Some(component_id) = create_body {
            self.create_body_for_component(component_id);
        }
        if let Some(body_id) = set_ground {
            self.set_grounded_body(body_id);
        }
        if let Some(body_id) = create_frame {
            self.add_reference_frame(body_id);
        }
        if let Some(frame_id) = delete_frame {
            match self.session.execute(
                DocumentCommand::RemoveReferenceFrame { frame_id },
                self.session.revision(),
            ) {
                Ok(_) => self.status = "Reference frame removed.".to_owned(),
                Err(error) => self.status = format!("Could not remove reference frame: {error}"),
            }
        }
        if let Some((name, kind, body_a, body_b, frame_a, frame_b)) = create_joint {
            self.add_assembly_joint(name, kind, body_a, body_b, frame_a, frame_b);
        }
        if let Some(joint_id) = delete_joint {
            match self.session.execute(
                DocumentCommand::RemoveAssemblyJoint { joint_id },
                self.session.revision(),
            ) {
                Ok(_) => self.status = "Assembly joint removed.".to_owned(),
                Err(error) => self.status = format!("Could not remove joint: {error}"),
            }
        }

        if dismiss_correction_preview {
            self.pending_mating_correction = None;
            self.confirm_mating_correction_apply = false;
            self.mating_correction_apply_acknowledged = false;
        }

        if request_correction_apply_confirmation && self.pending_mating_correction.is_some() {
            self.confirm_mating_correction_apply = true;
            self.mating_correction_apply_acknowledged = false;
        }

        let mut approved_correction = None;
        if self.confirm_mating_correction_apply {
            let proposal_for_dialog = self.pending_mating_correction.clone();
            let mut dialog_open = true;
            let mut cancel_clicked = false;
            let mut confirm_clicked = false;
            egui::Window::new("Confirm mating-frame correction")
                .collapsible(false)
                .resizable(true)
                .open(&mut dialog_open)
                .show(ctx, |ui| {
                    if let Some(proposal) = proposal_for_dialog.as_ref() {
                        ui.strong(format!("Apply correction to {}", proposal.joint_name));
                        ui.label(format!(
                            "Move component {} by changing its local transform. Body {} remains stationary.",
                            &proposal.moving_component_id.to_string()[..8],
                            &proposal.stationary_body_id.to_string()[..8]
                        ));
                        ui.label(format!(
                            "{} component(s) will move, affecting {} connected joint(s).",
                            proposal.affected_component_ids.len(),
                            proposal.affected_joint_impacts.len()
                        ));
                        ui.separator();
                        ui.strong("Connected-joint effects");
                        for impact in &proposal.affected_joint_impacts {
                            ui.horizontal(|ui| {
                                ui.label(&impact.joint_name);
                                if impact.proposed_report.is_compatible() {
                                    ui.colored_label(
                                        Color32::LIGHT_GREEN,
                                        "Within tolerance",
                                    );
                                } else {
                                    ui.colored_label(
                                        Color32::YELLOW,
                                        "Remains outside tolerance",
                                    );
                                }
                            });
                            ui.small(format!(
                                "Translation residual: {:.4} → {:.4} mm",
                                impact.original_report.translation_residual_m * 1000.0,
                                impact.proposed_report.translation_residual_m * 1000.0
                            ));
                            if let (Some(before), Some(after)) = (
                                impact.original_report.orientation_residual_rad,
                                impact.proposed_report.orientation_residual_rad,
                            ) {
                                ui.small(format!(
                                    "Orientation residual: {:.4}° → {:.4}°",
                                    before.to_degrees(),
                                    after.to_degrees()
                                ));
                            }
                            if let (Some(before), Some(after)) = (
                                impact.original_report.axis_residual_rad,
                                impact.proposed_report.axis_residual_rad,
                            ) {
                                ui.small(format!(
                                    "Axis residual: {:.4}° → {:.4}°",
                                    before.to_degrees(),
                                    after.to_degrees()
                                ));
                            }
                        }
                        ui.separator();
                        ui.checkbox(
                            &mut self.mating_correction_apply_acknowledged,
                            "I reviewed and accept the reported effects on all connected joints.",
                        );
                        ui.horizontal(|ui| {
                            if ui.button("Cancel").clicked() {
                                cancel_clicked = true;
                            }
                            if ui
                                .add_enabled(
                                    self.mating_correction_apply_acknowledged,
                                    egui::Button::new("Apply reviewed transform"),
                                )
                                .clicked()
                            {
                                confirm_clicked = true;
                            }
                        });
                    } else {
                        ui.colored_label(
                            Color32::LIGHT_RED,
                            "The preview no longer exists. Create a new preview before applying.",
                        );
                    }
                });
            self.confirm_mating_correction_apply =
                dialog_open && !cancel_clicked && !confirm_clicked;
            if confirm_clicked {
                approved_correction = proposal_for_dialog;
                self.confirm_mating_correction_apply = false;
                self.mating_correction_apply_acknowledged = false;
            } else if !dialog_open {
                self.confirm_mating_correction_apply = false;
                self.mating_correction_apply_acknowledged = false;
            }
        }

        if let Some(proposal) = approved_correction {
            let expected_revision = proposal.project_revision;
            match apply_mating_frame_correction(&mut self.session, expected_revision, &proposal) {
                Ok(receipt) => {
                    self.pending_mating_correction = None;
                    self.confirm_mating_correction_apply = false;
                    self.mating_correction_apply_acknowledged = false;
                    self.status = format!(
                        "Applied reviewed mating-frame correction in revision {}. Undo is available.",
                        receipt.revision
                    );
                }
                Err(error) => {
                    self.pending_mating_correction = None;
                    self.confirm_mating_correction_apply = false;
                    self.mating_correction_apply_acknowledged = false;
                    self.status = format!("Correction was not applied: {error}");
                }
            }
        }

        if let Some((joint_id, moving_body_id, expected_revision, tolerance)) =
            preview_correction_request
        {
            if self.session.revision() != expected_revision {
                self.status =
                    "Correction preview cancelled because the project changed during review."
                        .to_owned();
                self.pending_mating_correction = None;
            } else {
                match preview_mating_frame_correction(
                    self.session.document(),
                    expected_revision,
                    joint_id,
                    moving_body_id,
                    tolerance,
                ) {
                    Ok(proposal) => {
                        self.pending_mating_correction = Some(proposal);
                        self.status =
                            "Read-only mating-frame correction preview created.".to_owned();
                    }
                    Err(error) => {
                        self.pending_mating_correction = None;
                        self.status = format!("Could not preview mating-frame correction: {error}");
                    }
                }
            }
        }
    }

    fn ensure_viewport_meshes(&mut self) {
        let document = self.session.document();
        let revision = self.session.revision();
        if self.viewport_render_revision != Some(revision) {
            let mut components = document.components.clone();
            components.extend(viewport::build_feature_render_components(document));
            self.viewport_render_components = components;
            self.viewport_render_revision = Some(revision);
            if self.selected_component.is_some_and(|selected_id| {
                !self
                    .viewport_render_components
                    .iter()
                    .any(|component| component.id == selected_id)
            }) {
                self.selected_component = None;
            }
        }
        self.viewport_referenced_asset_ids.clear();
        self.viewport_referenced_asset_ids.extend(
            self.viewport_render_components
                .iter()
                .filter_map(|component| component.geometry_asset_id),
        );
        self.viewport_mesh_cache
            .retain(|asset_id, _| self.viewport_referenced_asset_ids.contains(asset_id));
        self.viewport_mesh_requested.retain(|asset_id, _| {
            self.viewport_referenced_asset_ids.contains(asset_id)
                || self.viewport_mesh_inflight.contains(asset_id)
        });
        // In-flight decode reservations survive asset removal until the worker
        // returns; this keeps temporary decoder memory inside the global cap.
        self.viewport_mesh_reserved_triangles
            .retain(|asset_id, _| self.viewport_mesh_inflight.contains(asset_id));
        self.viewport_mesh_last_used
            .retain(|asset_id, _| self.viewport_referenced_asset_ids.contains(asset_id));

        // Collect unique document asset indices into retained scratch storage.
        // Repeated component occurrences share one decoded mesh and must not
        // create duplicate work items or clone GeometryAsset records each frame.
        self.viewport_required_asset_indices.clear();
        self.viewport_required_asset_indices.extend(
            document
                .geometry_assets
                .iter()
                .enumerate()
                .filter(|(_, asset)| self.viewport_referenced_asset_ids.contains(&asset.id))
                .map(|(index, _)| index),
        );

        let selected_asset_id = self
            .selected_component
            .and_then(|selected_id| {
                self.viewport_render_components
                    .iter()
                    .find(|item| item.id == selected_id)
            })
            .and_then(|component| component.geometry_asset_id);
        if let Some(selected_asset_id) = selected_asset_id {
            self.viewport_required_asset_indices
                .sort_unstable_by_key(|&index| {
                    document
                        .geometry_assets
                        .get(index)
                        .is_none_or(|asset| asset.id != selected_asset_id)
                });
        }

        // Calculate cache occupancy once. Update these totals as new decode
        // reservations are scheduled instead of rescanning every mesh per asset.
        let mut cached_triangles: usize = self
            .viewport_mesh_cache
            .values()
            .map(|mesh| mesh.triangle_count())
            .fold(0usize, usize::saturating_add);
        let mut reserved_triangles: usize = self
            .viewport_mesh_reserved_triangles
            .values()
            .copied()
            .fold(0usize, usize::saturating_add);

        for asset_index in self.viewport_required_asset_indices.iter().copied() {
            let Some(asset) = document.geometry_assets.get(asset_index) else {
                continue;
            };
            if self
                .viewport_mesh_cache
                .get(&asset.id)
                .is_some_and(|mesh| mesh.source_sha256 == asset.mesh_sha256)
            {
                continue;
            }
            if let Some(stale_mesh) = self.viewport_mesh_cache.remove(&asset.id) {
                cached_triangles = cached_triangles.saturating_sub(stale_mesh.triangle_count());
                self.viewport_mesh_last_used.remove(&asset.id);
            }
            if let Some(requested_digest) = self.viewport_mesh_requested.get(&asset.id)
                && (requested_digest == &asset.mesh_sha256
                    || self.viewport_mesh_inflight.contains(&asset.id))
            {
                // Keep an older in-flight digest and its reservation until
                // that worker returns; never launch overlapping decoders
                // for the same logical asset ID.
                continue;
            }
            self.viewport_mesh_requested.remove(&asset.id);
            if let Some(stale_reservation) = self.viewport_mesh_reserved_triangles.remove(&asset.id)
            {
                reserved_triangles = reserved_triangles.saturating_sub(stale_reservation);
            }
            if self.viewport_mesh_inflight.len() >= MAX_CONCURRENT_VIEWPORT_MESH_DECODERS {
                continue;
            }

            let staged_object = self
                .staged_asset_objects
                .iter()
                .find(|object| object.sha256 == asset.mesh_sha256)
                .cloned();
            let project_path = if staged_object.is_none() {
                self.current_file.clone()
            } else {
                None
            };
            if staged_object.is_none() && project_path.is_none() {
                continue;
            }

            let mut budget =
                viewport::viewport_mesh_decode_budget(cached_triangles, reserved_triangles);
            // Make room for a full per-asset display mesh where possible. Evict
            // the least-recently-visible cached asset, but never the asset the
            // user has selected. If no victim remains, use the smaller budget
            // still available under the hard global triangle cap.
            let target_asset_budget =
                viewport::viewport_mesh_target_triangle_budget(asset.index_count);
            while budget < target_asset_budget {
                let victim_id = viewport::least_recently_visible_asset(
                    self.viewport_mesh_cache.keys().copied(),
                    &self.viewport_mesh_last_used,
                    selected_asset_id,
                );
                let Some(victim_id) = victim_id else {
                    break;
                };
                let Some(victim_mesh) = self.viewport_mesh_cache.remove(&victim_id) else {
                    break;
                };
                cached_triangles = cached_triangles.saturating_sub(victim_mesh.triangle_count());
                self.viewport_mesh_last_used.remove(&victim_id);
                budget =
                    viewport::viewport_mesh_decode_budget(cached_triangles, reserved_triangles);
            }
            if budget == 0 {
                self.status = "Viewport preview cache is full; remaining geometry stays available in the project and is not loaded into memory.".to_owned();
                continue;
            }

            if let Some(object) = staged_object {
                let asset_id = asset.id;
                let requested_mesh_sha256 = asset.mesh_sha256.clone();
                let asset_for_worker = asset.clone();
                self.viewport_mesh_requested
                    .insert(asset_id, requested_mesh_sha256.clone());
                self.viewport_mesh_reserved_triangles
                    .insert(asset_id, budget);
                reserved_triangles = reserved_triangles.saturating_add(budget);
                self.viewport_mesh_inflight.insert(asset_id);
                let task_tx = self.task_tx.clone();
                let spawn_result = thread::Builder::new()
                    .name("mechalab-viewport-staged-mesh-decode".to_owned())
                    .spawn(move || {
                        let result = decode_viewport_mesh_asset(asset_for_worker, object, budget);
                        let _ = task_tx.send(ProjectTaskResult::GeometryDecoded {
                            asset_id,
                            requested_mesh_sha256,
                            result: Box::new(result),
                        });
                    });
                if let Err(error) = spawn_result {
                    self.viewport_mesh_requested.remove(&asset_id);
                    self.viewport_mesh_reserved_triangles.remove(&asset_id);
                    reserved_triangles = reserved_triangles.saturating_sub(budget);
                    self.viewport_mesh_inflight.remove(&asset_id);
                    self.status = format!("Could not start viewport mesh decoder: {error}");
                }
                continue;
            }

            let Some(path) = project_path else {
                continue;
            };
            let asset_id = asset.id;
            let requested_mesh_sha256 = asset.mesh_sha256.clone();
            self.viewport_mesh_requested
                .insert(asset_id, requested_mesh_sha256.clone());
            self.viewport_mesh_reserved_triangles
                .insert(asset_id, budget);
            reserved_triangles = reserved_triangles.saturating_add(budget);
            self.viewport_mesh_inflight.insert(asset_id);
            let task_tx = self.task_tx.clone();
            let spawn_result = thread::Builder::new()
                .name("mechalab-viewport-mesh-load-decode".to_owned())
                .spawn(move || {
                    let result = mecha_project::load_project_geometry_mesh(&path, asset_id)
                        .map_err(|error| error.to_string())
                        .and_then(|(asset, object)| {
                            decode_viewport_mesh_asset(asset, Arc::new(object), budget)
                        });
                    let _ = task_tx.send(ProjectTaskResult::GeometryDecoded {
                        asset_id,
                        requested_mesh_sha256,
                        result: Box::new(result),
                    });
                });
            if let Err(error) = spawn_result {
                self.viewport_mesh_requested.remove(&asset_id);
                self.viewport_mesh_reserved_triangles.remove(&asset_id);
                reserved_triangles = reserved_triangles.saturating_sub(budget);
                self.viewport_mesh_inflight.remove(&asset_id);
                self.status = format!("Could not start viewport mesh loader: {error}");
            }
        }
    }
    fn draw_viewport(&mut self, ui: &mut egui::Ui) {
        self.viewport_camera.sketch_editing =
            self.show_sketch_workbench && self.sketch_viewport_tool == SketchViewportTool::Select;
        if self.show_sketch_workbench
            && let Some(sketch_id) = self.sketch_selected_id
            && let Some(sketch) = self
                .session
                .document()
                .sketches
                .iter()
                .find(|sketch| sketch.id == sketch_id)
        {
            self.viewport_camera.active_workplane = sketch.reference_frame_id;
        }
        self.viewport_scratch.sketch_radial_menu_enabled = self.show_sketch_workbench;
        self.viewport_scratch.sketch_active_tool = Some(match self.sketch_viewport_tool {
            SketchViewportTool::Select => viewport::SketchRadialAction::Select,
            SketchViewportTool::Point => viewport::SketchRadialAction::Point,
            SketchViewportTool::Line => viewport::SketchRadialAction::Line,
            SketchViewportTool::Circle => viewport::SketchRadialAction::Circle,
            SketchViewportTool::Arc => viewport::SketchRadialAction::Arc,
        });
        self.viewport_scratch.sketch_construction_enabled = self.sketch_construction;
        self.viewport_scratch.sketch_grid_snap_enabled = self.viewport_camera.snap_enabled;
        self.viewport_scratch.sketch_constraints_visible = self.show_sketch_constraint_annotations;
        if !self.show_sketch_workbench || self.sketch_viewport_tool != SketchViewportTool::Select {
            self.viewport_scratch.sketch_drag_preview = None;
        }
        self.viewport_scratch.selected_sketch = if self.show_sketch_workbench {
            self.sketch_selected_id
        } else {
            None
        };
        self.viewport_scratch.selected_sketch_entity = if self.show_sketch_workbench {
            self.sketch_selected_entity_id
        } else {
            None
        };
        self.viewport_scratch.sketch_preview = if self.show_sketch_workbench
            && self.sketch_viewport_tool != SketchViewportTool::Select
        {
            Some(viewport::SketchPlacementPreview {
                kind: match self.sketch_viewport_tool {
                    SketchViewportTool::Select => unreachable!(),
                    SketchViewportTool::Point => viewport::SketchPreviewKind::Point,
                    SketchViewportTool::Line => viewport::SketchPreviewKind::Line,
                    SketchViewportTool::Circle => viewport::SketchPreviewKind::Circle,
                    SketchViewportTool::Arc => viewport::SketchPreviewKind::Arc,
                },
                anchor_m: self.sketch_pending_viewport_point_m,
                arc_start_m: self.sketch_pending_arc_start_m,
                construction: self.sketch_construction,
            })
        } else {
            None
        };
        self.ensure_viewport_meshes();
        if let Some(gpu) = &self.viewport_gpu {
            viewport::draw_gpu_with_scratch(
                ui,
                self.session.document(),
                &self.viewport_render_components,
                &self.viewport_mesh_cache,
                &mut self.viewport_camera,
                &mut self.selected_component,
                gpu,
                &mut self.viewport_scratch,
            );
        } else {
            viewport::draw_with_scratch(
                ui,
                self.session.document(),
                &self.viewport_render_components,
                &self.viewport_mesh_cache,
                &mut self.viewport_camera,
                &mut self.selected_component,
                &mut self.viewport_scratch,
            );
        }

        if let Some(action) = self.viewport_scratch.pointer_sketch_radial_action.take() {
            self.viewport_scratch.pointer_workplane_click = None;
            match action {
                viewport::SketchRadialAction::Select => {
                    self.sketch_viewport_tool = SketchViewportTool::Select;
                    self.status =
                        "Select tool active. Drag sketch geometry; Q opens the radial menu."
                            .to_owned();
                }
                viewport::SketchRadialAction::Point => {
                    self.sketch_viewport_tool = SketchViewportTool::Point;
                    self.status = "Point tool active.".to_owned();
                }
                viewport::SketchRadialAction::Line => {
                    self.sketch_viewport_tool = SketchViewportTool::Line;
                    self.status = "Line tool active.".to_owned();
                }
                viewport::SketchRadialAction::Circle => {
                    self.sketch_viewport_tool = SketchViewportTool::Circle;
                    self.status = "Circle tool active.".to_owned();
                }
                viewport::SketchRadialAction::Arc => {
                    self.sketch_viewport_tool = SketchViewportTool::Arc;
                    self.status = "Arc tool active.".to_owned();
                }
                viewport::SketchRadialAction::ToggleConstruction => {
                    self.sketch_construction = !self.sketch_construction;
                    self.status = if self.sketch_construction {
                        "Construction geometry enabled for new entities.".to_owned()
                    } else {
                        "Construction geometry disabled for new entities.".to_owned()
                    };
                }
                viewport::SketchRadialAction::ToggleGridSnap => {
                    self.viewport_camera.snap_enabled = !self.viewport_camera.snap_enabled;
                    self.status = if self.viewport_camera.snap_enabled {
                        format!(
                            "Grid snap enabled for sketch placement and dragging ({:.3} mm).",
                            self.viewport_camera.snap_interval_mm
                        )
                    } else {
                        "Grid snap disabled; sketch dragging is free-form.".to_owned()
                    };
                }
                viewport::SketchRadialAction::ToggleConstraintAnnotations => {
                    self.show_sketch_constraint_annotations =
                        !self.show_sketch_constraint_annotations;
                    self.status = if self.show_sketch_constraint_annotations {
                        "Constraint annotations enabled.".to_owned()
                    } else {
                        "Constraint annotations hidden.".to_owned()
                    };
                }
            }
            self.sketch_pending_viewport_point_m = None;
            self.sketch_pending_arc_start_m = None;
            self.pending_sketch_solve_preview = None;
            self.viewport_scratch.sketch_drag_preview = None;
        }

        if self.show_sketch_workbench
            && let Some(coordinates_m) = self.viewport_scratch.pointer_workplane_click.take()
        {
            if self.sketch_viewport_tool == SketchViewportTool::Select {
                let tolerance_m = self.viewport_scratch.workplane_pick_tolerance_m;
                let selected = self
                    .sketch_selected_id
                    .and_then(|sketch_id| {
                        self.session
                            .document()
                            .sketches
                            .iter()
                            .find(|sketch| sketch.id == sketch_id)
                    })
                    .and_then(|sketch| {
                        hit_test_sketch_entities(sketch, coordinates_m, tolerance_m)
                    });
                self.sketch_selected_entity_id = selected;
                self.status = selected.map_or_else(
                    || "No sketch entity within the selection tolerance.".to_owned(),
                    |_| {
                        "Sketch entity selected. Drag to move; Q opens tool options; Undo restores geometry."
                            .to_owned()
                    },
                );
            } else {
                let geometry_snap = self.viewport_scratch.pointer_geometry_snap_click.take();
                self.handle_sketch_viewport_click(coordinates_m, geometry_snap);
            }
        }

        if self.show_sketch_workbench
            && self.sketch_viewport_tool == SketchViewportTool::Select
            && let Some((start_m, end_m)) = self.viewport_scratch.pointer_workplane_drag_update
        {
            self.viewport_scratch.sketch_drag_preview = None;
            let tolerance_m = self.viewport_scratch.workplane_pick_tolerance_m;
            let (delta_m, grid_snap_enabled) = self.sketch_drag_translation_delta(start_m, end_m);
            let sketch = self
                .session
                .document()
                .sketches
                .iter()
                .find(|sketch| Some(sketch.id) == self.sketch_selected_id)
                .cloned();
            let selected_id = sketch
                .as_ref()
                .and_then(|sketch| hit_test_sketch_entities(sketch, start_m, tolerance_m));
            self.sketch_selected_entity_id = selected_id;
            if let (Some(sketch), Some(entity_id)) = (sketch, selected_id) {
                match preview_sketch_translation_geometry(&sketch, entity_id, delta_m) {
                    Ok(preview) => {
                        let constraint_count = preview.residuals.len();
                        let satisfied_constraint_count = preview
                            .residuals
                            .iter()
                            .filter(|residual| residual.satisfied)
                            .count();
                        self.viewport_scratch.sketch_drag_preview =
                            Some(viewport::SketchDragPreview {
                                candidate_sketch: preview.candidate_sketch,
                                moved_entity_ids: preview.moved_entity_ids,
                                valid: preview.valid,
                                satisfied_constraint_count,
                                constraint_count,
                                grid_snap_enabled,
                            });
                    }
                    Err(error) => {
                        self.viewport_scratch.sketch_drag_preview = None;
                        self.status = format!("Drag preview blocked: {error}");
                    }
                }
            } else {
                self.viewport_scratch.sketch_drag_preview = None;
            }
        }

        if self.show_sketch_workbench
            && self.sketch_viewport_tool == SketchViewportTool::Select
            && let Some((start_m, end_m)) = self.viewport_scratch.pointer_workplane_drag.take()
            && let Some(sketch_id) = self.sketch_selected_id
        {
            self.viewport_scratch.sketch_drag_preview = None;
            let tolerance_m = self.viewport_scratch.workplane_pick_tolerance_m;
            let (delta_m, _) = self.sketch_drag_translation_delta(start_m, end_m);
            let sketch = self
                .session
                .document()
                .sketches
                .iter()
                .find(|sketch| sketch.id == sketch_id)
                .cloned();
            let selected_id = sketch
                .as_ref()
                .and_then(|sketch| hit_test_sketch_entities(sketch, start_m, tolerance_m));
            self.sketch_selected_entity_id = selected_id;
            if let (Some(sketch), Some(entity_id)) = (sketch, selected_id) {
                match preview_sketch_translation(
                    &sketch,
                    entity_id,
                    delta_m,
                    SketchSolveSettings::default(),
                ) {
                    Ok(preview) if preview.valid => {
                        let equation_count = preview.solve_result.equation_count;
                        let dof = preview.solve_result.remaining_degrees_of_freedom;
                        match self.session.execute(
                            DocumentCommand::UpdateSketch {
                                sketch: Box::new(preview.candidate_sketch),
                            },
                            self.session.revision(),
                        ) {
                            Ok(receipt) => {
                                self.pending_sketch_solve_preview = None;
                                self.status = format!(
                                    "Validated and moved {} connected entities ({} equations, {} DOF; revision {}).",
                                    preview.moved_entity_ids.len(),
                                    equation_count,
                                    dof,
                                    receipt.revision
                                );
                            }
                            Err(error) => {
                                self.status = format!("Could not commit sketch drag: {error}");
                            }
                        }
                    }
                    Ok(preview) => {
                        self.status = format!(
                            "Drag rejected: constraints did not converge ({:?}, {}/{} equations satisfied).",
                            preview.solve_result.status,
                            preview.solve_result.satisfied_equation_count,
                            preview.solve_result.equation_count
                        );
                    }
                    Err(error) => {
                        self.status = format!("Sketch drag preview failed: {error}");
                    }
                }
            } else {
                self.status = "Drag started outside sketch geometry.".to_owned();
            }
        }

        self.viewport_frame_index = self.viewport_frame_index.wrapping_add(1);
        let frame_index = self.viewport_frame_index;
        for asset_id in self.viewport_scratch.visible_asset_ids().iter().copied() {
            self.viewport_mesh_last_used.insert(asset_id, frame_index);
        }
        let selected_asset_id = self
            .selected_component
            .and_then(|selected_id| {
                self.viewport_render_components
                    .iter()
                    .find(|component| component.id == selected_id)
            })
            .and_then(|component| component.geometry_asset_id);
        if let Some(asset_id) = selected_asset_id {
            self.viewport_mesh_last_used.insert(asset_id, frame_index);
        }
    }
}

impl eframe::App for MechaLabApp {
    fn ui(&mut self, root: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.collect_task_results();
        #[cfg(feature = "truck-kernel")]
        self.collect_feature_recompute();

        let ctx = root.ctx().clone();
        let document_locked = self.busy || self.pending_reconciliation.is_some();
        let feature_recompute_pending = {
            #[cfg(feature = "truck-kernel")]
            {
                self.feature_recompute_ticket.is_some()
            }
            #[cfg(not(feature = "truck-kernel"))]
            {
                false
            }
        };
        if self.busy || feature_recompute_pending {
            ctx.request_repaint_after(Duration::from_millis(50));
        }

        egui::Panel::top("main_toolbar").show(root, |ui| {
            ui.horizontal(|ui| {
                ui.heading("MechaLab");
                ui.separator();

                ui.label("New project name");
                ui.add_enabled(
                    !document_locked,
                    egui::TextEdit::singleline(&mut self.project_name_input).desired_width(150.0),
                );

                if ui
                    .add_enabled(!document_locked, egui::Button::new("New"))
                    .clicked()
                {
                    self.request_document_action(PendingDocumentAction::NewProject);
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Open"))
                    .clicked()
                {
                    self.request_document_action(PendingDocumentAction::OpenProject);
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Save"))
                    .clicked()
                {
                    self.save_current_project();
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Save As"))
                    .clicked()
                {
                    self.choose_save_as_file();
                }
                if ui
                    .add_enabled(
                        !document_locked && self.session.can_undo(),
                        egui::Button::new("Undo"),
                    )
                    .clicked()
                {
                    self.undo_document_command();
                }
                if ui
                    .add_enabled(
                        !document_locked && self.session.can_redo(),
                        egui::Button::new("Redo"),
                    )
                    .clicked()
                {
                    self.redo_document_command();
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Add component"))
                    .clicked()
                {
                    self.add_placeholder();
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Import model"))
                    .clicked()
                {
                    self.choose_import_file();
                }
                if !self.import_transactions.is_empty()
                    && ui
                        .button(format!(
                            "Import recovery ({})",
                            self.import_transactions.len()
                        ))
                        .clicked()
                {
                    self.show_import_recovery = true;
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Kinematics"))
                    .clicked()
                {
                    self.show_kinematics_workbench = true;
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Sketch"))
                    .clicked()
                {
                    self.show_sketch_workbench = true;
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Extrude"))
                    .clicked()
                {
                    self.show_extrude_workbench = true;
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Assembly"))
                    .clicked()
                {
                    self.show_assembly_workbench = true;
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
                    } else if let Some(feature) = self
                        .session
                        .document()
                        .extrude_features
                        .iter()
                        .find(|feature| {
                            viewport::feature_render_instance_id(feature.id) == selected_id
                        })
                    {
                        ui.label("Parametric feature result");
                        ui.strong(feature.name.as_str());
                        ui.label(format!("State: {:?}", feature.state));
                        ui.label(format!("Feature ID: {}", feature.id));
                        if feature.state != ExtrudeFeatureState::UpToDate {
                            ui.colored_label(
                                Color32::from_rgb(220, 145, 55),
                                "Showing last valid geometry; recompute required.",
                            );
                        }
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
        self.draw_reconciliation_review(&ctx);
        self.draw_import_recovery(&ctx);
        self.draw_sketch_workbench(&ctx);
        self.draw_extrude_workbench(&ctx);
        self.draw_assembly_workbench(&ctx);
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
