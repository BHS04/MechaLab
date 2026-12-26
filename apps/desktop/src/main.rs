mod coworker_completion;
mod coworker_feedback;
mod coworker_parameters;
mod coworker_typed_command;
mod sketch_constraint_review;
mod coworker_workflow;
mod coworker_review;
mod coworker_fit;
mod coworker_fit_report;
mod coworker_correction_review;
mod clearance_workbench;
mod measurement_workbench;
mod component_inspector;
mod placement_editor;
mod duplicate_editor;
mod removal_editor;
mod grouping_editor;
mod organization_editor;
mod urdf_workbench;
mod motion_rehearsal_workbench;
use eframe::egui::{self, Align2, Color32, FontId, Stroke, Vec2};
#[cfg(feature = "physics-3d")]
mod assembly_physics_workbench;
mod desktop_smoke;
mod engineering_validation_workbench;
#[cfg(feature = "truck-kernel")]
pub mod feature_worker;
#[cfg(feature = "truck-kernel")]
mod native_topology_workbench;
pub mod geometry_snap;
#[cfg(feature = "physics-3d")]
mod recording_binding;
#[cfg(feature = "physics-3d")]
mod imu_recording;
#[cfg(feature = "physics-3d")]
mod imu_noise;
#[cfg(feature = "physics-3d")]
mod encoder_recording;
#[cfg(feature = "physics-3d")]
mod encoder_measurement;
#[cfg(feature = "physics-3d")]
mod episode_sensors;
#[cfg(feature = "physics-3d")]
mod training_batch;
#[cfg(feature = "physics-3d")]
mod batch_designer;
#[cfg(feature = "physics-3d")]
mod training_baseline;
#[cfg(feature = "physics-3d")]
mod training_workbench;
#[cfg(feature = "physics-3d")]
mod articulated_training_panel;
#[cfg(feature = "physics-3d")]
mod prediction_review;
#[cfg(feature = "physics-3d")]
mod motion_tracking;
#[cfg(feature = "physics-3d")]
mod training_dataset;
#[cfg(feature = "physics-3d")]
mod measured_dataset;
#[cfg(feature = "physics-3d")]
mod native_3d_workbench;
mod package_settings;
#[cfg(feature = "rover-bench")]
mod rover_bench_workbench;
mod saved_motion_workbench;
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
    hit_test_sketch_entities, preview_mating_frame_correction, preview_session_sketch_solve,
    preview_sketch_translation, preview_sketch_translation_geometry, snap_workplane_coordinates,
    validate_project_mating_frames,
};
#[cfg(feature = "truck-kernel")]
use mecha_domain::ExtrudeOperation;
use mecha_domain::{
    AssemblyBody, Component, ExtrudeFeatureState, GeneratedGeometryAsset, GeometryAsset,
    ImportEntityKind, ImportIdentityStability, JointType, LengthUnit, ProjectDocument,
    ReferenceFrame, Sketch, SketchConstraint, SketchConstraintKind, SketchEntity, SketchGeometry,
    SketchPointAnchor, SketchPointReference, Transform, UpAxis,
};
use mecha_import::{
    ImportOptions, ImportResult, ImportedAssembly, ImportedDefinition, ImportedOccurrence,
};
use mecha_kinematics::four_bar_motion::{FourBarDrive, MAX_TIMELINE_DURATION_S};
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

#[derive(Clone)]
enum ViewportAssetMetadata {
    Imported(GeometryAsset),
    Generated(GeneratedGeometryAsset),
}

impl ViewportAssetMetadata {
    fn id(&self) -> Uuid {
        match self {
            Self::Imported(asset) => asset.id,
            Self::Generated(asset) => asset.id,
        }
    }
    fn mesh_sha256(&self) -> &str {
        match self {
            Self::Imported(asset) => &asset.mesh_sha256,
            Self::Generated(asset) => &asset.mesh_sha256,
        }
    }
    fn index_count(&self) -> u64 {
        match self {
            Self::Imported(asset) => asset.index_count,
            Self::Generated(asset) => asset.index_count,
        }
    }
    fn is_generated(&self) -> bool {
        matches!(self, Self::Generated(_))
    }
    fn decode(
        &self,
        bytes: &[u8],
        triangle_budget: usize,
    ) -> Result<viewport::ViewportMesh, String> {
        match self {
            Self::Imported(asset) => {
                viewport::ViewportMesh::decode_with_budget(asset, bytes, triangle_budget)
            }
            Self::Generated(asset) => {
                viewport::ViewportMesh::decode_generated_with_budget(asset, bytes, triangle_budget)
            }
        }
    }
}

fn viewport_asset_at(document: &ProjectDocument, index: usize) -> Option<ViewportAssetMetadata> {
    if let Some(asset) = document.geometry_assets.get(index) {
        return Some(ViewportAssetMetadata::Imported(asset.clone()));
    }
    document
        .generated_geometry_assets
        .get(index.checked_sub(document.geometry_assets.len())?)
        .cloned()
        .map(ViewportAssetMetadata::Generated)
}

fn decode_viewport_mesh_asset(
    asset: ViewportAssetMetadata,
    object: Arc<AssetObject>,
    triangle_budget: usize,
) -> Result<viewport::ViewportMesh, String> {
    if object.sha256 != asset.mesh_sha256() {
        return Err("viewport mesh object digest does not match its manifest asset".to_owned());
    }
    asset.decode(&object.bytes, triangle_budget)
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
        result: Box<Result<viewport::ViewportMesh, String>>,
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
    completion: coworker_completion::CompletionPanel,
    workflow_completion: coworker_workflow::WorkflowPanel,
    fit_review: coworker_fit::FitReviewPanel,
    fit_run: Option<coworker_fit_report::FitRun>,
    fit_focus: Option<coworker_fit_report::FocusTarget>,
    applied_correction_review: Option<coworker_correction_review::AppliedReview>,
    session: DocumentSession,
    project_name_input: String,
    current_file: Option<PathBuf>,
    current_file_sha256: Option<String>,
    selected_component: Option<Uuid>,
    component_inspector: component_inspector::ComponentInspector,
    placement_editor: placement_editor::PlacementEditor,
    duplicate_editor: duplicate_editor::DuplicateEditor,
    removal_editor: removal_editor::RemovalEditor,
    grouping_editor: grouping_editor::GroupingEditor,
    organization_editor: organization_editor::OrganizationEditor,
    urdf_workbench: urdf_workbench::UrdfWorkbench,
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
    four_bar_motion: FourBarTimeline,
    saved_motion: saved_motion_workbench::SavedMotionWorkbench,
    engineering_validation: engineering_validation_workbench::EngineeringValidationWorkbench,
    clearance: clearance_workbench::ClearanceWorkbench,
    measurement: measurement_workbench::MeasurementWorkbench,
    motion_rehearsal: motion_rehearsal_workbench::MotionRehearsalWorkbench,
    #[cfg(feature = "rover-bench")]
    rover_bench: rover_bench_workbench::RoverBenchWorkbench,
    #[cfg(feature = "physics-3d")]
    native_3d: native_3d_workbench::PhysicsWorkbench,
    #[cfg(feature = "physics-3d")]
    assembly_physics: assembly_physics_workbench::AssemblyPhysicsWorkbench,
    #[cfg(feature = "physics-3d")]
    movement_training: training_workbench::TrainingWorkbench,
    staged_asset_objects: Vec<Arc<AssetObject>>,
    #[cfg(feature = "truck-kernel")]
    native_topology: native_topology_workbench::NativeTopologyWorkbench,
    #[cfg(feature = "truck-kernel")]
    feature_recompute_service: Option<feature_worker::FeatureRecomputeService>,
    #[cfg(feature = "truck-kernel")]
    pending_feature_recompute: Option<feature_worker::FeatureBatch>,
    #[cfg(feature = "truck-kernel")]
    auto_recompute: feature_worker::AutoRecompute,
    #[cfg(feature = "truck-kernel")]
    auto_recompute_enabled: bool,
    #[cfg(feature = "truck-kernel")]
    select_recomputed_part: bool,
    viewport_mesh_cache: HashMap<Uuid, viewport::ViewportMesh>,
    viewport_mesh_requested: HashMap<Uuid, String>,
    viewport_mesh_reserved_triangles: HashMap<Uuid, usize>,
    viewport_mesh_last_used: HashMap<Uuid, u64>,
    viewport_frame_index: u64,
    viewport_mesh_inflight: HashSet<Uuid>,
    viewport_referenced_asset_ids: HashSet<Uuid>,
    viewport_required_asset_indices: Vec<usize>,
    viewport_scratch: viewport::ViewportScratch,
    viewport_camera: viewport::ViewportCamera,
    viewport_gpu: Option<viewport_gpu::GpuViewportRenderer>,
    package_settings: package_settings::PackageSettings,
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
    pocket_target: Option<Uuid>,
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
    show_sketch_constraint_states: bool,
    sketch_constraint_review: sketch_constraint_review::ConstraintReview,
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

struct FourBarTimeline {
    start_speed_deg_s: f64,
    acceleration_deg_s2: f64,
    duration_s: f64,
    time_s: f64,
    playing_since: Option<std::time::Instant>,
}

impl Default for FourBarTimeline {
    fn default() -> Self {
        Self {
            start_speed_deg_s: 90.0,
            acceleration_deg_s2: 0.0,
            duration_s: 4.0,
            time_s: 0.0,
            playing_since: None,
        }
    }
}

impl FourBarTimeline {
    fn has_valid_duration(&self) -> bool {
        (0.1..=MAX_TIMELINE_DURATION_S).contains(&self.duration_s)
    }

    fn tick(&mut self, now: std::time::Instant) {
        if !self.has_valid_duration() {
            self.playing_since = None;
            return;
        }
        if let Some(previous) = self.playing_since {
            // A suspended window shouldn't silently skip through the motion.
            let delta = now
                .saturating_duration_since(previous)
                .as_secs_f64()
                .min(0.1);
            self.time_s = (self.time_s + delta).min(self.duration_s);
            self.playing_since = (self.time_s < self.duration_s).then_some(now);
        }
    }
}

impl Default for MechaLabApp {
    fn default() -> Self {
        let project = ProjectDocument::new("Untitled Project");
        let session = DocumentSession::new_clean(project.clone())
            .expect("a new empty project must satisfy the project schema");
        let (task_tx, task_rx) = mpsc::channel();

        Self {
            completion:coworker_completion::CompletionPanel::default(),
            workflow_completion:coworker_workflow::WorkflowPanel::default(),
            fit_review:coworker_fit::FitReviewPanel::default(),
            fit_run:None,
            fit_focus:None,
            applied_correction_review:None,
            project_name_input: project.name.clone(),
            session,
            current_file: None,
            current_file_sha256: None,
            selected_component: None,
            component_inspector: component_inspector::ComponentInspector::default(),
            placement_editor: placement_editor::PlacementEditor::default(),
            duplicate_editor: duplicate_editor::DuplicateEditor::default(),
            removal_editor: removal_editor::RemovalEditor::default(),
            grouping_editor: grouping_editor::GroupingEditor::default(),
            organization_editor: organization_editor::OrganizationEditor::default(),
            urdf_workbench: urdf_workbench::UrdfWorkbench::default(),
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
            four_bar_motion: FourBarTimeline::default(),
            saved_motion: saved_motion_workbench::SavedMotionWorkbench::default(),
            engineering_validation:
                engineering_validation_workbench::EngineeringValidationWorkbench::default(),
            clearance: clearance_workbench::ClearanceWorkbench::default(),
            measurement: measurement_workbench::MeasurementWorkbench::default(),
            motion_rehearsal: motion_rehearsal_workbench::MotionRehearsalWorkbench::default(),
            #[cfg(feature = "rover-bench")]
            rover_bench: rover_bench_workbench::RoverBenchWorkbench::default(),
            #[cfg(feature = "physics-3d")]
            native_3d: native_3d_workbench::PhysicsWorkbench::default(),
            #[cfg(feature = "physics-3d")]
            assembly_physics: assembly_physics_workbench::AssemblyPhysicsWorkbench::default(),
            #[cfg(feature = "physics-3d")]
            movement_training: training_workbench::TrainingWorkbench::default(),
            staged_asset_objects: Vec::new(),
            #[cfg(feature = "truck-kernel")]
            native_topology: native_topology_workbench::NativeTopologyWorkbench::default(),
            #[cfg(feature = "truck-kernel")]
            feature_recompute_service: None,
            #[cfg(feature = "truck-kernel")]
            pending_feature_recompute: None,
            #[cfg(feature = "truck-kernel")]
            auto_recompute: feature_worker::AutoRecompute::default(),
            #[cfg(feature = "truck-kernel")]
            auto_recompute_enabled: true,
            #[cfg(feature = "truck-kernel")]
            select_recomputed_part: false,
            viewport_mesh_cache: HashMap::new(),
            viewport_mesh_requested: HashMap::new(),
            viewport_mesh_reserved_triangles: HashMap::new(),
            viewport_mesh_last_used: HashMap::new(),
            viewport_frame_index: 0,
            viewport_mesh_inflight: HashSet::new(),
            viewport_referenced_asset_ids: HashSet::new(),
            viewport_required_asset_indices: Vec::new(),
            viewport_scratch: viewport::ViewportScratch::default(),
            viewport_camera: viewport::ViewportCamera::default(),
            viewport_gpu: None,
            package_settings: package_settings::PackageSettings::default(),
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
            pocket_target: None,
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
            show_sketch_constraint_states: true,
            sketch_constraint_review: sketch_constraint_review::ConstraintReview::default(),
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
    fn completion_context(&self)->coworker_completion::Context{
        coworker_completion::Context{
            locked:self.busy||self.pending_reconciliation.is_some(),
            saved:self.current_file.is_some(),
            components:!self.session.document().components.is_empty(),
            sketches:!self.session.document().sketches.is_empty(),
            physics:cfg!(feature="physics-3d"),
        }
    }

    fn open_coworker_command(&mut self,command:coworker_completion::Command)->bool{
        use coworker_completion::Command as C;
        if !command.eligible(self.completion_context()){return false;}
        match command{
            C::Measure=>self.measurement.open=true,
            C::Clearance=>self.clearance.open=true,
            C::Validation=>self.engineering_validation.open=true,
            C::Assembly=>self.show_assembly_workbench=true,
            C::Sketch=>self.show_sketch_workbench=true,
            C::Extrude=>self.show_extrude_workbench=true,
            C::Urdf=>self.urdf_workbench.open=true,
            C::MotionRehearsal=>self.motion_rehearsal.open=true,
            C::Kinematics=>self.show_kinematics_workbench=true,
            C::SavedMotion=>self.saved_motion.open=true,
            C::AssemblyPhysics=>{
                #[cfg(feature="physics-3d")] self.assembly_physics.open();
                #[cfg(not(feature="physics-3d"))] return false;
            }
            C::MovementTraining=>{
                #[cfg(feature="physics-3d")] {self.movement_training.open=true;}
                #[cfg(not(feature="physics-3d"))] return false;
            }
        }
        true
    }

    fn workflow_context(&self) -> coworker_workflow::WorkflowContext {
        coworker_workflow::WorkflowContext {
            commands: self.completion_context(),
            saved_clean: self.current_file.is_some()
                && self.current_file_sha256.is_some()
                && !self.session.is_dirty(),
            component_count: self.session.document().components.len(),
        }
    }

    fn open_workflow_step(&mut self, command: coworker_completion::Command) -> bool {
        if self.workflow_context().blocked(command).is_some() {
            return false;
        }
        self.open_coworker_command(command)
    }

    fn fit_focus_allowed(&self,target:coworker_fit_report::FocusTarget)->bool {
        if self.completion_context().locked{return false;}
        self.fit_run.as_ref().is_some_and(|run|run.focus_allowed(target,&self.session,
            self.current_file.as_deref().zip(self.current_file_sha256.as_deref()),
            &self.measurement,&self.clearance,&self.engineering_validation))
    }

    fn focus_fit_warning(&mut self,target:coworker_fit_report::FocusTarget)->bool {
        if !self.fit_focus_allowed(target){return false;}
        self.selected_component=Some(target.selected);
        self.fit_focus=Some(target);
        true
    }

    fn suggest_fit_correction(&mut self, target: coworker_fit_report::FocusTarget) -> Result<(),String> {
        self.placement_editor.invalidate_correction();
        if !self.focus_fit_warning(target) {return Err("Warning is no longer current.".into());}
        let gap = self.fit_run.as_ref().unwrap().request.gap_mm;
        let other = target.pair.into_iter().find(|id| *id != target.selected).ok_or("Missing warning partner.")?;
        let correction = mecha_application::clearance_correction::suggest_translation(
            &self.session,target.selected,other,
            mecha_application::clearance::ClearanceTolerance::new(gap/1000.).map_err(|e|e.to_string())?,
            |id| self.viewport_mesh_cache.get(&id).map(viewport::ViewportMesh::measurement_bounds)
        )?;
        self.placement_editor.open_correction(&self.session,target,correction);
        Ok(())
    }

    fn invalidate_stale_fit_correction(&mut self) {
        if self.placement_editor.correction_target().is_some_and(|target| !self.fit_focus_allowed(target)) {
            self.placement_editor.invalidate_correction();
            self.status="Clearance suggestion expired; rerun the fit audit.".into();
        }
    }

    fn record_placement_outcome(&mut self,outcome:placement_editor::PlacementOutcome) {
        self.status=outcome.status;
        if let Some(applied)=outcome.correction {
            self.applied_correction_review=Some(coworker_correction_review::AppliedReview::run(applied,&self.session,&self.viewport_mesh_cache));
            self.status="Placement updated; actual destination review available. Not saved automatically.".into();
        }
    }

    fn current_fit_request(&self) -> Option<clearance_workbench::Request> {
        if self.completion_context().locked { return None; }
        self.clearance.fit_request(&self.session,self.current_file.as_deref().zip(self.current_file_sha256.as_deref()))
    }

    fn run_fit_review(&mut self, request: &clearance_workbench::Request, ctx: &egui::Context) -> bool {
        if self.current_fit_request().as_ref()!=Some(request) { return false; }
        let saved=self.current_file.as_deref().zip(self.current_file_sha256.as_deref());
        if !self.clearance.start_confirmed(request,&self.session,saved,ctx) { return false; }
        self.measurement.prefill(&self.session,request.selected.map(Some));
        self.measurement.measure(&self.session,&self.viewport_mesh_cache);
        self.engineering_validation.run(&self.session);
        self.engineering_validation.open=true;
        self.fit_focus=None;
        self.fit_run=Some(coworker_fit_report::FitRun{
            request:request.clone(),
            measure_token:self.measurement.fit_token().expect("measurement run token"),
            clearance_token:self.clearance.fit_token().expect("clearance run token"),
            validation_token:self.engineering_validation.fit_token().expect("validation run token"),
        });
        true
    }

    fn apply_coworker_pair(&mut self, draft:coworker_parameters::PairDraft)->bool{
        let saved_clean=self.current_file.is_some()&&self.current_file_sha256.is_some()&&!self.session.is_dirty();
        if !draft.valid(&self.session,self.completion_context(),saved_clean){return false;}
        match draft.command{
            coworker_completion::Command::Measure=>{
                self.measurement.prefill(&self.session,draft.parts);
                true
            }
            coworker_completion::Command::Clearance=>if draft.gap_mm.is_some(){self.clearance.prefill_with_gap(&self.session,draft.parts,draft.gap_mm)}else{self.clearance.prefill(&self.session,draft.parts)},
            _=>false,
        }
    }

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
                #[cfg(feature = "truck-kernel")]
                self.cancel_feature_recompute();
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
                #[cfg(feature = "truck-kernel")]
                self.cancel_feature_recompute();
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
                        Ok(mesh) => {
                            let document = self.session.document();
                            let referenced_by_component = document
                                .components
                                .iter()
                                .any(|component| component.geometry_asset_id == Some(asset_id));
                            let current_metadata = document
                                .geometry_assets
                                .iter()
                                .find(|current| current.id == asset_id)
                                .map(|asset| (asset.mesh_sha256.as_str(), asset.mesh_byte_length))
                                .or_else(|| {
                                    document
                                        .generated_geometry_assets
                                        .iter()
                                        .find(|current| current.id == asset_id)
                                        .map(|asset| {
                                            (asset.mesh_sha256.as_str(), asset.mesh_byte_length)
                                        })
                                });
                            let still_current = request_is_current
                                && referenced_by_component
                                && current_metadata.is_some_and(|(digest, _)| {
                                    digest == requested_mesh_sha256.as_str()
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
            self.four_bar_motion.playing_since = None;
            return;
        }

        let now = std::time::Instant::now();
        self.four_bar_motion.tick(now);
        egui::Window::new("Kinematics Workbench")
            .open(&mut self.show_kinematics_workbench)
            .default_width(480.0)
            .show(ctx, |ui| {
                ui.label("Planar four-bar driven motion");
                ui.small("Set the link lengths and starting crank angle, then play or scrub the drive.");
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
                    ui.label("Starting crank angle");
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

                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    ui.label("Initial drive speed");
                    ui.add(
                        egui::DragValue::new(&mut self.four_bar_motion.start_speed_deg_s)
                            .range(-720.0..=720.0)
                            .suffix(" deg/s"),
                    );
                    ui.label("Drive acceleration");
                    ui.add(
                        egui::DragValue::new(&mut self.four_bar_motion.acceleration_deg_s2)
                            .range(-720.0..=720.0)
                            .suffix(" deg/s²"),
                    );
                    ui.label("Duration");
                    ui.add(
                        egui::DragValue::new(&mut self.four_bar_motion.duration_s)
                            .range(0.1..=MAX_TIMELINE_DURATION_S)
                            .suffix(" s"),
                    );
                });
                if !self.four_bar_motion.has_valid_duration() {
                    self.four_bar_motion.playing_since = None;
                    ui.colored_label(Color32::LIGHT_RED, "Enter a finite duration between 0.1 and 60 seconds.");
                    return;
                }
                self.four_bar_motion.time_s = self.four_bar_motion.time_s
                    .clamp(0.0, self.four_bar_motion.duration_s);
                ui.horizontal(|ui| {
                    let playing = self.four_bar_motion.playing_since.is_some();
                    if ui.button(if playing { "Pause" } else { "Play" }).clicked() {
                        if !playing && self.four_bar_motion.time_s >= self.four_bar_motion.duration_s {
                            self.four_bar_motion.time_s = 0.0;
                        }
                        self.four_bar_motion.playing_since = (!playing).then_some(now);
                    }
                    if ui.button("Reset").clicked() {
                        self.four_bar_motion.time_s = 0.0;
                        self.four_bar_motion.playing_since = None;
                    }
                    if ui
                        .add(
                            egui::Slider::new(
                                &mut self.four_bar_motion.time_s,
                                0.0..=self.four_bar_motion.duration_s,
                            )
                            .suffix(" s")
                            .fixed_decimals(2)
                            .text("Timeline"),
                        )
                        .changed()
                    {
                        self.four_bar_motion.playing_since = None;
                    }
                });
                let drive = FourBarDrive {
                    start_angle_rad: self.four_bar_input_angle_deg.to_radians(),
                    start_velocity_rad_s: self.four_bar_motion.start_speed_deg_s.to_radians(),
                    acceleration_rad_s2: self.four_bar_motion.acceleration_deg_s2.to_radians(),
                    duration_s: self.four_bar_motion.duration_s,
                };
                let time_s = self.four_bar_motion.time_s;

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
                    Ok(solver) => match drive
                        .input_at(time_s)
                        .and_then(|(angle, _)| solver.solve(angle, self.four_bar_branch).map_err(Into::into))
                    {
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
                            match drive.sample(&solver, self.four_bar_branch, time_s) {
                                Ok(sample) => {
                                    ui.label(format!(
                                        "Rocker angular speed: {:.3} deg/s · acceleration: {:.3} deg/s²",
                                        sample.angular_velocity_rad_s[2].to_degrees(),
                                        sample.angular_acceleration_rad_s2[2].to_degrees(),
                                    ));
                                    ui.label(format!(
                                        "Rocker pin speed: {:.3} m/s",
                                        sample.rocker_pin_velocity_m_s[0].hypot(sample.rocker_pin_velocity_m_s[1]),
                                    ));
                                }
                                Err(err) => {
                                    self.four_bar_motion.playing_since = None;
                                    ui.colored_label(Color32::YELLOW, err.to_string());
                                }
                            }
                            draw_four_bar_preview(ui, dimensions, &solution);
                        }
                        Err(error) => {
                            ui.separator();
                            ui.colored_label(Color32::LIGHT_RED, error.to_string());
                            self.four_bar_motion.playing_since = None;
                            ui.weak("Playback pauses when a sampled pose cannot close; no nearby pose is substituted.");
                        }
                    },
                    Err(error) => {
                        self.four_bar_motion.playing_since = None;
                        ui.separator();
                        ui.colored_label(Color32::LIGHT_RED, error.to_string());
                    }
                }

                ui.separator();
                ui.weak(
                    "This is a standalone planar analysis tool. It does not yet read or modify saved CAD components or assemblies.",
                );
            });
        if self.show_kinematics_workbench && self.four_bar_motion.playing_since.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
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

    #[cfg(feature = "truck-kernel")]
    fn create_fixed_face_sketch(&mut self, revision: u64, frame: ReferenceFrame, sketch: Sketch) {
        if self.busy || self.pending_reconciliation.is_some() {
            self.status = "Document is busy; inspect again before creating a datum.".into();
            return;
        }
        let id = sketch.id;
        let frame_id = frame.id;
        match self.session.execute_batch(vec![
            DocumentCommand::AddReferenceFrame { frame },
            DocumentCommand::AddSketch { sketch: Box::new(sketch), index: None },
        ], revision) {
            Ok(_) => {
                self.sketch_reference_frame_id = Some(frame_id);
                self.sketch_selected_id = Some(id);
                self.sketch_selected_entity_id = None;
                self.pending_sketch_solve_preview = None;
                self.sketch_pending_viewport_point_m = None;
                self.sketch_pending_arc_start_m = None;
                self.sketch_viewport_tool = SketchViewportTool::Select;
                self.show_sketch_workbench = true;
                self.show_extrude_workbench = false;
                self.status = "Fixed face datum and sketch created; face changes do not update the datum.".into();
            }
            Err(error) => self.status = format!("Could not create face sketch: {error}"),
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

                    self.sketch_constraint_review.refresh(&self.session,sketch.id);
                    ui.checkbox(&mut self.show_sketch_constraint_states,"Show constraint mobility markers");
                    if let Some(constraint)=self.sketch_constraint_review.draw(ui,&self.session,sketch.id,self.sketch_selected_entity_id,self.busy||self.pending_reconciliation.is_some()){
                        add_constraint=Some((sketch.id,constraint));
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
                                        if self.show_sketch_constraint_states && let Some(mark)=self.sketch_constraint_review.entity_mark(&self.session,sketch.id,entity.id){
                                            ui.colored_label(mark.color,&mark.label);
                                        }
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
                        if let Some(constraint)=self.sketch_constraint_review.draw_pair(ui,&self.session,sketch.id,[first_ref,second_ref],self.busy||self.pending_reconciliation.is_some()){
                            add_constraint=Some((sketch.id,constraint));
                        }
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
                        ui.weak("Hover a badge for residuals and related constraint numbers. Red conflict means incompatible targets of the same measurement; rank-neutral does not mean safe to delete.");
                        for (index, constraint) in sketch.constraints.iter().enumerate() {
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
                            ui.horizontal_wrapped(|ui| {
                                ui.label(format!("#{} {description}", index + 1));
                                self.sketch_constraint_review.draw_existing_constraint(ui,&self.session,sketch.id,constraint.id);
                                let constraint_id = constraint.id.to_string();
                                ui.small(&constraint_id[..8]).on_hover_text(&constraint_id);
                                if ui.add_enabled(!self.busy && self.pending_reconciliation.is_none(), egui::Button::new("Remove").small()).clicked() {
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
    fn request_feature_recompute(&mut self, feature_id: Uuid, select_result: bool) {
        if self.busy || self.pending_reconciliation.is_some() || self.show_unsaved_dialog {
            return;
        }
        let service = match self.feature_recompute_service.as_mut() {
            Some(service) => service,
            None => match feature_worker::FeatureRecomputeService::start() {
                Ok(service) => self.feature_recompute_service.insert(service),
                Err(error) => {
                    self.status = format!("Could not start CAD worker: {error}");
                    return;
                }
            },
        };
        if !service.ready_for_batch() {
            self.status =
                "Waiting on the previous geometry operation. Try again shortly.".to_owned();
            return;
        }
        let batch = if select_result {
            feature_worker::FeatureBatch::start(&self.session, feature_id, service)
        } else {
            feature_worker::FeatureBatch::start_automatic(
                &self.session,
                feature_id,
                service,
                &self.staged_asset_objects,
            )
        };
        match batch {
            Ok(batch) => {
                self.select_recomputed_part = select_result;
                self.pending_feature_recompute = Some(batch);
                self.status = "Evaluating connected features on the geometry worker…".to_owned();
            }
            Err(error) => self.status = format!("Could not start recomputation: {error}"),
        }
    }

    #[cfg(feature = "truck-kernel")]
    fn poll_feature_recompute(&mut self) {
        if self.busy || self.pending_reconciliation.is_some() || self.show_unsaved_dialog {
            return;
        }
        let Some(mut batch) = self.pending_feature_recompute.take() else {
            return;
        };
        let Some(service) = self.feature_recompute_service.as_mut() else {
            self.status = "Geometry worker unavailable".to_owned();
            return;
        };
        match batch.poll(&self.session, service) {
            Ok(false) => {
                self.pending_feature_recompute = Some(batch);
                return;
            }
            Err(error) => {
                service.cancel();
                self.status = format!("Recompute stopped: {error}");
                return;
            }
            Ok(true) => {}
        }
        match batch.publish(&mut self.session) {
            Ok((asset_id, objects)) => {
                for object in objects {
                    if !self
                        .staged_asset_objects
                        .iter()
                        .any(|existing| existing.sha256 == object.sha256)
                    {
                        self.staged_asset_objects.push(Arc::new(object));
                    }
                }
                self.auto_recompute.record_publication(&self.session);
                if self.select_recomputed_part {
                    self.selected_component = self
                        .session
                        .document()
                        .components
                        .iter()
                        .find(|item| item.geometry_asset_id == Some(asset_id))
                        .map(|item| item.id);
                }
                self.status = format!(
                    "Recomputed connected features (revision {}).",
                    self.session.revision()
                );
            }
            Err(error) => self.status = format!("Could not publish feature results: {error}"),
        }
    }

    #[cfg(feature = "truck-kernel")]
    fn cancel_feature_recompute(&mut self) {
        if let Some(service) = self.feature_recompute_service.as_mut() {
            service.cancel();
        }
        self.pending_feature_recompute = None;
        self.auto_recompute.clear_at(&self.session);
    }

    #[cfg(feature = "truck-kernel")]
    fn schedule_feature_recompute(&mut self, ctx: &egui::Context) {
        let now = std::time::Instant::now();
        if self.auto_recompute_enabled {
            self.auto_recompute.observe(&self.session, now);
        } else {
            self.auto_recompute.clear_at(&self.session);
        }
        if self.busy || self.pending_reconciliation.is_some() || self.show_unsaved_dialog {
            return;
        }
        if self.pending_feature_recompute.is_some()
            || self
                .feature_recompute_service
                .as_mut()
                .is_some_and(|service| !service.ready_for_batch())
        {
            ctx.request_repaint_after(Duration::from_millis(40));
            return;
        }
        match self.auto_recompute.next(&self.session, now) {
            Ok(Some(feature_id)) => self.request_feature_recompute(feature_id, false),
            Ok(None) => {}
            Err(error) => self.status = format!("Could not schedule recomputation: {error}"),
        }
        if self.pending_feature_recompute.is_some() {
            ctx.request_repaint_after(Duration::from_millis(40));
        } else if let Some(delay) = self.auto_recompute.repaint_after(now) {
            ctx.request_repaint_after(delay);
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

        #[cfg(feature = "truck-kernel")]
        let mut recompute_feature_id = None;
        #[cfg(feature = "truck-kernel")]
        let mut inspect_feature_id = None;
        let mut depth_edit = None;
        let mut edit_source_sketch = None;
        let mut open = self.show_extrude_workbench;
        egui::Window::new("Extrude Feature")
            .open(&mut open)
            .default_width(360.0)
            .show(ctx, |ui| {
                ui.label("Create an editable parametric feature from a closed sketch profile.");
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

                let features = &self.session.document().extrude_features;
                if cfg!(feature = "truck-boolean") {
                    let target = features
                        .iter()
                        .find(|item| Some(item.id) == self.pocket_target);
                    let label = match (self.pocket_target, target) {
                        (None, _) => "New Solid".to_owned(),
                        (_, Some(item)) => format!("Pocket in {}", item.name),
                        _ => "Select a new target".to_owned(),
                    };
                    egui::ComboBox::from_label("Operation")
                        .selected_text(label)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.pocket_target, None, "New Solid");
                            for item in features {
                                let label = format!("Pocket in {} ({})", item.name, item.id);
                                ui.selectable_value(&mut self.pocket_target, Some(item.id), label);
                            }
                        });
                    if self.pocket_target.is_some() {
                        ui.weak("Cut along the sketch normal. Use a plane that crosses the solid.");
                    }
                } else {
                    ui.weak("Enable truck-boolean for Pocket operations.");
                }
                let target_exists = self
                    .pocket_target
                    .is_none_or(|id| features.iter().any(|item| item.id == id));
                let can_create = target_exists
                    && self.extrude_source_sketch_id.is_some()
                    && self.extrude_distance_mm.is_finite()
                    && self.extrude_distance_mm > 0.0
                    && !self.extrude_feature_name.trim().is_empty()
                    && !self.busy
                    && self.pending_reconciliation.is_none();

                if ui
                    .add_enabled(can_create, egui::Button::new("Create feature"))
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
                        let name = self.extrude_feature_name.trim();
                        let depth = self.extrude_distance_mm * 0.001;
                        let tolerance = SketchProfileTolerance::default();
                        let created = match self.pocket_target {
                            Some(target) => mecha_application::create_pocket_feature(
                                &sketch, name, depth, target, tolerance,
                            ),
                            None => create_extrude_feature(&sketch, name, depth, tolerance),
                        };
                        match created {
                            Ok(feature) => {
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
                                            "{}: {feature_name}.",
                                            receipt.command
                                        );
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

                ui.separator();
                ui.heading("Feature history");
                #[cfg(feature = "truck-kernel")]
                {
                    ui.checkbox(&mut self.auto_recompute_enabled, "Automatically recompute after edits");
                    if self.pending_feature_recompute.is_some() && ui.button("Cancel recompute").clicked() {
                        self.cancel_feature_recompute();
                        self.status = "Cancelled pending feature results.".to_owned();
                    }
                }
                if self.session.document().extrude_features.is_empty() {
                    ui.weak("No parametric features have been created.");
                } else {
                    for feature in &self.session.document().extrude_features {
                        ui.horizontal(|ui| {
                            ui.label(feature.name.as_str());
                            #[cfg(feature = "truck-kernel")]
                            if ui
                                .add_enabled(
                                    self.pending_feature_recompute.is_none()
                                        && !self.busy
                                        && (feature.operation == ExtrudeOperation::NewSolid
                                            || cfg!(feature = "truck-boolean")),
                                    egui::Button::new("Recompute"),
                                )
                                .clicked()
                            {
                                recompute_feature_id = Some(feature.id);
                            }
                            #[cfg(not(feature = "truck-kernel"))]
                            ui.weak("Enable truck-kernel to recompute");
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
                        #[cfg(feature = "truck-kernel")]
                        if ui.add_enabled(
                            feature.state == ExtrudeFeatureState::UpToDate && !self.busy
                                && self.pending_feature_recompute.is_none()
                                && !self.native_topology.is_busy(),
                            egui::Button::new("Inspect native topology"),
                        ).clicked() {
                            inspect_feature_id = Some(feature.id);
                        }
                        let can_edit = !self.busy && self.pending_reconciliation.is_none();
                        ui.horizontal(|ui| {
                            // The draft belongs to this feature, not to the
                            // new-feature form or another row in the history.
                            let key = egui::Id::unique((
                                "feature-depth",
                                self.session.session_id(),
                                feature.id,
                                feature.distance_m.to_bits(),
                            ));
                            let mut distance_mm = ui
                                .data_mut(|data| data.get_temp::<f64>(key))
                                .unwrap_or(feature.distance_m * 1000.0);
                            ui.label("Depth");
                            ui.add_enabled(
                                can_edit,
                                egui::DragValue::new(&mut distance_mm)
                                    .speed(0.1)
                                    .range(0.0..=f64::INFINITY)
                                    .suffix(" mm"),
                            );
                            let distance_m = distance_mm / 1000.0;
                            let changed = (distance_m - feature.distance_m).abs() > f64::EPSILON;
                            if ui
                                .add_enabled(
                                    can_edit && changed && distance_m.is_finite() && distance_m > 0.0,
                                    egui::Button::new("Apply depth"),
                                )
                                .clicked()
                            {
                                let mut edited = feature.clone();
                                edited.distance_m = distance_m;
                                depth_edit = Some(edited);
                                ui.data_mut(|data| data.remove::<f64>(key));
                            } else if changed {
                                ui.data_mut(|data| data.insert_temp(key, distance_mm));
                            } else {
                                ui.data_mut(|data| data.remove::<f64>(key));
                            }
                            if ui.add_enabled(can_edit, egui::Button::new("Edit source sketch")).clicked() {
                                edit_source_sketch = Some(feature.source_sketch_id);
                            }
                        });
                        if let Some(error) = &feature.last_error {
                            ui.colored_label(Color32::LIGHT_RED, error);
                        }
                    }
                }
                ui.separator();
                ui.weak(
                    "Editing the distance preserves the previous solid until recomputation succeeds.",
                );
            });
        self.show_extrude_workbench = open;
        if let Some(sketch_id) = edit_source_sketch {
            self.sketch_selected_id = Some(sketch_id);
            self.sketch_selected_entity_id = None;
            self.pending_sketch_solve_preview = None;
            self.sketch_pending_viewport_point_m = None;
            self.sketch_pending_arc_start_m = None;
            self.sketch_viewport_tool = SketchViewportTool::Select;
            self.show_sketch_workbench = true;
            self.show_extrude_workbench = false;
        }
        if let Some(feature) = depth_edit {
            let command = DocumentCommand::UpdateExtrudeFeature {
                feature: Box::new(feature),
            };
            self.status = match self.session.execute(command, self.session.revision()) {
                Ok(_) => "Distance updated.".to_owned(),
                Err(error) => format!("Could not change extrusion distance: {error}"),
            };
        }
        #[cfg(feature = "truck-kernel")]
        if let Some(feature_id) = recompute_feature_id {
            self.request_feature_recompute(feature_id, true);
        }
        #[cfg(feature = "truck-kernel")]
        if let Some(feature_id) = inspect_feature_id {
            if let Err(error) = self.native_topology.request(&self.session, feature_id, &self.staged_asset_objects, self.current_file.as_deref(), self.selected_component) {
                self.status = error;
            }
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
        self.viewport_referenced_asset_ids.clear();
        self.viewport_referenced_asset_ids.extend(
            document
                .components
                .iter()
                .filter_map(|component| component.geometry_asset_id),
        );
        // Display the tips of committed histories. Drawing an upstream
        // solid over the cut would fill the opening and intercept picks.
        for item in &document.generated_geometry_provenance {
            if let Some(upstream) = item.upstream_geometry_asset_id {
                self.viewport_referenced_asset_ids.remove(&upstream);
            }
        }
        self.viewport_mesh_cache
            .retain(|asset_id, _| self.viewport_referenced_asset_ids.contains(asset_id));
        self.viewport_mesh_requested.retain(|asset_id, _| {
            self.viewport_referenced_asset_ids.contains(asset_id)
                || self.viewport_mesh_inflight.contains(asset_id)
        });
        self.viewport_mesh_reserved_triangles
            .retain(|asset_id, _| self.viewport_mesh_inflight.contains(asset_id));
        self.viewport_mesh_last_used
            .retain(|asset_id, _| self.viewport_referenced_asset_ids.contains(asset_id));

        self.viewport_required_asset_indices.clear();
        self.viewport_required_asset_indices.extend(
            document
                .geometry_assets
                .iter()
                .enumerate()
                .filter(|(_, asset)| self.viewport_referenced_asset_ids.contains(&asset.id))
                .map(|(index, _)| index),
        );
        let generated_offset = document.geometry_assets.len();
        self.viewport_required_asset_indices.extend(
            document
                .generated_geometry_assets
                .iter()
                .enumerate()
                .filter(|(_, asset)| self.viewport_referenced_asset_ids.contains(&asset.id))
                .map(|(index, _)| generated_offset + index),
        );

        let selected_asset_id = self
            .selected_component
            .and_then(|selected_id| {
                document
                    .components
                    .iter()
                    .find(|item| item.id == selected_id)
            })
            .and_then(|component| component.geometry_asset_id);
        if let Some(selected_asset_id) = selected_asset_id {
            self.viewport_required_asset_indices
                .sort_unstable_by_key(|&index| {
                    viewport_asset_at(document, index)
                        .is_none_or(|asset| asset.id() != selected_asset_id)
                });
        }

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
            let Some(asset) = viewport_asset_at(document, asset_index) else {
                continue;
            };
            let asset_id = asset.id();
            let mesh_sha256 = asset.mesh_sha256().to_owned();
            let index_count = asset.index_count();
            let generated_asset = asset.is_generated();

            if self
                .viewport_mesh_cache
                .get(&asset_id)
                .is_some_and(|mesh| mesh.source_sha256 == mesh_sha256)
            {
                continue;
            }
            if let Some(stale_mesh) = self.viewport_mesh_cache.remove(&asset_id) {
                cached_triangles = cached_triangles.saturating_sub(stale_mesh.triangle_count());
                self.viewport_mesh_last_used.remove(&asset_id);
            }
            if let Some(requested_digest) = self.viewport_mesh_requested.get(&asset_id)
                && (requested_digest == &mesh_sha256
                    || self.viewport_mesh_inflight.contains(&asset_id))
            {
                continue;
            }
            self.viewport_mesh_requested.remove(&asset_id);
            if let Some(stale_reservation) = self.viewport_mesh_reserved_triangles.remove(&asset_id)
            {
                reserved_triangles = reserved_triangles.saturating_sub(stale_reservation);
            }
            if self.viewport_mesh_inflight.len() >= MAX_CONCURRENT_VIEWPORT_MESH_DECODERS {
                continue;
            }

            let staged_object = self
                .staged_asset_objects
                .iter()
                .find(|object| object.sha256 == mesh_sha256)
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
            let target_asset_budget = viewport::viewport_mesh_target_triangle_budget(index_count);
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

            let requested_mesh_sha256 = mesh_sha256.clone();
            self.viewport_mesh_requested
                .insert(asset_id, requested_mesh_sha256.clone());
            self.viewport_mesh_reserved_triangles
                .insert(asset_id, budget);
            reserved_triangles = reserved_triangles.saturating_add(budget);
            self.viewport_mesh_inflight.insert(asset_id);
            let task_tx = self.task_tx.clone();
            let asset_for_worker = asset.clone();

            let spawn_result = if let Some(object) = staged_object {
                thread::Builder::new()
                    .name("mechalab-viewport-staged-mesh-decode".to_owned())
                    .spawn(move || {
                        let result = decode_viewport_mesh_asset(asset_for_worker, object, budget);
                        let _ = task_tx.send(ProjectTaskResult::GeometryDecoded {
                            asset_id,
                            requested_mesh_sha256,
                            result: Box::new(result),
                        });
                    })
            } else {
                let Some(path) = project_path else {
                    continue;
                };
                thread::Builder::new()
                    .name("mechalab-viewport-mesh-load-decode".to_owned())
                    .spawn(move || {
                        let result = if generated_asset {
                            mecha_project::load_project_generated_geometry_mesh(&path, asset_id)
                                .map(|(_, object)| object)
                        } else {
                            mecha_project::load_project_geometry_mesh(&path, asset_id)
                                .map(|(_, object)| object)
                        }
                        .map_err(|error| error.to_string())
                        .and_then(|object| {
                            decode_viewport_mesh_asset(asset_for_worker, Arc::new(object), budget)
                        });
                        let _ = task_tx.send(ProjectTaskResult::GeometryDecoded {
                            asset_id,
                            requested_mesh_sha256,
                            result: Box::new(result),
                        });
                    })
            };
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
        self.viewport_scratch.sketch_constraint_marks.clear();
        if self.show_sketch_workbench && self.show_sketch_constraint_states && let Some(sketch)=self.sketch_selected_id{
            self.sketch_constraint_review.refresh(&self.session,sketch);
            self.viewport_scratch.sketch_constraint_marks=self.sketch_constraint_review.marks(&self.session,sketch);
        }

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
        self.invalidate_stale_fit_correction();
        self.viewport_scratch.placement_preview = self.placement_editor.viewport_preview(
            &self.session, self.busy || self.pending_reconciliation.is_some()
        ).cloned();
        self.viewport_scratch.pattern_preview = self.duplicate_editor.viewport_preview(
            &self.session, self.busy || self.pending_reconciliation.is_some()
        ).cloned();
        self.viewport_scratch.pattern_warning_ids = self.duplicate_editor.fit_warning_ids();
        if self.fit_focus.is_some_and(|target|!self.fit_focus_allowed(target)){self.fit_focus=None;}
        self.viewport_scratch.fit_warning_pair=self.fit_focus.map(|target|target.pair);
        #[cfg(feature = "truck-kernel")]
        {
            self.native_topology.poll(&self.session, ui.ctx());
            self.viewport_scratch.native_topology_overlay = self.native_topology.overlay(&self.session);
            self.viewport_scratch.native_topology_pick_scene = self.native_topology.pick_scene(&self.session);
        }
        if let Some(gpu) = &self.viewport_gpu {
            viewport::draw_gpu_with_scratch(
                ui,
                self.session.document(),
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
                &self.viewport_mesh_cache,
                &mut self.viewport_camera,
                &mut self.selected_component,
                &mut self.viewport_scratch,
            );
        }

        #[cfg(feature = "truck-kernel")]
        if let Some(event) = self.viewport_scratch.native_topology_pick_event.take() {
            self.native_topology.accept_pick(&self.session, event);
            ui.ctx().request_repaint();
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
                self.session
                    .document()
                    .components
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

        let ctx = root.ctx().clone();
        #[cfg(feature = "truck-kernel")]
        self.poll_feature_recompute();
        let document_locked = self.busy || self.pending_reconciliation.is_some();
        if self.busy {
            ctx.request_repaint_after(Duration::from_millis(50));
        }

        egui::Panel::top("main_toolbar").show(root, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.heading("MechaLab");
                if ui.button("Settings").clicked() {
                    self.package_settings.open = true;
                }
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
                    .add_enabled(!document_locked, egui::Button::new("Saved motion"))
                    .clicked()
                {
                    self.saved_motion.open = true;
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Validation"))
                    .clicked()
                {
                    self.engineering_validation.open = true;
                }
                if ui
                    .add_enabled(!document_locked, egui::Button::new("Clearance"))
                    .clicked()
                {
                    self.clearance.open = true;
                }
                if ui.button("Measure").clicked() { self.measurement.open = true; }
                if ui.button("URDF export").clicked() { self.urdf_workbench.open = true; }
                if ui.button("Motion Rehearsal").clicked() {
                    self.motion_rehearsal.open = true;
                }

                #[cfg(feature = "physics-3d")]
                if ui.button("Assembly Physics").clicked() {
                    self.assembly_physics.open();
                }
                #[cfg(feature = "physics-3d")]
                if ui.button("Movement Training").clicked() {
                    self.movement_training.open = true;
                }
                #[cfg(feature = "physics-3d")]
                if ui.button("3D Physics").clicked() {
                    self.native_3d.open();
                }
                #[cfg(feature = "rover-bench")]
                if ui.button("Rover Bench").clicked() {
                    self.rover_bench.open();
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

            let context=self.completion_context();
            let saved_clean=self.current_file.is_some()&&self.current_file_sha256.is_some()&&!self.session.is_dirty();
            if let Some(action)=self.completion.draw(ui,context,&self.session,self.selected_component,saved_clean){
                let ok=match action{
                    coworker_completion::CompletionAction::Open(command)=>self.open_coworker_command(command),
                    coworker_completion::CompletionAction::Pair(draft)=>self.apply_coworker_pair(draft),
                };
                if !ok{self.status="Coworker suggestion no longer available.".into();}
            }
            let workflow_context=self.workflow_context();
            let workflow_evidence=coworker_review::Snapshot{
                measure:self.measurement.review_evidence(&self.session),
                clearance:self.clearance.review_evidence(&self.session,self.current_file.as_deref().zip(self.current_file_sha256.as_deref())),
                validation:self.engineering_validation.review_evidence(&self.session),
            };
            if let Some(command)=self.workflow_completion.draw(ui,workflow_context,&self.session,&workflow_evidence){
                if !self.open_workflow_step(command){self.status="Workflow step no longer available.".into();}
            }
            let fit_request=self.current_fit_request();
            let fit_summary=self.fit_run.as_ref().and_then(|run|run.report(&self.session,self.current_file.as_deref().zip(self.current_file_sha256.as_deref()),&self.measurement,&self.clearance,&self.engineering_validation));
            if let Some(action)=self.fit_review.draw(ui,&self.session,fit_request,context.locked,self.fit_run.is_some(),self.fit_focus.is_some(),fit_summary.as_ref()) {
                match action {
                    coworker_fit::FitAction::Setup=>{self.clearance.open=true;},
                    coworker_fit::FitAction::Focus(target)=>{
                        self.status=if self.focus_fit_warning(target){"Warning occurrence selected. Highlight shows conservative mesh bounds only.".into()}else{"Warning is no longer current.".into()};
                    }
                    coworker_fit::FitAction::Suggest(target)=>{
                        self.status=match self.suggest_fit_correction(target){Ok(())=> "Proposed translation is preview-only. Review before applying.".into(),Err(e)=>e};
                    }
                    coworker_fit::FitAction::ClearFocus=>{self.fit_focus=None;},
                    coworker_fit::FitAction::Run(request)=>{
                        self.status=if self.run_fit_review(&request,ui.ctx()){
                            "Measurement and validation computed; saved clearance worker running. Review all three results.".into()
                        }else{
                            "Fit review no longer available; refresh its preview.".into()
                        };
                    }
                }
            }
            if self.applied_correction_review.as_mut().is_some_and(|r|r.draw(ui,&self.session,context.locked,&self.viewport_mesh_cache)){
                self.applied_correction_review=None;
            }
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

                self.component_inspector.draw_list(ui, &self.session, &mut self.selected_component);
            });

        egui::Panel::right("properties_panel")
            .default_size(245.0)
            .resizable(true)
            .show(root, |ui| {
                ui.heading("Properties");
                ui.separator();

                if ui
                    .add_enabled(
                        !document_locked && self.selected_component.is_some(),
                        egui::Button::new("Edit placement"),
                    )
                    .clicked()
                    && let Some(id) = self.selected_component
                {
                    self.placement_editor.open(&self.session, id);
                }
                if ui
                    .add_enabled(
                        !document_locked && self.selected_component.is_some(),
                        egui::Button::new("Duplicate / pattern"),
                    )
                    .clicked()
                    && let Some(id) = self.selected_component
                {
                    self.duplicate_editor.open(&self.session, id);
                }
                if ui
                    .add_enabled(
                        !document_locked && self.selected_component.is_some(),
                        egui::Button::new("Remove occurrence"),
                    )
                    .clicked()
                    && let Some(id) = self.selected_component
                {
                    self.removal_editor.open(&self.session, id);
                }
                if ui.add_enabled(
                    !document_locked && self.selected_component.is_some(),
                    egui::Button::new("Group siblings"),
                ).clicked() && let Some(id) = self.selected_component {
                    self.grouping_editor.open(&self.session, id);
                }
                ui.horizontal(|ui| {
                    if ui.add_enabled(!document_locked && self.selected_component.is_some(), egui::Button::new("Rename")).clicked()
                        && let Some(id) = self.selected_component {
                        self.organization_editor.open_rename(&self.session, id);
                    }
                    if ui.add_enabled(!document_locked && self.selected_component.is_some(), egui::Button::new("Ungroup")).clicked()
                        && let Some(id) = self.selected_component {
                        self.organization_editor.open_ungroup(&self.session, id);
                    }
                });
                self.component_inspector.draw_properties(ui, &self.session, &mut self.selected_component);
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

        self.invalidate_stale_fit_correction();
        if let Some(outcome) = self.placement_editor.draw(&ctx, &mut self.session, document_locked) {
            self.record_placement_outcome(outcome);
        }
        if let Some(id) = self.duplicate_editor.draw(&ctx, &mut self.session, document_locked, &self.viewport_mesh_cache) {
            self.selected_component = Some(id);
            self.status = "Created occurrence(s) of shared imported geometry.".into();
        }
        if let Some(outcome) = self.removal_editor.draw(&ctx, &mut self.session, document_locked) {
            if self.selected_component == Some(outcome.removed_id) {
                self.selected_component = outcome.parent_id;
            }
            self.status = "Removed occurrence; shared geometry retained. Undo restores it.".into();
        }
        if let Some(group) = self.grouping_editor.draw(&ctx, &mut self.session, document_locked) {
            self.selected_component = Some(group);
            self.status = "Created subassembly; original placements preserved.".into();
        }
        if let Some(outcome) = self.organization_editor.draw(&ctx, &mut self.session, document_locked) {
            match outcome {
                organization_editor::OrganizationOutcome::Renamed { id } => {
                    self.selected_component = Some(id);
                    self.status = "Occurrence renamed; geometry and placement retained.".into();
                }
                organization_editor::OrganizationOutcome::Ungrouped { group_id, first_member } => {
                    if self.selected_component == Some(group_id) {
                        self.selected_component = Some(first_member);
                    }
                    self.status = "Subassembly dissolved; member placements preserved.".into();
                }
            }
        }
        self.draw_unsaved_changes_dialog(&ctx);
        self.draw_import_settings(&ctx);
        self.package_settings.draw(&ctx);
        self.draw_reconciliation_review(&ctx);
        self.draw_import_recovery(&ctx);
        self.draw_sketch_workbench(&ctx);
        self.draw_extrude_workbench(&ctx);
        #[cfg(feature = "truck-kernel")]
        if let Some((revision, frame, sketch)) = self.native_topology.draw(&ctx, &self.session, document_locked) {
            self.create_fixed_face_sketch(revision, frame, sketch);
        }
        self.draw_assembly_workbench(&ctx);
        self.draw_kinematics_workbench(&ctx);
        self.saved_motion
            .draw(&ctx, &self.session, &self.viewport_mesh_cache);
        self.engineering_validation.draw(&ctx, &self.session);
        self.urdf_workbench.draw(&ctx, &self.session, document_locked, self.current_file.as_deref());
        let clearance_saved = if document_locked {
            None
        } else {
            self.current_file
                .as_deref()
                .zip(self.current_file_sha256.as_deref())
        };
        self.clearance.draw(&ctx, &self.session, clearance_saved);
        self.measurement.draw(&ctx, &self.session, self.selected_component, &self.viewport_mesh_cache);
        self.motion_rehearsal.draw(&ctx);
        #[cfg(feature = "rover-bench")]
        self.rover_bench.draw(&ctx);
        #[cfg(feature = "physics-3d")]
        self.native_3d
            .draw(&ctx, &self.session, self.current_file.as_deref());
        #[cfg(feature = "physics-3d")]
        self.assembly_physics
            .draw(&ctx, &self.session, self.current_file.as_deref());
        #[cfg(feature = "physics-3d")]
        self.movement_training.draw(&ctx);
        #[cfg(feature = "truck-kernel")]
        self.schedule_feature_recompute(&ctx);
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

fn main() -> std::process::ExitCode {
    let mut args = std::env::args_os().skip(1).peekable();
    if args.peek().is_some_and(|arg| arg == "--open") {
        args.next();
        let Some(path) = args
            .next()
            .filter(|path| !path.is_empty() && args.next().is_none())
        else {
            eprintln!("usage: mechalab --open PROJECT.json");
            return std::process::ExitCode::FAILURE;
        };
        return match run_desktop(Some(PathBuf::from(path))) {
            Ok(()) => std::process::ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("{error}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-forecast") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [directory, joint, ticks, output] = paths.as_slice() else {
            eprintln!(
                "usage: mechalab --training-forecast BATCH_DIRECTORY LINEAR_JOINT_INDEX HORIZON_TICKS REPORT.json"
            );
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint) = joint.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Joint index must be a one-based integer.");
            return std::process::ExitCode::FAILURE;
        };
        let Some(ticks) = ticks.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Horizon must be 6 or 24 ticks.");
            return std::process::ExitCode::FAILURE;
        };
        if ![6, 24].contains(&ticks) {
            eprintln!("Horizon must be 6 or 24 ticks.");
            return std::process::ExitCode::FAILURE;
        }
        return match training_baseline::run_at_horizon(
            std::path::Path::new(directory),
            joint,
            ticks,
            std::path::Path::new(output),
        ) {
            Ok((model, persistence, velocity, n)) => {
                println!(
                    "MECHALAB_TRAINING_FORECAST result=ok horizon_ticks={ticks} moving_samples={n} guarded_rmse_m={model:.9} carry_last_rmse_m={persistence:.9} constant_velocity_rmse_m={velocity:.9}"
                );
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_FORECAST result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-freeze") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [report, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-freeze REPORT.json NEW_MODEL.json");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::freeze(std::path::Path::new(report), std::path::Path::new(output)) {
            Ok(()) => {
                println!("MECHALAB_TRAINING_FREEZE result=ok");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_FREEZE result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-origin-trace") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [input, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-origin-trace EPISODE.csv NEW_ORIGINS.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::origin_trace(std::path::Path::new(input), std::path::Path::new(output)) {
            Ok(n) => {
                println!("MECHALAB_TRAINING_ORIGIN_TRACE result=ok observations={n}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_ORIGIN_TRACE result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-predict") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [model, input, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-predict MODEL.json ORIGIN_OBSERVATIONS.csv NEW_PREDICTIONS.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::predict_trace(std::path::Path::new(model), std::path::Path::new(input), std::path::Path::new(output)) {
            Ok(n) => {
                println!("MECHALAB_TRAINING_PREDICT result=ok predictions={n}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_PREDICT result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-coupled-forecast") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [directory, joint, companion, ticks, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-coupled-forecast BATCH_DIRECTORY TARGET_ROTARY_JOINT COMPANION_ROTARY_JOINT HORIZON_TICKS REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        let parse = |s: &std::ffi::OsString| s.to_str().and_then(|v| v.parse::<usize>().ok());
        let (Some(joint), Some(companion), Some(ticks)) = (parse(joint), parse(companion), parse(ticks)) else {
            eprintln!("Joint indices and horizon must be integers.");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::run_coupled(
            std::path::Path::new(directory), joint, companion, ticks, std::path::Path::new(output),
        ) {
            Ok((model, persistence, velocity, n)) => {
                println!("MECHALAB_COUPLED_FORECAST result=ok target={joint} companion={companion} horizon_ticks={ticks} moving_samples={n} guarded_rmse_rad={model:.9} carry_last_rmse_rad={persistence:.9} constant_velocity_rmse_rad={velocity:.9}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_COUPLED_FORECAST result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-rotary-forecast") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [directory, joint, ticks, output] = paths.as_slice() else {
            eprintln!(
                "usage: mechalab --training-rotary-forecast BATCH_DIRECTORY ROTARY_JOINT_INDEX HORIZON_TICKS REPORT.json"
            );
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint) = joint.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Joint index must be a one-based integer.");
            return std::process::ExitCode::FAILURE;
        };
        let Some(ticks) = ticks.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Horizon must be 1, 6 or 24 ticks.");
            return std::process::ExitCode::FAILURE;
        };
        if ![1, 6, 24].contains(&ticks) {
            eprintln!("Horizon must be 1, 6 or 24 ticks.");
            return std::process::ExitCode::FAILURE;
        }
        return match training_baseline::run_rotary(
            std::path::Path::new(directory),
            joint,
            ticks,
            std::path::Path::new(output),
        ) {
            Ok((model, persistence, velocity, n)) => {
                println!(
                    "MECHALAB_ROTARY_FORECAST result=ok horizon_ticks={ticks} moving_samples={n} guarded_rmse_rad={model:.9} carry_last_rmse_rad={persistence:.9} constant_velocity_rmse_rad={velocity:.9}"
                );
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_ROTARY_FORECAST result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-baseline") {
        args.next();
        let paths = args.collect::<Vec<_>>();
        let [directory, joint, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-baseline BATCH_DIRECTORY LINEAR_JOINT_INDEX REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint) = joint.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Joint index must be a one-based integer.");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::run(std::path::Path::new(directory), joint, std::path::Path::new(output)) {
            Ok((model, persistence, velocity, n)) => {
                println!("MECHALAB_TRAINING_BASELINE result=ok moving_samples={n} guarded_rmse_m={model:.9} carry_last_rmse_m={persistence:.9} constant_velocity_rmse_m={velocity:.9}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_BASELINE result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-batch") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [plan, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-batch PLAN.json NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        return match training_batch::run(plan, output) {
            Ok((cases, unique)) => {
                println!("MECHALAB_TRAINING_BATCH result=ok cases={cases} unique_datasets={unique}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_BATCH result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--export-imu-model") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [study, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --export-imu-model STUDY.json NEW_MODEL.json");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::export_imu_model(study, output) {
            Ok(()) => { println!("MECHALAB_IMU_MODEL result=ok"); std::process::ExitCode::SUCCESS }
            Err(e) => { eprintln!("MECHALAB_IMU_MODEL result=error {e}"); std::process::ExitCode::FAILURE }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--predict-measured-imu") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [model,origins,measured,output]=paths.as_slice() else {
            eprintln!("usage: mechalab --predict-measured-imu MODEL.json ORIGINS.csv IMU-MEASURED.csv NEW_OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::predict_measured_imu(model,origins,measured,output) {
            Ok(n)=>{println!("MECHALAB_MEASURED_IMU_PREDICT result=ok rows={n}");std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_MEASURED_IMU_PREDICT result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--predict-imu-model") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [model, origins, profile, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --predict-imu-model MODEL.json ORIGINS.csv PROFILE.json NEW_OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::predict_imu_model(model, origins, profile, output) {
            Ok(rows) => { println!("MECHALAB_IMU_PREDICT result=ok rows={rows}"); std::process::ExitCode::SUCCESS }
            Err(e) => { eprintln!("MECHALAB_IMU_PREDICT result=error {e}"); std::process::ExitCode::FAILURE }
        };
    }
    if args.peek().is_some_and(|arg| arg == "--train-cad-workflows") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [model,report]=paths.as_slice() else {
            eprintln!("usage: mechalab --train-cad-workflows NEW_MODEL.json NEW_REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        return match coworker_workflow::train_workflows(model,report) {
            Ok(report)=>{println!("MECHALAB_CAD_WORKFLOWS result=ok top1={} top3={} model_bytes={}",report["top1"],report["top3"],report["model_bytes"]);std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_CAD_WORKFLOWS result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    if args.peek().is_some_and(|arg| arg == "--train-cad-completion") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [model,report]=paths.as_slice() else {
            eprintln!("usage: mechalab --train-cad-completion NEW_MODEL.json NEW_REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        return match coworker_completion::train_completion(model,report) {
            Ok(report)=>{println!("MECHALAB_CAD_COMPLETION result=ok top1={} top3={} model_bytes={}",report["top1"],report["top3"],report["model_bytes"]);std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_CAD_COMPLETION result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--train-age-aware") {
        args.next();
        let values=args.collect::<Vec<_>>();
        let [project,settings,sensors,plan,imu,encoder,joint,output]=values.as_slice() else {
            eprintln!("usage: mechalab --train-age-aware PROJECT.json SETTINGS.json SENSORS.json PLAN.json IMU_PROFILE.json ENCODER_PROFILE.json JOINT_INDEX NEW_REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint)=joint.to_str().and_then(|s|s.parse::<usize>().ok()) else {eprintln!("Invalid joint index");return std::process::ExitCode::FAILURE;};
        return match training_baseline::train_age_aware(std::path::Path::new(project),std::path::Path::new(settings),std::path::Path::new(sensors),std::path::Path::new(plan),std::path::Path::new(imu),std::path::Path::new(encoder),joint,std::path::Path::new(output)){
            Ok(_)=>{println!("MECHALAB_AGE_AWARE_TRAINING result=ok");std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_AGE_AWARE_TRAINING result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--articulated-imu-augmentation") {
        args.next();
        let values = args.collect::<Vec<_>>();
        let [project,settings,sensors,plan,grid,augmentation,joint,output] = values.as_slice() else {
            eprintln!("usage: mechalab --articulated-imu-augmentation PROJECT.json SETTINGS.json SENSORS.json PLAN.json GRID.json AUGMENTATION.json JOINT_INDEX NEW_REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint) = joint.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Invalid joint index");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::train_imu_augmentation_study(
            std::path::Path::new(project), std::path::Path::new(settings),
            std::path::Path::new(sensors), std::path::Path::new(plan),
            std::path::Path::new(grid), std::path::Path::new(augmentation),
            joint, std::path::Path::new(output),
        ) {
            Ok(_) => {
                println!("MECHALAB_IMU_AUGMENTATION result=ok");
                std::process::ExitCode::SUCCESS
            }
            Err(error) => {
                eprintln!("MECHALAB_IMU_AUGMENTATION result=error {error}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--articulated-imu-robustness") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [model, dataset, profile, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --articulated-imu-robustness MODEL.json DATASET.csv PROFILE.json NEW_REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::run_imu_robustness(model, dataset, profile, output) {
            Ok(rows) => {
                println!("MECHALAB_IMU_ROBUSTNESS result=ok rows={rows}");
                std::process::ExitCode::SUCCESS
            }
            Err(error) => {
                eprintln!("MECHALAB_IMU_ROBUSTNESS result=error {error}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--articulated-origin-trace") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [input, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --articulated-origin-trace DATASET.csv ORIGINS.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::origin_articulated(input,output) {
            Ok(rows)=>{println!("MECHALAB_ARTICULATED_ORIGIN result=ok rows={rows}");std::process::ExitCode::SUCCESS}
            Err(error)=>{eprintln!("MECHALAB_ARTICULATED_ORIGIN result=error {error}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--predict-articulated") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [model,input,output]=paths.as_slice() else {
            eprintln!("usage: mechalab --predict-articulated MODEL.json ORIGINS.csv OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::predict_articulated(model,input,output) {
            Ok(rows)=>{println!("MECHALAB_ARTICULATED_PREDICT result=ok rows={rows}");std::process::ExitCode::SUCCESS}
            Err(error)=>{eprintln!("MECHALAB_ARTICULATED_PREDICT result=error {error}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--export-shared-model") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [study,output]=paths.as_slice() else {
            eprintln!("usage: mechalab --export-shared-model STUDY.json NEW_MODEL.json");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::export_shared_forecast(study,output) {
            Ok(())=>{println!("MECHALAB_SHARED_MODEL result=ok");std::process::ExitCode::SUCCESS}
            Err(error)=>{eprintln!("MECHALAB_SHARED_MODEL result=error {error}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--predict-shared") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [model,input,output]=paths.as_slice() else {
            eprintln!("usage: mechalab --predict-shared MODEL.json ORIGINS.csv NEW_OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::predict_shared_forecast(model,input,output) {
            Ok(rows)=>{println!("MECHALAB_SHARED_PREDICT result=ok rows={rows}");std::process::ExitCode::SUCCESS}
            Err(error)=>{eprintln!("MECHALAB_SHARED_PREDICT result=error {error}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--articulated-shared-study") {
        args.next();
        let values=args.collect::<Vec<_>>();
        let [project,settings,sensors,plan,study,joint,output]=values.as_slice() else {
            eprintln!("usage: mechalab --articulated-shared-study PROJECT.json SETTINGS.json SENSORS.json PLAN.json STUDY.json JOINT_INDEX NEW_REPORT.json");
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint)=joint.to_str().and_then(|s|s.parse::<usize>().ok()) else {
            eprintln!("Invalid joint index");return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::train_shared_context_study(
            std::path::Path::new(project),std::path::Path::new(settings),std::path::Path::new(sensors),
            std::path::Path::new(plan),std::path::Path::new(study),joint,std::path::Path::new(output)
        ){
            Ok(report)=>{println!("MECHALAB_ARTICULATED_SHARED_STUDY result=ok contexts={}",report["contexts"].as_array().map_or(0,Vec::len));std::process::ExitCode::SUCCESS}
            Err(error)=>{eprintln!("MECHALAB_ARTICULATED_SHARED_STUDY result=error {error}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--articulated-context-study") {
        args.next();
        let values=args.collect::<Vec<_>>();
        let [project,settings,sensors,plan,study,joint,output]=values.as_slice() else {
            eprintln!("usage: mechalab --articulated-context-study PROJECT.json SETTINGS.json SENSORS.json PLAN.json STUDY.json JOINT_INDEX NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint)=joint.to_str().and_then(|s|s.parse::<usize>().ok()) else {
            eprintln!("Invalid joint index");return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::train_articulated_study(
            std::path::Path::new(project),std::path::Path::new(settings),std::path::Path::new(sensors),
            std::path::Path::new(plan),std::path::Path::new(study),joint,std::path::Path::new(output)
        ){
            Ok(report)=>{println!("MECHALAB_ARTICULATED_STUDY result=ok contexts={}",report["contexts"].as_array().map_or(0,Vec::len));std::process::ExitCode::SUCCESS}
            Err(error)=>{eprintln!("MECHALAB_ARTICULATED_STUDY result=error {error}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--train-articulated") {
        args.next();
        let values = args.collect::<Vec<_>>();
        let [project, settings, sensors, plan, joint, output] = values.as_slice() else {
            eprintln!("usage: mechalab --train-articulated PROJECT.json SOLVER_SETTINGS.json SENSORS.json PLAN.json JOINT_INDEX NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        let Some(joint) = joint.to_str().and_then(|s| s.parse::<usize>().ok()) else {
            eprintln!("Invalid joint index");
            return std::process::ExitCode::FAILURE;
        };
        return match training_baseline::train_articulated(
            std::path::Path::new(project), std::path::Path::new(settings), std::path::Path::new(sensors), std::path::Path::new(plan), joint, std::path::Path::new(output)
        ) {
            Ok(report) => {
                println!("MECHALAB_ARTICULATED_TRAIN result=ok test={}",report["scores"]["test"]);
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_ARTICULATED_TRAIN result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--solver-training-episode") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [project, settings, timeline, sensors, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --solver-training-episode PROJECT.json SOLVER_SETTINGS.json TIMELINE.json SENSORS.json OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_articulated_training_episode(
            project, settings, timeline, sensors, output,
        ) {
            Ok(rows) => {
                println!("MECHALAB_SOLVER_TRAINING_EPISODE result=ok transitions={rows}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_SOLVER_TRAINING_EPISODE result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--solver-measured-episode") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [project,settings,timeline,sensors,imu_profile,encoder_profile,output]=paths.as_slice() else {
            eprintln!("usage: mechalab --solver-measured-episode PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json IMU_PROFILE.json ENCODER_PROFILE.json NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_articulated_measured_episode(project,settings,timeline,sensors,imu_profile,encoder_profile,output) {
            Ok(n)=>{println!("MECHALAB_MEASURED_EPISODE result=ok transitions={n}");std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_MEASURED_EPISODE result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--solver-encoder-measurement-replay") {
        args.next();
        let paths=args.map(PathBuf::from).collect::<Vec<_>>();
        let [project,settings,timeline,sensors,profile,output]=paths.as_slice() else {
            eprintln!("usage: mechalab --solver-encoder-measurement-replay PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json PROFILE.json NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_articulated_encoder_measurements(project,settings,timeline,sensors,profile,output){
            Ok(n)=>{println!("MECHALAB_ENCODER_MEASUREMENT_REPLAY result=ok samples={n}");std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_ENCODER_MEASUREMENT_REPLAY result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--solver-imu-measurement-replay") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [project, settings, timeline, sensors, noise, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --solver-imu-measurement-replay PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json PROFILE.json NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_articulated_imu_measurements(project,settings,timeline,sensors,noise,output) {
            Ok(n)=>{println!("MECHALAB_IMU_MEASUREMENT_REPLAY result=ok samples={n}");std::process::ExitCode::SUCCESS}
            Err(e)=>{eprintln!("MECHALAB_IMU_MEASUREMENT_REPLAY result=error {e}");std::process::ExitCode::FAILURE}
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--solver-sensor-replay") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [project, settings, timeline, sensors, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --solver-sensor-replay PROJECT.json SOLVER_SETTINGS.json TIMELINE.json SENSORS.json NEW_DIRECTORY");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_articulated_sensor_replay(
            project, settings, timeline, sensors, output,
        ) {
            Ok(rows) => {
                println!("MECHALAB_SOLVER_SENSOR_REPLAY result=ok samples={rows}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_SOLVER_SENSOR_REPLAY result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--solver-timeline") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [project, settings, timeline, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --solver-timeline PROJECT.json SOLVER_SETTINGS.json TIMELINE.json OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_articulated_timeline(
            project, settings, timeline, output,
        ) {
            Ok(rows) => {
                println!("MECHALAB_SOLVER_TIMELINE result=ok samples={rows}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_SOLVER_TIMELINE result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args.peek().is_some_and(|arg| arg == "--training-episode") {
        args.next();
        let paths = args.map(PathBuf::from).collect::<Vec<_>>();
        let [project, settings, timeline, sensors, output] = paths.as_slice() else {
            eprintln!("usage: mechalab --training-episode PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json OUTPUT.csv");
            return std::process::ExitCode::FAILURE;
        };
        return match assembly_physics_workbench::export_headless_episode(
            project, settings, timeline, sensors, output,
        ) {
            Ok(rows) => {
                println!("MECHALAB_TRAINING_EPISODE result=ok transitions={rows}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_TRAINING_EPISODE result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args
        .peek()
        .is_some_and(|arg| arg == "--check-native-physics")
    {
        if args.nth(1).is_some() {
            eprintln!("usage: mechalab --check-native-physics");
            return std::process::ExitCode::FAILURE;
        }
        return match native_3d_workbench::check_embedded() {
            Ok(travel) => {
                println!("MECHALAB_NATIVE_PHYSICS result=ok travel_m={travel:.6}");
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_NATIVE_PHYSICS result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    #[cfg(feature = "physics-3d")]
    if args
        .peek()
        .is_some_and(|arg| arg == "--check-native-four-bar")
    {
        args.next();
        let Some(path) = args.next().filter(|_| args.next().is_none()) else {
            eprintln!("usage: mechalab --check-native-four-bar SAVED_DEMO_PROJECT");
            return std::process::ExitCode::FAILURE;
        };
        return match mecha_application::native_assembly::check_four_bar_fixture(
            std::path::Path::new(&path),
        ) {
            Ok(report) => {
                println!(
                    "MECHALAB_SAVED_FOUR_BAR result=ok max_pin_error_m={:.9} max_rocker_error_rad={:.9} max_hinge_gap_m={:.9} max_off_plane_m={:.9}",
                    report.max_pin_error_m,
                    report.max_rocker_error_rad,
                    report.max_anchor_gap_m,
                    report.max_off_plane_m
                );
                std::process::ExitCode::SUCCESS
            }
            Err(err) => {
                eprintln!("MECHALAB_SAVED_FOUR_BAR result=error {err}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    let result = match desktop_smoke::parse_mode(args) {
        Ok(Some(request)) => match desktop_smoke::run(&request) {
            Ok(report) => {
                println!("MECHALAB_SMOKE result=ok {report}");
                return std::process::ExitCode::SUCCESS;
            }
            Err(error) => Err(format!("MECHALAB_SMOKE result=error: {error}")),
        },
        Ok(None) => run_desktop(None).map_err(|error| error.to_string()),
        Err(error) => Err(error),
    };
    if let Err(error) = result {
        eprintln!("{error}");
        std::process::ExitCode::FAILURE
    } else {
        std::process::ExitCode::SUCCESS
    }
}

fn run_desktop(open_path: Option<PathBuf>) -> eframe::Result {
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
        Box::new(move |cc| {
            let mut app = MechaLabApp::new(cc);
            if let Some(path) = open_path {
                app.start_open_worker(path);
            }
            Ok(Box::new(app))
        }),
    )
}

#[cfg(all(test, feature = "truck-kernel"))]
mod feature_worker_desktop_tests {
    use super::*;

    #[test]
    fn committed_feature_edits_rebuild_via_desktop_scheduler() {
        fn finish(app: &mut MechaLabApp, ctx: &egui::Context) {
            let deadline = std::time::Instant::now() + Duration::from_secs(20);
            loop {
                app.poll_feature_recompute();
                app.schedule_feature_recompute(ctx);
                if app.session.document().extrude_features[0].state == ExtrudeFeatureState::UpToDate
                {
                    return;
                }
                assert!(std::time::Instant::now() < deadline, "{}", app.status);
                thread::sleep(Duration::from_millis(10));
            }
        }

        let mut app = MechaLabApp::default();
        let ctx = egui::Context::default();
        app.schedule_feature_recompute(&ctx);
        let mut sketch = Sketch::new("Rectangle", None);
        let points = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.1], [0.0, 0.1], [0.0, 0.0]];
        sketch.entities.extend(points.windows(2).map(|pair| {
            SketchEntity::new(SketchGeometry::LineSegment {
                start_m: pair[0],
                end_m: pair[1],
            })
        }));
        let feature = create_extrude_feature(&sketch, "Box", 0.1, Default::default()).unwrap();
        app.session
            .execute_batch(
                vec![
                    DocumentCommand::AddSketch {
                        sketch: Box::new(sketch),
                        index: None,
                    },
                    DocumentCommand::AddExtrudeFeature {
                        feature: Box::new(feature),
                        index: None,
                    },
                ],
                app.session.revision(),
            )
            .unwrap();
        finish(&mut app, &ctx);
        let original = app.session.document().extrude_features[0].clone();
        let part_id = app.session.document().components[0].id;
        let mut edited = original.clone();
        edited.distance_m = 0.15;
        app.session
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(edited),
                },
                app.session.revision(),
            )
            .unwrap();
        assert_eq!(
            app.session.document().extrude_features[0].result_geometry_asset_id,
            original.result_geometry_asset_id
        );
        finish(&mut app, &ctx);
        assert_ne!(
            app.session.document().extrude_features[0].result_geometry_asset_id,
            original.result_geometry_asset_id
        );
        assert_eq!(app.session.document().components[0].id, part_id);
        app.undo_document_command();
        assert_eq!(
            app.session.document().extrude_features[0].result_geometry_asset_id,
            original.result_geometry_asset_id
        );
        app.schedule_feature_recompute(&ctx);
        assert!(app.pending_feature_recompute.is_none());
    }
}

#[cfg(test)]
mod coworker_desktop_tests{
    use super::*;
    use coworker_completion::Command;
    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn fit_review_runs_three_existing_checks_on_saved_fixture_without_mutating() {
        use mecha_application::clearance_selection::{saved_mesh_members,saved_mesh_pairs};
        use mecha_application::clearance::ClearanceTolerance;
        let path=PathBuf::from(std::env::var("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap()).join("assembly.json");
        let (doc,sha)=mecha_project::load_project_with_fingerprint(&path).unwrap();
        let before_file=std::fs::read(&path).unwrap();
        let mut app=MechaLabApp::default();
        app.session=DocumentSession::new_clean(doc.clone()).unwrap();
        app.current_file=Some(path.clone());
        app.current_file_sha256=Some(sha.clone());
        let revision=app.session.revision();
        let ids=doc.components.iter().filter(|c|c.geometry_asset_id.is_some()).map(|c|c.id).take(2).collect::<Vec<_>>();
        assert_eq!(ids.len(),2);
        let [a,b]=[ids[0],ids[1]];
        for asset in &doc.geometry_assets {
            let (metadata,object)=mecha_project::load_project_geometry_mesh(&path,asset.id).unwrap();
            app.viewport_mesh_cache.insert(asset.id,viewport::ViewportMesh::decode_with_budget(&metadata,&object.bytes,1).unwrap());
        }
        let typed=coworker_typed_command::parse(&format!("clearance @{a} to @{b} gap 10 m"),&app.session).unwrap().unwrap();
        assert!(app.apply_coworker_pair(typed)); // Force a warning on the small test assembly, not a recommended design gap.
        assert!(app.clearance.completed_report().is_none());
        let request=app.current_fit_request().unwrap();
        assert!(!app.measurement.open);
        app.current_file_sha256=Some("stale".into());
        assert!(!app.run_fit_review(&request,&egui::Context::default()));
        assert!(!app.measurement.open);
        app.current_file_sha256=Some(sha.clone());
        let ctx=egui::Context::default();
        assert!(app.run_fit_review(&request,&ctx));
        assert!(app.measurement.open&&app.clearance.open&&app.engineering_validation.open);
        let pending_summary=app.fit_run.as_ref().unwrap().report(&app.session,Some((&path,&sha)),&app.measurement,&app.clearance,&app.engineering_validation).unwrap();
        assert_eq!(serde_json::to_value(pending_summary).unwrap()["checks"][1]["state"],"pending");
        let deadline=std::time::Instant::now()+std::time::Duration::from_secs(15);
        while app.clearance.completed_report().is_none() && std::time::Instant::now()<deadline {
            app.clearance.poll();
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let expected_measure=mecha_application::live_measurement::measure_live(&app.session,a,Some(b),|id|app.viewport_mesh_cache.get(&id).map(viewport::ViewportMesh::measurement_bounds)).unwrap();
        assert_eq!(app.measurement.completed_report(),Some(&expected_measure));
        assert!(expected_measure.a.world_envelope.is_ok()&&expected_measure.b.as_ref().unwrap().world_envelope.is_ok());
        let groups=saved_mesh_pairs(&saved_mesh_members(&doc.components,a).unwrap(),&saved_mesh_members(&doc.components,b).unwrap()).unwrap();
        let expected_clearance=mecha_application::saved_clearance::assess_saved_mesh_clearance_at(&path,&groups,ClearanceTolerance::new(request.gap_mm/1000.).unwrap(),Some(&sha)).unwrap();
        assert_eq!(app.clearance.completed_report(),Some(&expected_clearance));
        let expected_validation=mecha_application::engineering_validation::build_engineering_validation_report(&doc,Default::default());
        assert_eq!(app.engineering_validation.completed_report(),Some(&expected_validation));
        let audit=app.fit_run.as_ref().unwrap();
        let summary=audit.report(&app.session,Some((&path,&sha)),&app.measurement,&app.clearance,&app.engineering_validation).unwrap();
        let value=serde_json::to_value(&summary).unwrap();
        assert_eq!(value["format"],"mechalab.coworker.fit-review.v1");
        assert_eq!(value["checks"][1]["details"]["pairs"],expected_clearance.findings.len());
        assert_eq!(value["checks"][2]["details"]["not_evaluated"],expected_validation.findings.iter().filter(|f|f.status==mecha_application::engineering_validation::ValidationStatus::NotEvaluated).count());
        assert_eq!(value["manifest_sha256"],sha);
        let finding=expected_clearance.findings.iter().find(|f|f.status!=mecha_application::clearance::BroadPhaseStatus::MinimumClearanceEstablished).expect("test gap must create a warning");
        let pair=finding.pair.ids();
        let target=coworker_fit_report::FocusTarget{token:audit.clearance_token,pair,selected:pair[0]};
        assert!(audit.focus_allowed(target,&app.session,Some((&path,&sha)),&app.measurement,&app.clearance,&app.engineering_validation));
        assert!(!audit.focus_allowed(coworker_fit_report::FocusTarget{selected:Uuid::new_v4(),..target},&app.session,Some((&path,&sha)),&app.measurement,&app.clearance,&app.engineering_validation));
        assert_eq!(value["warning_pairs"][0]["pair"],serde_json::to_value(pair).unwrap());
        assert!(audit.report(&app.session,Some((&path,"changed")), &app.measurement,&app.clearance,&app.engineering_validation).is_none());
        assert!(app.focus_fit_warning(target));
        assert_eq!(app.selected_component,Some(pair[0]));
        assert_eq!(app.fit_focus,Some(target));
        assert!(app.focus_fit_warning(coworker_fit_report::FocusTarget{selected:pair[1],..target}));
        assert_eq!(app.selected_component,Some(pair[1]));
        let mut output=ctx.run_ui(egui::RawInput{screen_rect:Some(egui::Rect::from_min_size(egui::Pos2::ZERO,egui::vec2(960.,640.))),..Default::default()},|ui|{
            egui::CentralPanel::default().show(ui,|ui|{
                app.viewport_scratch.fit_warning_pair=Some(pair);
                viewport::draw_with_scratch(ui,app.session.document(),&app.viewport_mesh_cache,&mut app.viewport_camera,&mut app.selected_component,&mut app.viewport_scratch);
            });
        });
        let primitives=ctx.tessellate(std::mem::take(&mut output.shapes),output.pixels_per_point);
        output.textures_delta.clear();
        for color in [egui::Color32::from_rgb(255,90,96),egui::Color32::from_rgb(255,184,74)] {
            assert!(primitives.iter().any(|p|match &p.primitive{egui::epaint::Primitive::Mesh(mesh)=>mesh.vertices.iter().any(|v|v.color==color),_=>false}),"warning bounds missing");
        }
        app.engineering_validation.run(&app.session);
        assert!(!app.fit_focus_allowed(target));
        assert!(!app.focus_fit_warning(target));
        assert!(app.fit_run.as_ref().unwrap().report(&app.session,Some((&path,&sha)),&app.measurement,&app.clearance,&app.engineering_validation).is_none());
        println!("FIT_REVIEW measurement_envelopes=2 clearance_pairs={} validation_findings={}",expected_clearance.findings.len(),expected_validation.findings.len());
        assert_eq!(app.session.document(),&doc);
        assert_eq!(app.session.revision(),revision);
        assert!(!app.session.is_dirty());
        assert_eq!(std::fs::read(&path).unwrap(),before_file);
        app.session=DocumentSession::new_clean(doc).unwrap();
        assert!(!app.run_fit_review(&request,&ctx));
    }

    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn fit_correction_rechecks_actual_meshes_and_undoes_on_copy() {
        use mecha_application::clearance::{ClearanceTolerance, BroadPhaseStatus, ClearancePair};
        let source=PathBuf::from(std::env::var("MECHALAB_DESKTOP_ARTICULATED_FIXTURE").unwrap()).join("assembly.json");
        let source_bytes=std::fs::read(&source).unwrap();
        let original=mecha_project::load_project(&source).unwrap();
        let asset=original.geometry_assets[0].clone();
        let root=std::env::temp_dir().join(format!("mechalab-correction-{}",Uuid::new_v4()));
        std::fs::create_dir_all(&root).unwrap();
        let path=root.join("assembly.json");
        let mut doc=mecha_domain::ProjectDocument::new("Correction test");
        let fixed=mecha_domain::Component::imported_part("Fixture",asset.id,mecha_domain::Transform::identity());
        let mut moving=mecha_domain::Component::imported_part("Loose occurrence",asset.id,mecha_domain::Transform::identity());
        let q=std::f64::consts::FRAC_1_SQRT_2;
        moving.transform.rotation_xyzw=[0.,0.,q,q];
        moving.transform.scale=[1.2,0.75,1.];
        let mut third=mecha_domain::Component::imported_part("Nearby obstacle",asset.id,mecha_domain::Transform::identity());
        third.transform.position_m=[0.4,0.4,0.4];
        let (a,b,c)=(moving.id,fixed.id,third.id);
        doc.geometry_assets.push(asset.clone());
        doc.components=vec![fixed,moving,third];
        mecha_project::save_project_with_assets_from(&path,&doc,&[],Some(&source)).unwrap();
        let before_file=std::fs::read(&path).unwrap();
        let (doc,sha)=mecha_project::load_project_with_fingerprint(&path).unwrap();
        let mut app=MechaLabApp::default();
        app.session=DocumentSession::new_clean(doc.clone()).unwrap();
        app.current_file=Some(path.clone());
        app.current_file_sha256=Some(sha.clone());
        let (metadata,object)=mecha_project::load_project_geometry_mesh(&path,asset.id).unwrap();
        app.viewport_mesh_cache.insert(asset.id,viewport::ViewportMesh::decode_with_budget(&metadata,&object.bytes,1).unwrap());
        assert!(app.clearance.prefill(&app.session,[Some(a),Some(b)]));
        app.clearance.set_test_gap_mm(2.);
        let ctx=egui::Context::default();
        let request=app.current_fit_request().unwrap();
        assert!(app.run_fit_review(&request,&ctx));
        let deadline=std::time::Instant::now()+std::time::Duration::from_secs(15);
        while app.clearance.completed_report().is_none() && std::time::Instant::now()<deadline {
            app.clearance.poll();
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let pair=ClearancePair::new(a,b).unwrap();
        let report=app.clearance.completed_report().unwrap();
        assert_eq!(report.findings[0].status,BroadPhaseStatus::PossibleInterference);
        let target=coworker_fit_report::FocusTarget{token:app.fit_run.as_ref().unwrap().clearance_token,pair:pair.ids(),selected:a};
        let revision=app.session.revision();
        assert!(app.suggest_fit_correction(target).is_ok());
        let preview=app.placement_editor.viewport_preview(&app.session,false).unwrap().clone();
        assert_eq!(preview.occurrences.len(),1);
        assert_eq!(app.session.document(),&doc);
        assert_eq!(app.session.revision(),revision);
        assert_eq!(std::fs::read(&path).unwrap(),before_file);
        let correction=mecha_application::clearance_correction::suggest_translation(&app.session,a,b,ClearanceTolerance::new(0.002).unwrap(),|id|app.viewport_mesh_cache.get(&id).map(viewport::ViewportMesh::measurement_bounds)).unwrap();
        assert_eq!(correction.checked_pairs,2);
        assert_eq!(correction.sweep.checked_pairs,2);
        assert_eq!(correction.sweep.start_warning_pairs,1);
        assert!(correction.sweep.new_or_worsened_pairs.is_empty());
        assert!(correction.closest_after_mm>=2.);
        assert!(mecha_application::clearance_correction::suggest_translation(&app.session,a,b,ClearanceTolerance::new(0.002).unwrap(),|_|None).is_err());
        // Actual existing placement command on the independent temporary copy, followed by
        // independent saved-mesh clearance across both destination pairs.
        let mut applied=DocumentSession::new_clean(doc.clone()).unwrap();
        let applied_correction=mecha_application::clearance_correction::suggest_translation(&applied,a,b,ClearanceTolerance::new(0.002).unwrap(),|id|app.viewport_mesh_cache.get(&id).map(viewport::ViewportMesh::measurement_bounds)).unwrap();
        assert!(mecha_application::component_placement::apply_translation(&mut applied,&applied_correction.draft,applied_correction.target_mm).unwrap());
        let after_path=root.join("after.json");
        mecha_project::save_project_with_assets_from(&after_path,applied.document(),&[],Some(&path)).unwrap();
        let checked=mecha_application::saved_clearance::assess_saved_mesh_clearance_at(&after_path,&[pair,ClearancePair::new(a,c).unwrap()],ClearanceTolerance::new(0.002).unwrap(),None).unwrap();
        assert!(checked.findings.iter().all(|f|f.status==BroadPhaseStatus::MinimumClearanceEstablished));
        let pair_gap=checked.findings.iter().find(|f|f.pair==pair).unwrap().aabb_separation_m*1000.;
        assert!((pair_gap-correction.pair_after_mm).abs()<1e-7);
        applied.undo(applied.revision()).unwrap();
        assert_eq!(applied.document(),&doc);
        // Exercise exactly the desktop Apply path, not just the core command.
        let outcome=app.placement_editor.apply_current(&mut app.session,false).unwrap();
        app.record_placement_outcome(outcome);
        assert!(app.session.is_dirty());
        assert_eq!(std::fs::read(&path).unwrap(),before_file);
        let review=app.applied_correction_review.as_ref().unwrap().current_result(&app.session).unwrap().as_ref().unwrap();
        assert_eq!(review.report,checked);
        assert_eq!(app.session.document(),mecha_project::load_project(&after_path).as_ref().unwrap());
        // Missing cache must not inherit the previous positive result.
        let review=app.applied_correction_review.as_mut().unwrap();
        review.recheck(&app.session,&HashMap::new());
        assert!(review.current_result(&app.session).unwrap().is_err());
        review.recheck(&app.session,&app.viewport_mesh_cache);
        assert_eq!(review.current_result(&app.session).unwrap().as_ref().unwrap().report,checked);
        let mut output=ctx.run_ui(egui::RawInput::default(),|ui|{
            egui::CentralPanel::default().show(ui,|ui|{
                assert!(!review.draw(ui,&app.session,false,&app.viewport_mesh_cache));
            });
        });
        output.textures_delta.clear();
        app.session.undo(app.session.revision()).unwrap();
        assert!(review.current_result(&app.session).is_none());
        assert_eq!(app.session.document(),&doc);
        // Explicitly edited draft still rechecks but must report actual overlap.
        app.session=DocumentSession::new_clean(doc.clone()).unwrap();
        assert!(app.clearance.prefill(&app.session,[Some(a),Some(b)]));
        let request=app.current_fit_request().unwrap();
        assert!(app.run_fit_review(&request,&ctx));
        let deadline=std::time::Instant::now()+std::time::Duration::from_secs(15);
        while app.clearance.completed_report().is_none() && std::time::Instant::now()<deadline {
            app.clearance.poll();
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let new_target=coworker_fit_report::FocusTarget{token:app.fit_run.as_ref().unwrap().clearance_token,..target};
        assert!(app.suggest_fit_correction(new_target).is_ok());
        app.placement_editor.set_test_target_mm([0.,0.,1.]);
        let outcome=app.placement_editor.apply_current(&mut app.session,false).unwrap();
        app.record_placement_outcome(outcome);
        let edited=app.applied_correction_review.as_ref().unwrap().current_result(&app.session).unwrap().as_ref().unwrap();
        assert!(edited.report.findings.iter().any(|f|f.pair==pair&&f.status==BroadPhaseStatus::PossibleInterference));
        app.session.undo(app.session.revision()).unwrap();
        assert!(app.applied_correction_review.as_ref().unwrap().current_result(&app.session).is_none());

        app.engineering_validation.run(&app.session);
        app.invalidate_stale_fit_correction();
        assert!(app.placement_editor.viewport_preview(&app.session,false).is_none());
        assert!(app.suggest_fit_correction(target).is_err());
        assert_eq!(std::fs::read(&path).unwrap(),before_file);
        assert_eq!(std::fs::read(&source).unwrap(),source_bytes);
        let protected=DocumentSession::new_clean(original.clone()).unwrap();
        let body=original.bodies[0].component_id;
        assert!(mecha_application::clearance_correction::suggest_translation(&protected,body,original.bodies[1].component_id,ClearanceTolerance::new(0.002).unwrap(),|_|None).unwrap_err().contains("loose root"));
        println!("CORRECTION delta_mm={:?} pair_gap_mm={:.6} checked_pairs={} closest_mm={:.6}",correction.delta_mm,pair_gap,checked.findings.len(),correction.closest_after_mm);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn workflow_step_opens_only_available_workbench_without_edits() {
        let mut app = MechaLabApp::default();
        let before = app.session.document().clone();
        let revision = app.session.revision();
        assert!(!app.open_workflow_step(Command::Clearance));
        assert!(!app.open_workflow_step(Command::Extrude));
        assert!(app.open_workflow_step(Command::Sketch));
        assert!(app.show_sketch_workbench);
        assert_eq!(app.session.document(), &before);
        assert_eq!(app.session.revision(), revision);
        app.busy = true;
        assert!(!app.open_workflow_step(Command::Kinematics));
    }

    #[test]
    fn typed_pair_prefill_preserves_document_and_rejects_stale_or_unsaved_clearance(){
        let mut app=MechaLabApp::default();
        let mut doc=mecha_domain::ProjectDocument::new("Parts");
        doc.components=vec![mecha_domain::Component::placeholder("A"),mecha_domain::Component::placeholder("B")];
        app.session=DocumentSession::new_clean(doc.clone()).unwrap();
        let draft=coworker_parameters::PairDraft{
            command:Command::Measure,session:app.session.session_id(),revision:app.session.revision(),
            parts:[Some(doc.components[0].id),Some(doc.components[1].id)],gap_mm:None
        };
        assert!(app.apply_coworker_pair(draft));
        assert!(app.measurement.open);
        assert_eq!(app.measurement.draft_parts(),draft.parts);
        let clearance=coworker_typed_command::parse("clearance \"A\" to \"B\" gap 0.1 in",&app.session).unwrap().unwrap();
        assert!(!app.apply_coworker_pair(clearance));
        assert_eq!(app.clearance.draft_parts(),[None,None]);
        app.current_file=Some(std::path::PathBuf::from("fixture.json"));
        app.current_file_sha256=Some("test-fingerprint".into());
        assert!(app.apply_coworker_pair(clearance));
        assert!(app.clearance.open);
        assert_eq!(app.clearance.draft_parts(),draft.parts);
        let request=app.current_fit_request().unwrap();
        assert_eq!(request.selected,[doc.components[0].id,doc.components[1].id]);
        assert!((request.gap_mm-2.54).abs()<1e-12);
        assert!(app.clearance.completed_report().is_none());
        let invalid=coworker_parameters::PairDraft{gap_mm:Some(f64::NAN),..clearance};
        assert!(!app.apply_coworker_pair(invalid));
        assert_eq!(app.current_fit_request().unwrap(),request);
        assert_eq!(app.session.document(),&doc);
        assert_eq!(app.session.revision(),draft.revision);
        assert!(!app.session.is_dirty());
        app.session=DocumentSession::new_clean(doc.clone()).unwrap();
        assert!(!app.apply_coworker_pair(draft));
        app.busy=true;
        assert!(!app.apply_coworker_pair(coworker_parameters::PairDraft{session:app.session.session_id(),..draft}));
    }
    #[test]
    fn autocomplete_opens_existing_workbench_without_document_edit(){
        let mut app=MechaLabApp::default();
        let before=app.session.document().clone();
        let rev=app.session.revision();
        assert!(!app.open_coworker_command(Command::Measure));
        assert!(!app.open_coworker_command(Command::Urdf));
        assert!(app.open_coworker_command(Command::Sketch));
        assert!(app.show_sketch_workbench);
        assert_eq!(app.session.revision(),rev);
        assert_eq!(app.session.document(),&before);
        app.busy=true;
        assert!(!app.open_coworker_command(Command::Kinematics));
        assert!(!app.show_kinematics_workbench);
        assert_eq!(app.session.document(),&before);
    }
}

#[cfg(test)]
mod four_bar_timeline_tests {
    use super::*;

    #[test]
    fn playback_caps_suspended_frames_and_stops_at_the_end() {
        let now = std::time::Instant::now();
        let mut timeline = FourBarTimeline {
            duration_s: 0.2,
            playing_since: Some(now),
            ..Default::default()
        };
        timeline.tick(now + Duration::from_secs(30));
        assert!((timeline.time_s - 0.1).abs() < f64::EPSILON);
        timeline.tick(now + Duration::from_secs(31));
        assert!((timeline.time_s - 0.2).abs() < f64::EPSILON);
        assert!(timeline.playing_since.is_none());
        timeline.duration_s = f64::NAN;
        timeline.playing_since = Some(now);
        timeline.tick(now + Duration::from_secs(32));
        assert!(timeline.playing_since.is_none());
    }
}
