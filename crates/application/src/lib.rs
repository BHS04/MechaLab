//! Protocol-neutral application services for the active engineering document.
//!
//! The desktop and future external adapters must use this command path rather
//! than mutating project records directly. A session is the single in-memory
//! writer for one open project document.

pub use mecha_geometry as geometry;
#[cfg(feature = "truck-kernel")]
pub use mecha_geometry_truck::TruckKernel;

pub mod clearance;
pub mod clearance_selection;
pub mod component_inspection;
pub mod component_duplicate;
pub mod pattern_fit;
pub mod component_placement;
pub mod clearance_correction;
pub mod component_removal;
pub mod component_grouping;
pub mod urdf_export;
pub mod urdf_visuals;
pub mod live_measurement;
pub mod engineering_validation;
pub mod extrude_feature;
pub mod feature_graph;
pub mod feature_recompute;
pub mod geometry_query;
pub mod native_topology;
pub mod geometry_snap;
pub mod inert_visual_glb;
pub mod kinematics;
pub mod mechasim_replay;
pub mod motion_rehearsal;
#[cfg(feature = "physics-3d")]
pub mod native_3d;
#[cfg(feature = "physics-3d")]
pub mod native_assembly;
pub mod pocket_feature;
#[cfg(feature = "physics-3d")]
pub mod position_timeline;
pub mod reconcile;
pub mod rover_visual_export;
pub mod saved_clearance;
pub mod saved_four_bar;
#[cfg(feature = "rover-bench")]
pub mod saved_rover_bench;
pub mod sketch;
pub mod sketch_dependency;
pub mod sketch_placement;

#[cfg(feature = "occt-solid-poc")]
mod sketch_prism;
pub mod sketch_profile;
pub mod sketch_solver;
pub mod workplane;

pub use extrude_feature::{
    ExtrudeFeatureCreateError, ExtrudeFeatureEvaluationError, create_extrude_feature,
    evaluate_extrude, evaluate_extrude_on_plane,
};
pub use feature_graph::{FeatureEvaluationPlan, FeatureGraphError};
pub use feature_recompute::{
    FEATURE_EVALUATOR_VERSION, FeatureEvaluationError, FeatureEvaluationOutput,
    FeatureEvaluationSnapshot, FeatureFingerprintContext, FeatureFingerprintError,
    FeatureOccurrencePlacement, FeaturePublicationError, FeatureRecomputeAction,
    FeatureRecomputeCoordinator, FeatureRecomputePlanningError, FeatureRecomputeTicket,
    FeatureResultPublication, StagedFeatureResult, compute_feature_fingerprint,
    evaluate_feature_snapshot, next_feature_recompute_action, publish_feature_results,
    publish_feature_results_with_placements, publish_staged_feature_result,
    stage_feature_evaluation_output,
};
pub use geometry_query::{
    CoaxialCandidateTolerance, CoaxialCylindricalCandidate, CylindricalFeatureOccurrence,
    CylindricalFeatureQuery, CylindricalFeatureSkipReason, GeometryQueryError,
    SkippedCylindricalFeature, find_coaxial_cylindrical_candidates,
    query_project_cylindrical_features,
};
pub use geometry_snap::{
    SnapCandidate, SnapFeatureKind, SnapFeatureMask, SnapQueryAccumulator, SnapQuerySettings,
    SnapTriangle, query_geometry_snap,
};
pub use kinematics::{
    MatingFrameCorrectionApplyError, MatingFrameCorrectionError, MatingFrameCorrectionJointImpact,
    MatingFrameCorrectionProposal, ProjectJointMatingFrameReport, ProjectKinematicsError,
    analyze_project_mobility, apply_mating_frame_correction, preview_mating_frame_correction,
    validate_project_mating_frames,
};
pub use pocket_feature::{
    PocketEvaluationError, create_pocket_feature, evaluate_pocket, evaluate_pocket_on_plane,
    subtract_pocket_volume,
};
pub use reconcile::{
    ImportDetachmentCandidate, ImportLineageApproval, OccurrenceDecision, ReconciliationAction,
    ReconciliationApplyResult, ReconciliationDisposition, ReconciliationEntry, ReconciliationError,
    ReconciliationPreview, ReconciliationTarget, ReconciliationTolerance, UnresolvedReason,
    apply_reconciliation_preview, apply_reconciliation_preview_with_lineage,
    build_import_detachment_preview, build_reconciliation_preview,
};
pub use sketch::{
    SketchBounds, SketchConstraintResidual, SketchQueryError, SketchQueryTolerance,
    SketchResidualUnit, evaluate_sketch_constraint, hit_test_sketch_entities,
    resolve_sketch_point_reference, sketch_drag_translation_delta, sketch_entity_bounds,
    sketch_entity_is_fixed, sketch_translation_group,
};
pub use sketch_dependency::{
    SketchConstraintComponent, SketchDependencyError, partition_sketch_constraints,
};
pub use sketch_placement::{ResolvedSketchPlane, RigidTransform, SketchPlacementError};
#[cfg(feature = "occt-solid-poc")]
pub use sketch_prism::{SketchPrismError, SketchPrismPreview, create_sketch_prism_with_occt};
pub use sketch_profile::{
    OrientedProfileEdge, ProfileIntersectionKind, ProfileLoopOrientation, ProfileLoopRole,
    SketchProfileAnalysis, SketchProfileDiagnostic, SketchProfileError, SketchProfileLoop,
    SketchProfileTolerance, analyze_sketch_profiles,
};
pub use sketch_solver::{
    SketchSessionSolveError, SketchSolveError, SketchSolvePreview, SketchSolveResidual,
    SketchSolveResult, SketchSolveSettings, SketchSolveStatus, SketchTranslationGeometryPreview,
    SketchTranslationPreview, apply_session_sketch_solve, preview_session_sketch_solve,
    preview_sketch_translation, preview_sketch_translation_geometry, solve_sketch,
};
pub use workplane::{WorkplaneFrame, WorkplaneIntersection, snap_workplane_coordinates};

use mecha_domain::{
    AssemblyBody, AssemblyJoint, Component, ExtrudeFeature, ExtrudeFeatureState,
    GeneratedGeometryAsset, GeneratedGeometryProvenance, GeometryAsset, ImportEntityKind,
    ImportLineage, ProjectDocument, ReferenceFrame, Sketch, SketchConstraint, SketchEntity,
    Transform,
};
use mecha_project::{ProjectError, validate_project};
use std::collections::{HashMap, HashSet};
use thiserror::Error;
use uuid::Uuid;

/// Maximum number of in-memory document commands retained for undo/redo.
pub const MAX_HISTORY_ENTRIES: usize = 256;

/// A validated mutation that can be applied to a DocumentSession.
///
/// Component insertion/removal preserves array order. The optional insertion
/// index is primarily used by inverse commands so undo restores the original
/// presentation order.
#[derive(Clone, Debug, PartialEq)]
pub enum DocumentCommand {
    RenameProject {
        name: String,
    },
    AddComponent {
        component: Component,
        index: Option<usize>,
    },
    RemoveComponent {
        component_id: Uuid,
    },
    RenameComponent {
        component_id: Uuid,
        name: String,
    },
    SetComponentTransform {
        component_id: Uuid,
        transform: Transform,
    },
    /// Insert or remove an unbound identity-transform parent frame; keeps local and world placement.
    SetIdentityGroupParent {
        component_id: Uuid,
        parent_component_id: Option<Uuid>,
    },
    /// Register an immutable generated or imported geometry asset.
    AddGeometryAsset {
        asset: Box<GeometryAsset>,
        index: Option<usize>,
    },
    /// Remove an unreferenced geometry asset; retained in history for undo.
    RemoveGeometryAsset {
        asset_id: Uuid,
    },
    /// Register an immutable feature-generated geometry asset.
    AddGeneratedGeometryAsset {
        asset: Box<GeneratedGeometryAsset>,
        index: Option<usize>,
    },
    /// Remove an unreferenced generated geometry asset; retained for undo.
    RemoveGeneratedGeometryAsset {
        asset_id: Uuid,
    },
    /// Replace a component's geometry and placement as one undoable operation.
    ///
    /// When `asset` is `Some`, the asset record is added by this command.
    /// When it is `None`, `component.geometry_asset_id` must already resolve
    /// in the candidate document (for sharing one staged asset across parts).
    SetComponentGeometry {
        component: Box<Component>,
        asset: Option<Box<GeometryAsset>>,
    },
    ImportGeometry {
        component: Box<Component>,
        asset: Option<Box<GeometryAsset>>,
        body: Box<AssemblyBody>,
        reference_frame: Box<ReferenceFrame>,
        index: Option<usize>,
    },
    RemoveImportedGeometry {
        component_id: Uuid,
    },
    AddAssemblyBody {
        body: AssemblyBody,
    },
    RemoveAssemblyBody {
        body_id: Uuid,
    },
    SetAssemblyBodyGrounded {
        body_id: Uuid,
        grounded: bool,
    },
    AddReferenceFrame {
        frame: ReferenceFrame,
    },
    RemoveReferenceFrame {
        frame_id: Uuid,
    },
    AddAssemblyJoint {
        joint: AssemblyJoint,
    },
    RemoveAssemblyJoint {
        joint_id: Uuid,
    },
    /// Add a persistent sketch, preserving its insertion index for undo.
    AddSketch {
        sketch: Box<Sketch>,
        index: Option<usize>,
    },
    /// Replace a sketch document as one atomic, undoable edit.
    UpdateSketch {
        sketch: Box<Sketch>,
    },
    /// Internal inverse for an UpdateSketch operation; restores both the source
    /// sketch and the exact prior dependent-feature states in one history step.
    RestoreSketchAndFeatures {
        sketch: Box<Sketch>,
        features: Vec<ExtrudeFeature>,
    },
    /// Remove a sketch while retaining its complete record for undo.
    RemoveSketch {
        sketch_id: Uuid,
    },
    /// Insert one native sketch entity at a stable array position.
    AddSketchEntity {
        sketch_id: Uuid,
        entity: Box<SketchEntity>,
        index: Option<usize>,
    },
    /// Replace an entity while preserving its persistent identity.
    UpdateSketchEntity {
        sketch_id: Uuid,
        entity_id: Uuid,
        entity: Box<SketchEntity>,
    },
    /// Remove one entity; referencing constraints must be removed in the same transaction.
    RemoveSketchEntity {
        sketch_id: Uuid,
        entity_id: Uuid,
    },
    /// Insert one geometric or dimensional constraint.
    AddSketchConstraint {
        sketch_id: Uuid,
        constraint: Box<SketchConstraint>,
        index: Option<usize>,
    },
    /// Replace one constraint while preserving its persistent identity.
    UpdateSketchConstraint {
        sketch_id: Uuid,
        constraint_id: Uuid,
        constraint: Box<SketchConstraint>,
    },
    /// Remove one persistent sketch constraint.
    RemoveSketchConstraint {
        sketch_id: Uuid,
        constraint_id: Uuid,
    },
    /// Add a persistent extrusion feature, preserving its insertion index for undo.
    AddExtrudeFeature {
        feature: Box<ExtrudeFeature>,
        index: Option<usize>,
    },
    /// Replace a persistent extrusion feature while preserving its identity.
    UpdateExtrudeFeature {
        feature: Box<ExtrudeFeature>,
    },
    /// Remove a persistent extrusion feature while retaining it for undo.
    RemoveExtrudeFeature {
        feature_id: Uuid,
    },
    /// Register provenance for an immutable feature-generated result. This
    /// command is intended to share an execute_batch transaction with the
    /// feature result and geometry asset updates.
    AddGeneratedGeometryProvenance {
        provenance: Box<GeneratedGeometryProvenance>,
        index: Option<usize>,
    },
    /// Remove generated provenance while retaining it for undo.
    RemoveGeneratedGeometryProvenance {
        geometry_asset_id: Uuid,
    },
    /// Register an approved source-import lineage as part of the same undoable
    /// transaction as the imported component/asset records.
    AddImportLineage {
        lineage: Box<ImportLineage>,
        index: Option<usize>,
    },
    /// Replace a lineage snapshot after an explicit reconciliation approval.
    UpdateImportLineage {
        lineage: Box<ImportLineage>,
    },
    /// Detach source provenance while leaving its project geometry/components intact.
    RemoveImportLineage {
        lineage_id: Uuid,
    },
}

impl DocumentCommand {
    fn label(&self) -> &'static str {
        match self {
            Self::RenameProject { .. } => "Rename project",
            Self::AddComponent { .. } => "Add component",
            Self::RemoveComponent { .. } => "Remove component",
            Self::RenameComponent { .. } => "Rename component",
            Self::SetComponentTransform { .. } => "Set component transform",
            Self::SetIdentityGroupParent { .. } => "Group occurrence",
            Self::AddGeometryAsset { .. } => "Register geometry asset",
            Self::RemoveGeometryAsset { .. } => "Remove geometry asset",
            Self::AddGeneratedGeometryAsset { .. } => "Register generated geometry asset",
            Self::RemoveGeneratedGeometryAsset { .. } => "Remove generated geometry asset",
            Self::SetComponentGeometry { .. } => "Replace component geometry",
            Self::ImportGeometry { .. } => "Import geometry",
            Self::RemoveImportedGeometry { .. } => "Remove imported geometry",
            Self::AddAssemblyBody { .. } => "Add assembly body",
            Self::RemoveAssemblyBody { .. } => "Remove assembly body",
            Self::SetAssemblyBodyGrounded { .. } => "Set grounded body",
            Self::AddReferenceFrame { .. } => "Add reference frame",
            Self::RemoveReferenceFrame { .. } => "Remove reference frame",
            Self::AddAssemblyJoint { .. } => "Add assembly joint",
            Self::RemoveAssemblyJoint { .. } => "Remove assembly joint",
            Self::AddSketch { .. } => "Create sketch",
            Self::UpdateSketch { .. } => "Edit sketch",
            Self::RestoreSketchAndFeatures { .. } => "Restore sketch and dependent features",
            Self::RemoveSketch { .. } => "Remove sketch",
            Self::AddSketchEntity { .. } => "Add sketch entity",
            Self::UpdateSketchEntity { .. } => "Edit sketch entity",
            Self::RemoveSketchEntity { .. } => "Remove sketch entity",
            Self::AddSketchConstraint { .. } => "Add sketch constraint",
            Self::UpdateSketchConstraint { .. } => "Edit sketch constraint",
            Self::RemoveSketchConstraint { .. } => "Remove sketch constraint",
            Self::AddExtrudeFeature { .. } => "Create extrude feature",
            Self::UpdateExtrudeFeature { .. } => "Edit extrude feature",
            Self::RemoveExtrudeFeature { .. } => "Remove extrude feature",
            Self::AddGeneratedGeometryProvenance { .. } => "Register generated geometry provenance",
            Self::RemoveGeneratedGeometryProvenance { .. } => {
                "Remove generated geometry provenance"
            }
            Self::AddImportLineage { .. } => "Register import lineage",
            Self::UpdateImportLineage { .. } => "Update import lineage",
            Self::RemoveImportLineage { .. } => "Detach import lineage",
        }
    }
}

/// A receipt for a committed document operation.
///
/// Revision is monotonically increasing within a session. Undo and redo also
/// advance it, because they are new state transitions for readers holding an
/// earlier snapshot.
#[derive(Clone, Debug, PartialEq)]
pub struct CommandReceipt {
    pub revision: u64,
    pub command: String,
    pub affected_ids: Vec<Uuid>,
    pub changed: bool,
    pub dirty: bool,
}

/// An immutable, owned snapshot suitable for background I/O or read-only
/// consumers. Its session and logical state identifiers remain private so a
/// caller cannot fabricate a valid save point.
#[derive(Clone, Debug)]
pub struct DocumentSnapshot {
    document: ProjectDocument,
    revision: u64,
    session_id: Uuid,
    state_id: u64,
}

impl DocumentSnapshot {
    #[must_use]
    pub const fn document(&self) -> &ProjectDocument {
        &self.document
    }

    #[must_use]
    pub const fn revision(&self) -> u64 {
        self.revision
    }
}

#[derive(Debug, Error)]
pub enum SessionError {
    #[error("The document revision is stale: expected {expected}, current revision is {actual}")]
    StaleRevision { expected: u64, actual: u64 },
    #[error("There is no document command to undo")]
    NothingToUndo,
    #[error("There is no document command to redo")]
    NothingToRedo,
    #[error("Component {0} does not exist in the active document")]
    ComponentNotFound(Uuid),
    #[error("Insertion index {index} is outside the component list (length {length})")]
    InvalidInsertionIndex { index: usize, length: usize },
    #[error("The save snapshot belongs to a different document session")]
    ForeignSnapshot,
    #[error("The document revision counter is exhausted")]
    RevisionExhausted,
    #[error("The document state identifier counter is exhausted")]
    StateIdExhausted,
    #[error("Document history invariant failed: {0}")]
    HistoryInvariant(&'static str),
    #[error(transparent)]
    Project(#[from] ProjectError),
}

#[derive(Clone, Debug)]
struct HistoryEntry {
    prior_features: Vec<ExtrudeFeature>,
    forward: Vec<DocumentCommand>,
    inverse: Vec<DocumentCommand>,
    label: String,
    affected_ids: Vec<Uuid>,
    before_state_id: u64,
    after_state_id: u64,
}

struct AppliedCommand {
    inverse: DocumentCommand,
    affected_ids: Vec<Uuid>,
}

/// Owns the active project document and its validated mutation history.
///
/// Create one session per opened document. The desktop is currently the sole
/// owner of its session; future integrations should submit commands through
/// the same API and supply the revision they observed.
#[derive(Debug)]
pub struct DocumentSession {
    session_id: Uuid,
    document: ProjectDocument,
    revision: u64,
    current_state_id: u64,
    next_state_id: u64,
    saved_state_id: Option<u64>,
    undo_stack: Vec<HistoryEntry>,
    redo_stack: Vec<HistoryEntry>,
}

impl DocumentSession {
    #[must_use]
    pub const fn session_id(&self) -> Uuid {
        self.session_id
    }

    /// Create a session for a document that has not yet been saved.
    pub fn new_unsaved(document: ProjectDocument) -> Result<Self, SessionError> {
        Self::new(document, None)
    }

    /// Create a session for a document that has already been loaded or saved.
    pub fn new_clean(document: ProjectDocument) -> Result<Self, SessionError> {
        Self::new(document, Some(0))
    }

    fn new(document: ProjectDocument, saved_state_id: Option<u64>) -> Result<Self, SessionError> {
        validate_project(&document)?;

        Ok(Self {
            session_id: Uuid::new_v4(),
            document,
            revision: 0,
            current_state_id: 0,
            next_state_id: 1,
            saved_state_id,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        })
    }

    #[must_use]
    pub const fn document(&self) -> &ProjectDocument {
        &self.document
    }

    #[must_use]
    pub const fn revision(&self) -> u64 {
        self.revision
    }

    #[must_use]
    pub fn is_dirty(&self) -> bool {
        self.saved_state_id != Some(self.current_state_id)
    }

    #[must_use]
    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    #[must_use]
    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    /// Return an owned immutable document snapshot.
    #[must_use]
    pub fn snapshot(&self) -> DocumentSnapshot {
        DocumentSnapshot {
            document: self.document.clone(),
            revision: self.revision,
            session_id: self.session_id,
            state_id: self.current_state_id,
        }
    }

    /// Mark exactly the snapshot written by a successful save operation.
    ///
    /// The snapshot may be older than the current revision if edits were
    /// allowed while I/O was in progress. In that case the session remains
    /// dirty, because its current logical state differs from the saved state.
    pub fn mark_saved(&mut self, snapshot: &DocumentSnapshot) -> Result<(), SessionError> {
        if snapshot.session_id != self.session_id {
            return Err(SessionError::ForeignSnapshot);
        }

        self.saved_state_id = Some(snapshot.state_id);
        Ok(())
    }

    /// Execute one validated document command as an atomic transaction.
    ///
    /// The caller must provide the revision it observed. A stale command is
    /// rejected before the document or history is changed.
    pub fn execute(
        &mut self,
        command: DocumentCommand,
        expected_revision: u64,
    ) -> Result<CommandReceipt, SessionError> {
        self.execute_batch(vec![command], expected_revision)
    }

    /// Execute several commands as one atomic transaction and one history step.
    ///
    /// All commands use the same observed revision. The candidate document is
    /// validated after the full batch; if any command or final validation fails,
    /// no command in the batch is committed.
    pub fn execute_batch(
        &mut self,
        commands: Vec<DocumentCommand>,
        expected_revision: u64,
    ) -> Result<CommandReceipt, SessionError> {
        self.check_revision(expected_revision)?;

        let label = match commands.as_slice() {
            [] => "Empty transaction".to_owned(),
            [command] => command.label().to_owned(),
            _ => format!("Transaction ({} commands)", commands.len()),
        };

        let mut candidate = self.document.clone();
        let mut inverse_commands = Vec::with_capacity(commands.len());
        let mut affected_ids = Vec::new();

        for command in &commands {
            let applied = apply_command(&mut candidate, command)?;
            inverse_commands.push(applied.inverse);
            for affected_id in applied.affected_ids {
                if !affected_ids.contains(&affected_id) {
                    affected_ids.push(affected_id);
                }
            }
        }

        validate_project(&candidate)?;

        if candidate == self.document {
            return Ok(self.receipt(label, affected_ids, false));
        }

        let next_revision = self.next_revision()?;
        let after_state_id = self.next_state_id;
        let following_state_id = after_state_id
            .checked_add(1)
            .ok_or(SessionError::StateIdExhausted)?;
        inverse_commands.reverse();

        // Inverse commands run in reverse dependency order. Restoring an
        // upstream result can otherwise mark an already restored cut stale.
        let current: HashMap<_, _> = candidate
            .extrude_features
            .iter()
            .map(|item| (item.id, item))
            .collect();
        let prior_features = self
            .document
            .extrude_features
            .iter()
            .filter(|item| current.get(&item.id).is_some_and(|next| next != item))
            .cloned()
            .collect();
        let entry = HistoryEntry {
            prior_features,
            forward: commands,
            inverse: inverse_commands,
            label: label.clone(),
            affected_ids: affected_ids.clone(),
            before_state_id: self.current_state_id,
            after_state_id,
        };

        self.document = candidate;
        self.revision = next_revision;
        self.current_state_id = after_state_id;
        self.next_state_id = following_state_id;
        self.undo_stack.push(entry);
        if self.undo_stack.len() > MAX_HISTORY_ENTRIES {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();

        Ok(self.receipt(label, affected_ids, true))
    }

    /// Undo the latest committed command as a new revision.
    pub fn undo(&mut self, expected_revision: u64) -> Result<CommandReceipt, SessionError> {
        self.check_revision(expected_revision)?;
        let entry = self
            .undo_stack
            .last()
            .cloned()
            .ok_or(SessionError::NothingToUndo)?;

        let mut candidate = self.document.clone();
        for command in &entry.inverse {
            apply_command(&mut candidate, command)?;
        }
        for previous in &entry.prior_features {
            if let Some(item) = candidate
                .extrude_features
                .iter_mut()
                .find(|item| item.id == previous.id)
            {
                item.clone_from(previous);
            }
        }
        validate_project(&candidate)?;

        if candidate == self.document {
            return Err(SessionError::HistoryInvariant(
                "undo command produced no document change",
            ));
        }

        let next_revision = self.next_revision()?;
        self.undo_stack.pop();
        self.redo_stack.push(entry.clone());
        self.document = candidate;
        self.revision = next_revision;
        self.current_state_id = entry.before_state_id;

        Ok(self.receipt(format!("Undo: {}", entry.label), entry.affected_ids, true))
    }

    /// Redo the latest undone command as a new revision.
    pub fn redo(&mut self, expected_revision: u64) -> Result<CommandReceipt, SessionError> {
        self.check_revision(expected_revision)?;
        let entry = self
            .redo_stack
            .last()
            .cloned()
            .ok_or(SessionError::NothingToRedo)?;

        let mut candidate = self.document.clone();
        for command in &entry.forward {
            apply_command(&mut candidate, command)?;
        }
        validate_project(&candidate)?;

        if candidate == self.document {
            return Err(SessionError::HistoryInvariant(
                "redo command produced no document change",
            ));
        }

        let next_revision = self.next_revision()?;
        self.redo_stack.pop();
        self.undo_stack.push(entry.clone());
        if self.undo_stack.len() > MAX_HISTORY_ENTRIES {
            self.undo_stack.remove(0);
        }
        self.document = candidate;
        self.revision = next_revision;
        self.current_state_id = entry.after_state_id;

        Ok(self.receipt(format!("Redo: {}", entry.label), entry.affected_ids, true))
    }

    fn check_revision(&self, expected_revision: u64) -> Result<(), SessionError> {
        if expected_revision != self.revision {
            return Err(SessionError::StaleRevision {
                expected: expected_revision,
                actual: self.revision,
            });
        }
        Ok(())
    }

    fn next_revision(&self) -> Result<u64, SessionError> {
        self.revision
            .checked_add(1)
            .ok_or(SessionError::RevisionExhausted)
    }

    fn receipt(
        &self,
        command: impl Into<String>,
        affected_ids: Vec<Uuid>,
        changed: bool,
    ) -> CommandReceipt {
        CommandReceipt {
            revision: self.revision,
            command: command.into(),
            affected_ids,
            changed,
            dirty: self.is_dirty(),
        }
    }
}

/// Commit a reviewed import approval and its document mutations as one
/// revision-checked transaction. A new lineage starts at approval revision 1;
/// an existing lineage must advance by exactly one revision. This is the
/// application boundary for saving reconciliation decisions.
pub fn commit_import_approval(
    session: &mut DocumentSession,
    expected_revision: u64,
    mut commands: Vec<DocumentCommand>,
    lineage: ImportLineage,
    detached_component_ids: &[Uuid],
) -> Result<CommandReceipt, SessionError> {
    if expected_revision != session.revision() {
        return Err(SessionError::StaleRevision {
            expected: expected_revision,
            actual: session.revision(),
        });
    }
    if commands.iter().any(|command| {
        matches!(
            command,
            DocumentCommand::AddImportLineage { .. }
                | DocumentCommand::UpdateImportLineage { .. }
                | DocumentCommand::RemoveImportLineage { .. }
        )
    }) {
        return Err(ProjectError::InvalidProject(
            "import approval commands must not mutate lineage records directly".to_owned(),
        )
        .into());
    }

    let existing = session
        .document()
        .import_lineages
        .iter()
        .find(|current| current.id == lineage.id);
    let lineage_command = match existing {
        Some(current) => {
            if lineage.identity_namespace != current.identity_namespace
                || lineage.identity_contract_version != current.identity_contract_version
                || lineage.identity_stability != current.identity_stability
            {
                return Err(ProjectError::InvalidProject(format!(
                    "import lineage {} identity namespace and contract must remain unchanged; create a new lineage to change source identity semantics",
                    lineage.id
                ))
                .into());
            }
            let next_revision = current.approved_revision.checked_add(1).ok_or_else(|| {
                ProjectError::InvalidProject(format!(
                    "import lineage {} approval revision is exhausted",
                    lineage.id
                ))
            })?;
            if lineage.approved_revision != next_revision {
                return Err(ProjectError::InvalidProject(format!(
                    "import lineage {} must advance from approval revision {} to {}",
                    lineage.id, current.approved_revision, next_revision
                ))
                .into());
            }
            let previous_component_ids: HashSet<Uuid> = current
                .mappings
                .iter()
                .filter(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence)
                .map(|mapping| {
                    mapping.component_id.ok_or_else(|| {
                        ProjectError::InvalidProject(format!(
                            "import lineage {} contains an occurrence without a component target",
                            lineage.id
                        ))
                    })
                })
                .collect::<Result<_, _>>()?;
            let next_component_ids: HashSet<Uuid> = lineage
                .mappings
                .iter()
                .filter(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence)
                .filter_map(|mapping| mapping.component_id)
                .collect();
            let mut detached_ids = HashSet::new();
            for component_id in detached_component_ids {
                if !detached_ids.insert(*component_id) {
                    return Err(ProjectError::InvalidProject(format!(
                        "component {} appears more than once in the detach approval",
                        component_id
                    ))
                    .into());
                }
                if !previous_component_ids.contains(component_id) {
                    return Err(ProjectError::InvalidProject(format!(
                        "component {} is not owned by import lineage {} and cannot be detached from it",
                        component_id, lineage.id
                    ))
                    .into());
                }
                if next_component_ids.contains(component_id) {
                    return Err(ProjectError::InvalidProject(format!(
                        "component {} cannot be both retained and detached by import lineage {}",
                        component_id, lineage.id
                    ))
                    .into());
                }
                let document = session.document();
                let mut detached_tree_component_ids = HashSet::from([*component_id]);
                loop {
                    let previous_len = detached_tree_component_ids.len();
                    for component in &document.components {
                        if component.parent_component_id.is_some_and(|parent_id| {
                            detached_tree_component_ids.contains(&parent_id)
                        }) {
                            detached_tree_component_ids.insert(component.id);
                        }
                    }
                    if detached_tree_component_ids.len() == previous_len {
                        break;
                    }
                }

                let body_ids: HashSet<Uuid> = document
                    .bodies
                    .iter()
                    .filter(|body| detached_tree_component_ids.contains(&body.component_id))
                    .map(|body| body.id)
                    .collect();
                let frame_ids: HashSet<Uuid> = document
                    .reference_frames
                    .iter()
                    .filter(|frame| body_ids.contains(&frame.body_id))
                    .map(|frame| frame.id)
                    .collect();
                let joint_ids: HashSet<Uuid> = document
                    .joints
                    .iter()
                    .filter(|joint| {
                        body_ids.contains(&joint.body_a_id) || body_ids.contains(&joint.body_b_id)
                    })
                    .map(|joint| joint.id)
                    .collect();

                // A provenance detachment must be the only change to the
                // managed component tree. Keep the component/subtree and all
                // mechanical dependencies exactly as they were reviewed.
                let modifies_detached_tree = commands.iter().any(|command| match command {
                    DocumentCommand::AddComponent { component, .. } => component
                        .parent_component_id
                        .is_some_and(|parent_id| detached_tree_component_ids.contains(&parent_id)),
                    DocumentCommand::RemoveComponent {
                        component_id: target,
                    }
                    | DocumentCommand::RemoveImportedGeometry {
                        component_id: target,
                    }
                    | DocumentCommand::RenameComponent {
                        component_id: target,
                        ..
                    }
                    | DocumentCommand::SetComponentTransform {
                        component_id: target,
                        ..
                    } => detached_tree_component_ids.contains(target),
                    DocumentCommand::SetIdentityGroupParent {
                        component_id,
                        parent_component_id,
                    } => {
                        detached_tree_component_ids.contains(component_id)
                            || parent_component_id.is_some_and(|id| detached_tree_component_ids.contains(&id))
                    }
                    DocumentCommand::SetComponentGeometry { component, .. }
                    | DocumentCommand::ImportGeometry { component, .. } => {
                        detached_tree_component_ids.contains(&component.id)
                    }
                    DocumentCommand::AddAssemblyBody { body } => {
                        detached_tree_component_ids.contains(&body.component_id)
                    }
                    DocumentCommand::RemoveAssemblyBody { body_id }
                    | DocumentCommand::SetAssemblyBodyGrounded { body_id, .. } => {
                        body_ids.contains(body_id)
                    }
                    DocumentCommand::AddReferenceFrame { frame } => {
                        body_ids.contains(&frame.body_id)
                    }
                    DocumentCommand::RemoveReferenceFrame { frame_id } => {
                        frame_ids.contains(frame_id)
                    }
                    DocumentCommand::AddAssemblyJoint { joint } => {
                        body_ids.contains(&joint.body_a_id)
                            || body_ids.contains(&joint.body_b_id)
                            || frame_ids.contains(&joint.frame_a_id)
                            || frame_ids.contains(&joint.frame_b_id)
                    }
                    DocumentCommand::RemoveAssemblyJoint { joint_id } => {
                        joint_ids.contains(joint_id)
                    }
                    _ => false,
                });
                if modifies_detached_tree {
                    return Err(ProjectError::InvalidProject(format!(
                        "detachment of component {} must not modify its component tree, geometry, bodies, frames, or dependent joints",
                        component_id
                    ))
                    .into());
                }
            }
            for component_id in previous_component_ids.difference(&next_component_ids) {
                if !detached_ids.contains(component_id) {
                    return Err(ProjectError::InvalidProject(format!(
                        "import lineage {} omits previously managed component {}; explicitly approve detachment to keep the component in the project",
                        lineage.id, component_id
                    ))
                    .into());
                }
            }
            DocumentCommand::UpdateImportLineage {
                lineage: Box::new(lineage),
            }
        }
        None => {
            if !detached_component_ids.is_empty() {
                return Err(ProjectError::InvalidProject(
                    "a new import lineage cannot detach components from another lineage".to_owned(),
                )
                .into());
            }
            if lineage.approved_revision != 1 {
                return Err(ProjectError::InvalidProject(
                    "a new import lineage must start at approval revision 1".to_owned(),
                )
                .into());
            }
            DocumentCommand::AddImportLineage {
                lineage: Box::new(lineage),
                index: None,
            }
        }
    };
    commands.push(lineage_command);
    session.execute_batch(commands, expected_revision)
}

fn normalize_name(name: &str, entity: &str) -> Result<String, SessionError> {
    let normalized = name.trim();
    if normalized.is_empty() {
        return Err(ProjectError::InvalidProject(format!("{entity} name cannot be empty")).into());
    }
    Ok(normalized.to_owned())
}

fn find_sketch_mut(
    document: &mut ProjectDocument,
    sketch_id: Uuid,
) -> Result<&mut Sketch, SessionError> {
    document
        .sketches
        .iter_mut()
        .find(|sketch| sketch.id == sketch_id)
        .ok_or_else(|| {
            ProjectError::InvalidProject(format!("sketch {sketch_id} does not exist")).into()
        })
}

fn insert_sketch_record<T>(
    records: &mut Vec<T>,
    record: T,
    index: Option<usize>,
    sketch_id: Uuid,
    record_kind: &str,
) -> Result<usize, SessionError> {
    let insertion_index = index.unwrap_or(records.len());
    if insertion_index > records.len() {
        return Err(ProjectError::InvalidProject(format!(
            "{record_kind} insertion index {insertion_index} is outside sketch {sketch_id} list (length {})",
            records.len()
        ))
        .into());
    }
    records.insert(insertion_index, record);
    Ok(insertion_index)
}

fn sketch_affected_ids(sketch: &Sketch) -> Vec<Uuid> {
    let mut ids = vec![sketch.id];
    for id in sketch
        .entities
        .iter()
        .map(|entity| entity.id)
        .chain(sketch.constraints.iter().map(|constraint| constraint.id))
    {
        if !ids.contains(&id) {
            ids.push(id);
        }
    }
    ids
}

fn extrude_definition_changed(previous: &ExtrudeFeature, next: &ExtrudeFeature) -> bool {
    previous.source_sketch_id != next.source_sketch_id
        || previous.source_reference_frame_id != next.source_reference_frame_id
        || previous.profile_entity_ids != next.profile_entity_ids
        || previous.profile_signature_sha256 != next.profile_signature_sha256
        || previous.distance_m != next.distance_m
        || previous.direction != next.direction
        || previous.operation != next.operation
}

fn profile_entity_references_valid(sketch: &Sketch, feature: &ExtrudeFeature) -> bool {
    feature.profile_entity_ids.iter().all(|entity_id| {
        sketch.entities.iter().any(|entity| {
            entity.id == *entity_id
                && !entity.construction
                && !matches!(&entity.geometry, mecha_domain::SketchGeometry::Point { .. })
        })
    })
}

fn invalidate_extrude_feature(feature: &mut ExtrudeFeature, sketch: &Sketch) {
    feature.source_reference_frame_id = sketch.reference_frame_id;
    if !profile_entity_references_valid(sketch, feature) {
        feature.state = ExtrudeFeatureState::Failed;
        feature.last_error = Some(
            "selected profile entity was removed or is no longer boundary geometry; reselect the profile"
                .to_owned(),
        );
    } else {
        feature.state = if feature.result_geometry_asset_id.is_some() {
            ExtrudeFeatureState::Stale
        } else {
            ExtrudeFeatureState::NeedsRecompute
        };
        feature.last_error = None;
    }
}

/// Mark every pocket downstream of a changed feature stale without
/// discarding its last successful result. The returned IDs are included in the
/// command receipt so viewport and inspector consumers refresh deterministically.
fn invalidate_dependent_pocket_features(
    document: &mut ProjectDocument,
    upstream_feature_ids: impl IntoIterator<Item = Uuid>,
) -> Vec<Uuid> {
    let feature_index_by_id: HashMap<Uuid, usize> = document
        .extrude_features
        .iter()
        .enumerate()
        .map(|(index, feature)| (feature.id, index))
        .collect();
    let mut dependents_by_target: HashMap<Uuid, Vec<Uuid>> = HashMap::new();
    for feature in &document.extrude_features {
        if let mecha_domain::ExtrudeOperation::Pocket { target_feature_id } = feature.operation {
            dependents_by_target
                .entry(target_feature_id)
                .or_default()
                .push(feature.id);
        }
    }

    let mut frontier: Vec<Uuid> = upstream_feature_ids.into_iter().collect();
    let mut affected = HashSet::new();
    let mut affected_id_set = HashSet::new();
    let mut affected_ids = Vec::new();
    while let Some(upstream_id) = frontier.pop() {
        let Some(dependents) = dependents_by_target.get(&upstream_id) else {
            continue;
        };
        for dependent_id in dependents.iter().copied() {
            if !affected.insert(dependent_id) {
                continue;
            }
            if let Some(index) = feature_index_by_id.get(&dependent_id).copied() {
                let feature = &mut document.extrude_features[index];
                for id in extrude_feature_affected_ids(feature) {
                    if affected_id_set.insert(id) {
                        affected_ids.push(id);
                    }
                }
                feature.state = if feature.result_geometry_asset_id.is_some() {
                    ExtrudeFeatureState::Stale
                } else {
                    ExtrudeFeatureState::NeedsRecompute
                };
                feature.last_error = None;
            }
            frontier.push(dependent_id);
        }
    }
    affected_ids
}

fn invalidate_attached_sketches(document: &mut ProjectDocument, root: Uuid) -> Vec<Uuid> {
    if document.extrude_features.is_empty() {
        return Vec::new();
    }
    let mut children: HashMap<Uuid, Vec<Uuid>> = HashMap::new();
    for item in &document.components {
        if let Some(parent) = item.parent_component_id {
            children.entry(parent).or_default().push(item.id);
        }
    }
    let mut moved = HashSet::new();
    let mut stack = vec![root];
    while let Some(id) = stack.pop() {
        if moved.insert(id)
            && let Some(ids) = children.get(&id)
        {
            stack.extend_from_slice(ids);
        }
    }
    let moved_assets: HashSet<_> = document
        .components
        .iter()
        .filter(|component| moved.contains(&component.id))
        .filter_map(|component| component.geometry_asset_id)
        .collect();
    let moved_features: Vec<_> = document
        .extrude_features
        .iter()
        .filter(|feature| {
            feature
                .result_geometry_asset_id
                .is_some_and(|id| moved_assets.contains(&id))
        })
        .map(|feature| feature.id)
        .collect();
    let mut affected = invalidate_dependent_pocket_features(document, moved_features);
    let bodies: HashSet<_> = document
        .bodies
        .iter()
        .filter(|body| moved.contains(&body.component_id))
        .map(|body| body.id)
        .collect();
    let frames: HashSet<_> = document
        .reference_frames
        .iter()
        .filter(|frame| bodies.contains(&frame.body_id))
        .map(|frame| frame.id)
        .collect();
    let sketches: Vec<_> = document
        .sketches
        .iter()
        .filter_map(|item| {
            let frame = item.reference_frame_id?;
            frames.contains(&frame).then_some(item.id)
        })
        .collect();
    affected.extend(
        sketches
            .into_iter()
            .flat_map(|id| invalidate_features_for_sketch(document, id)),
    );
    affected
}

fn invalidate_features_for_sketch(document: &mut ProjectDocument, sketch_id: Uuid) -> Vec<Uuid> {
    let Some(sketch) = document
        .sketches
        .iter()
        .find(|sketch| sketch.id == sketch_id)
        .cloned()
    else {
        return Vec::new();
    };
    let mut affected_ids = Vec::new();
    let mut affected_id_set = HashSet::new();
    let mut invalidated_feature_ids = Vec::new();
    for feature in document
        .extrude_features
        .iter_mut()
        .filter(|feature| feature.source_sketch_id == sketch_id)
    {
        invalidated_feature_ids.push(feature.id);
        for id in extrude_feature_affected_ids(feature) {
            if affected_id_set.insert(id) {
                affected_ids.push(id);
            }
        }
        invalidate_extrude_feature(feature, &sketch);
    }
    for id in invalidate_dependent_pocket_features(document, invalidated_feature_ids) {
        if affected_id_set.insert(id) {
            affected_ids.push(id);
        }
    }
    affected_ids
}

fn invalidate_extrude_feature_after_definition_edit(
    previous: &ExtrudeFeature,
    next: &mut ExtrudeFeature,
) {
    if !extrude_definition_changed(previous, next) {
        return;
    }
    // Keep the last successful solid and its provenance visible until a
    // separate evaluation transaction publishes a replacement result.
    next.result_geometry_asset_id = previous.result_geometry_asset_id;
    next.input_fingerprint_sha256 = previous.input_fingerprint_sha256.clone();
    next.evaluator_version = previous.evaluator_version.clone();
    next.state = if next.result_geometry_asset_id.is_some() {
        ExtrudeFeatureState::Stale
    } else {
        ExtrudeFeatureState::NeedsRecompute
    };
    next.last_error = None;
}

fn extrude_feature_affected_ids(feature: &ExtrudeFeature) -> Vec<Uuid> {
    let mut ids = vec![feature.id, feature.source_sketch_id];
    for id in feature
        .profile_entity_ids
        .iter()
        .copied()
        .chain(feature.source_reference_frame_id)
        .chain(feature.result_geometry_asset_id)
    {
        if !ids.contains(&id) {
            ids.push(id);
        }
    }
    ids
}

fn import_lineage_affected_ids(lineage: &ImportLineage) -> Vec<Uuid> {
    let mut ids = vec![lineage.id];
    for mapping in &lineage.mappings {
        for id in [mapping.component_id, mapping.geometry_asset_id]
            .into_iter()
            .flatten()
        {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
    }
    ids
}

fn apply_command(
    document: &mut ProjectDocument,
    command: &DocumentCommand,
) -> Result<AppliedCommand, SessionError> {
    match command {
        DocumentCommand::RenameProject { name } => {
            let name = normalize_name(name, "project")?;
            let old_name = std::mem::replace(&mut document.name, name);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RenameProject { name: old_name },
                affected_ids: vec![document.project_id],
            })
        }
        DocumentCommand::AddComponent { component, index } => {
            let mut component = component.clone();
            component.name = normalize_name(&component.name, "component")?;
            let insertion_index = index.unwrap_or(document.components.len());
            if insertion_index > document.components.len() {
                return Err(SessionError::InvalidInsertionIndex {
                    index: insertion_index,
                    length: document.components.len(),
                });
            }
            let component_id = component.id;
            document.components.insert(insertion_index, component);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveComponent { component_id },
                affected_ids: vec![component_id],
            })
        }
        DocumentCommand::RemoveComponent { component_id } => {
            let index = document
                .components
                .iter()
                .position(|component| component.id == *component_id)
                .ok_or(SessionError::ComponentNotFound(*component_id))?;
            let component = document.components.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddComponent {
                    component,
                    index: Some(index),
                },
                affected_ids: vec![*component_id],
            })
        }
        DocumentCommand::RenameComponent { component_id, name } => {
            let name = normalize_name(name, "component")?;
            let component = document
                .components
                .iter_mut()
                .find(|component| component.id == *component_id)
                .ok_or(SessionError::ComponentNotFound(*component_id))?;
            let old_name = std::mem::replace(&mut component.name, name);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RenameComponent {
                    component_id: *component_id,
                    name: old_name,
                },
                affected_ids: vec![*component_id],
            })
        }
        DocumentCommand::SetComponentTransform {
            component_id,
            transform,
        } => {
            let component = document
                .components
                .iter_mut()
                .find(|component| component.id == *component_id)
                .ok_or(SessionError::ComponentNotFound(*component_id))?;
            let old_transform = std::mem::replace(&mut component.transform, transform.clone());
            let mut affected_ids = vec![*component_id];
            if old_transform != *transform {
                affected_ids.extend(invalidate_attached_sketches(document, *component_id));
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::SetComponentTransform {
                    component_id: *component_id,
                    transform: old_transform,
                },
                affected_ids,
            })
        }
        DocumentCommand::SetIdentityGroupParent {
            component_id,
            parent_component_id,
        } => {
            component_grouping::validate_identity_reparent(
                document, *component_id, *parent_component_id,
            ).map_err(ProjectError::InvalidProject)?;
            let component = document.components.iter_mut()
                .find(|c| c.id == *component_id)
                .ok_or(SessionError::ComponentNotFound(*component_id))?;
            let old_parent = std::mem::replace(
                &mut component.parent_component_id, *parent_component_id,
            );
            Ok(AppliedCommand {
                inverse: DocumentCommand::SetIdentityGroupParent {
                    component_id: *component_id,
                    parent_component_id: old_parent,
                },
                affected_ids: vec![*component_id],
            })
        }
        DocumentCommand::AddGeometryAsset { asset, index } => {
            let asset = (**asset).clone();
            if document
                .geometry_assets
                .iter()
                .any(|existing| existing.id == asset.id)
            {
                return Err(ProjectError::InvalidProject(format!(
                    "geometry asset {} is already registered",
                    asset.id
                ))
                .into());
            }
            let insertion_index = index.unwrap_or(document.geometry_assets.len());
            if insertion_index > document.geometry_assets.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "geometry asset insertion index {insertion_index} is outside the asset list (length {})",
                    document.geometry_assets.len()
                ))
                .into());
            }
            let asset_id = asset.id;
            document.geometry_assets.insert(insertion_index, asset);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveGeometryAsset { asset_id },
                affected_ids: vec![asset_id],
            })
        }
        DocumentCommand::RemoveGeometryAsset { asset_id } => {
            let referenced_by_component = document
                .components
                .iter()
                .any(|component| component.geometry_asset_id == Some(*asset_id));
            let referenced_by_feature = document
                .extrude_features
                .iter()
                .any(|feature| feature.result_geometry_asset_id == Some(*asset_id));
            let referenced_by_lineage = document.import_lineages.iter().any(|lineage| {
                lineage
                    .mappings
                    .iter()
                    .any(|mapping| mapping.geometry_asset_id == Some(*asset_id))
            });
            if referenced_by_component || referenced_by_feature || referenced_by_lineage {
                return Err(ProjectError::InvalidProject(format!(
                    "geometry asset {asset_id} is still referenced by the project"
                ))
                .into());
            }
            let index = document
                .geometry_assets
                .iter()
                .position(|asset| asset.id == *asset_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "geometry asset {asset_id} does not exist"
                    ))
                })?;
            let asset = document.geometry_assets.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddGeometryAsset {
                    asset: Box::new(asset),
                    index: Some(index),
                },
                affected_ids: vec![*asset_id],
            })
        }
        DocumentCommand::AddGeneratedGeometryAsset { asset, index } => {
            let asset = (**asset).clone();
            if document
                .generated_geometry_assets
                .iter()
                .any(|existing| existing.id == asset.id)
                || document
                    .geometry_assets
                    .iter()
                    .any(|existing| existing.id == asset.id)
            {
                return Err(ProjectError::InvalidProject(format!(
                    "geometry asset {} is already registered",
                    asset.id
                ))
                .into());
            }
            let insertion_index = index.unwrap_or(document.generated_geometry_assets.len());
            if insertion_index > document.generated_geometry_assets.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "generated geometry insertion index {insertion_index} is outside the asset list (length {})",
                    document.generated_geometry_assets.len()
                ))
                .into());
            }
            let asset_id = asset.id;
            document
                .generated_geometry_assets
                .insert(insertion_index, asset);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveGeneratedGeometryAsset { asset_id },
                affected_ids: vec![asset_id],
            })
        }
        DocumentCommand::RemoveGeneratedGeometryAsset { asset_id } => {
            let referenced = document
                .components
                .iter()
                .any(|component| component.geometry_asset_id == Some(*asset_id))
                || document
                    .extrude_features
                    .iter()
                    .any(|feature| feature.result_geometry_asset_id == Some(*asset_id))
                || document
                    .generated_geometry_provenance
                    .iter()
                    .any(|item| item.geometry_asset_id == *asset_id)
                || document
                    .generated_geometry_provenance
                    .iter()
                    .any(|item| item.upstream_geometry_asset_id == Some(*asset_id));
            if referenced {
                return Err(ProjectError::InvalidProject(format!(
                    "generated geometry asset {asset_id} is still referenced by the project"
                ))
                .into());
            }
            let index = document
                .generated_geometry_assets
                .iter()
                .position(|asset| asset.id == *asset_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "generated geometry asset {asset_id} does not exist"
                    ))
                })?;
            let asset = document.generated_geometry_assets.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddGeneratedGeometryAsset {
                    asset: Box::new(asset),
                    index: Some(index),
                },
                affected_ids: vec![*asset_id],
            })
        }
        DocumentCommand::SetComponentGeometry { component, asset } => {
            let mut component = (**component).clone();
            component.name = normalize_name(&component.name, "component")?;
            let new_asset_id = component.geometry_asset_id;
            let component_index = document
                .components
                .iter()
                .position(|existing| existing.id == component.id)
                .ok_or(SessionError::ComponentNotFound(component.id))?;

            match (new_asset_id, asset) {
                (Some(asset_id), Some(asset)) => {
                    if asset.id != asset_id {
                        return Err(ProjectError::InvalidProject(
                            "replacement asset ID does not match the component geometry reference"
                                .to_owned(),
                        )
                        .into());
                    }
                    if document
                        .geometry_assets
                        .iter()
                        .any(|existing| existing.id == asset.id)
                    {
                        return Err(ProjectError::InvalidProject(format!(
                            "geometry asset {} is already registered",
                            asset.id
                        ))
                        .into());
                    }
                    document.geometry_assets.push((**asset).clone());
                }
                (Some(asset_id), None) => {
                    if !document
                        .geometry_assets
                        .iter()
                        .any(|existing| existing.id == asset_id)
                        && !document
                            .generated_geometry_assets
                            .iter()
                            .any(|existing| existing.id == asset_id)
                    {
                        return Err(ProjectError::InvalidProject(format!(
                            "replacement component references missing geometry asset {asset_id}"
                        ))
                        .into());
                    }
                }
                (None, None) => {}
                (None, Some(_)) => {
                    return Err(ProjectError::InvalidProject(
                        "a component without geometry cannot register a replacement asset"
                            .to_owned(),
                    )
                    .into());
                }
            }

            let previous_component =
                std::mem::replace(&mut document.components[component_index], component);
            let previous_asset_id = previous_component.geometry_asset_id;
            let removed_asset = if let Some(previous_asset_id) = previous_asset_id
                && Some(previous_asset_id) != new_asset_id
                // Generated results are retired explicitly by the publication batch.
                && !document
                    .generated_geometry_assets
                    .iter()
                    .any(|asset| asset.id == previous_asset_id)
                && !document
                    .components
                    .iter()
                    .any(|existing| existing.geometry_asset_id == Some(previous_asset_id))
            {
                let asset_index = document
                    .geometry_assets
                    .iter()
                    .position(|existing| existing.id == previous_asset_id)
                    .ok_or_else(|| {
                        ProjectError::InvalidProject(format!(
                            "previous geometry asset {previous_asset_id} is missing"
                        ))
                    })?;
                Some(document.geometry_assets.remove(asset_index))
            } else {
                None
            };

            let mut affected_ids = vec![previous_component.id];
            let updated = &document.components[component_index];
            if updated.transform != previous_component.transform
                || updated.parent_component_id != previous_component.parent_component_id
            {
                affected_ids.extend(invalidate_attached_sketches(
                    document,
                    previous_component.id,
                ));
            }
            if let Some(new_asset_id) = new_asset_id {
                affected_ids.push(new_asset_id);
            }
            if let Some(removed_asset) = &removed_asset {
                affected_ids.push(removed_asset.id);
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::SetComponentGeometry {
                    component: Box::new(previous_component),
                    asset: removed_asset.map(Box::new),
                },
                affected_ids,
            })
        }
        DocumentCommand::ImportGeometry {
            component,
            asset,
            body,
            reference_frame,
            index,
        } => {
            let mut component = (**component).clone();
            component.name = normalize_name(&component.name, "component")?;
            let mut body = (**body).clone();
            body.name = normalize_name(&body.name, "body")?;
            let mut reference_frame = (**reference_frame).clone();
            reference_frame.name = normalize_name(&reference_frame.name, "reference frame")?;
            let insertion_index = index.unwrap_or(document.components.len());
            if insertion_index > document.components.len() {
                return Err(SessionError::InvalidInsertionIndex {
                    index: insertion_index,
                    length: document.components.len(),
                });
            }
            let component_id = component.id;
            let mut affected_ids = vec![component_id, body.id, reference_frame.id];
            if let Some(asset) = &asset {
                affected_ids.push(asset.id);
                document.geometry_assets.push((**asset).clone());
            }
            document.components.insert(insertion_index, component);
            document.bodies.push(body);
            document.reference_frames.push(reference_frame);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveImportedGeometry { component_id },
                affected_ids,
            })
        }
        DocumentCommand::RemoveImportedGeometry { component_id } => {
            let component_index = document
                .components
                .iter()
                .position(|component| component.id == *component_id)
                .ok_or(SessionError::ComponentNotFound(*component_id))?;
            let component = document.components[component_index].clone();
            let asset_id = component.geometry_asset_id.ok_or_else(|| {
                ProjectError::InvalidProject("component has no geometry asset to remove".to_owned())
            })?;
            let body_index = document
                .bodies
                .iter()
                .position(|body| body.component_id == *component_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject("imported component has no rigid body".to_owned())
                })?;
            let body = document.bodies[body_index].clone();
            let frame_indices: Vec<_> = document
                .reference_frames
                .iter()
                .enumerate()
                .filter(|(_, frame)| frame.body_id == body.id)
                .map(|(index, _)| index)
                .collect();
            if frame_indices.len() != 1 {
                return Err(ProjectError::InvalidProject(
                    "imported body must have exactly one origin frame before removal".to_owned(),
                )
                .into());
            }
            let frame_index = frame_indices[0];
            let frame = document.reference_frames[frame_index].clone();
            if document.joints.iter().any(|joint| {
                joint.body_a_id == body.id
                    || joint.body_b_id == body.id
                    || joint.frame_a_id == frame.id
                    || joint.frame_b_id == frame.id
            }) {
                return Err(ProjectError::InvalidProject(
                    "remove joints attached to this body before removing its imported geometry"
                        .to_owned(),
                )
                .into());
            }
            document.reference_frames.remove(frame_index);
            document.bodies.remove(body_index);
            document.components.remove(component_index);
            let asset_still_used = document
                .components
                .iter()
                .any(|item| item.geometry_asset_id == Some(asset_id));
            let asset = if asset_still_used {
                None
            } else {
                let asset_index = document
                    .geometry_assets
                    .iter()
                    .position(|item| item.id == asset_id)
                    .ok_or_else(|| {
                        ProjectError::InvalidProject("geometry asset record is missing".to_owned())
                    })?;
                Some(document.geometry_assets.remove(asset_index))
            };
            let mut affected_ids = vec![*component_id, body.id, frame.id];
            if let Some(item) = &asset {
                affected_ids.push(item.id);
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::ImportGeometry {
                    component: Box::new(component),
                    asset: asset.map(Box::new),
                    body: Box::new(body),
                    reference_frame: Box::new(frame),
                    index: Some(component_index),
                },
                affected_ids,
            })
        }
        DocumentCommand::AddAssemblyBody { body } => {
            let mut body = body.clone();
            body.name = normalize_name(&body.name, "body")?;
            let body_id = body.id;
            document.bodies.push(body);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveAssemblyBody { body_id },
                affected_ids: vec![body_id],
            })
        }
        DocumentCommand::RemoveAssemblyBody { body_id } => {
            if document
                .reference_frames
                .iter()
                .any(|frame| frame.body_id == *body_id)
                || document
                    .joints
                    .iter()
                    .any(|joint| joint.body_a_id == *body_id || joint.body_b_id == *body_id)
            {
                return Err(ProjectError::InvalidProject(
                    "remove reference frames and joints before removing a body".to_owned(),
                )
                .into());
            }
            let index = document
                .bodies
                .iter()
                .position(|body| body.id == *body_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!("body {body_id} does not exist"))
                })?;
            let body = document.bodies.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddAssemblyBody { body },
                affected_ids: vec![*body_id],
            })
        }
        DocumentCommand::SetAssemblyBodyGrounded { body_id, grounded } => {
            let body = document
                .bodies
                .iter_mut()
                .find(|body| body.id == *body_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!("body {body_id} does not exist"))
                })?;
            let previous = std::mem::replace(&mut body.grounded, *grounded);
            Ok(AppliedCommand {
                inverse: DocumentCommand::SetAssemblyBodyGrounded {
                    body_id: *body_id,
                    grounded: previous,
                },
                affected_ids: vec![*body_id],
            })
        }
        DocumentCommand::AddReferenceFrame { frame } => {
            let mut frame = frame.clone();
            frame.name = normalize_name(&frame.name, "reference frame")?;
            let frame_id = frame.id;
            document.reference_frames.push(frame);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveReferenceFrame { frame_id },
                affected_ids: vec![frame_id],
            })
        }
        DocumentCommand::RemoveReferenceFrame { frame_id } => {
            if document
                .joints
                .iter()
                .any(|joint| joint.frame_a_id == *frame_id || joint.frame_b_id == *frame_id)
            {
                return Err(ProjectError::InvalidProject(
                    "remove attached joints before removing a reference frame".to_owned(),
                )
                .into());
            }
            let index = document
                .reference_frames
                .iter()
                .position(|frame| frame.id == *frame_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "reference frame {frame_id} does not exist"
                    ))
                })?;
            let frame = document.reference_frames.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddReferenceFrame { frame },
                affected_ids: vec![*frame_id],
            })
        }
        DocumentCommand::AddAssemblyJoint { joint } => {
            let mut joint = joint.clone();
            joint.name = normalize_name(&joint.name, "joint")?;
            let joint_id = joint.id;
            document.joints.push(joint);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveAssemblyJoint { joint_id },
                affected_ids: vec![joint_id],
            })
        }
        DocumentCommand::RemoveAssemblyJoint { joint_id } => {
            let index = document
                .joints
                .iter()
                .position(|joint| joint.id == *joint_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!("joint {joint_id} does not exist"))
                })?;
            let joint = document.joints.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddAssemblyJoint { joint },
                affected_ids: vec![*joint_id],
            })
        }
        DocumentCommand::AddSketch { sketch, index } => {
            let mut sketch = (**sketch).clone();
            sketch.name = normalize_name(&sketch.name, "sketch")?;
            let insertion_index = index.unwrap_or(document.sketches.len());
            if insertion_index > document.sketches.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "sketch insertion index {insertion_index} is outside the sketch list (length {})",
                    document.sketches.len()
                ))
                .into());
            }
            let affected_ids = sketch_affected_ids(&sketch);
            let sketch_id = sketch.id;
            document.sketches.insert(insertion_index, sketch);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveSketch { sketch_id },
                affected_ids,
            })
        }
        DocumentCommand::UpdateSketch { sketch } => {
            let mut sketch = (**sketch).clone();
            sketch.name = normalize_name(&sketch.name, "sketch")?;
            let index = document
                .sketches
                .iter()
                .position(|existing| existing.id == sketch.id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!("sketch {} does not exist", sketch.id))
                })?;
            let previous = std::mem::replace(&mut document.sketches[index], sketch.clone());
            let geometry_changed = previous.entities != sketch.entities
                || previous.reference_frame_id != sketch.reference_frame_id;
            let previous_features = document
                .extrude_features
                .iter()
                .filter(|feature| feature.source_sketch_id == sketch.id)
                .cloned()
                .collect::<Vec<_>>();
            if geometry_changed {
                for feature in document
                    .extrude_features
                    .iter_mut()
                    .filter(|feature| feature.source_sketch_id == sketch.id)
                {
                    invalidate_extrude_feature(feature, &sketch);
                }
            }
            let mut affected_ids = sketch_affected_ids(&previous);
            if geometry_changed {
                let roots = previous_features.iter().map(|feature| feature.id);
                affected_ids.extend(invalidate_dependent_pocket_features(document, roots));
            }
            for id in sketch_affected_ids(&sketch).into_iter().chain(
                previous_features
                    .iter()
                    .flat_map(extrude_feature_affected_ids),
            ) {
                if !affected_ids.contains(&id) {
                    affected_ids.push(id);
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::RestoreSketchAndFeatures {
                    sketch: Box::new(previous),
                    features: previous_features,
                },
                affected_ids,
            })
        }
        DocumentCommand::RestoreSketchAndFeatures { sketch, features } => {
            let sketch = (**sketch).clone();
            let index = document
                .sketches
                .iter()
                .position(|existing| existing.id == sketch.id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!("sketch {} does not exist", sketch.id))
                })?;
            let previous_sketch = std::mem::replace(&mut document.sketches[index], sketch.clone());
            let current_features = document
                .extrude_features
                .iter()
                .filter(|feature| feature.source_sketch_id == sketch.id)
                .cloned()
                .collect::<Vec<_>>();
            if current_features.len() != features.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "sketch {} dependent feature set changed before history restoration",
                    sketch.id
                ))
                .into());
            }
            for restored in features {
                let feature_index = document
                    .extrude_features
                    .iter()
                    .position(|feature| feature.id == restored.id)
                    .ok_or_else(|| {
                        ProjectError::InvalidProject(format!(
                            "dependent extrude feature {} is missing during history restoration",
                            restored.id
                        ))
                    })?;
                if document.extrude_features[feature_index].source_sketch_id != sketch.id {
                    return Err(ProjectError::InvalidProject(format!(
                        "extrude feature {} no longer depends on sketch {}",
                        restored.id, sketch.id
                    ))
                    .into());
                }
                document.extrude_features[feature_index] = restored.clone();
            }
            let mut affected_ids = sketch_affected_ids(&previous_sketch);
            for id in sketch_affected_ids(&sketch).into_iter().chain(
                current_features
                    .iter()
                    .flat_map(extrude_feature_affected_ids),
            ) {
                if !affected_ids.contains(&id) {
                    affected_ids.push(id);
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::RestoreSketchAndFeatures {
                    sketch: Box::new(previous_sketch),
                    features: current_features,
                },
                affected_ids,
            })
        }
        DocumentCommand::RemoveSketch { sketch_id } => {
            let index = document
                .sketches
                .iter()
                .position(|sketch| sketch.id == *sketch_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!("sketch {sketch_id} does not exist"))
                })?;
            let sketch = document.sketches.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddSketch {
                    sketch: Box::new(sketch.clone()),
                    index: Some(index),
                },
                affected_ids: sketch_affected_ids(&sketch),
            })
        }
        DocumentCommand::AddSketchEntity {
            sketch_id,
            entity,
            index,
        } => {
            let sketch = find_sketch_mut(document, *sketch_id)?;
            let entity = (**entity).clone();
            let entity_id = entity.id;
            insert_sketch_record(&mut sketch.entities, entity, *index, *sketch_id, "entity")?;
            let mut affected_ids = vec![*sketch_id, entity_id];
            for id in invalidate_features_for_sketch(document, *sketch_id) {
                if !affected_ids.contains(&id) {
                    affected_ids.push(id);
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveSketchEntity {
                    sketch_id: *sketch_id,
                    entity_id,
                },
                affected_ids,
            })
        }
        DocumentCommand::UpdateSketchEntity {
            sketch_id,
            entity_id,
            entity,
        } => {
            if entity.id != *entity_id {
                return Err(ProjectError::InvalidProject(
                    "sketch entity replacement must preserve its persistent ID".to_owned(),
                )
                .into());
            }
            let sketch = find_sketch_mut(document, *sketch_id)?;
            let index = sketch
                .entities
                .iter()
                .position(|existing| existing.id == *entity_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "sketch entity {entity_id} does not exist in sketch {sketch_id}"
                    ))
                })?;
            let previous = std::mem::replace(&mut sketch.entities[index], (**entity).clone());
            let mut affected_ids = vec![*sketch_id, *entity_id];
            for id in invalidate_features_for_sketch(document, *sketch_id) {
                if !affected_ids.contains(&id) {
                    affected_ids.push(id);
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::UpdateSketchEntity {
                    sketch_id: *sketch_id,
                    entity_id: *entity_id,
                    entity: Box::new(previous),
                },
                affected_ids,
            })
        }
        DocumentCommand::RemoveSketchEntity {
            sketch_id,
            entity_id,
        } => {
            let sketch = find_sketch_mut(document, *sketch_id)?;
            let index = sketch
                .entities
                .iter()
                .position(|entity| entity.id == *entity_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "sketch entity {entity_id} does not exist in sketch {sketch_id}"
                    ))
                })?;
            let entity = sketch.entities.remove(index);
            let mut affected_ids = vec![*sketch_id, *entity_id];
            for id in invalidate_features_for_sketch(document, *sketch_id) {
                if !affected_ids.contains(&id) {
                    affected_ids.push(id);
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddSketchEntity {
                    sketch_id: *sketch_id,
                    entity: Box::new(entity),
                    index: Some(index),
                },
                affected_ids,
            })
        }
        DocumentCommand::AddSketchConstraint {
            sketch_id,
            constraint,
            index,
        } => {
            let sketch = find_sketch_mut(document, *sketch_id)?;
            let constraint = (**constraint).clone();
            let constraint_id = constraint.id;
            insert_sketch_record(
                &mut sketch.constraints,
                constraint,
                *index,
                *sketch_id,
                "constraint",
            )?;
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveSketchConstraint {
                    sketch_id: *sketch_id,
                    constraint_id,
                },
                affected_ids: vec![*sketch_id, constraint_id],
            })
        }
        DocumentCommand::UpdateSketchConstraint {
            sketch_id,
            constraint_id,
            constraint,
        } => {
            if constraint.id != *constraint_id {
                return Err(ProjectError::InvalidProject(
                    "sketch constraint replacement must preserve its persistent ID".to_owned(),
                )
                .into());
            }
            let sketch = find_sketch_mut(document, *sketch_id)?;
            let index = sketch
                .constraints
                .iter()
                .position(|existing| existing.id == *constraint_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "sketch constraint {constraint_id} does not exist in sketch {sketch_id}"
                    ))
                })?;
            let previous =
                std::mem::replace(&mut sketch.constraints[index], (**constraint).clone());
            Ok(AppliedCommand {
                inverse: DocumentCommand::UpdateSketchConstraint {
                    sketch_id: *sketch_id,
                    constraint_id: *constraint_id,
                    constraint: Box::new(previous),
                },
                affected_ids: vec![*sketch_id, *constraint_id],
            })
        }
        DocumentCommand::RemoveSketchConstraint {
            sketch_id,
            constraint_id,
        } => {
            let sketch = find_sketch_mut(document, *sketch_id)?;
            let index = sketch
                .constraints
                .iter()
                .position(|constraint| constraint.id == *constraint_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "sketch constraint {constraint_id} does not exist in sketch {sketch_id}"
                    ))
                })?;
            let constraint = sketch.constraints.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddSketchConstraint {
                    sketch_id: *sketch_id,
                    constraint: Box::new(constraint),
                    index: Some(index),
                },
                affected_ids: vec![*sketch_id, *constraint_id],
            })
        }
        DocumentCommand::AddExtrudeFeature { feature, index } => {
            let mut feature = (**feature).clone();
            feature.name = normalize_name(&feature.name, "extrude feature")?;
            let insertion_index = index.unwrap_or(document.extrude_features.len());
            if insertion_index > document.extrude_features.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "extrude feature insertion index {insertion_index} is outside the feature list (length {})",
                    document.extrude_features.len()
                ))
                .into());
            }
            let affected_ids = extrude_feature_affected_ids(&feature);
            let feature_id = feature.id;
            document.extrude_features.insert(insertion_index, feature);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveExtrudeFeature { feature_id },
                affected_ids,
            })
        }
        DocumentCommand::UpdateExtrudeFeature { feature } => {
            let mut feature = (**feature).clone();
            feature.name = normalize_name(&feature.name, "extrude feature")?;
            let index = document
                .extrude_features
                .iter()
                .position(|existing| existing.id == feature.id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "extrude feature {} does not exist",
                        feature.id
                    ))
                })?;
            let previous = document.extrude_features[index].clone();
            let definition_changed = extrude_definition_changed(&previous, &feature);
            let evaluation_changed = previous.result_geometry_asset_id
                != feature.result_geometry_asset_id
                || previous.input_fingerprint_sha256 != feature.input_fingerprint_sha256
                || previous.evaluator_version != feature.evaluator_version;
            let upstream_became_unavailable =
                previous.state != feature.state && feature.state != ExtrudeFeatureState::UpToDate;
            if definition_changed {
                invalidate_extrude_feature_after_definition_edit(&previous, &mut feature);
                if let Some(sketch) = document
                    .sketches
                    .iter()
                    .find(|sketch| sketch.id == feature.source_sketch_id)
                    && !profile_entity_references_valid(sketch, &feature)
                {
                    feature.state = ExtrudeFeatureState::Failed;
                    feature.last_error = Some(
                        "selected profile entity is missing or is no longer boundary geometry; reselect the profile"
                            .to_owned(),
                    );
                }
            }
            let previous =
                std::mem::replace(&mut document.extrude_features[index], feature.clone());
            let mut affected_ids = extrude_feature_affected_ids(&previous);
            let mut affected_id_set: HashSet<Uuid> = affected_ids.iter().copied().collect();
            for id in extrude_feature_affected_ids(&feature) {
                if affected_id_set.insert(id) {
                    affected_ids.push(id);
                }
            }
            if definition_changed || evaluation_changed || upstream_became_unavailable {
                for id in invalidate_dependent_pocket_features(document, [feature.id]) {
                    if affected_id_set.insert(id) {
                        affected_ids.push(id);
                    }
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(previous),
                },
                affected_ids,
            })
        }
        DocumentCommand::RemoveExtrudeFeature { feature_id } => {
            let index = document
                .extrude_features
                .iter()
                .position(|feature| feature.id == *feature_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "extrude feature {feature_id} does not exist"
                    ))
                })?;
            let feature = document.extrude_features.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddExtrudeFeature {
                    feature: Box::new(feature.clone()),
                    index: Some(index),
                },
                affected_ids: extrude_feature_affected_ids(&feature),
            })
        }
        DocumentCommand::AddGeneratedGeometryProvenance { provenance, index } => {
            let provenance = (**provenance).clone();
            let insertion_index = index.unwrap_or(document.generated_geometry_provenance.len());
            if insertion_index > document.generated_geometry_provenance.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "generated provenance insertion index {insertion_index} is outside the provenance list (length {})",
                    document.generated_geometry_provenance.len()
                ))
                .into());
            }
            if document
                .generated_geometry_provenance
                .iter()
                .any(|existing| existing.geometry_asset_id == provenance.geometry_asset_id)
            {
                return Err(ProjectError::InvalidProject(format!(
                    "geometry asset {} already has generated provenance",
                    provenance.geometry_asset_id
                ))
                .into());
            }
            let affected_ids = vec![provenance.geometry_asset_id, provenance.feature_id];
            let geometry_asset_id = provenance.geometry_asset_id;
            document
                .generated_geometry_provenance
                .insert(insertion_index, provenance);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveGeneratedGeometryProvenance { geometry_asset_id },
                affected_ids,
            })
        }
        DocumentCommand::RemoveGeneratedGeometryProvenance { geometry_asset_id } => {
            let index = document
                .generated_geometry_provenance
                .iter()
                .position(|item| item.geometry_asset_id == *geometry_asset_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "generated geometry provenance for asset {geometry_asset_id} does not exist"
                    ))
                })?;
            let provenance = document.generated_geometry_provenance.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddGeneratedGeometryProvenance {
                    provenance: Box::new(provenance.clone()),
                    index: Some(index),
                },
                affected_ids: vec![provenance.geometry_asset_id, provenance.feature_id],
            })
        }
        DocumentCommand::AddImportLineage { lineage, index } => {
            let mut lineage = (**lineage).clone();
            lineage.name = normalize_name(&lineage.name, "import lineage")?;
            let insertion_index = index.unwrap_or(document.import_lineages.len());
            if insertion_index > document.import_lineages.len() {
                return Err(ProjectError::InvalidProject(format!(
                    "import lineage insertion index {insertion_index} is outside the lineage list (length {})",
                    document.import_lineages.len()
                ))
                .into());
            }
            let affected_ids = import_lineage_affected_ids(&lineage);
            let lineage_id = lineage.id;
            document.import_lineages.insert(insertion_index, lineage);
            Ok(AppliedCommand {
                inverse: DocumentCommand::RemoveImportLineage { lineage_id },
                affected_ids,
            })
        }
        DocumentCommand::UpdateImportLineage { lineage } => {
            let mut lineage = (**lineage).clone();
            lineage.name = normalize_name(&lineage.name, "import lineage")?;
            let index = document
                .import_lineages
                .iter()
                .position(|existing| existing.id == lineage.id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "import lineage {} does not exist",
                        lineage.id
                    ))
                })?;
            let previous = std::mem::replace(&mut document.import_lineages[index], lineage.clone());
            let mut affected_ids = import_lineage_affected_ids(&previous);
            for id in import_lineage_affected_ids(&lineage) {
                if !affected_ids.contains(&id) {
                    affected_ids.push(id);
                }
            }
            Ok(AppliedCommand {
                inverse: DocumentCommand::UpdateImportLineage {
                    lineage: Box::new(previous),
                },
                affected_ids,
            })
        }
        DocumentCommand::RemoveImportLineage { lineage_id } => {
            let index = document
                .import_lineages
                .iter()
                .position(|lineage| lineage.id == *lineage_id)
                .ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "import lineage {lineage_id} does not exist"
                    ))
                })?;
            let lineage = document.import_lineages.remove(index);
            Ok(AppliedCommand {
                inverse: DocumentCommand::AddImportLineage {
                    lineage: Box::new(lineage.clone()),
                    index: Some(index),
                },
                affected_ids: import_lineage_affected_ids(&lineage),
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        GeometryFormat, ImportEntityKind, ImportIdentityMapping, ImportIdentityStability,
        LengthUnit, SketchConstraintKind, UpAxis,
    };

    fn new_session() -> DocumentSession {
        DocumentSession::new_clean(ProjectDocument::new("Rover"))
            .expect("fresh project should be valid")
    }

    #[test]
    fn editing_up_to_date_extrude_parameters_preserves_last_valid_result_as_stale() {
        let mut previous = ExtrudeFeature::new(
            "Extrusion",
            Uuid::new_v4(),
            None,
            vec![Uuid::new_v4(), Uuid::new_v4(), Uuid::new_v4()],
            "a".repeat(64),
            0.01,
        );
        previous.state = ExtrudeFeatureState::UpToDate;
        previous.result_geometry_asset_id = Some(Uuid::new_v4());
        previous.input_fingerprint_sha256 = Some("b".repeat(64));
        previous.evaluator_version = Some("occt-prism-v1".to_owned());

        let mut edited = previous.clone();
        edited.distance_m = 0.02;
        edited.result_geometry_asset_id = None;
        edited.input_fingerprint_sha256 = None;
        edited.evaluator_version = None;

        invalidate_extrude_feature_after_definition_edit(&previous, &mut edited);

        assert_eq!(edited.state, ExtrudeFeatureState::Stale);
        assert_eq!(
            edited.result_geometry_asset_id,
            previous.result_geometry_asset_id
        );
        assert_eq!(
            edited.input_fingerprint_sha256,
            previous.input_fingerprint_sha256
        );
        assert_eq!(edited.evaluator_version, previous.evaluator_version);
    }

    #[test]
    fn editing_source_sketch_invalidates_dependent_feature_and_undo_restores_state() {
        let mut session = new_session();
        let mut sketch = Sketch::new("Extrusion profile", None);
        let points = [[0.0, 0.0], [0.04, 0.0], [0.04, 0.03], [0.0, 0.03]];
        for (start_m, end_m) in points
            .iter()
            .copied()
            .zip(points.iter().copied().cycle().skip(1))
            .take(points.len())
        {
            sketch.entities.push(mecha_domain::SketchEntity::new(
                mecha_domain::SketchGeometry::LineSegment { start_m, end_m },
            ));
        }
        let feature = create_extrude_feature(
            &sketch,
            "Base plate extrusion",
            0.012,
            SketchProfileTolerance::default(),
        )
        .expect("valid source profile");
        let feature_id = feature.id;
        let sketch_id = sketch.id;
        let mut feature = feature;
        feature.state = ExtrudeFeatureState::Failed;
        feature.last_error = Some("previous evaluation failed".to_owned());

        session
            .execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("add source sketch");
        session
            .execute(
                DocumentCommand::AddExtrudeFeature {
                    feature: Box::new(feature.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("add dependent feature");

        let mut edited_sketch = sketch.clone();
        if let mecha_domain::SketchGeometry::LineSegment { end_m, .. } =
            &mut edited_sketch.entities[0].geometry
        {
            *end_m = [0.05, 0.0];
        }
        if let mecha_domain::SketchGeometry::LineSegment { start_m, .. } =
            &mut edited_sketch.entities[1].geometry
        {
            *start_m = [0.05, 0.0];
        }
        session
            .execute(
                DocumentCommand::UpdateSketch {
                    sketch: Box::new(edited_sketch),
                },
                session.revision(),
            )
            .expect("edit source sketch");

        let updated = session
            .document()
            .extrude_features
            .iter()
            .find(|item| item.id == feature_id)
            .expect("dependent feature remains");
        assert_eq!(updated.state, ExtrudeFeatureState::NeedsRecompute);
        assert!(updated.last_error.is_none());

        session
            .undo(session.revision())
            .expect("undo sketch and feature invalidation");
        assert_eq!(
            session.document().extrude_features[0].state,
            ExtrudeFeatureState::Failed
        );
        assert_eq!(
            session.document().extrude_features[0].last_error.as_deref(),
            Some("previous evaluation failed")
        );
        assert_eq!(session.document().sketches[0], sketch);

        session
            .redo(session.revision())
            .expect("redo sketch and feature invalidation");
        assert_eq!(
            session.document().extrude_features[0].state,
            ExtrudeFeatureState::NeedsRecompute
        );
        assert_eq!(session.document().sketches[0].id, sketch_id);
    }

    #[test]
    fn removing_a_selected_profile_entity_marks_feature_failed_until_profile_is_restored() {
        let mut session = new_session();
        let mut sketch = Sketch::new("Profile with removable edge", None);
        let points = [[0.0, 0.0], [0.04, 0.0], [0.04, 0.03], [0.0, 0.03]];
        for (start_m, end_m) in points
            .iter()
            .copied()
            .zip(points.iter().copied().cycle().skip(1))
            .take(points.len())
        {
            sketch.entities.push(mecha_domain::SketchEntity::new(
                mecha_domain::SketchGeometry::LineSegment { start_m, end_m },
            ));
        }
        let sketch_id = sketch.id;
        let removed_entity_id = sketch.entities[0].id;
        let feature = create_extrude_feature(
            &sketch,
            "Profile extrusion",
            0.01,
            SketchProfileTolerance::default(),
        )
        .expect("valid profile");
        session
            .execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch),
                    index: None,
                },
                session.revision(),
            )
            .expect("add sketch");
        session
            .execute(
                DocumentCommand::AddExtrudeFeature {
                    feature: Box::new(feature.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("add feature");

        session
            .execute(
                DocumentCommand::RemoveSketchEntity {
                    sketch_id,
                    entity_id: removed_entity_id,
                },
                session.revision(),
            )
            .expect("remove selected profile edge");
        let broken = &session.document().extrude_features[0];
        assert_eq!(broken.state, ExtrudeFeatureState::Failed);
        assert!(
            broken
                .last_error
                .as_deref()
                .is_some_and(|error| error.contains("reselect"))
        );

        session
            .undo(session.revision())
            .expect("restore selected profile edge");
        assert_eq!(
            session.document().extrude_features[0].state,
            ExtrudeFeatureState::NeedsRecompute
        );
        assert!(session.document().extrude_features[0].last_error.is_none());
        assert_eq!(session.document().sketches[0].entities.len(), 4);
    }

    #[test]
    fn extrude_feature_records_are_persistent_and_undoable() {
        let mut session = new_session();
        let mut sketch = Sketch::new("Extrusion profile", None);
        let points = [[0.0, 0.0], [0.04, 0.0], [0.04, 0.03], [0.0, 0.03]];
        for (start_m, end_m) in points
            .iter()
            .copied()
            .zip(points.iter().copied().cycle().skip(1))
            .take(points.len())
        {
            sketch.entities.push(mecha_domain::SketchEntity::new(
                mecha_domain::SketchGeometry::LineSegment { start_m, end_m },
            ));
        }
        let sketch_id = sketch.id;
        let feature = create_extrude_feature(
            &sketch,
            "Base plate extrusion",
            0.012,
            SketchProfileTolerance::default(),
        )
        .expect("derive persistent feature from valid sketch profile");
        session
            .execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch),
                    index: None,
                },
                session.revision(),
            )
            .expect("add source sketch");
        let feature_id = feature.id;
        session
            .execute(
                DocumentCommand::AddExtrudeFeature {
                    feature: Box::new(feature.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("add persistent feature");
        assert_eq!(session.document().extrude_features, vec![feature.clone()]);
        assert_eq!(
            session.document().extrude_features[0].state,
            mecha_domain::ExtrudeFeatureState::NeedsRecompute
        );

        let mut edited = feature.clone();
        edited.distance_m = 0.02;
        session
            .execute(
                DocumentCommand::UpdateExtrudeFeature {
                    feature: Box::new(edited),
                },
                session.revision(),
            )
            .expect("edit extrusion distance");
        assert_eq!(session.document().extrude_features[0].distance_m, 0.02);

        session.undo(session.revision()).expect("undo feature edit");
        assert_eq!(session.document().extrude_features[0].distance_m, 0.012);
        session.redo(session.revision()).expect("redo feature edit");
        assert_eq!(session.document().extrude_features[0].distance_m, 0.02);

        let before_remove = session.document().clone();
        assert!(
            session
                .execute(
                    DocumentCommand::RemoveSketch { sketch_id },
                    session.revision(),
                )
                .is_err(),
            "source sketch removal must be rejected while a feature references it"
        );
        assert_eq!(session.document(), &before_remove);

        session
            .execute(
                DocumentCommand::RemoveExtrudeFeature { feature_id },
                session.revision(),
            )
            .expect("remove feature");
        assert!(session.document().extrude_features.is_empty());
        session
            .undo(session.revision())
            .expect("undo feature removal");
        assert_eq!(session.document().extrude_features[0].id, feature_id);
    }

    #[test]
    fn sketch_create_edit_remove_and_undo_redo_preserve_complete_records() {
        let mut session = new_session();
        let mut sketch = Sketch::new("Profile", None);
        sketch.entities.push(mecha_domain::SketchEntity::new(
            mecha_domain::SketchGeometry::LineSegment {
                start_m: [0.0, 0.0],
                end_m: [0.05, 0.0],
            },
        ));
        let sketch_id = sketch.id;
        let entity_id = sketch.entities[0].id;

        let added = session
            .execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("create sketch");
        assert!(added.changed);
        assert_eq!(session.document().sketches, vec![sketch.clone()]);
        assert!(added.affected_ids.contains(&sketch_id));
        assert!(added.affected_ids.contains(&entity_id));

        session
            .undo(session.revision())
            .expect("undo sketch creation");
        assert!(session.document().sketches.is_empty());
        session
            .redo(session.revision())
            .expect("redo sketch creation");
        assert_eq!(session.document().sketches, vec![sketch.clone()]);

        let mut edited = sketch.clone();
        edited.name = "Updated profile".to_owned();
        edited.entities[0].construction = true;
        session
            .execute(
                DocumentCommand::UpdateSketch {
                    sketch: Box::new(edited.clone()),
                },
                session.revision(),
            )
            .expect("edit sketch");
        assert_eq!(session.document().sketches, vec![edited]);
        session.undo(session.revision()).expect("undo sketch edit");
        assert_eq!(session.document().sketches, vec![sketch.clone()]);

        session
            .execute(
                DocumentCommand::RemoveSketch { sketch_id },
                session.revision(),
            )
            .expect("remove sketch");
        assert!(session.document().sketches.is_empty());
        session
            .undo(session.revision())
            .expect("undo sketch removal");
        assert_eq!(session.document().sketches, vec![sketch]);
    }

    #[test]
    fn granular_sketch_commands_preserve_ids_and_batch_dependent_deletions() {
        let mut session = new_session();
        let mut sketch = Sketch::new("Editable profile", None);
        let line = SketchEntity::new(mecha_domain::SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.02, 0.0],
        });
        let line_id = line.id;
        let constraint =
            SketchConstraint::new(SketchConstraintKind::Horizontal { entity_id: line_id });
        let constraint_id = constraint.id;
        sketch.entities.push(line);
        sketch.constraints.push(constraint);
        let sketch_id = sketch.id;
        session
            .execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("create sketch");

        let extra = SketchEntity::new(mecha_domain::SketchGeometry::Point {
            position_m: [0.01, 0.02],
        });
        let extra_id = extra.id;
        session
            .execute(
                DocumentCommand::AddSketchEntity {
                    sketch_id,
                    entity: Box::new(extra),
                    index: Some(0),
                },
                session.revision(),
            )
            .expect("add point");
        assert_eq!(session.document().sketches[0].entities[0].id, extra_id);

        let mut moved = session.document().sketches[0].entities[0].clone();
        moved.geometry = mecha_domain::SketchGeometry::Point {
            position_m: [0.03, 0.04],
        };
        session
            .execute(
                DocumentCommand::UpdateSketchEntity {
                    sketch_id,
                    entity_id: extra_id,
                    entity: Box::new(moved),
                },
                session.revision(),
            )
            .expect("move point");

        let revision_before_rejection = session.revision();
        assert!(
            session
                .execute(
                    DocumentCommand::RemoveSketchEntity {
                        sketch_id,
                        entity_id: line_id,
                    },
                    revision_before_rejection,
                )
                .is_err()
        );
        assert_eq!(session.revision(), revision_before_rejection);
        assert_eq!(
            session.document().sketches[0].constraints[0].id,
            constraint_id
        );

        let receipt = session
            .execute_batch(
                vec![
                    DocumentCommand::RemoveSketchConstraint {
                        sketch_id,
                        constraint_id,
                    },
                    DocumentCommand::RemoveSketchEntity {
                        sketch_id,
                        entity_id: line_id,
                    },
                ],
                session.revision(),
            )
            .expect("remove dependent constraint and entity atomically");
        assert!(receipt.changed);
        assert_eq!(session.document().sketches[0].constraints.len(), 0);
        assert_eq!(session.document().sketches[0].entities.len(), 1);

        session
            .undo(session.revision())
            .expect("undo batch deletion");
        assert_eq!(
            session.document().sketches[0].constraints[0].id,
            constraint_id
        );
        assert_eq!(session.document().sketches[0].entities[1].id, line_id);
    }

    #[test]
    fn granular_constraint_edits_preserve_constraint_identity() {
        let mut session = new_session();
        let mut sketch = Sketch::new("Constraint edit", None);
        let line = SketchEntity::new(mecha_domain::SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.02, 0.0],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        let sketch_id = sketch.id;
        session
            .execute(
                DocumentCommand::AddSketch {
                    sketch: Box::new(sketch),
                    index: None,
                },
                session.revision(),
            )
            .expect("create sketch");

        let constraint =
            SketchConstraint::new(SketchConstraintKind::Horizontal { entity_id: line_id });
        let constraint_id = constraint.id;
        session
            .execute(
                DocumentCommand::AddSketchConstraint {
                    sketch_id,
                    constraint: Box::new(constraint),
                    index: None,
                },
                session.revision(),
            )
            .expect("add horizontal constraint");

        let replacement = SketchConstraint {
            id: constraint_id,
            definition: SketchConstraintKind::Vertical { entity_id: line_id },
        };
        session
            .execute(
                DocumentCommand::UpdateSketchConstraint {
                    sketch_id,
                    constraint_id,
                    constraint: Box::new(replacement),
                },
                session.revision(),
            )
            .expect("edit constraint");
        assert!(matches!(
            session.document().sketches[0].constraints[0].definition,
            SketchConstraintKind::Vertical { entity_id } if entity_id == line_id
        ));
        session
            .undo(session.revision())
            .expect("undo constraint edit");
        assert!(matches!(
            session.document().sketches[0].constraints[0].definition,
            SketchConstraintKind::Horizontal { entity_id } if entity_id == line_id
        ));
    }

    #[test]
    fn invalid_sketch_commands_are_rejected_without_mutating_session() {
        let mut session = new_session();
        let sketch = Sketch::new("Broken attachment", Some(Uuid::new_v4()));
        let result = session.execute(
            DocumentCommand::AddSketch {
                sketch: Box::new(sketch),
                index: None,
            },
            session.revision(),
        );

        assert!(matches!(
            result,
            Err(SessionError::Project(ProjectError::InvalidProject(message)))
                if message.contains("missing workplane frame")
        ));
        assert!(session.document().sketches.is_empty());
        assert_eq!(session.revision(), 0);
        assert!(!session.is_dirty());
    }

    fn add_component(session: &mut DocumentSession, name: &str) -> Component {
        let component = Component::placeholder(name);
        session
            .execute(
                DocumentCommand::AddComponent {
                    component: component.clone(),
                    index: None,
                },
                session.revision(),
            )
            .expect("component should be added");
        component
    }

    fn test_import_lineage(component_id: Uuid) -> ImportLineage {
        ImportLineage {
            id: Uuid::new_v4(),
            name: "Imported linkage".to_owned(),
            source_file_name: "linkage.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: "a".repeat(64),
            source_byte_length: 1024,
            source_unit: LengthUnit::Millimeter,
            source_file_length_units: Vec::new(),
            source_up_axis: UpAxis::Z,
            source_document_id: Some("source-document".to_owned()),
            importer: "mecha-import".to_owned(),
            importer_version: "0.1.0".to_owned(),
            identity_namespace: "step-xcaf-label-path".to_owned(),
            identity_contract_version: "1".to_owned(),
            identity_stability: ImportIdentityStability::SnapshotScoped,
            snapshot_complete: true,
            approved_revision: 1,
            approved_at_unix_ms: 1,
            mappings: vec![
                ImportIdentityMapping {
                    source_id: "definition/root".to_owned(),
                    entity_kind: ImportEntityKind::Definition,
                    definition_source_id: None,
                    component_id: None,
                    geometry_asset_id: None,
                },
                ImportIdentityMapping {
                    source_id: "occurrence/root/link".to_owned(),
                    entity_kind: ImportEntityKind::Occurrence,
                    definition_source_id: Some("definition/root".to_owned()),
                    component_id: Some(component_id),
                    geometry_asset_id: None,
                },
            ],
        }
    }

    fn test_geometry_asset() -> GeometryAsset {
        let source = b"source bytes";
        let mesh = b"mesh bytes";
        GeometryAsset {
            id: Uuid::new_v4(),
            name: "Imported part".to_owned(),
            source_file_name: "part.obj".to_owned(),
            source_format: mecha_domain::GeometryFormat::Obj,
            source_sha256: mecha_project::sha256_hex(source),
            source_byte_length: source.len() as u64,
            mesh_sha256: mecha_project::sha256_hex(mesh),
            mesh_byte_length: mesh.len() as u64,
            brep_sha256: None,
            brep_byte_length: None,
            brep_format: None,
            brep_kernel_id: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: mecha_domain::LengthUnit::Millimeter,
            source_up_axis: mecha_domain::UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "0.1.0".to_owned(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        }
    }

    #[test]
    fn reviewed_import_approval_commits_project_records_and_lineage_as_one_undo_step() {
        let mut session = new_session();
        let component = Component::placeholder("Imported link");
        let lineage = test_import_lineage(component.id);
        let receipt = commit_import_approval(
            &mut session,
            0,
            vec![DocumentCommand::AddComponent {
                component: component.clone(),
                index: None,
            }],
            lineage.clone(),
            &[],
        )
        .expect("approved import should commit atomically");

        assert!(receipt.changed);
        assert_eq!(session.document().components, vec![component]);
        assert_eq!(session.document().import_lineages, vec![lineage.clone()]);
        assert!(session.can_undo());

        session
            .undo(session.revision())
            .expect("approval should undo as one step");
        assert!(session.document().components.is_empty());
        assert!(session.document().import_lineages.is_empty());
    }

    #[test]
    fn reviewed_import_approval_requires_monotonic_lineage_revisions() {
        let mut session = new_session();
        let component = Component::placeholder("Imported link");
        let mut lineage = test_import_lineage(component.id);
        commit_import_approval(
            &mut session,
            0,
            vec![DocumentCommand::AddComponent {
                component,
                index: None,
            }],
            lineage.clone(),
            &[],
        )
        .expect("first approval should register revision one");

        let before = session.document().clone();
        lineage.source_sha256 = "b".repeat(64);
        assert!(matches!(
            commit_import_approval(&mut session, 1, Vec::new(), lineage.clone(), &[]),
            Err(SessionError::Project(ProjectError::InvalidProject(_)))
        ));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), 1);

        lineage.approved_revision = 2;
        commit_import_approval(&mut session, 1, Vec::new(), lineage.clone(), &[])
            .expect("second approval should advance exactly one revision");
        assert_eq!(session.document().import_lineages[0].approved_revision, 2);
        assert_eq!(
            session.document().import_lineages[0].source_sha256,
            "b".repeat(64)
        );
    }

    #[test]
    fn reviewed_import_approval_cannot_silently_drop_previous_occurrence_ownership() {
        let mut session = new_session();
        let first_component = add_component(&mut session, "Previously imported");
        let first = test_import_lineage(first_component.id);
        let lineage_id = first.id;
        let first_revision = session.revision();
        commit_import_approval(&mut session, first_revision, Vec::new(), first.clone(), &[])
            .expect("first lineage approval should commit");

        let second_component = Component::placeholder("Newly imported");
        let second_revision = session.revision();
        session
            .execute(
                DocumentCommand::AddComponent {
                    component: second_component.clone(),
                    index: None,
                },
                second_revision,
            )
            .expect("second component should exist before test update");

        let mut incomplete = first;
        incomplete.approved_revision = 2;
        incomplete.source_sha256 = "c".repeat(64);
        incomplete
            .mappings
            .retain(|mapping| mapping.entity_kind == ImportEntityKind::Definition);
        incomplete.mappings.push(ImportIdentityMapping {
            source_id: "occurrence/new".to_owned(),
            entity_kind: ImportEntityKind::Occurrence,
            definition_source_id: Some("definition/root".to_owned()),
            component_id: Some(second_component.id),
            geometry_asset_id: None,
        });
        let before = session.document().clone();
        let revision = session.revision();

        let error = commit_import_approval(&mut session, revision, Vec::new(), incomplete, &[])
            .expect_err("removed occurrence must not be forgotten without explicit approval");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("explicitly approve detachment")
        ));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), revision);
        assert_eq!(session.document().import_lineages[0].id, lineage_id);
    }

    #[test]
    fn explicitly_detaching_import_ownership_preserves_component_and_mechanical_dependencies() {
        let mut session = new_session();
        let mut imported_component = add_component(&mut session, "Previously imported component");
        let imported_asset = test_geometry_asset();
        imported_component.geometry_asset_id = Some(imported_asset.id);
        let geometry_revision = session.revision();
        session
            .execute(
                DocumentCommand::SetComponentGeometry {
                    component: Box::new(imported_component.clone()),
                    asset: Some(Box::new(imported_asset.clone())),
                },
                geometry_revision,
            )
            .expect("imported component geometry should be registered");
        let connected_component = add_component(&mut session, "Connected user component");

        let imported_body = AssemblyBody::new("Imported body", imported_component.id, true);
        let user_body = AssemblyBody::new("User body", connected_component.id, false);
        let imported_frame =
            ReferenceFrame::new("Imported datum", imported_body.id, Transform::identity());
        let user_frame = ReferenceFrame::new("User datum", user_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "User revolute joint",
            mecha_domain::JointType::Revolute,
            imported_body.id,
            user_body.id,
            imported_frame.id,
            user_frame.id,
        );
        let setup_revision = session.revision();
        session
            .execute_batch(
                vec![
                    DocumentCommand::AddAssemblyBody {
                        body: imported_body.clone(),
                    },
                    DocumentCommand::AddAssemblyBody {
                        body: user_body.clone(),
                    },
                    DocumentCommand::AddReferenceFrame {
                        frame: imported_frame.clone(),
                    },
                    DocumentCommand::AddReferenceFrame {
                        frame: user_frame.clone(),
                    },
                    DocumentCommand::AddAssemblyJoint {
                        joint: joint.clone(),
                    },
                ],
                setup_revision,
            )
            .expect("mechanical dependencies should be valid");

        let mut first = test_import_lineage(imported_component.id);
        first.mappings[0].geometry_asset_id = Some(imported_asset.id);
        let lineage_id = first.id;
        let first_revision = session.revision();
        commit_import_approval(&mut session, first_revision, Vec::new(), first.clone(), &[])
            .expect("first lineage approval should commit");

        let mut updated = first.clone();
        updated.approved_revision = 2;
        updated.source_sha256 = "d".repeat(64);
        updated.source_byte_length = 2048;
        updated
            .mappings
            .retain(|mapping| mapping.entity_kind == ImportEntityKind::Definition);

        let approval_revision = session.revision();
        commit_import_approval(
            &mut session,
            approval_revision,
            Vec::new(),
            updated,
            &[imported_component.id],
        )
        .expect("explicit detach should remove only lineage ownership");

        let document = session.document();
        assert_eq!(document.components.len(), 2);
        assert!(
            document
                .components
                .iter()
                .any(|item| item.id == imported_component.id)
        );
        assert_eq!(document.bodies, vec![imported_body, user_body]);
        assert_eq!(document.geometry_assets, vec![imported_asset.clone()]);
        assert_eq!(
            document.components[0].geometry_asset_id,
            Some(imported_asset.id)
        );
        assert_eq!(document.reference_frames, vec![imported_frame, user_frame]);
        assert_eq!(document.joints, vec![joint]);
        assert_eq!(document.import_lineages.len(), 1);
        assert_eq!(document.import_lineages[0].id, lineage_id);
        assert_eq!(document.import_lineages[0].approved_revision, 2);
        assert!(
            document.import_lineages[0]
                .mappings
                .iter()
                .all(|mapping| mapping.entity_kind == ImportEntityKind::Definition)
        );

        session
            .undo(session.revision())
            .expect("detach approval should undo");
        assert_eq!(
            session.document().import_lineages[0].mappings,
            first.mappings
        );
        assert_eq!(session.document().components.len(), 2);
        assert_eq!(session.document().joints.len(), 1);
    }

    #[test]
    fn import_detachment_rejects_removal_of_the_component_or_its_dependencies() {
        let mut session = new_session();
        let component = add_component(&mut session, "Detached but preserved");
        let connected_component = add_component(&mut session, "Connected component");
        let body = AssemblyBody::new("Preserved body", component.id, true);
        let connected_body = AssemblyBody::new("Connected body", connected_component.id, false);
        let frame = ReferenceFrame::new("Preserved frame", body.id, Transform::identity());
        let connected_frame =
            ReferenceFrame::new("Connected frame", connected_body.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Preserved revolute joint",
            mecha_domain::JointType::Revolute,
            body.id,
            connected_body.id,
            frame.id,
            connected_frame.id,
        );
        let setup_revision = session.revision();
        session
            .execute_batch(
                vec![
                    DocumentCommand::AddAssemblyBody { body: body.clone() },
                    DocumentCommand::AddAssemblyBody {
                        body: connected_body.clone(),
                    },
                    DocumentCommand::AddReferenceFrame {
                        frame: frame.clone(),
                    },
                    DocumentCommand::AddReferenceFrame {
                        frame: connected_frame.clone(),
                    },
                    DocumentCommand::AddAssemblyJoint {
                        joint: joint.clone(),
                    },
                ],
                setup_revision,
            )
            .expect("bodies, frames, and joint should be valid");

        let first = test_import_lineage(component.id);
        let first_revision = session.revision();
        commit_import_approval(&mut session, first_revision, Vec::new(), first.clone(), &[])
            .expect("lineage should register");

        let mut updated = first;
        updated.approved_revision = 2;
        updated.source_sha256 = "e".repeat(64);
        updated.source_byte_length = 4096;
        updated
            .mappings
            .retain(|mapping| mapping.entity_kind == ImportEntityKind::Definition);

        let revision = session.revision();
        let before = session.document().clone();
        let error = commit_import_approval(
            &mut session,
            revision,
            vec![DocumentCommand::RemoveReferenceFrame { frame_id: frame.id }],
            updated.clone(),
            &[component.id],
        )
        .expect_err("detach must preserve its mating frame");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("must not modify its component tree, geometry, bodies, frames")
        ));
        assert_eq!(session.document(), &before);

        let error = commit_import_approval(
            &mut session,
            revision,
            vec![DocumentCommand::RemoveAssemblyBody { body_id: body.id }],
            updated.clone(),
            &[component.id],
        )
        .expect_err("detach must preserve its rigid body");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("must not modify its component tree, geometry, bodies, frames")
        ));
        assert_eq!(session.document(), &before);

        let error = commit_import_approval(
            &mut session,
            revision,
            vec![DocumentCommand::RemoveAssemblyJoint { joint_id: joint.id }],
            updated.clone(),
            &[component.id],
        )
        .expect_err("detach must preserve its connected mechanical joint");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("must not modify its component tree, geometry, bodies, frames")
        ));
        assert_eq!(session.document(), &before);

        let error = commit_import_approval(
            &mut session,
            revision,
            vec![DocumentCommand::RemoveComponent {
                component_id: component.id,
            }],
            updated,
            &[component.id],
        )
        .expect_err("detach must preserve its native component");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("must not modify its component tree, geometry, bodies, frames")
        ));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), revision);
    }

    #[test]
    fn import_lineage_update_rejects_a_different_identity_namespace_or_contract() {
        let mut session = new_session();
        let component = add_component(&mut session, "Imported component");
        let lineage = test_import_lineage(component.id);
        let first_revision = session.revision();
        commit_import_approval(
            &mut session,
            first_revision,
            Vec::new(),
            lineage.clone(),
            &[],
        )
        .expect("initial lineage should commit");

        let mut changed_namespace = lineage.clone();
        changed_namespace.approved_revision = 2;
        changed_namespace.identity_namespace = "occt-xcaf-label-entry-path".to_owned();
        let revision = session.revision();
        let error =
            commit_import_approval(&mut session, revision, Vec::new(), changed_namespace, &[])
                .expect_err("an import identity namespace must not change within a lineage");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("identity namespace and contract must remain unchanged")
        ));
        assert_eq!(session.revision(), revision);
        assert_eq!(session.document().import_lineages[0], lineage);

        let mut changed_contract = lineage.clone();
        changed_contract.approved_revision = 2;
        changed_contract.identity_contract_version = "2".to_owned();
        let error =
            commit_import_approval(&mut session, revision, Vec::new(), changed_contract, &[])
                .expect_err("an import identity contract must not change within a lineage");
        assert!(matches!(
            error,
            SessionError::Project(ProjectError::InvalidProject(message))
                if message.contains("identity namespace and contract must remain unchanged")
        ));
        assert_eq!(session.revision(), revision);
        assert_eq!(session.document().import_lineages[0], lineage);
    }

    #[test]
    fn reviewed_import_approval_rejects_stale_or_untrusted_lineage_commands() {
        let mut session = new_session();
        let component = Component::placeholder("Imported link");
        let lineage = test_import_lineage(component.id);
        let error = commit_import_approval(
            &mut session,
            1,
            vec![DocumentCommand::AddComponent {
                component: component.clone(),
                index: None,
            }],
            lineage.clone(),
            &[],
        )
        .expect_err("stale preview revision must be rejected");
        assert!(matches!(error, SessionError::StaleRevision { .. }));
        assert_eq!(session.revision(), 0);
        assert!(session.document().components.is_empty());

        let error = commit_import_approval(
            &mut session,
            0,
            vec![DocumentCommand::AddImportLineage {
                lineage: Box::new(lineage.clone()),
                index: None,
            }],
            lineage,
            &[],
        )
        .expect_err("the approval API owns lineage mutation");
        assert!(matches!(error, SessionError::Project(_)));
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn import_lineage_add_update_remove_and_undo_are_atomic() {
        let mut session = new_session();
        let component = add_component(&mut session, "Imported link");
        let first = test_import_lineage(component.id);
        let lineage_id = first.id;
        let add = session
            .execute(
                DocumentCommand::AddImportLineage {
                    lineage: Box::new(first.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("lineage should be registered");
        assert!(add.changed);
        assert_eq!(session.document().import_lineages, vec![first.clone()]);

        let mut second = first.clone();
        second.approved_revision = 2;
        second.source_sha256 = "b".repeat(64);
        second.source_byte_length = 2048;
        let update = session
            .execute(
                DocumentCommand::UpdateImportLineage {
                    lineage: Box::new(second.clone()),
                },
                session.revision(),
            )
            .expect("approved lineage snapshot should be updated");
        assert!(update.changed);
        assert_eq!(session.document().import_lineages, vec![second]);

        session
            .undo(session.revision())
            .expect("update should undo");
        assert_eq!(session.document().import_lineages, vec![first.clone()]);
        session
            .redo(session.revision())
            .expect("update should redo");
        assert_eq!(session.document().import_lineages[0].approved_revision, 2);

        session
            .execute(
                DocumentCommand::RemoveImportLineage { lineage_id },
                session.revision(),
            )
            .expect("lineage can be detached without deleting components");
        assert!(session.document().import_lineages.is_empty());
        assert_eq!(session.document().components.len(), 1);

        session
            .undo(session.revision())
            .expect("detach should undo");
        assert_eq!(session.document().import_lineages[0].id, lineage_id);
        assert_eq!(session.document().components.len(), 1);
    }

    #[test]
    fn invalid_import_lineage_batch_rolls_back_geometry_and_history() {
        let mut session = new_session();
        let component = Component::placeholder("Unregistered target");
        let mut lineage = test_import_lineage(Uuid::new_v4());
        lineage
            .mappings
            .retain(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence);
        let before = session.document().clone();

        let error = session
            .execute_batch(
                vec![
                    DocumentCommand::AddComponent {
                        component: component.clone(),
                        index: None,
                    },
                    DocumentCommand::AddImportLineage {
                        lineage: Box::new(lineage),
                        index: None,
                    },
                ],
                session.revision(),
            )
            .expect_err("lineage mapping target must resolve in candidate state");
        assert!(matches!(error, SessionError::Project(_)));
        assert_eq!(session.document(), &before);
        assert!(!session.can_undo());
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn grounding_can_be_switched_in_one_atomic_batch() {
        let mut session = new_session();
        let first = Component::placeholder("Base");
        let second = Component::placeholder("Link");
        session
            .execute_batch(
                vec![
                    DocumentCommand::AddComponent {
                        component: first.clone(),
                        index: None,
                    },
                    DocumentCommand::AddComponent {
                        component: second.clone(),
                        index: None,
                    },
                    DocumentCommand::AddAssemblyBody {
                        body: AssemblyBody::new("Base body", first.id, true),
                    },
                    DocumentCommand::AddAssemblyBody {
                        body: AssemblyBody::new("Link body", second.id, false),
                    },
                ],
                session.revision(),
            )
            .expect("two-body assembly");

        let base_id = session.document().bodies[0].id;
        let link_id = session.document().bodies[1].id;
        session
            .execute_batch(
                vec![
                    DocumentCommand::SetAssemblyBodyGrounded {
                        body_id: base_id,
                        grounded: false,
                    },
                    DocumentCommand::SetAssemblyBodyGrounded {
                        body_id: link_id,
                        grounded: true,
                    },
                ],
                session.revision(),
            )
            .expect("switch grounding in one transaction");
        assert!(!session.document().bodies[0].grounded);
        assert!(session.document().bodies[1].grounded);

        session
            .undo(session.revision())
            .expect("grounding change should undo");
        assert!(session.document().bodies[0].grounded);
        assert!(!session.document().bodies[1].grounded);
    }

    #[test]
    fn geometry_import_is_one_undoable_transaction() {
        let mut session = new_session();
        let asset = test_geometry_asset();
        let component = Component::imported_part("Imported part", asset.id, Transform::identity());
        let body = AssemblyBody::new("Imported body", component.id, true);
        let frame = ReferenceFrame::new("Origin", body.id, Transform::identity());
        let receipt = session
            .execute(
                DocumentCommand::ImportGeometry {
                    component: Box::new(component.clone()),
                    asset: Some(Box::new(asset.clone())),
                    body: Box::new(body.clone()),
                    reference_frame: Box::new(frame.clone()),
                    index: None,
                },
                session.revision(),
            )
            .expect("geometry import should commit as one command");

        assert!(receipt.changed);
        assert_eq!(session.document().components, vec![component]);
        assert_eq!(session.document().geometry_assets, vec![asset]);
        assert_eq!(session.document().bodies, vec![body]);
        assert_eq!(session.document().reference_frames, vec![frame]);

        session
            .undo(session.revision())
            .expect("import should undo atomically");
        assert!(session.document().components.is_empty());
        assert!(session.document().geometry_assets.is_empty());
        assert!(session.document().bodies.is_empty());
        assert!(session.document().reference_frames.is_empty());

        session
            .redo(session.revision())
            .expect("import should redo atomically");
        assert_eq!(session.document().components.len(), 1);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(session.document().bodies.len(), 1);
        assert_eq!(session.document().reference_frames.len(), 1);
    }

    #[test]
    fn joint_addition_and_removal_are_undoable_and_validated() {
        let mut session = new_session();
        let component_a = Component::placeholder("Ground");
        let component_b = Component::placeholder("Link");
        session
            .execute_batch(
                vec![
                    DocumentCommand::AddComponent {
                        component: component_a.clone(),
                        index: None,
                    },
                    DocumentCommand::AddComponent {
                        component: component_b.clone(),
                        index: None,
                    },
                    DocumentCommand::AddAssemblyBody {
                        body: AssemblyBody::new("Ground", component_a.id, true),
                    },
                    DocumentCommand::AddAssemblyBody {
                        body: AssemblyBody::new("Link", component_b.id, false),
                    },
                ],
                session.revision(),
            )
            .expect("components and bodies should be added");

        let body_a = session.document().bodies[0].clone();
        let body_b = session.document().bodies[1].clone();
        let frame_a = ReferenceFrame::new("Ground frame", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new("Link frame", body_b.id, Transform::identity());
        session
            .execute_batch(
                vec![
                    DocumentCommand::AddReferenceFrame {
                        frame: frame_a.clone(),
                    },
                    DocumentCommand::AddReferenceFrame {
                        frame: frame_b.clone(),
                    },
                ],
                session.revision(),
            )
            .expect("reference frames should be added");

        let joint = AssemblyJoint::new(
            "Hinge",
            mecha_domain::JointType::Revolute,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        );
        session
            .execute(
                DocumentCommand::AddAssemblyJoint {
                    joint: joint.clone(),
                },
                session.revision(),
            )
            .expect("joint should be added");
        assert_eq!(session.document().joints, vec![joint.clone()]);
        session
            .undo(session.revision())
            .expect("joint addition should undo");
        assert!(session.document().joints.is_empty());
        session
            .redo(session.revision())
            .expect("joint addition should redo");
        assert_eq!(session.document().joints, vec![joint]);
    }

    #[test]
    fn invalid_import_batch_rolls_back_all_assembly_records() {
        let mut session = new_session();
        let asset = test_geometry_asset();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let wrong_body = AssemblyBody::new("Wrong body", Uuid::new_v4(), true);
        let frame = ReferenceFrame::new("Origin", wrong_body.id, Transform::identity());
        let error = session
            .execute(
                DocumentCommand::ImportGeometry {
                    component: Box::new(component),
                    asset: Some(Box::new(asset)),
                    body: Box::new(wrong_body),
                    reference_frame: Box::new(frame),
                    index: None,
                },
                session.revision(),
            )
            .expect_err("body must reference an existing component");
        assert!(matches!(error, SessionError::Project(_)));
        assert!(session.document().components.is_empty());
        assert!(session.document().geometry_assets.is_empty());
        assert!(session.document().bodies.is_empty());
        assert!(session.document().reference_frames.is_empty());
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn command_commits_one_validated_revision() {
        let mut session = new_session();
        let component = Component::placeholder("Chassis");

        let receipt = session
            .execute(
                DocumentCommand::AddComponent {
                    component: component.clone(),
                    index: None,
                },
                0,
            )
            .expect("valid component should be added");

        assert!(receipt.changed);
        assert_eq!(receipt.revision, 1);
        assert!(receipt.dirty);
        assert_eq!(session.document().components, vec![component]);
        assert!(session.can_undo());
    }

    #[test]
    fn stale_revision_is_rejected_without_mutation() {
        let mut session = new_session();
        let error = session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Stale".to_owned(),
                },
                9,
            )
            .expect_err("stale commands must fail");

        assert!(matches!(
            error,
            SessionError::StaleRevision {
                expected: 9,
                actual: 0
            }
        ));
        assert_eq!(session.document().name, "Rover");
        assert_eq!(session.revision(), 0);
        assert!(!session.can_undo());
    }

    #[test]
    fn invalid_command_is_atomic_and_does_not_enter_history() {
        let mut session = new_session();
        let component = add_component(&mut session, "Chassis");
        let before = session.document().clone();

        let error = session
            .execute(
                DocumentCommand::AddComponent {
                    component,
                    index: None,
                },
                session.revision(),
            )
            .expect_err("duplicate component ID must fail");

        assert!(matches!(error, SessionError::Project(_)));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), 1);
        assert!(!session.can_redo());
    }

    #[test]
    fn batch_commits_as_one_revision_and_one_undo_step() {
        let mut session = new_session();
        let component = Component::placeholder("Chassis");

        let receipt = session
            .execute_batch(
                vec![
                    DocumentCommand::RenameProject {
                        name: "Rover Mk II".to_owned(),
                    },
                    DocumentCommand::AddComponent {
                        component: component.clone(),
                        index: None,
                    },
                ],
                0,
            )
            .expect("valid batch should commit");

        assert!(receipt.changed);
        assert_eq!(receipt.revision, 1);
        assert_eq!(receipt.affected_ids.len(), 2);
        assert_eq!(session.document().name, "Rover Mk II");
        assert_eq!(session.document().components, vec![component]);

        session.undo(1).expect("batch should undo as one step");
        assert_eq!(session.document().name, "Rover");
        assert!(session.document().components.is_empty());

        session.redo(2).expect("batch should redo as one step");
        assert_eq!(session.document().name, "Rover Mk II");
        assert_eq!(session.document().components.len(), 1);
    }

    #[test]
    fn failed_batch_rolls_back_earlier_valid_commands() {
        let mut session = new_session();
        let component = Component::placeholder("Chassis");
        let mut invalid_transform = Transform::identity();
        invalid_transform.rotation_xyzw = [0.0, 0.0, 0.0, 2.0];

        let error = session
            .execute_batch(
                vec![
                    DocumentCommand::AddComponent {
                        component: component.clone(),
                        index: None,
                    },
                    DocumentCommand::SetComponentTransform {
                        component_id: component.id,
                        transform: invalid_transform,
                    },
                ],
                0,
            )
            .expect_err("the final invalid transform must abort the whole batch");

        assert!(matches!(error, SessionError::Project(_)));
        assert!(session.document().components.is_empty());
        assert_eq!(session.document().name, "Rover");
        assert_eq!(session.revision(), 0);
        assert!(!session.can_undo());
        assert!(!session.can_redo());
    }

    #[test]
    fn undo_and_redo_preserve_savepoint_and_advance_revision() {
        let mut session = new_session();
        let component = Component::placeholder("Chassis");
        session
            .execute(
                DocumentCommand::AddComponent {
                    component: component.clone(),
                    index: None,
                },
                0,
            )
            .expect("component should be added");
        assert!(session.is_dirty());

        let undo = session.undo(1).expect("add should be undoable");
        assert_eq!(undo.revision, 2);
        assert!(session.document().components.is_empty());
        assert!(!session.is_dirty());

        let redo = session.redo(2).expect("add should be redoable");
        assert_eq!(redo.revision, 3);
        assert_eq!(session.document().components, vec![component]);
        assert!(session.is_dirty());
    }

    #[test]
    fn saved_snapshot_remains_a_precise_savepoint_after_later_edits() {
        let mut session = new_session();
        let component = add_component(&mut session, "Chassis");
        let saved_snapshot = session.snapshot();

        session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Rover Mk II".to_owned(),
                },
                session.revision(),
            )
            .expect("rename should work");

        session
            .mark_saved(&saved_snapshot)
            .expect("snapshot belongs to this session");
        assert!(session.is_dirty());

        session
            .undo(session.revision())
            .expect("rename should be undoable");
        assert!(!session.is_dirty());
        assert_eq!(session.document().components[0], component);
    }

    #[test]
    fn removing_a_component_and_undoing_restores_its_original_order() {
        let mut session = new_session();
        let first = add_component(&mut session, "First");
        let second = add_component(&mut session, "Second");
        let third = add_component(&mut session, "Third");

        session
            .execute(
                DocumentCommand::RemoveComponent {
                    component_id: second.id,
                },
                session.revision(),
            )
            .expect("component should be removed");
        assert_eq!(
            session
                .document()
                .components
                .iter()
                .map(|component| component.id)
                .collect::<Vec<_>>(),
            vec![first.id, third.id]
        );

        session
            .undo(session.revision())
            .expect("removal should be undoable");
        assert_eq!(
            session
                .document()
                .components
                .iter()
                .map(|component| component.id)
                .collect::<Vec<_>>(),
            vec![first.id, second.id, third.id]
        );
    }

    #[test]
    fn a_new_command_after_undo_discards_the_redo_branch() {
        let mut session = new_session();
        add_component(&mut session, "Chassis");
        session
            .undo(session.revision())
            .expect("component addition should be undoable");
        assert!(session.can_redo());

        session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Changed branch".to_owned(),
                },
                session.revision(),
            )
            .expect("new command should be accepted");

        assert!(!session.can_redo());
    }

    #[test]
    fn snapshots_cannot_be_used_to_mark_another_session_saved() {
        let first = new_session();
        let snapshot = first.snapshot();
        let mut second = new_session();

        assert!(matches!(
            second.mark_saved(&snapshot),
            Err(SessionError::ForeignSnapshot)
        ));
    }

    #[test]
    fn component_rename_and_transform_commands_support_undo_and_redo() {
        let mut session = new_session();
        let component = add_component(&mut session, "Chassis");
        let component_id = component.id;

        session
            .execute(
                DocumentCommand::RenameComponent {
                    component_id,
                    name: "Main chassis".to_owned(),
                },
                session.revision(),
            )
            .expect("component should be renamed");

        let mut moved_transform = Transform::identity();
        moved_transform.position_m = [0.1, 0.2, 0.3];
        moved_transform.rotation_xyzw = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        session
            .execute(
                DocumentCommand::SetComponentTransform {
                    component_id,
                    transform: moved_transform.clone(),
                },
                session.revision(),
            )
            .expect("valid transform should be applied");

        let current = &session.document().components[0];
        assert_eq!(current.name, "Main chassis");
        assert_eq!(current.transform, moved_transform);

        session
            .undo(session.revision())
            .expect("transform should undo");
        assert_eq!(
            session.document().components[0].transform,
            Transform::identity()
        );

        session
            .undo(session.revision())
            .expect("rename should undo");
        assert_eq!(session.document().components[0].name, "Chassis");

        session
            .redo(session.revision())
            .expect("rename should redo");
        session
            .redo(session.revision())
            .expect("transform should redo");
        let current = &session.document().components[0];
        assert_eq!(current.name, "Main chassis");
        assert_eq!(current.transform, moved_transform);
    }

    #[test]
    fn invalid_transform_is_rejected_without_partial_commit() {
        let mut session = new_session();
        let component = add_component(&mut session, "Chassis");
        let before = session.document().clone();
        let mut invalid_transform = Transform::identity();
        invalid_transform.scale = [1.0, -1.0, 1.0];

        let error = session
            .execute(
                DocumentCommand::SetComponentTransform {
                    component_id: component.id,
                    transform: invalid_transform,
                },
                session.revision(),
            )
            .expect_err("negative scale must fail validation");

        assert!(matches!(error, SessionError::Project(_)));
        assert_eq!(session.document(), &before);
        assert_eq!(session.revision(), 1);

        session
            .undo(session.revision())
            .expect("only the add command is in history");
        assert!(session.document().components.is_empty());
    }

    #[test]
    fn undo_history_is_bounded_and_oldest_entries_are_dropped() {
        let mut session = new_session();

        for index in 0..=MAX_HISTORY_ENTRIES {
            session
                .execute(
                    DocumentCommand::RenameProject {
                        name: format!("Revision {index}"),
                    },
                    session.revision(),
                )
                .expect("unique project name should be accepted");
        }

        for _ in 0..MAX_HISTORY_ENTRIES {
            session
                .undo(session.revision())
                .expect("each retained history entry should be undoable");
        }

        assert!(!session.can_undo());
        assert_eq!(session.document().name, "Revision 0");
    }

    #[test]
    fn blank_names_are_rejected_without_changing_the_document() {
        let mut session = new_session();

        let error = session
            .execute(
                DocumentCommand::RenameProject {
                    name: "  ".to_owned(),
                },
                0,
            )
            .expect_err("blank names must fail");

        assert!(matches!(error, SessionError::Project(_)));
        assert_eq!(session.document().name, "Rover");
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn no_op_commands_do_not_create_revisions_or_history() {
        let mut session = new_session();
        let receipt = session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Rover".to_owned(),
                },
                0,
            )
            .expect("same-name rename is a valid no-op");

        assert!(!receipt.changed);
        assert_eq!(receipt.revision, 0);
        assert!(!session.can_undo());
    }
}
