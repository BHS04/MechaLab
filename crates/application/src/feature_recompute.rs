//! Deterministic feature fingerprints and atomic document publication.
//!
//! Geometry is evaluated and serialized by a worker before this module is
//! called. Publication accepts immutable, already-staged asset metadata and
//! commits all assets plus all feature-result references as one undoable
//! DocumentSession transaction. The sidecar store must retain staged objects
//! until this transaction succeeds or the objects are safely collectible.

use mecha_domain::{
    ExtrudeFeature, ExtrudeFeatureState, ExtrudeOperation, GeometryAsset, ProjectDocument, Sketch,
};
use mecha_geometry::{
    BackendShape, GeometryKernel, KernelDescriptor, KernelError, PlaneFrame3, SerializedShape,
    ShapeValidation, TessellationOptions, TriangleMesh,
};
use mecha_project::sha256_hex;
use serde_json::json;
use std::collections::{HashMap, HashSet};
use thiserror::Error;
use uuid::Uuid;

use crate::{
    DocumentCommand, DocumentSession, ExtrudeFeatureEvaluationError, PocketEvaluationError,
    SessionError, SketchProfileTolerance, evaluate_extrude_on_plane, evaluate_pocket_on_plane,
};

pub const FEATURE_EVALUATOR_VERSION: &str = "mechalab-parametric-evaluator-v2";

fn is_sha256_hex(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
}

fn is_kernel_format_identifier(value: &str) -> bool {
    let bytes = value.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 96
        && bytes[0].is_ascii_lowercase()
        && bytes
            .iter()
            .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"._-".contains(byte))
}

#[derive(Clone, Copy, Debug)]
/// Resolve a feature's sketch plane into the coordinate space used by its BREP.
///
/// An attached reference frame maps sketch-local coordinates into its owning
/// body's local coordinates. Feature solids are therefore stored in body-local
/// coordinates, while unplaced sketches remain in project coordinates. A
/// Pocket may use a different reference frame from its target only when both
/// frames belong to the same body.
#[derive(Debug, Error)]
pub enum FeaturePlaneResolutionError {
    #[error("feature {0} does not exist")]
    FeatureNotFound(Uuid),
    #[error("feature source sketch {0} does not exist")]
    SketchNotFound(Uuid),
    #[error("feature source sketch and feature reference-frame IDs do not match")]
    SketchReferenceMismatch,
    #[error("reference frame {0} does not exist")]
    ReferenceFrameNotFound(Uuid),
    #[error("reference frame {0} has no owning body")]
    ReferenceFrameBodyNotFound(Uuid),
    #[error("pocket target feature {0} does not exist")]
    PocketTargetNotFound(Uuid),
    #[error("pocket sketch and target solid are not in the same coordinate space")]
    IncompatiblePocketCoordinateSpace,
    #[error(transparent)]
    Placement(#[from] crate::SketchPlacementError),
}

/// Resolve the local sketch plane used to generate this feature's BREP.
/// For a Pocket, also validates that its target solid belongs to the same
/// project coordinate space or the same owning body.
pub fn resolve_feature_plane(
    document: &ProjectDocument,
    feature_id: Uuid,
) -> Result<PlaneFrame3, FeaturePlaneResolutionError> {
    let feature = document
        .extrude_features
        .iter()
        .find(|feature| feature.id == feature_id)
        .ok_or(FeaturePlaneResolutionError::FeatureNotFound(feature_id))?;
    let sketch = document
        .sketches
        .iter()
        .find(|sketch| sketch.id == feature.source_sketch_id)
        .ok_or(FeaturePlaneResolutionError::SketchNotFound(
            feature.source_sketch_id,
        ))?;
    if sketch.reference_frame_id != feature.source_reference_frame_id {
        return Err(FeaturePlaneResolutionError::SketchReferenceMismatch);
    }

    let source_frame = resolve_reference_frame(document, feature.source_reference_frame_id)?;
    if let ExtrudeOperation::Pocket { target_feature_id } = feature.operation {
        let target = document
            .extrude_features
            .iter()
            .find(|candidate| candidate.id == target_feature_id)
            .ok_or(FeaturePlaneResolutionError::PocketTargetNotFound(
                target_feature_id,
            ))?;
        let target_sketch = document
            .sketches
            .iter()
            .find(|candidate| candidate.id == target.source_sketch_id)
            .ok_or(FeaturePlaneResolutionError::SketchNotFound(
                target.source_sketch_id,
            ))?;
        if target_sketch.reference_frame_id != target.source_reference_frame_id {
            return Err(FeaturePlaneResolutionError::SketchReferenceMismatch);
        }
        let target_frame = resolve_reference_frame(document, target.source_reference_frame_id)?;
        match (source_frame.as_ref(), target_frame.as_ref()) {
            (None, None) => {}
            (Some(source), Some(target)) if source.0 == target.0 => {}
            _ => {
                return Err(
                    FeaturePlaneResolutionError::IncompatiblePocketCoordinateSpace,
                );
            }
        }
    }

    match source_frame {
        None => Ok(PlaneFrame3::IDENTITY),
        Some((_, transform)) => Ok(transform.sketch_plane().to_kernel_frame()?),
    }
}

fn resolve_reference_frame(
    document: &ProjectDocument,
    frame_id: Option<Uuid>,
) -> Result<Option<(Uuid, crate::RigidTransform)>, FeaturePlaneResolutionError> {
    let Some(frame_id) = frame_id else {
        return Ok(None);
    };
    let frame = document
        .reference_frames
        .iter()
        .find(|frame| frame.id == frame_id)
        .ok_or(FeaturePlaneResolutionError::ReferenceFrameNotFound(
            frame_id,
        ))?;
    if !document
        .bodies
        .iter()
        .any(|body| body.id == frame.body_id)
    {
        return Err(FeaturePlaneResolutionError::ReferenceFrameBodyNotFound(
            frame.id,
        ));
    }
    let transform = crate::RigidTransform::from_transform(&frame.transform)?;
    Ok(Some((frame.body_id, transform)))
}

pub struct FeatureFingerprintContext<'a> {
    /// Sketch-local plane resolved into the target solid's local coordinates.
    pub plane: PlaneFrame3,
    pub kernel: &'a KernelDescriptor,
    /// Backend serialization format selected for newly generated BREP objects.
    pub brep_format: &'a str,
    /// Profile/geometry linear tolerance in SI metres.
    pub linear_tolerance_m: f64,
}

#[derive(Debug, Error)]
pub enum FeatureFingerprintError {
    #[error("feature {0} does not exist")]
    FeatureNotFound(Uuid),
    #[error("source sketch {0} does not exist")]
    SketchNotFound(Uuid),
    #[error("profile entity {entity_id} is missing from sketch {sketch_id}")]
    ProfileEntityMissing { sketch_id: Uuid, entity_id: Uuid },
    #[error("pocket target feature {0} is not ready for recomputation")]
    TargetNotReady(Uuid),
    #[error("pocket target BREP was created by a different geometry backend")]
    TargetKernelMismatch,
    #[error("the sketch placement does not match the feature's source sketch")]
    SketchReferenceMismatch,
    #[error("invalid plane frame: {0}")]
    InvalidPlane(String),
    #[error("kernel descriptor is invalid: {0}")]
    InvalidKernel(String),
    #[error("fingerprint linear tolerance must be finite and positive")]
    InvalidTolerance,
    #[error("BREP format must be a stable lowercase identifier")]
    InvalidBrepFormat,
    #[error("the selected kernel does not support placed extrusion")]
    PlacedExtrusionUnsupported,
    #[error("the selected kernel does not support required capability {0:?}")]
    UnsupportedKernelCapability(mecha_geometry::KernelCapability),
    #[error("fingerprint serialization failed: {0}")]
    Serialization(#[from] serde_json::Error),
}

/// Compute a canonical SHA-256 fingerprint for one feature evaluation.
///
/// The payload intentionally excludes display names, timestamps, presentation
/// order, and worker completion order. Selected geometry follows the persistent
/// profile entity order, and JSON object keys are canonicalized by serde_json.
pub fn compute_feature_fingerprint(
    document: &ProjectDocument,
    feature_id: Uuid,
    context: FeatureFingerprintContext<'_>,
) -> Result<String, FeatureFingerprintError> {
    context
        .plane
        .validate()
        .map_err(|error| FeatureFingerprintError::InvalidPlane(error.to_string()))?;
    context
        .kernel
        .validate()
        .map_err(|error| FeatureFingerprintError::InvalidKernel(error.to_string()))?;
    if !context.linear_tolerance_m.is_finite() || context.linear_tolerance_m <= 0.0 {
        return Err(FeatureFingerprintError::InvalidTolerance);
    }
    if !is_kernel_format_identifier(context.brep_format) {
        return Err(FeatureFingerprintError::InvalidBrepFormat);
    }
    if context.plane != PlaneFrame3::IDENTITY
        && !context
            .kernel
            .supports(mecha_geometry::KernelCapability::PlacedExtrusion)
    {
        return Err(FeatureFingerprintError::PlacedExtrusionUnsupported);
    }

    let feature = document
        .extrude_features
        .iter()
        .find(|feature| feature.id == feature_id)
        .ok_or(FeatureFingerprintError::FeatureNotFound(feature_id))?;
    if !context
        .kernel
        .supports(mecha_geometry::KernelCapability::Extrusion)
    {
        return Err(FeatureFingerprintError::UnsupportedKernelCapability(
            mecha_geometry::KernelCapability::Extrusion,
        ));
    }
    if matches!(feature.operation, ExtrudeOperation::Pocket { .. })
        && !context
            .kernel
            .supports(mecha_geometry::KernelCapability::BooleanDifference)
    {
        return Err(FeatureFingerprintError::UnsupportedKernelCapability(
            mecha_geometry::KernelCapability::BooleanDifference,
        ));
    }

    let sketch = document
        .sketches
        .iter()
        .find(|sketch| sketch.id == feature.source_sketch_id)
        .ok_or(FeatureFingerprintError::SketchNotFound(
            feature.source_sketch_id,
        ))?;
    if sketch.reference_frame_id != feature.source_reference_frame_id {
        return Err(FeatureFingerprintError::SketchReferenceMismatch);
    }

    let mut profile_entities = Vec::with_capacity(feature.profile_entity_ids.len());
    for entity_id in &feature.profile_entity_ids {
        let entity = sketch
            .entities
            .iter()
            .find(|entity| entity.id == *entity_id)
            .ok_or(FeatureFingerprintError::ProfileEntityMissing {
                sketch_id: sketch.id,
                entity_id: *entity_id,
            })?;
        profile_entities.push(json!({
            "entity_id": entity.id,
            "construction": entity.construction,
            "geometry": entity.geometry,
        }));
    }

    let upstream = match feature.operation {
        ExtrudeOperation::NewSolid => None,
        ExtrudeOperation::Pocket { target_feature_id } => Some({
            let target = document
                .extrude_features
                .iter()
                .find(|candidate| candidate.id == target_feature_id)
                .filter(|target| {
                    target.state == ExtrudeFeatureState::UpToDate
                        && target.input_fingerprint_sha256.is_some()
                })
                .ok_or(FeatureFingerprintError::TargetNotReady(target_feature_id))?;
            let asset_id = target
                .result_geometry_asset_id
                .ok_or(FeatureFingerprintError::TargetNotReady(target_feature_id))?;
            let asset = document
                .geometry_assets
                .iter()
                .find(|asset| asset.id == asset_id)
                .ok_or(FeatureFingerprintError::TargetNotReady(target_feature_id))?;
            if asset.brep_kernel_id.as_deref() != Some(context.kernel.backend_id.as_str()) {
                return Err(FeatureFingerprintError::TargetKernelMismatch);
            }
            let brep_sha256 = asset
                .brep_sha256
                .as_deref()
                .ok_or(FeatureFingerprintError::TargetNotReady(target_feature_id))?;
            json!({
                "feature_id": target.id,
                "input_fingerprint_sha256": target.input_fingerprint_sha256,
                "brep_sha256": brep_sha256,
                "brep_format": asset.brep_format,
                "brep_kernel_version": asset.brep_kernel_version,
            })
        }),
    };

    let payload = json!({
        "contract": FEATURE_EVALUATOR_VERSION,
        "feature_id": feature.id,
        "operation": feature.operation,
        "direction": feature.direction,
        "source_sketch_id": feature.source_sketch_id,
        "source_reference_frame_id": feature.source_reference_frame_id,
        "profile_signature_sha256": feature.profile_signature_sha256,
        "profile_entities": profile_entities,
        "distance_m": feature.distance_m,
        "linear_tolerance_m": context.linear_tolerance_m,
        "resolved_plane": context.plane,
        "upstream": upstream,
        "kernel": {
            "api_version": context.kernel.api_version,
            "backend_id": context.kernel.backend_id.as_str(),
            "backend_version": context.kernel.backend_version,
            "brep_format": context.brep_format,
        },
    });
    let bytes = serde_json::to_vec(&payload)?;
    Ok(sha256_hex(&bytes))
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FeatureRecomputeAction {
    /// Evaluate this feature on the geometry worker, then publish its result
    /// against the same document revision and fingerprint.
    Evaluate {
        feature_id: Uuid,
        input_fingerprint_sha256: String,
    },
}

#[derive(Debug, Error)]
pub enum FeatureRecomputePlanningError {
    #[error(transparent)]
    Graph(#[from] crate::FeatureGraphError),
    #[error(transparent)]
    Fingerprint(#[from] FeatureFingerprintError),
    #[error("feature {0} has no resolved sketch plane")]
    MissingPlane(Uuid),
}

/// Return the first feature that must be evaluated in deterministic dependency
/// order. Assets count as cache hits only when the sidecar layer has verified
/// their actual BREP and mesh bytes and the metadata matches this kernel build.
///
/// Call again after each successful publication. This incremental design lets
/// a downstream pocket fingerprint include the newly published upstream BREP
/// hash without predicting geometry before the kernel has produced it.
pub fn next_feature_recompute_action(
    document: &ProjectDocument,
    plane_frames: &HashMap<Uuid, PlaneFrame3>,
    kernel: &KernelDescriptor,
    brep_format: &str,
    linear_tolerance_m: f64,
    verified_asset_ids: &HashSet<Uuid>,
) -> Result<Option<FeatureRecomputeAction>, FeatureRecomputePlanningError> {
    let evaluation_plan = crate::FeatureEvaluationPlan::build(&document.extrude_features)?;
    for feature_id in evaluation_plan.ordered_feature_ids {
        let plane = plane_frames
            .get(&feature_id)
            .copied()
            .ok_or(FeatureRecomputePlanningError::MissingPlane(feature_id))?;
        let fingerprint = compute_feature_fingerprint(
            document,
            feature_id,
            FeatureFingerprintContext {
                plane,
                kernel,
                brep_format,
                linear_tolerance_m,
            },
        )?;
        let feature = document
            .extrude_features
            .iter()
            .find(|feature| feature.id == feature_id)
            .expect("evaluation plan only contains document feature IDs");

        let cached_asset_is_valid = feature
            .result_geometry_asset_id
            .and_then(|asset_id| {
                document
                    .geometry_assets
                    .iter()
                    .find(|asset| asset.id == asset_id)
            })
            .is_some_and(|asset| {
                verified_asset_ids.contains(&asset.id)
                    && asset.brep_sha256.as_deref().is_some_and(is_sha256_hex)
                    && asset.brep_byte_length.is_some_and(|length| length > 0)
                    && asset.brep_kernel_id.as_deref() == Some(kernel.backend_id.as_str())
                    && asset.brep_format.as_deref() == Some(brep_format)
                    && asset.brep_kernel_version.as_deref() == Some(kernel.backend_version.as_str())
                    && asset.mesh_byte_length > 0
                    && is_sha256_hex(&asset.mesh_sha256)
            });

        let cache_hit = feature.state == ExtrudeFeatureState::UpToDate
            && feature.input_fingerprint_sha256.as_deref() == Some(fingerprint.as_str())
            && feature.evaluator_version.as_deref() == Some(FEATURE_EVALUATOR_VERSION)
            && cached_asset_is_valid;
        if !cache_hit {
            return Ok(Some(FeatureRecomputeAction::Evaluate {
                feature_id,
                input_fingerprint_sha256: fingerprint,
            }));
        }
    }
    Ok(None)
}

/// Identity for one worker evaluation request. A newer request supersedes
/// every earlier ticket, even when it targets the same feature.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FeatureRecomputeTicket {
    pub generation: u64,
    pub document_revision: u64,
    pub feature_id: Uuid,
    pub input_fingerprint_sha256: String,
}

/// UI-thread-owned request coordinator. It does not execute kernel work; it
/// decides whether a returned worker result is still eligible for publication.
#[derive(Clone, Debug, Default)]
pub struct FeatureRecomputeCoordinator {
    generation: u64,
    active: Option<FeatureRecomputeTicket>,
}

impl FeatureRecomputeCoordinator {
    pub fn begin(
        &mut self,
        document_revision: u64,
        feature_id: Uuid,
        input_fingerprint_sha256: impl Into<String>,
    ) -> Result<FeatureRecomputeTicket, FeatureEvaluationError> {
        let input_fingerprint_sha256 = input_fingerprint_sha256.into();
        if !is_sha256_hex(&input_fingerprint_sha256) {
            return Err(FeatureEvaluationError::InvalidFingerprint);
        }
        self.generation = self.generation.wrapping_add(1);
        let ticket = FeatureRecomputeTicket {
            generation: self.generation,
            document_revision,
            feature_id,
            input_fingerprint_sha256,
        };
        self.active = Some(ticket.clone());
        Ok(ticket)
    }

    #[must_use]
    pub fn accepts(
        &self,
        ticket: &FeatureRecomputeTicket,
        current_document_revision: u64,
        current_feature_id: Uuid,
        current_input_fingerprint_sha256: &str,
    ) -> bool {
        self.active.as_ref() == Some(ticket)
            && ticket.document_revision == current_document_revision
            && ticket.feature_id == current_feature_id
            && ticket.input_fingerprint_sha256 == current_input_fingerprint_sha256
    }

    /// Clear only the matching request; a late completion cannot clear a newer
    /// request that superseded it.
    pub fn complete(&mut self, ticket: &FeatureRecomputeTicket) -> bool {
        if self.active.as_ref() != Some(ticket) {
            return false;
        }
        self.active = None;
        true
    }

    pub fn cancel(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.active = None;
    }

    #[must_use]
    pub fn active_ticket(&self) -> Option<&FeatureRecomputeTicket> {
        self.active.as_ref()
    }
}

/// Immutable, revision-tagged inputs for one geometry-worker evaluation.
/// Native shapes are never included: a pocket receives serialized target BREP
/// bytes and deserializes them inside the worker that owns its kernel instance.
#[derive(Clone, Debug)]
pub struct FeatureEvaluationSnapshot {
    pub document_revision: u64,
    pub input_fingerprint_sha256: String,
    pub feature: ExtrudeFeature,
    pub sketch: Sketch,
    pub plane: PlaneFrame3,
    pub target_feature: Option<ExtrudeFeature>,
    pub target_brep: Option<SerializedShape>,
}

/// Worker output contains only owned neutral data. BackendShape is dropped on
/// the worker after validation, tessellation, and serialization are complete.
#[derive(Clone, Debug)]
pub struct FeatureEvaluationOutput {
    pub document_revision: u64,
    pub feature_id: Uuid,
    pub input_fingerprint_sha256: String,
    pub feature: ExtrudeFeature,
    pub serialized_shape: SerializedShape,
    pub mesh: TriangleMesh,
    pub validation: ShapeValidation,
}

#[derive(Debug, Error)]
pub enum FeatureEvaluationError {
    #[error("feature input fingerprint is not a lowercase SHA-256 digest")]
    InvalidFingerprint,
    #[error("the supplied target feature/BREP does not match the pocket dependency")]
    InvalidPocketTarget,
    #[error("pocket evaluation requires the target feature and its serialized BREP")]
    MissingPocketTarget,
    #[error(transparent)]
    Extrude(#[from] ExtrudeFeatureEvaluationError),
    #[error(transparent)]
    Pocket(#[from] PocketEvaluationError),
    #[error(transparent)]
    Kernel(#[from] KernelError),
}

/// Evaluate one immutable feature snapshot on a geometry worker. This function
/// is synchronous by design; callers run it on a bounded worker thread/queue,
/// never from the viewport paint or input handlers.
pub fn evaluate_feature_snapshot(
    kernel: &dyn GeometryKernel,
    snapshot: FeatureEvaluationSnapshot,
    profile_tolerance: SketchProfileTolerance,
    tessellation: TessellationOptions,
) -> Result<FeatureEvaluationOutput, FeatureEvaluationError> {
    if !is_sha256_hex(&snapshot.input_fingerprint_sha256) {
        return Err(FeatureEvaluationError::InvalidFingerprint);
    }
    snapshot.plane.validate()?;
    tessellation.validate()?;
    let solid: BackendShape = match snapshot.feature.operation {
        ExtrudeOperation::NewSolid => {
            if snapshot.target_feature.is_some() || snapshot.target_brep.is_some() {
                return Err(FeatureEvaluationError::InvalidPocketTarget);
            }
            evaluate_extrude_on_plane(
                kernel,
                &snapshot.sketch,
                &snapshot.feature,
                &snapshot.plane,
                profile_tolerance,
            )?
        }
        ExtrudeOperation::Pocket { target_feature_id } => {
            let target_feature = snapshot
                .target_feature
                .as_ref()
                .ok_or(FeatureEvaluationError::MissingPocketTarget)?;
            let target_brep = snapshot
                .target_brep
                .as_ref()
                .ok_or(FeatureEvaluationError::MissingPocketTarget)?;
            if target_feature.id != target_feature_id
                || target_brep.backend_id != kernel.descriptor().backend_id
            {
                return Err(FeatureEvaluationError::InvalidPocketTarget);
            }
            let target_solid = kernel.deserialize_shape(target_brep)?;
            evaluate_pocket_on_plane(
                kernel,
                &snapshot.sketch,
                &snapshot.feature,
                target_feature,
                &target_solid,
                &snapshot.plane,
                profile_tolerance,
            )?
        }
    };
    let validation = kernel.validate_shape(&solid)?;
    validation.validate()?;
    if !validation.is_valid || validation.solid_count != 1 {
        return Err(KernelError::BackendFailure(
            "feature evaluation did not produce exactly one valid solid".to_owned(),
        )
        .into());
    }
    let mesh = kernel.tessellate(&solid, tessellation)?;
    mesh.validate()?;
    let serialized_shape = kernel.serialize_shape(&solid)?;
    serialized_shape.validate()?;
    if serialized_shape.backend_id != kernel.descriptor().backend_id
        || serialized_shape.backend_version != kernel.descriptor().backend_version
    {
        return Err(KernelError::InvalidSerializedShape.into());
    }

    let mut feature = snapshot.feature;
    feature.state = ExtrudeFeatureState::UpToDate;
    feature.result_geometry_asset_id = None;
    feature.input_fingerprint_sha256 = Some(snapshot.input_fingerprint_sha256.clone());
    feature.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
    feature.last_error = None;

    Ok(FeatureEvaluationOutput {
        document_revision: snapshot.document_revision,
        feature_id: feature.id,
        input_fingerprint_sha256: snapshot.input_fingerprint_sha256,
        feature,
        serialized_shape,
        mesh,
        validation,
    })
}

#[derive(Clone, Debug)]
pub struct FeatureResultPublication {
    /// The complete feature record after successful geometry evaluation.
    pub feature: ExtrudeFeature,
    /// Immutable BREP and display-mesh metadata for this feature's result.
    pub asset: GeometryAsset,
}

/// Atomically publish a complete recompute result set as one undoable history
/// entry. All binary objects must already be staged under immutable content
/// hashes; this function changes only the project manifest/session state.
pub fn publish_feature_results(
    session: &mut DocumentSession,
    expected_revision: u64,
    publications: Vec<FeatureResultPublication>,
) -> Result<crate::CommandReceipt, FeaturePublicationError> {
    if publications.is_empty() {
        return Err(FeaturePublicationError::EmptyPublication);
    }
    let evaluation_plan =
        crate::FeatureEvaluationPlan::build(&session.document().extrude_features)?;
    let evaluation_order: HashMap<_, _> = evaluation_plan
        .ordered_feature_ids
        .into_iter()
        .enumerate()
        .map(|(index, feature_id)| (feature_id, index))
        .collect();
    let mut publications = publications;
    if publications
        .iter()
        .any(|publication| !evaluation_order.contains_key(&publication.feature.id))
    {
        return Err(FeaturePublicationError::UnknownFeature);
    }
    publications.sort_by_key(|publication| evaluation_order[&publication.feature.id]);

    let mut feature_ids = HashSet::with_capacity(publications.len());
    let mut asset_ids = HashSet::with_capacity(publications.len());
    let mut commands = Vec::with_capacity(publications.len() * 2);

    for publication in &publications {
        let feature = &publication.feature;
        let asset = &publication.asset;
        if !feature_ids.insert(feature.id) {
            return Err(FeaturePublicationError::DuplicateFeature(feature.id));
        }
        if !asset_ids.insert(asset.id) {
            return Err(FeaturePublicationError::DuplicateAsset(asset.id));
        }
        if feature.state != ExtrudeFeatureState::UpToDate
            || feature.result_geometry_asset_id != Some(asset.id)
            || feature
                .input_fingerprint_sha256
                .as_deref()
                .is_none_or(|value| !is_sha256_hex(value))
            || feature.evaluator_version.as_deref() != Some(FEATURE_EVALUATOR_VERSION)
            || asset
                .brep_sha256
                .as_deref()
                .is_none_or(|value| !is_sha256_hex(value))
            || asset.brep_byte_length.unwrap_or_default() == 0
            || asset.brep_kernel_id.is_none()
            || asset.brep_format.is_none()
            || asset.brep_kernel_version.is_none()
            || !is_sha256_hex(&asset.mesh_sha256)
            || asset.mesh_byte_length == 0
        {
            return Err(FeaturePublicationError::InvalidResult(feature.id));
        }
    }

    // Track previous result assets so replacements can be detached in the
    // same undoable transaction. The inverse batch restores assets before
    // restoring feature references.
    let previous_results: HashSet<_> = publications
        .iter()
        .filter_map(|publication| {
            session
                .document()
                .extrude_features
                .iter()
                .find(|feature| feature.id == publication.feature.id)
                .and_then(|feature| feature.result_geometry_asset_id)
                .filter(|asset_id| *asset_id != publication.asset.id)
        })
        .collect();

    // Register every immutable asset before updating any feature reference.
    // execute_batch validates only after all commands have been applied.
    for publication in publications {
        commands.push(DocumentCommand::AddGeometryAsset {
            asset: Box::new(publication.asset),
            index: None,
        });
        commands.push(DocumentCommand::UpdateExtrudeFeature {
            feature: Box::new(publication.feature),
        });
    }

    let mut retained_asset_ids: HashSet<_> = session
        .document()
        .components
        .iter()
        .filter_map(|component| component.geometry_asset_id)
        .collect();
    for feature in &session.document().extrude_features {
        if !feature_ids.contains(&feature.id)
            && let Some(asset_id) = feature.result_geometry_asset_id
        {
            retained_asset_ids.insert(asset_id);
        }
    }
    for asset_id in previous_results.difference(&retained_asset_ids) {
        commands.push(DocumentCommand::RemoveGeometryAsset {
            asset_id: *asset_id,
        });
    }

    Ok(session.execute_batch(commands, expected_revision)?)
}

#[derive(Debug, Error)]
pub enum FeaturePublicationError {
    #[error("a feature publication must contain at least one result")]
    EmptyPublication,
    #[error("feature {0} appears more than once in a publication")]
    DuplicateFeature(Uuid),
    #[error("geometry asset {0} appears more than once in a publication")]
    DuplicateAsset(Uuid),
    #[error("feature {0} or its geometry asset metadata is incomplete or inconsistent")]
    InvalidResult(Uuid),
    #[error("publication references a feature that is not in the active document")]
    UnknownFeature,
    #[error(transparent)]
    Graph(#[from] crate::FeatureGraphError),
    #[error(transparent)]
    Session(#[from] SessionError),
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Sketch, SketchEntity, SketchGeometry};
    use mecha_geometry::{BackendId, KernelCapability};

    fn descriptor() -> KernelDescriptor {
        KernelDescriptor {
            api_version: mecha_geometry::GEOMETRY_API_VERSION,
            backend_id: BackendId::new("truck").unwrap(),
            display_name: "Truck".to_owned(),
            backend_version: "truck-test".to_owned(),
            capabilities: vec![
                KernelCapability::Extrusion,
                KernelCapability::PlacedExtrusion,
                KernelCapability::BooleanDifference,
            ],
        }
    }

    fn document_with_profile() -> (ProjectDocument, Uuid) {
        let mut document = ProjectDocument::new("Fingerprint test");
        let mut sketch = Sketch::new("Profile", None);
        let corners = [[0.0, 0.0], [0.02, 0.0], [0.02, 0.01], [0.0, 0.01]];
        for (start_m, end_m) in corners
            .iter()
            .copied()
            .zip(corners.iter().copied().cycle().skip(1))
            .take(corners.len())
        {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::LineSegment {
                    start_m,
                    end_m,
                }));
        }
        let feature = crate::create_extrude_feature(
            &sketch,
            "Base",
            0.01,
            crate::SketchProfileTolerance::default(),
        )
        .unwrap();
        let feature_id = feature.id;
        document.sketches.push(sketch);
        document.extrude_features.push(feature);
        (document, feature_id)
    }

    #[test]
    fn recompute_coordinator_rejects_late_and_stale_worker_results() {
        let mut coordinator = FeatureRecomputeCoordinator::default();
        let feature_id = Uuid::new_v4();
        let first = coordinator.begin(4, feature_id, "a".repeat(64)).unwrap();
        let second = coordinator.begin(5, feature_id, "b".repeat(64)).unwrap();

        assert!(!coordinator.accepts(&first, 4, feature_id, &"a".repeat(64)));
        assert!(!coordinator.complete(&first));
        assert!(coordinator.accepts(&second, 5, feature_id, &"b".repeat(64)));
        assert!(!coordinator.accepts(&second, 6, feature_id, &"b".repeat(64)));
        assert!(!coordinator.accepts(&second, 5, feature_id, &"c".repeat(64)));
        assert!(coordinator.complete(&second));
        assert!(coordinator.active_ticket().is_none());
    }

    #[test]
    fn cancelling_recompute_invalidates_the_active_ticket() {
        let mut coordinator = FeatureRecomputeCoordinator::default();
        let ticket = coordinator
            .begin(1, Uuid::new_v4(), "d".repeat(64))
            .unwrap();
        coordinator.cancel();
        assert!(!coordinator.accepts(&ticket, 1, ticket.feature_id, &"d".repeat(64)));
        assert!(!coordinator.complete(&ticket));
    }

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn worker_evaluates_feature_and_returns_only_neutral_geometry_data() {
        let (document, feature_id) = document_with_profile();
        let sketch = document.sketches[0].clone();
        let feature = document
            .extrude_features
            .iter()
            .find(|feature| feature.id == feature_id)
            .unwrap()
            .clone();
        let kernel = crate::TruckKernel::new();
        let output = evaluate_feature_snapshot(
            &kernel,
            FeatureEvaluationSnapshot {
                document_revision: 17,
                input_fingerprint_sha256: "a".repeat(64),
                feature,
                sketch,
                plane: PlaneFrame3::IDENTITY,
                target_feature: None,
                target_brep: None,
            },
            crate::SketchProfileTolerance::default(),
            mecha_geometry::TessellationOptions {
                chordal_deviation_m: 1.0e-4,
                angular_deflection_rad: 0.25,
                max_triangles: 10_000,
            },
        )
        .unwrap();

        assert_eq!(output.document_revision, 17);
        assert_eq!(output.feature_id, feature_id);
        assert_eq!(output.feature.state, ExtrudeFeatureState::UpToDate);
        assert_eq!(output.feature.result_geometry_asset_id, None);
        assert_eq!(
            output.input_fingerprint_sha256,
            output.feature.input_fingerprint_sha256.unwrap()
        );
        assert!(output.validation.is_valid);
        assert_eq!(output.validation.solid_count, 1);
        assert!(!output.serialized_shape.bytes.is_empty());
        assert!(output.mesh.indices.len() >= 3);
    }

    #[test]
    fn fingerprint_is_deterministic_and_excludes_display_names() {
        let (mut document, feature_id) = document_with_profile();
        let kernel = descriptor();
        let context = FeatureFingerprintContext {
            plane: PlaneFrame3::IDENTITY,
            kernel: &kernel,
            brep_format: "truck-solid-json-v1",
            linear_tolerance_m: 1.0e-9,
        };
        let first = compute_feature_fingerprint(&document, feature_id, context).unwrap();
        document.extrude_features[0].name = "Renamed only".to_owned();
        let second = compute_feature_fingerprint(&document, feature_id, context).unwrap();
        assert_eq!(first, second);
        assert_eq!(first.len(), 64);
    }

    #[test]
    fn fingerprint_changes_when_profile_geometry_or_plane_changes() {
        let (mut document, feature_id) = document_with_profile();
        let kernel = descriptor();
        let first_context = FeatureFingerprintContext {
            plane: PlaneFrame3::IDENTITY,
            kernel: &kernel,
            brep_format: "truck-solid-json-v1",
            linear_tolerance_m: 1.0e-9,
        };
        let first = compute_feature_fingerprint(&document, feature_id, first_context).unwrap();
        if let SketchGeometry::LineSegment { end_m, .. } =
            &mut document.sketches[0].entities[0].geometry
        {
            end_m[0] += 0.001;
        }
        let changed_profile =
            compute_feature_fingerprint(&document, feature_id, first_context).unwrap();
        assert_ne!(first, changed_profile);

        let translated = FeatureFingerprintContext {
            plane: PlaneFrame3 {
                origin_m: [0.0, 0.0, 0.01],
                ..PlaneFrame3::IDENTITY
            },
            kernel: &kernel,
            brep_format: "truck-solid-json-v1",
            linear_tolerance_m: 1.0e-9,
        };
        assert_ne!(
            changed_profile,
            compute_feature_fingerprint(&document, feature_id, translated).unwrap()
        );
    }

    #[test]
    fn pocket_fingerprint_includes_upstream_result_content_hash() {
        let (mut document, base_id) = document_with_profile();
        let asset = test_asset();
        let base_index = document
            .extrude_features
            .iter()
            .position(|feature| feature.id == base_id)
            .unwrap();
        let base = &mut document.extrude_features[base_index];
        base.state = ExtrudeFeatureState::UpToDate;
        base.result_geometry_asset_id = Some(asset.id);
        base.input_fingerprint_sha256 = Some("a".repeat(64));
        base.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        document.geometry_assets.push(asset);

        let sketch = document.sketches[0].clone();
        let pocket = crate::create_pocket_feature(
            &sketch,
            "Pocket",
            0.002,
            base_id,
            crate::SketchProfileTolerance::default(),
        )
        .unwrap();
        let pocket_id = pocket.id;
        document.extrude_features.push(pocket);

        let kernel = descriptor();
        let context = FeatureFingerprintContext {
            plane: PlaneFrame3::IDENTITY,
            kernel: &kernel,
            brep_format: "truck-solid-json-v1",
            linear_tolerance_m: 1.0e-9,
        };
        let first = compute_feature_fingerprint(&document, pocket_id, context).unwrap();
        document.geometry_assets[0].brep_sha256 = Some("f".repeat(64));
        let second = compute_feature_fingerprint(&document, pocket_id, context).unwrap();
        assert_ne!(first, second);
    }

    #[test]
    fn profile_entity_order_is_persistent_and_fingerprinted() {
        let (mut document, feature_id) = document_with_profile();
        let kernel = descriptor();
        let context = FeatureFingerprintContext {
            plane: PlaneFrame3::IDENTITY,
            kernel: &kernel,
            brep_format: "truck-solid-json-v1",
            linear_tolerance_m: 1.0e-9,
        };
        let first = compute_feature_fingerprint(&document, feature_id, context).unwrap();
        document.extrude_features[0].profile_entity_ids.reverse();
        let second = compute_feature_fingerprint(&document, feature_id, context).unwrap();
        assert_ne!(first, second);
    }

    #[test]
    fn recompute_planner_evaluates_upstream_before_dependent_pocket() {
        let (mut document, base_id) = document_with_profile();
        let sketch = document.sketches[0].clone();
        let pocket = crate::create_pocket_feature(
            &sketch,
            "Pocket",
            0.002,
            base_id,
            crate::SketchProfileTolerance::default(),
        )
        .unwrap();
        let pocket_id = pocket.id;
        document.extrude_features.push(pocket);
        let planes = HashMap::from([
            (base_id, PlaneFrame3::IDENTITY),
            (pocket_id, PlaneFrame3::IDENTITY),
        ]);
        let kernel = descriptor();
        let action = next_feature_recompute_action(
            &document,
            &planes,
            &kernel,
            "truck-solid-json-v1",
            1.0e-9,
            &HashSet::new(),
        )
        .unwrap();
        assert!(matches!(
            action,
            Some(FeatureRecomputeAction::Evaluate { feature_id, .. }) if feature_id == base_id
        ));
    }

    #[test]
    fn recompute_planner_reuses_only_verified_matching_cache_entries() {
        let (mut document, feature_id) = document_with_profile();
        let kernel = descriptor();
        let context = FeatureFingerprintContext {
            plane: PlaneFrame3::IDENTITY,
            kernel: &kernel,
            brep_format: "truck-solid-json-v1",
            linear_tolerance_m: 1.0e-9,
        };
        let fingerprint = compute_feature_fingerprint(&document, feature_id, context).unwrap();
        let asset = test_asset();
        let feature = &mut document.extrude_features[0];
        feature.state = ExtrudeFeatureState::UpToDate;
        feature.result_geometry_asset_id = Some(asset.id);
        feature.input_fingerprint_sha256 = Some(fingerprint);
        feature.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        document.geometry_assets.push(asset.clone());

        let planes = HashMap::from([(feature_id, PlaneFrame3::IDENTITY)]);
        let verified = HashSet::from([asset.id]);
        document.extrude_features[0].evaluator_version =
            Some("mechalab-parametric-evaluator-old".to_owned());
        assert!(matches!(
            next_feature_recompute_action(
                &document,
                &planes,
                &kernel,
                "truck-solid-json-v1",
                1.0e-9,
                &verified,
            )
            .unwrap(),
            Some(FeatureRecomputeAction::Evaluate { feature_id: id, .. }) if id == feature_id
        ));
        document.extrude_features[0].evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        assert_eq!(
            next_feature_recompute_action(
                &document,
                &planes,
                &kernel,
                "truck-solid-json-v1",
                1.0e-9,
                &verified,
            )
            .unwrap(),
            None
        );
        assert!(matches!(
            next_feature_recompute_action(
                &document,
                &planes,
                &kernel,
                "truck-solid-json-v1",
                1.0e-9,
                &HashSet::new(),
            )
            .unwrap(),
            Some(FeatureRecomputeAction::Evaluate { feature_id: id, .. }) if id == feature_id
        ));
    }

    #[test]
    fn rejects_duplicate_feature_publication_ids_before_mutation() {
        let (document, feature_id) = document_with_profile();
        let session = DocumentSession::new_unsaved(document).unwrap();
        let feature = session
            .document()
            .extrude_features
            .iter()
            .find(|feature| feature.id == feature_id)
            .unwrap()
            .clone();
        let asset = test_asset();
        let mut ready = feature.clone();
        ready.state = ExtrudeFeatureState::UpToDate;
        ready.result_geometry_asset_id = Some(asset.id);
        ready.input_fingerprint_sha256 = Some("a".repeat(64));
        ready.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        let publication = FeatureResultPublication {
            feature: ready,
            asset,
        };
        let mut session = session;
        let expected_revision = session.revision();
        let result = publish_feature_results(
            &mut session,
            expected_revision,
            vec![publication.clone(), publication],
        );
        assert!(matches!(
            result,
            Err(FeaturePublicationError::DuplicateFeature(_))
        ));
        assert_eq!(session.document().geometry_assets.len(), 0);
    }

    #[test]
    fn publication_commits_assets_and_feature_results_as_one_undoable_step() {
        let (document, feature_id) = document_with_profile();
        let mut session = DocumentSession::new_unsaved(document).unwrap();
        let asset = test_asset();
        let mut feature = session.document().extrude_features[0].clone();
        feature.state = ExtrudeFeatureState::UpToDate;
        feature.result_geometry_asset_id = Some(asset.id);
        feature.input_fingerprint_sha256 = Some("a".repeat(64));
        feature.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());

        let revision = session.revision();
        let receipt = publish_feature_results(
            &mut session,
            revision,
            vec![FeatureResultPublication {
                feature,
                asset: asset.clone(),
            }],
        )
        .unwrap();
        assert!(receipt.changed);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(
            session.document().extrude_features[0].result_geometry_asset_id,
            Some(asset.id)
        );

        session.undo(session.revision()).unwrap();
        assert!(session.document().geometry_assets.is_empty());
        assert_eq!(
            session.document().extrude_features[0].state,
            ExtrudeFeatureState::NeedsRecompute
        );

        session.redo(session.revision()).unwrap();
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(
            session.document().extrude_features[0].result_geometry_asset_id,
            Some(asset.id)
        );
        assert_eq!(session.document().extrude_features[0].id, feature_id);
    }

    #[test]
    fn replacing_a_feature_result_retires_old_asset_and_undo_restores_it() {
        let (mut document, feature_id) = document_with_profile();
        let old_asset = test_asset();
        let new_asset = test_asset();
        let feature = &mut document.extrude_features[0];
        feature.state = ExtrudeFeatureState::UpToDate;
        feature.result_geometry_asset_id = Some(old_asset.id);
        feature.input_fingerprint_sha256 = Some("a".repeat(64));
        feature.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        document.geometry_assets.push(old_asset.clone());
        let mut session = DocumentSession::new_unsaved(document).unwrap();

        let mut updated_feature = session.document().extrude_features[0].clone();
        updated_feature.result_geometry_asset_id = Some(new_asset.id);
        updated_feature.input_fingerprint_sha256 = Some("b".repeat(64));
        let revision = session.revision();
        publish_feature_results(
            &mut session,
            revision,
            vec![FeatureResultPublication {
                feature: updated_feature,
                asset: new_asset.clone(),
            }],
        )
        .unwrap();

        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(session.document().geometry_assets[0].id, new_asset.id);
        assert_eq!(
            session.document().extrude_features[0].result_geometry_asset_id,
            Some(new_asset.id)
        );

        session.undo(session.revision()).unwrap();
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(session.document().geometry_assets[0].id, old_asset.id);
        assert_eq!(
            session.document().extrude_features[0].result_geometry_asset_id,
            Some(old_asset.id)
        );
        assert_eq!(session.document().extrude_features[0].id, feature_id);

        session.redo(session.revision()).unwrap();
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(session.document().geometry_assets[0].id, new_asset.id);
    }

    #[test]
    fn publication_reorders_reversed_results_into_dependency_order() {
        let (mut document, base_id) = document_with_profile();
        let sketch = document.sketches[0].clone();
        let pocket = crate::create_pocket_feature(
            &sketch,
            "Pocket",
            0.002,
            base_id,
            crate::SketchProfileTolerance::default(),
        )
        .unwrap();
        let pocket_id = pocket.id;
        document.extrude_features.push(pocket);
        let mut session = DocumentSession::new_unsaved(document).unwrap();

        let base_asset = test_asset();
        let pocket_asset = test_asset();
        let mut base = session
            .document()
            .extrude_features
            .iter()
            .find(|feature| feature.id == base_id)
            .unwrap()
            .clone();
        base.state = ExtrudeFeatureState::UpToDate;
        base.result_geometry_asset_id = Some(base_asset.id);
        base.input_fingerprint_sha256 = Some("a".repeat(64));
        base.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());

        let mut pocket = session
            .document()
            .extrude_features
            .iter()
            .find(|feature| feature.id == pocket_id)
            .unwrap()
            .clone();
        pocket.state = ExtrudeFeatureState::UpToDate;
        pocket.result_geometry_asset_id = Some(pocket_asset.id);
        pocket.input_fingerprint_sha256 = Some("b".repeat(64));
        pocket.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());

        let revision = session.revision();
        publish_feature_results(
            &mut session,
            revision,
            vec![
                FeatureResultPublication {
                    feature: pocket,
                    asset: pocket_asset.clone(),
                },
                FeatureResultPublication {
                    feature: base,
                    asset: base_asset.clone(),
                },
            ],
        )
        .unwrap();

        let committed_pocket = session
            .document()
            .extrude_features
            .iter()
            .find(|feature| feature.id == pocket_id)
            .unwrap();
        assert_eq!(committed_pocket.state, ExtrudeFeatureState::UpToDate);
        assert_eq!(
            committed_pocket.result_geometry_asset_id,
            Some(pocket_asset.id)
        );
        assert!(
            session
                .document()
                .geometry_assets
                .iter()
                .any(|asset| asset.id == base_asset.id)
        );
    }

    #[test]
    fn changing_an_upstream_result_invalidates_dependent_pocket_result() {
        let (mut document, base_id) = document_with_profile();
        let sketch = document.sketches[0].clone();
        let base_asset = test_asset();
        let pocket_asset = test_asset();
        let next_base_asset = test_asset();

        let base_index = document
            .extrude_features
            .iter()
            .position(|feature| feature.id == base_id)
            .unwrap();
        let base = &mut document.extrude_features[base_index];
        base.state = ExtrudeFeatureState::UpToDate;
        base.result_geometry_asset_id = Some(base_asset.id);
        base.input_fingerprint_sha256 = Some("a".repeat(64));
        base.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());

        let mut pocket = crate::create_pocket_feature(
            &sketch,
            "Pocket",
            0.002,
            base_id,
            crate::SketchProfileTolerance::default(),
        )
        .unwrap();
        pocket.state = ExtrudeFeatureState::UpToDate;
        pocket.result_geometry_asset_id = Some(pocket_asset.id);
        pocket.input_fingerprint_sha256 = Some("c".repeat(64));
        pocket.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        let pocket_id = pocket.id;

        document
            .geometry_assets
            .extend([base_asset.clone(), pocket_asset.clone()]);
        document.extrude_features.push(pocket);
        let mut session = DocumentSession::new_unsaved(document).unwrap();

        let mut updated_base = session.document().extrude_features[0].clone();
        updated_base.result_geometry_asset_id = Some(next_base_asset.id);
        updated_base.input_fingerprint_sha256 = Some("b".repeat(64));
        let expected_revision = session.revision();
        let receipt = session
            .execute_batch(
                vec![
                    DocumentCommand::AddGeometryAsset {
                        asset: Box::new(next_base_asset),
                        index: None,
                    },
                    DocumentCommand::UpdateExtrudeFeature {
                        feature: Box::new(updated_base),
                    },
                    DocumentCommand::RemoveGeometryAsset {
                        asset_id: base_asset.id,
                    },
                ],
                expected_revision,
            )
            .unwrap();

        let pocket_after = session
            .document()
            .extrude_features
            .iter()
            .find(|feature| feature.id == pocket_id)
            .unwrap();
        assert_eq!(pocket_after.state, ExtrudeFeatureState::Stale);
        assert_eq!(pocket_after.result_geometry_asset_id, Some(pocket_asset.id));
        assert!(receipt.affected_ids.contains(&pocket_id));
    }

    #[test]
    fn stale_revision_cannot_publish_a_feature_result() {
        let (document, _) = document_with_profile();
        let mut session = DocumentSession::new_unsaved(document).unwrap();
        let asset = test_asset();
        let mut feature = session.document().extrude_features[0].clone();
        feature.state = ExtrudeFeatureState::UpToDate;
        feature.result_geometry_asset_id = Some(asset.id);
        feature.input_fingerprint_sha256 = Some("b".repeat(64));
        feature.evaluator_version = Some(FEATURE_EVALUATOR_VERSION.to_owned());
        let stale_revision = session.revision() + 1;
        let result = publish_feature_results(
            &mut session,
            stale_revision,
            vec![FeatureResultPublication {
                feature,
                asset: asset.clone(),
            }],
        );
        assert!(matches!(
            result,
            Err(FeaturePublicationError::Session(
                SessionError::StaleRevision { .. }
            ))
        ));
        assert!(session.document().geometry_assets.is_empty());
    }

    fn test_asset() -> GeometryAsset {
        GeometryAsset {
            id: Uuid::new_v4(),
            name: "Feature result".to_owned(),
            source_file_name: "generated".to_owned(),
            source_format: mecha_domain::GeometryFormat::Step,
            source_sha256: "0".repeat(64),
            source_byte_length: 1,
            mesh_sha256: "1".repeat(64),
            mesh_byte_length: 1,
            brep_sha256: Some("2".repeat(64)),
            brep_byte_length: Some(1),
            brep_kernel_id: Some("truck".to_owned()),
            brep_format: Some("truck-solid-json-v1".to_owned()),
            brep_kernel_version: Some("truck-test".to_owned()),
            vertex_count: 3,
            index_count: 3,
            source_unit: mecha_domain::LengthUnit::Meter,
            source_up_axis: mecha_domain::UpAxis::Z,
            importer: "mechalab-feature-evaluator".to_owned(),
            importer_version: FEATURE_EVALUATOR_VERSION.to_owned(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        }
    }
}


#[cfg(test)]
mod feature_plane_resolution_tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, ExtrudeFeature, ExtrudeOperation, ReferenceFrame, Sketch, Transform,
    };

    fn feature(id: Uuid, sketch_id: Uuid, frame_id: Option<Uuid>) -> ExtrudeFeature {
        ExtrudeFeature {
            id,
            name: "Feature".to_owned(),
            source_sketch_id: sketch_id,
            source_reference_frame_id: frame_id,
            profile_entity_ids: Vec::new(),
            profile_signature_sha256: "0".repeat(64),
            distance_m: 0.01,
            direction: mecha_domain::ExtrudeDirection::SketchNormalPositive,
            operation: ExtrudeOperation::NewSolid,
            state: ExtrudeFeatureState::NeedsRecompute,
            result_geometry_asset_id: None,
            input_fingerprint_sha256: None,
            evaluator_version: None,
            last_error: None,
        }
    }

    #[test]
    fn unplaced_feature_resolves_to_global_xy() {
        let mut document = ProjectDocument::new("Placement test");
        let sketch = Sketch::new("Global", None);
        let feature = feature(Uuid::new_v4(), sketch.id, None);
        document.sketches.push(sketch);
        document.extrude_features.push(feature.clone());
        assert_eq!(
            resolve_feature_plane(&document, feature.id).unwrap(),
            PlaneFrame3::IDENTITY
        );
    }

    #[test]
    fn attached_feature_resolves_frame_transform_into_body_coordinates() {
        let mut document = ProjectDocument::new("Placement test");
        let component_id = Uuid::new_v4();
        let body = AssemblyBody::new("Body", component_id, false);
        let mut transform = Transform::identity();
        transform.position_m = [0.1, -0.2, 0.3];
        let frame = ReferenceFrame::new("Sketch plane", body.id, transform);
        let sketch = Sketch::new("Attached", Some(frame.id));
        let feature = feature(Uuid::new_v4(), sketch.id, Some(frame.id));
        document.bodies.push(body);
        document.reference_frames.push(frame);
        document.sketches.push(sketch);
        document.extrude_features.push(feature.clone());

        let plane = resolve_feature_plane(&document, feature.id).unwrap();
        assert_eq!(plane.origin_m, [0.1, -0.2, 0.3]);
        assert_eq!(plane.x_axis_unit, [1.0, 0.0, 0.0]);
        assert_eq!(plane.y_axis_unit, [0.0, 1.0, 0.0]);
        assert_eq!(plane.normal_unit, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn pocket_allows_distinct_reference_frames_on_the_same_body() {
        let mut document = ProjectDocument::new("Placement test");
        let body = AssemblyBody::new("Body", Uuid::new_v4(), false);
        let target_frame = ReferenceFrame::new("Target frame", body.id, Transform::identity());
        let mut sketch_transform = Transform::identity();
        sketch_transform.position_m = [0.0, 0.0, 0.02];
        let sketch_frame =
            ReferenceFrame::new("Pocket frame", body.id, sketch_transform);
        let target_sketch = Sketch::new("Target", Some(target_frame.id));
        let pocket_sketch = Sketch::new("Pocket", Some(sketch_frame.id));
        let mut target = feature(Uuid::new_v4(), target_sketch.id, Some(target_frame.id));
        target.state = ExtrudeFeatureState::UpToDate;
        let mut pocket = feature(Uuid::new_v4(), pocket_sketch.id, Some(sketch_frame.id));
        pocket.operation = ExtrudeOperation::Pocket {
            target_feature_id: target.id,
        };
        document.bodies.push(body);
        document.reference_frames.extend([target_frame, sketch_frame]);
        document.sketches.extend([target_sketch, pocket_sketch]);
        document.extrude_features.extend([target, pocket.clone()]);

        let plane = resolve_feature_plane(&document, pocket.id).unwrap();
        assert_eq!(plane.origin_m, [0.0, 0.0, 0.02]);
    }

    #[test]
    fn pocket_rejects_frames_from_different_bodies() {
        let mut document = ProjectDocument::new("Placement test");
        let first_body = AssemblyBody::new("First", Uuid::new_v4(), false);
        let second_body = AssemblyBody::new("Second", Uuid::new_v4(), false);
        let target_frame =
            ReferenceFrame::new("Target frame", first_body.id, Transform::identity());
        let sketch_frame =
            ReferenceFrame::new("Pocket frame", second_body.id, Transform::identity());
        let target_sketch = Sketch::new("Target", Some(target_frame.id));
        let pocket_sketch = Sketch::new("Pocket", Some(sketch_frame.id));
        let target = feature(Uuid::new_v4(), target_sketch.id, Some(target_frame.id));
        let mut pocket = feature(Uuid::new_v4(), pocket_sketch.id, Some(sketch_frame.id));
        pocket.operation = ExtrudeOperation::Pocket {
            target_feature_id: target.id,
        };
        document.bodies.extend([first_body, second_body]);
        document.reference_frames.extend([target_frame, sketch_frame]);
        document.sketches.extend([target_sketch, pocket_sketch]);
        document.extrude_features.extend([target, pocket.clone()]);

        assert!(matches!(
            resolve_feature_plane(&document, pocket.id),
            Err(FeaturePlaneResolutionError::IncompatiblePocketCoordinateSpace)
        ));
    }
}
