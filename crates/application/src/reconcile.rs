//! Conservative, non-mutating reconciliation of an incoming CAD assembly
//! against an existing MechaLab project.
//!
//! Exact geometry hashes are candidate signals, not persistent source identity.
//! Schema v3 preserves the source definition/occurrence graph separately from
//! the flat engineering component/body graph. Nested part occurrences are
//! composed into world-space component transforms and linked back to their
//! exact source occurrence; assembly-only nodes remain provenance records.

use crate::{CommandReceipt, DocumentCommand, DocumentSession, SessionError};
use mecha_domain::{
    AssemblyBody, CadDefinition, CadDefinitionKind, CadImport, CadOccurrence, Component,
    ComponentKind, ComponentSourceOccurrence, GeometryAsset, ProjectDocument, ReferenceFrame,
    Transform,
};
use mecha_import::{AssemblyValidationError, ImportResult, ImportedAssembly, sha256_hex};
use mecha_project::{AssetObject, ProjectError, validate_project};
use std::collections::{HashMap, HashSet};
use thiserror::Error;
use uuid::Uuid;

/// Explicit numeric tolerances used only to compare placements in a preview.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReconciliationTolerance {
    /// Euclidean translation difference in meters.
    pub position_m: f64,
    /// Per-axis dimensionless scale difference.
    pub scale: f64,
    /// Quaternion orientation difference in radians.
    pub angular_rad: f64,
}

impl Default for ReconciliationTolerance {
    fn default() -> Self {
        Self {
            position_m: 1.0e-8,
            scale: 1.0e-9,
            angular_rad: 1.0e-8,
        }
    }
}

impl ReconciliationTolerance {
    fn validate(self) -> Result<(), ReconciliationError> {
        if [self.position_m, self.scale, self.angular_rad]
            .iter()
            .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(ReconciliationError::InvalidTolerance);
        }
        Ok(())
    }
}

/// A deliberate user decision for one imported occurrence.
///
/// No decision is inferred from names, list order, centroids, or proximity.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct OccurrenceDecision {
    pub occurrence_id: String,
    pub target: ReconciliationTarget,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReconciliationTarget {
    /// Explicitly map this source occurrence to an existing project component.
    ExistingComponent(Uuid),
    /// Explicitly create a new project component for this occurrence.
    AddAsNew,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ReconciliationAction {
    /// Preserve an assembly-only source occurrence as hierarchy metadata. It
    /// does not create a flat component or rigid body.
    PreserveHierarchyNode,
    /// The selected component already has this exact mesh and placement.
    Keep { component_id: Uuid },
    /// Geometry is byte-identical; only placement needs to be updated.
    UpdatePlacement { component_id: Uuid },
    /// The user explicitly mapped this occurrence, but its mesh has changed.
    ReplaceGeometry {
        component_id: Uuid,
        geometry_part_index: usize,
        placement_changed: bool,
    },
    /// The user explicitly chose to add a new component.
    AddComponent { geometry_part_index: usize },
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UnresolvedReason {
    /// A definition has no directly correlated geometry part.
    NoDirectGeometry,
    /// No existing component references a byte-identical geometry asset.
    NoExactGeometryCandidate,
    /// One exact geometry candidate exists; explicit user confirmation is required.
    ConfirmUniqueGeometryCandidate,
    /// More than one component has the same exact mesh; identity is ambiguous.
    AmbiguousGeometryCandidates,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ReconciliationDisposition {
    Unresolved(UnresolvedReason),
    Planned(ReconciliationAction),
}

#[derive(Clone, Debug, PartialEq)]
pub struct ReconciliationEntry {
    pub occurrence_id: String,
    pub definition_id: String,
    pub display_name: String,
    pub parent_occurrence_id: Option<String>,
    pub geometry_part_index: Option<usize>,
    /// Original source-local-to-parent placement, retained verbatim.
    pub source_local_transform: Transform,
    /// Composed project world placement used by the existing flat component API.
    pub incoming_transform: Transform,
    /// Components with the same exact mesh hash. These are hints only.
    pub exact_geometry_candidates: Vec<Uuid>,
    pub disposition: ReconciliationDisposition,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ReconciliationPreview {
    /// Canonical fingerprint of the entire project snapshot used to create this preview.
    pub base_project_sha256: String,
    /// The tolerances used when classifying placement changes.
    pub tolerance: ReconciliationTolerance,
    pub source_sha256: String,
    pub source_document_id: Option<String>,
    pub entries: Vec<ReconciliationEntry>,
}

impl ReconciliationPreview {
    #[must_use]
    pub fn has_unresolved_entries(&self) -> bool {
        self.entries
            .iter()
            .any(|entry| matches!(entry.disposition, ReconciliationDisposition::Unresolved(_)))
    }
}

#[derive(Debug, Error)]
pub enum ReconciliationError {
    #[error(transparent)]
    Project(#[from] ProjectError),
    #[error(transparent)]
    Assembly(#[from] AssemblyValidationError),
    #[error("reconciliation tolerances must be finite and non-negative")]
    InvalidTolerance,
    #[error("the imported source bytes do not match the supplied source SHA-256")]
    SourceDigestMismatch,
    #[error("the imported source or importer metadata is incomplete")]
    InvalidImportMetadata,
    #[error("imported mesh part {0} is not a valid canonical triangle mesh")]
    InvalidMeshPayload(usize),
    #[error("source filename must be a non-empty basename without path separators")]
    InvalidSourceFileName,
    #[error("reconciliation preview was created from a different project snapshot")]
    PreviewProjectMismatch,
    #[error("reconciliation preview does not match the supplied import assembly: {0}")]
    PreviewMismatch(String),
    #[error("reconciliation preview contains unresolved occurrences: {0}")]
    UnresolvedPreview(String),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Session(#[from] SessionError),
    #[error("duplicate decision for source occurrence {0}")]
    DuplicateDecision(String),
    #[error("decision references unknown source occurrence {0}")]
    UnknownOccurrence(String),
    #[error("occurrence {0} has no directly correlated geometry part")]
    NoGeometryForDecision(String),
    #[error(
        "occurrence {0} uses non-rigid scaling that cannot be represented losslessly in the project component transform"
    )]
    NonRigidHierarchyTransform(String),
    #[error("project component {0} does not exist")]
    ComponentNotFound(Uuid),
    #[error("project component {0} is selected by more than one source occurrence")]
    ComponentSelectedMoreThanOnce(Uuid),
}

pub(super) fn transforms_close(
    a: &Transform,
    b: &Transform,
    tolerance: ReconciliationTolerance,
) -> bool {
    let position_distance = (0..3)
        .map(|index| {
            let delta = a.position_m[index] - b.position_m[index];
            delta * delta
        })
        .sum::<f64>()
        .sqrt();
    if position_distance > tolerance.position_m {
        return false;
    }

    if (0..3).any(|index| (a.scale[index] - b.scale[index]).abs() > tolerance.scale) {
        return false;
    }

    // q and -q encode the same orientation, so compare the absolute dot.
    let dot = a
        .rotation_xyzw
        .iter()
        .zip(b.rotation_xyzw.iter())
        .map(|(left, right)| left * right)
        .sum::<f64>()
        .abs()
        .clamp(0.0, 1.0);
    let angular_difference = 2.0 * dot.acos();
    angular_difference <= tolerance.angular_rad
}

fn quaternion_multiply(left: [f64; 4], right: [f64; 4]) -> [f64; 4] {
    let [x1, y1, z1, w1] = left;
    let [x2, y2, z2, w2] = right;
    [
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ]
}

fn rotate_vector(rotation: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = rotation;
    let q = [x, y, z];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let uv = cross(q, vector);
    let uuv = cross(q, uv);
    [
        vector[0] + 2.0 * (w * uv[0] + uuv[0]),
        vector[1] + 2.0 * (w * uv[1] + uuv[1]),
        vector[2] + 2.0 * (w * uv[2] + uuv[2]),
    ]
}

fn compose_rigid(
    parent: &Transform,
    local: &Transform,
    occurrence_id: &str,
) -> Result<Transform, ReconciliationError> {
    let unit_scale = [1.0; 3];
    let rigid_parent = parent
        .scale
        .iter()
        .zip(unit_scale)
        .all(|(actual, expected)| (*actual - expected).abs() <= 1.0e-9);
    let rigid_local = local
        .scale
        .iter()
        .zip(unit_scale)
        .all(|(actual, expected)| (*actual - expected).abs() <= 1.0e-9);
    if !rigid_parent || !rigid_local {
        return Err(ReconciliationError::NonRigidHierarchyTransform(
            occurrence_id.to_owned(),
        ));
    }

    let translated = rotate_vector(parent.rotation_xyzw, local.position_m);
    let position_m = [
        parent.position_m[0] + translated[0],
        parent.position_m[1] + translated[1],
        parent.position_m[2] + translated[2],
    ];
    let mut rotation_xyzw = quaternion_multiply(parent.rotation_xyzw, local.rotation_xyzw);
    let norm = rotation_xyzw
        .iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt();
    if !norm.is_finite()
        || norm <= f64::EPSILON
        || position_m.iter().any(|value| !value.is_finite())
    {
        return Err(ReconciliationError::NonRigidHierarchyTransform(
            occurrence_id.to_owned(),
        ));
    }
    for value in &mut rotation_xyzw {
        *value /= norm;
    }
    Ok(Transform {
        position_m,
        rotation_xyzw,
        scale: unit_scale,
    })
}

fn world_transforms(
    assembly: &ImportedAssembly,
) -> Result<HashMap<String, Transform>, ReconciliationError> {
    let occurrences: HashMap<&str, _> = assembly
        .occurrences
        .iter()
        .map(|occurrence| (occurrence.source_id.as_str(), occurrence))
        .collect();
    let mut resolved: HashMap<String, Transform> =
        HashMap::with_capacity(assembly.occurrences.len());

    // Resolve chains iteratively. Imported source files can contain deeply
    // nested assemblies; avoid making source-controlled depth consume the Rust
    // call stack. Memoized ancestors make repeated branches linear in total
    // occurrence count rather than repeatedly composing the same parent path.
    for occurrence in &assembly.occurrences {
        if resolved.contains_key(&occurrence.source_id) {
            continue;
        }

        let mut chain = Vec::new();
        let mut current_id = Some(occurrence.source_id.as_str());
        let mut world = Transform::identity();
        while let Some(source_id) = current_id {
            if let Some(existing) = resolved.get(source_id) {
                world = existing.clone();
                break;
            }
            let current = occurrences
                .get(source_id)
                .expect("assembly validation guarantees occurrence references exist");
            chain.push(*current);
            current_id = current.parent_occurrence_id.as_deref();
        }

        for node in chain.into_iter().rev() {
            world = compose_rigid(&world, &node.transform, &node.source_id)?;
            resolved.insert(node.source_id.clone(), world.clone());
        }
    }

    Ok(resolved)
}

/// Build an immutable reconciliation preview. This function never mutates the
/// project, import result, assembly, or session. Only explicit decisions create
/// planned actions. There is deliberately no automatic removal operation.
pub fn build_reconciliation_preview(
    project: &ProjectDocument,
    import: &ImportResult,
    assembly: &ImportedAssembly,
    decisions: &[OccurrenceDecision],
    tolerance: ReconciliationTolerance,
) -> Result<ReconciliationPreview, ReconciliationError> {
    validate_project(project)?;
    validate_import_result(import)?;
    tolerance.validate()?;
    assembly.validate(import.parts.len())?;

    let occurrence_ids: HashSet<String> = assembly
        .occurrences
        .iter()
        .map(|occurrence| occurrence.source_id.clone())
        .collect();
    let mut decisions_by_occurrence = HashMap::with_capacity(decisions.len());
    for decision in decisions {
        if !occurrence_ids.contains(&decision.occurrence_id) {
            return Err(ReconciliationError::UnknownOccurrence(
                decision.occurrence_id.clone(),
            ));
        }
        if decisions_by_occurrence
            .insert(decision.occurrence_id.clone(), decision.target)
            .is_some()
        {
            return Err(ReconciliationError::DuplicateDecision(
                decision.occurrence_id.clone(),
            ));
        }
    }

    let component_by_id: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    let asset_by_id: HashMap<Uuid, &GeometryAsset> = project
        .geometry_assets
        .iter()
        .map(|asset| (asset.id, asset))
        .collect();
    let definition_by_id: HashMap<String, _> = assembly
        .definitions
        .iter()
        .map(|definition| (definition.source_id.clone(), definition))
        .collect();
    // A definition can have many occurrences; hash each imported geometry
    // part once rather than re-hashing the full mesh for every placement.
    let part_mesh_sha256: Vec<String> = import
        .parts
        .iter()
        .map(|part| sha256_hex(&part.mesh_bytes))
        .collect();

    let world_by_occurrence = world_transforms(assembly)?;
    let mut selected_components = HashSet::new();
    let mut entries = Vec::with_capacity(assembly.occurrences.len());

    for occurrence in &assembly.occurrences {
        let definition = definition_by_id
            .get(&occurrence.definition_id)
            .expect("assembly validation guarantees referenced definitions exist");
        let geometry_part_index = definition.geometry_part_index;
        let incoming_mesh_sha256 =
            geometry_part_index.map(|index| part_mesh_sha256[index].as_str());

        let exact_geometry_candidates = incoming_mesh_sha256
            .as_ref()
            .map(|mesh_sha256| {
                project
                    .components
                    .iter()
                    .filter(|component| {
                        component
                            .geometry_asset_id
                            .and_then(|asset_id| asset_by_id.get(&asset_id))
                            .is_some_and(|asset| asset.mesh_sha256 == *mesh_sha256)
                    })
                    .map(|component| component.id)
                    .collect::<Vec<_>>()
            })
            .unwrap_or_default();

        let incoming_transform = world_by_occurrence
            .get(&occurrence.source_id)
            .expect("validated occurrence has a composed world transform");
        let display_name = if occurrence.name.trim().is_empty() {
            definition.name.clone()
        } else {
            occurrence.name.clone()
        };
        let disposition = if definition.kind == CadDefinitionKind::Assembly {
            ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode)
        } else if geometry_part_index.is_none() {
            ReconciliationDisposition::Unresolved(UnresolvedReason::NoDirectGeometry)
        } else if let Some(target) = decisions_by_occurrence.get(&occurrence.source_id) {
            let part_index = geometry_part_index.expect("geometry presence checked above");
            match target {
                ReconciliationTarget::AddAsNew => {
                    ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                        geometry_part_index: part_index,
                    })
                }
                ReconciliationTarget::ExistingComponent(component_id) => {
                    let component = component_by_id
                        .get(component_id)
                        .ok_or(ReconciliationError::ComponentNotFound(*component_id))?;
                    if !selected_components.insert(*component_id) {
                        return Err(ReconciliationError::ComponentSelectedMoreThanOnce(
                            *component_id,
                        ));
                    }
                    let existing_mesh_sha256 = component
                        .geometry_asset_id
                        .and_then(|asset_id| asset_by_id.get(&asset_id))
                        .map(|asset| asset.mesh_sha256.as_str());
                    let geometry_unchanged = component.kind == ComponentKind::Part
                        && existing_mesh_sha256 == incoming_mesh_sha256;
                    let placement_unchanged =
                        transforms_close(&component.transform, incoming_transform, tolerance);

                    let action = if geometry_unchanged && placement_unchanged {
                        ReconciliationAction::Keep {
                            component_id: *component_id,
                        }
                    } else if geometry_unchanged {
                        ReconciliationAction::UpdatePlacement {
                            component_id: *component_id,
                        }
                    } else {
                        ReconciliationAction::ReplaceGeometry {
                            component_id: *component_id,
                            geometry_part_index: part_index,
                            placement_changed: !placement_unchanged,
                        }
                    };
                    ReconciliationDisposition::Planned(action)
                }
            }
        } else {
            let reason = match exact_geometry_candidates.len() {
                0 => UnresolvedReason::NoExactGeometryCandidate,
                1 => UnresolvedReason::ConfirmUniqueGeometryCandidate,
                _ => UnresolvedReason::AmbiguousGeometryCandidates,
            };
            ReconciliationDisposition::Unresolved(reason)
        };

        entries.push(ReconciliationEntry {
            occurrence_id: occurrence.source_id.clone(),
            definition_id: occurrence.definition_id.clone(),
            display_name,
            parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
            geometry_part_index,
            source_local_transform: occurrence.transform.clone(),
            incoming_transform: incoming_transform.clone(),
            exact_geometry_candidates,
            disposition,
        });
    }

    Ok(ReconciliationPreview {
        base_project_sha256: project_fingerprint(project)?,
        tolerance,
        source_sha256: import.source_sha256.clone(),
        source_document_id: assembly.source_document_id.clone(),
        entries,
    })
}

fn project_fingerprint(project: &ProjectDocument) -> Result<String, ReconciliationError> {
    let serialized = serde_json::to_vec(project)?;
    Ok(sha256_hex(&serialized))
}

fn transform_is_valid(transform: &Transform) -> bool {
    if transform
        .position_m
        .iter()
        .chain(transform.rotation_xyzw.iter())
        .chain(transform.scale.iter())
        .any(|value| !value.is_finite())
    {
        return false;
    }
    let norm_squared: f64 = transform
        .rotation_xyzw
        .iter()
        .map(|value| value * value)
        .sum();
    (norm_squared - 1.0).abs() <= 1.0e-6 && transform.scale.iter().all(|scale| *scale > 0.0)
}

/// Validate the canonical MLMESH01 payload rather than trusting the public
/// ImportedPart counters. The importer produces this representation at its
/// boundary; this check protects the application transaction from stale or
/// hand-constructed ImportResult values.
fn validate_mesh_payload(part: &mecha_import::ImportedPart) -> bool {
    let bytes = &part.mesh_bytes;
    if bytes.len() < 24 || &bytes[..8] != b"MLMESH01" {
        return false;
    }
    let vertex_count = u64::from_le_bytes(bytes[8..16].try_into().expect("fixed header slice"));
    let index_count = u64::from_le_bytes(bytes[16..24].try_into().expect("fixed header slice"));
    if vertex_count == 0
        || index_count == 0
        || index_count % 3 != 0
        || vertex_count != part.vertex_count
        || index_count != part.index_count
    {
        return false;
    }

    let Ok(vertex_count_usize) = usize::try_from(vertex_count) else {
        return false;
    };
    let Ok(index_count_usize) = usize::try_from(index_count) else {
        return false;
    };
    let Some(vertex_bytes) = vertex_count_usize.checked_mul(12) else {
        return false;
    };
    let Some(index_bytes) = index_count_usize.checked_mul(4) else {
        return false;
    };
    let Some(expected_length) = 24usize
        .checked_add(vertex_bytes)
        .and_then(|length| length.checked_add(index_bytes))
    else {
        return false;
    };
    if bytes.len() != expected_length {
        return false;
    }

    let vertex_end = 24 + vertex_bytes;
    let vertex_chunks = bytes[24..vertex_end].as_chunks::<4>().0;
    if vertex_chunks
        .iter()
        .any(|chunk| !f32::from_le_bytes(*chunk).is_finite())
    {
        return false;
    }
    let index_chunks = bytes[vertex_end..].as_chunks::<4>().0;
    !index_chunks
        .iter()
        .any(|chunk| u32::from_le_bytes(*chunk) as u64 >= vertex_count)
}

fn validate_import_result(import: &ImportResult) -> Result<(), ReconciliationError> {
    if import.source_bytes.is_empty() || sha256_hex(&import.source_bytes) != import.source_sha256 {
        return Err(ReconciliationError::SourceDigestMismatch);
    }
    if import.importer.trim().is_empty()
        || import.importer_version.trim().is_empty()
        || import.parts.is_empty()
    {
        return Err(ReconciliationError::InvalidImportMetadata);
    }
    for (index, part) in import.parts.iter().enumerate() {
        if part.name.trim().is_empty() || !transform_is_valid(&part.transform) {
            return Err(ReconciliationError::InvalidImportMetadata);
        }
        if !validate_mesh_payload(part) {
            return Err(ReconciliationError::InvalidMeshPayload(index));
        }
    }
    Ok(())
}

fn validate_source_file_name(name: &str) -> Result<&str, ReconciliationError> {
    let name = name.trim();
    if name.is_empty()
        || name == "."
        || name == ".."
        || name.contains('/')
        || name.contains('\\')
        || name.chars().any(char::is_control)
    {
        return Err(ReconciliationError::InvalidSourceFileName);
    }
    Ok(name)
}

/// The asset objects returned here are immutable sidecar objects. The caller
/// should append them to its pending-save buffer only after this function
/// succeeds, then persist them with the returned session snapshot.
#[derive(Clone, Debug, PartialEq)]
pub struct ReconciliationApplyResult {
    pub receipt: CommandReceipt,
    pub staged_asset_objects: Vec<AssetObject>,
    pub added_component_ids: Vec<Uuid>,
    pub updated_component_ids: Vec<Uuid>,
    pub cad_import_id: Option<Uuid>,
}

fn validate_preview_for_apply(
    project: &ProjectDocument,
    import: &ImportResult,
    assembly: &ImportedAssembly,
    preview: &ReconciliationPreview,
) -> Result<(), ReconciliationError> {
    if preview.base_project_sha256 != project_fingerprint(project)? {
        return Err(ReconciliationError::PreviewProjectMismatch);
    }
    preview.tolerance.validate()?;
    if preview.source_sha256 != import.source_sha256
        || preview.source_sha256 != sha256_hex(&import.source_bytes)
        || preview.source_document_id != assembly.source_document_id
    {
        return Err(ReconciliationError::PreviewMismatch(
            "source document fingerprint does not match".to_owned(),
        ));
    }
    if import.format == mecha_domain::GeometryFormat::Step
        && import.assembly.as_ref() != Some(assembly)
    {
        return Err(ReconciliationError::PreviewMismatch(
            "STEP import result does not contain this exact source assembly".to_owned(),
        ));
    }
    if preview.entries.len() != assembly.occurrences.len() {
        return Err(ReconciliationError::PreviewMismatch(
            "occurrence count does not match".to_owned(),
        ));
    }

    let assets_by_id: HashMap<Uuid, &GeometryAsset> = project
        .geometry_assets
        .iter()
        .map(|asset| (asset.id, asset))
        .collect();
    let components_by_id: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    let definitions_by_id: HashMap<&str, _> = assembly
        .definitions
        .iter()
        .map(|definition| (definition.source_id.as_str(), definition))
        .collect();
    let world_by_occurrence = world_transforms(assembly)?;
    let mut selected_components = HashSet::new();

    for (entry, occurrence) in preview.entries.iter().zip(&assembly.occurrences) {
        let definition = definitions_by_id
            .get(occurrence.definition_id.as_str())
            .expect("assembly validation guarantees referenced definitions exist");
        let expected_display_name = if occurrence.name.trim().is_empty() {
            definition.name.as_str()
        } else {
            occurrence.name.as_str()
        };
        let expected_world_transform = world_by_occurrence
            .get(&occurrence.source_id)
            .expect("validated occurrence has a composed world transform");
        if entry.occurrence_id != occurrence.source_id
            || entry.definition_id != occurrence.definition_id
            || entry.parent_occurrence_id != occurrence.parent_occurrence_id
            || entry.geometry_part_index != definition.geometry_part_index
            || entry.display_name != expected_display_name
            || entry.source_local_transform != occurrence.transform
            || entry.incoming_transform != *expected_world_transform
        {
            return Err(ReconciliationError::PreviewMismatch(format!(
                "occurrence {} metadata was changed after preview",
                occurrence.source_id
            )));
        }

        let part_index = definition.geometry_part_index;
        match &entry.disposition {
            ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode) => {
                if definition.kind != CadDefinitionKind::Assembly || part_index.is_some() {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "hierarchy-only action for {} is not an assembly definition",
                        occurrence.source_id
                    )));
                }
            }
            ReconciliationDisposition::Unresolved(reason) => {
                return Err(ReconciliationError::UnresolvedPreview(format!(
                    "{} ({reason:?})",
                    occurrence.source_id
                )));
            }
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index,
            }) => {
                if definition.kind != CadDefinitionKind::Part
                    || part_index != Some(*geometry_part_index)
                {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "add action for {} does not map to a part definition",
                        occurrence.source_id
                    )));
                }
            }
            ReconciliationDisposition::Planned(ReconciliationAction::Keep { component_id }) => {
                let component = components_by_id
                    .get(component_id)
                    .ok_or(ReconciliationError::ComponentNotFound(*component_id))?;
                if !selected_components.insert(*component_id) {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} is mapped more than once"
                    )));
                }
                let incoming_index = part_index.ok_or_else(|| {
                    ReconciliationError::PreviewMismatch(
                        "keep action has no correlated geometry".to_owned(),
                    )
                })?;
                let incoming_hash = sha256_hex(&import.parts[incoming_index].mesh_bytes);
                let existing_hash = component
                    .geometry_asset_id
                    .and_then(|asset_id| assets_by_id.get(&asset_id))
                    .map(|asset| asset.mesh_sha256.as_str());
                if component.kind != ComponentKind::Part
                    || existing_hash != Some(incoming_hash.as_str())
                    || !transforms_close(
                        &component.transform,
                        &entry.incoming_transform,
                        preview.tolerance,
                    )
                {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "keep action for {} is no longer valid",
                        occurrence.source_id
                    )));
                }
            }
            ReconciliationDisposition::Planned(ReconciliationAction::UpdatePlacement {
                component_id,
            }) => {
                let component = components_by_id
                    .get(component_id)
                    .ok_or(ReconciliationError::ComponentNotFound(*component_id))?;
                if !selected_components.insert(*component_id) {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} is mapped more than once"
                    )));
                }
                let incoming_index = part_index.ok_or_else(|| {
                    ReconciliationError::PreviewMismatch(
                        "placement update has no correlated geometry".to_owned(),
                    )
                })?;
                let incoming_hash = sha256_hex(&import.parts[incoming_index].mesh_bytes);
                let existing_hash = component
                    .geometry_asset_id
                    .and_then(|asset_id| assets_by_id.get(&asset_id))
                    .map(|asset| asset.mesh_sha256.as_str());
                if component.kind != ComponentKind::Part
                    || existing_hash != Some(incoming_hash.as_str())
                    || transforms_close(
                        &component.transform,
                        &entry.incoming_transform,
                        preview.tolerance,
                    )
                {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "placement update for {} is no longer valid",
                        occurrence.source_id
                    )));
                }
            }
            ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
                component_id,
                geometry_part_index,
                placement_changed,
            }) => {
                let component = components_by_id
                    .get(component_id)
                    .ok_or(ReconciliationError::ComponentNotFound(*component_id))?;
                if !selected_components.insert(*component_id)
                    || part_index != Some(*geometry_part_index)
                {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "geometry replacement for {} is not a unique part occurrence mapping",
                        occurrence.source_id
                    )));
                }
                let incoming_hash = sha256_hex(&import.parts[*geometry_part_index].mesh_bytes);
                let existing_hash = component
                    .geometry_asset_id
                    .and_then(|asset_id| assets_by_id.get(&asset_id))
                    .map(|asset| asset.mesh_sha256.as_str());
                let actually_changed = component.kind != ComponentKind::Part
                    || existing_hash != Some(incoming_hash.as_str());
                let actually_moved = !transforms_close(
                    &component.transform,
                    &entry.incoming_transform,
                    preview.tolerance,
                );
                if !actually_changed || *placement_changed != actually_moved {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "geometry replacement for {} no longer matches the project",
                        occurrence.source_id
                    )));
                }
            }
        }
    }
    Ok(())
}

/// Apply a fully reviewed preview as one undoable document transaction.
///
/// The preview must belong to the exact current project snapshot. The expected
/// session revision is checked by DocumentSession immediately before mutation.
/// Immutable source/mesh objects are returned only after the command batch has
/// committed; callers then add them to their pending-save buffer.
pub fn apply_reconciliation_preview(
    session: &mut DocumentSession,
    expected_revision: u64,
    import: &ImportResult,
    assembly: &ImportedAssembly,
    preview: &ReconciliationPreview,
    source_file_name: &str,
) -> Result<ReconciliationApplyResult, ReconciliationError> {
    validate_import_result(import)?;
    validate_source_file_name(source_file_name)?;
    validate_project(session.document())?;
    assembly.validate(import.parts.len())?;
    validate_preview_for_apply(session.document(), import, assembly, preview)?;

    let project = session.document();
    let mut required_part_indices = std::collections::BTreeSet::new();
    for entry in &preview.entries {
        match &entry.disposition {
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index,
            })
            | ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
                geometry_part_index,
                ..
            }) => {
                required_part_indices.insert(*geometry_part_index);
            }
            ReconciliationDisposition::Planned(
                ReconciliationAction::Keep { .. }
                | ReconciliationAction::UpdatePlacement { .. }
                | ReconciliationAction::PreserveHierarchyNode,
            ) => {}
            ReconciliationDisposition::Unresolved(_) => {
                unreachable!("validate_preview_for_apply rejects unresolved entries")
            }
        }
    }

    let cad_import = if import.assembly.is_some() {
        Some(CadImport {
            id: Uuid::new_v4(),
            source_file_name: source_file_name.trim().to_owned(),
            source_format: import.format,
            source_sha256: import.source_sha256.clone(),
            source_byte_length: import.source_bytes.len() as u64,
            source_unit: import.source_unit,
            source_up_axis: import.source_up_axis,
            importer: import.importer.clone(),
            importer_version: import.importer_version.clone(),
            warnings: import.warnings.clone(),
            definitions: assembly
                .definitions
                .iter()
                .map(|definition| CadDefinition {
                    source_id: definition.source_id.clone(),
                    name: definition.name.clone(),
                    kind: definition.kind,
                    geometry_sha256: definition
                        .geometry_part_index
                        .map(|index| sha256_hex(&import.parts[index].mesh_bytes)),
                })
                .collect(),
            occurrences: assembly
                .occurrences
                .iter()
                .map(|occurrence| CadOccurrence {
                    source_id: occurrence.source_id.clone(),
                    definition_id: occurrence.definition_id.clone(),
                    parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
                    name: occurrence.name.clone(),
                    transform_local_to_parent: occurrence.transform.clone(),
                })
                .collect(),
        })
    } else {
        None
    };
    let cad_import_id = cad_import.as_ref().map(|record| record.id);

    let mut assets_by_part = HashMap::with_capacity(required_part_indices.len());
    let mut objects_by_hash = std::collections::BTreeMap::new();
    if cad_import.is_some() || !required_part_indices.is_empty() {
        let source_object = AssetObject::from_bytes(import.source_bytes.clone());
        objects_by_hash.insert(source_object.sha256.clone(), source_object);
    }
    for part_index in &required_part_indices {
        let part = &import.parts[*part_index];
        let mesh_object = AssetObject::from_bytes(part.mesh_bytes.clone());
        let mut warnings = import.warnings.clone();
        warnings.extend(part.warnings.clone());
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: part.name.clone(),
            source_file_name: source_file_name.trim().to_owned(),
            source_format: import.format,
            source_sha256: import.source_sha256.clone(),
            source_byte_length: import.source_bytes.len() as u64,
            mesh_sha256: mesh_object.sha256.clone(),
            mesh_byte_length: mesh_object.bytes.len() as u64,
            vertex_count: part.vertex_count,
            index_count: part.index_count,
            source_unit: import.source_unit,
            source_up_axis: import.source_up_axis,
            importer: import.importer.clone(),
            importer_version: import.importer_version.clone(),
            warnings,
        };
        objects_by_hash
            .entry(mesh_object.sha256.clone())
            .or_insert(mesh_object);
        assets_by_part.insert(*part_index, asset);
    }

    let mut registered_parts = HashSet::new();
    let mut commands = Vec::new();
    if let Some(cad_import) = &cad_import {
        commands.push(DocumentCommand::AddCadImport {
            cad_import: Box::new(cad_import.clone()),
        });
    }
    let mut added_component_ids = Vec::new();
    let mut updated_component_ids = Vec::new();
    let mut grounded_available = project.bodies.is_empty();

    for entry in &preview.entries {
        let source_occurrence = cad_import_id.map(|cad_import_id| ComponentSourceOccurrence {
            cad_import_id,
            occurrence_source_id: entry.occurrence_id.clone(),
        });
        match &entry.disposition {
            ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode) => {}
            ReconciliationDisposition::Planned(ReconciliationAction::Keep { component_id }) => {
                if let Some(source_occurrence) = source_occurrence {
                    commands.push(DocumentCommand::SetComponentSourceOccurrence {
                        component_id: *component_id,
                        source_occurrence: Some(source_occurrence),
                    });
                    updated_component_ids.push(*component_id);
                }
            }
            ReconciliationDisposition::Planned(ReconciliationAction::UpdatePlacement {
                component_id,
            }) => {
                commands.push(DocumentCommand::SetComponentTransform {
                    component_id: *component_id,
                    transform: entry.incoming_transform.clone(),
                });
                if let Some(source_occurrence) = source_occurrence {
                    commands.push(DocumentCommand::SetComponentSourceOccurrence {
                        component_id: *component_id,
                        source_occurrence: Some(source_occurrence),
                    });
                }
                updated_component_ids.push(*component_id);
            }
            ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
                component_id,
                geometry_part_index,
                ..
            }) => {
                let mut component = project
                    .components
                    .iter()
                    .find(|component| component.id == *component_id)
                    .expect("preview validation guarantees mapped component exists")
                    .clone();
                let asset = assets_by_part
                    .get(geometry_part_index)
                    .expect("required geometry assets are staged");
                component.kind = ComponentKind::Part;
                component.geometry_asset_id = Some(asset.id);
                component.source_occurrence = source_occurrence;
                component.transform = entry.incoming_transform.clone();
                let asset_record = if registered_parts.insert(*geometry_part_index) {
                    Some(Box::new(asset.clone()))
                } else {
                    None
                };
                commands.push(DocumentCommand::SetComponentGeometry {
                    component: Box::new(component),
                    asset: asset_record,
                });
                updated_component_ids.push(*component_id);
            }
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index,
            }) => {
                let asset = assets_by_part
                    .get(geometry_part_index)
                    .expect("required geometry assets are staged");
                let asset_record = if registered_parts.insert(*geometry_part_index) {
                    Some(Box::new(asset.clone()))
                } else {
                    None
                };
                let part = &import.parts[*geometry_part_index];
                let component_name = if entry.display_name.trim().is_empty() {
                    part.name.clone()
                } else {
                    entry.display_name.trim().to_owned()
                };
                let mut component = Component::imported_part(
                    component_name.clone(),
                    asset.id,
                    entry.incoming_transform.clone(),
                );
                component.source_occurrence = source_occurrence;
                let body = AssemblyBody::new(
                    format!("{component_name} body"),
                    component.id,
                    grounded_available,
                );
                grounded_available = false;
                let frame = ReferenceFrame::new("Origin", body.id, Transform::identity());
                added_component_ids.push(component.id);
                commands.push(DocumentCommand::ImportGeometry {
                    component: Box::new(component),
                    asset: asset_record,
                    body: Box::new(body),
                    reference_frame: Box::new(frame),
                    index: None,
                });
            }
            ReconciliationDisposition::Unresolved(_) => {
                unreachable!("validate_preview_for_apply rejects unresolved entries")
            }
        }
    }
    let receipt = session.execute_batch(commands, expected_revision)?;
    Ok(ReconciliationApplyResult {
        receipt,
        staged_asset_objects: objects_by_hash.into_values().collect(),
        added_component_ids,
        updated_component_ids,
        cad_import_id,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{GeometryFormat, LengthUnit, UpAxis};
    use mecha_import::{ImportedDefinition, ImportedOccurrence, ImportedPart};

    fn canonical_mesh(tag: &[u8]) -> Vec<u8> {
        let offset = tag.iter().fold(0_u32, |value, byte| {
            value.wrapping_mul(31).wrapping_add(u32::from(*byte))
        }) as f32
            / 10_000.0;
        let positions = [
            [offset, 0.0, 0.0],
            [offset + 1.0, 0.0, 0.0],
            [offset, 1.0, 0.0],
        ];
        let indices = [0_u32, 1, 2];
        let mut bytes = Vec::with_capacity(24 + 36 + 12);
        bytes.extend_from_slice(b"MLMESH01");
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for point in positions {
            for value in point {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in indices {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        bytes
    }

    fn fixture(
        mesh_bytes: &[u8],
        source_bytes: &[u8],
        transform: Transform,
    ) -> (ProjectDocument, ImportResult, ImportedAssembly) {
        let source_sha256 = sha256_hex(source_bytes);
        let mesh_bytes = canonical_mesh(mesh_bytes);
        let mesh_sha256 = sha256_hex(&mesh_bytes);
        let mut project = ProjectDocument::new("Reconciliation test");
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Existing mesh".to_owned(),
            source_file_name: "source.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256,
            source_byte_length: source_bytes.len() as u64,
            mesh_sha256,
            mesh_byte_length: mesh_bytes.len() as u64,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
        };
        let component =
            Component::imported_part("Existing component", asset.id, Transform::identity());
        project.geometry_assets.push(asset);
        project.components.push(component);

        let mut import = ImportResult {
            format: GeometryFormat::Step,
            source_bytes: source_bytes.to_vec(),
            source_sha256: sha256_hex(source_bytes),
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
            parts: vec![ImportedPart {
                name: "Incoming part".to_owned(),
                transform: transform.clone(),
                mesh_bytes: mesh_bytes.clone(),
                vertex_count: 3,
                index_count: 3,
                warnings: Vec::new(),
            }],
            assembly: None,
        };
        let assembly = ImportedAssembly {
            source_document_id: Some("source-doc-1".to_owned()),
            definitions: vec![ImportedDefinition {
                source_id: "definition-1".to_owned(),
                name: "Incoming part".to_owned(),
                kind: CadDefinitionKind::Part,
                geometry_part_index: Some(0),
            }],
            occurrences: vec![ImportedOccurrence {
                source_id: "occurrence-1".to_owned(),
                definition_id: "definition-1".to_owned(),
                name: "Incoming part".to_owned(),
                parent_occurrence_id: None,
                transform,
            }],
        };
        import.assembly = Some(assembly.clone());
        (project, import, assembly)
    }

    fn decision(target: ReconciliationTarget) -> Vec<OccurrenceDecision> {
        vec![OccurrenceDecision {
            occurrence_id: "occurrence-1".to_owned(),
            target,
        }]
    }

    fn preview(
        project: &ProjectDocument,
        import: &ImportResult,
        assembly: &ImportedAssembly,
        decisions: &[OccurrenceDecision],
    ) -> Result<ReconciliationPreview, ReconciliationError> {
        build_reconciliation_preview(
            project,
            import,
            assembly,
            decisions,
            ReconciliationTolerance::default(),
        )
    }

    #[test]
    fn unique_exact_geometry_is_only_a_candidate_until_user_confirms() {
        let (project, import, assembly) = fixture(b"same mesh", b"source", Transform::identity());
        let result = preview(&project, &import, &assembly, &[]).unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Unresolved(UnresolvedReason::ConfirmUniqueGeometryCandidate)
        );
        assert_eq!(
            result.entries[0].exact_geometry_candidates,
            vec![project.components[0].id]
        );
    }

    #[test]
    fn explicit_mapping_with_identical_geometry_and_placement_is_keep() {
        let (project, import, assembly) = fixture(b"same mesh", b"source", Transform::identity());
        let result = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::Keep {
                component_id: project.components[0].id
            })
        );
    }

    #[test]
    fn explicit_mapping_detects_placement_only_change() {
        let mut incoming = Transform::identity();
        incoming.position_m = [0.1, 0.0, 0.0];
        let (project, import, assembly) = fixture(b"same mesh", b"source", incoming);
        let result = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::UpdatePlacement {
                component_id: project.components[0].id
            })
        );
    }

    #[test]
    fn explicit_mapping_detects_changed_geometry_without_guessing_identity() {
        let mut incoming = Transform::identity();
        incoming.position_m = [0.2, 0.0, 0.0];
        let (project, mut import, assembly) = fixture(b"same mesh", b"source", incoming);
        import.parts[0].mesh_bytes = canonical_mesh(b"changed mesh");
        let result = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
                component_id: project.components[0].id,
                geometry_part_index: 0,
                placement_changed: true
            })
        );
    }

    #[test]
    fn add_is_only_planned_after_an_explicit_user_choice() {
        let (project, import, assembly) = fixture(b"new mesh", b"source", Transform::identity());
        let before = project.clone();
        let result = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: 0
            })
        );
        assert_eq!(project, before, "preview must not mutate the project");
    }

    #[test]
    fn same_mesh_used_by_multiple_components_is_ambiguous() {
        let (mut project, import, assembly) =
            fixture(b"same mesh", b"source", Transform::identity());
        let first = project.components[0].clone();
        project.components.push(Component::imported_part(
            "Repeated component",
            first.geometry_asset_id.unwrap(),
            Transform::identity(),
        ));
        let result = preview(&project, &import, &assembly, &[]).unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Unresolved(UnresolvedReason::AmbiguousGeometryCandidates)
        );
        assert_eq!(result.entries[0].exact_geometry_candidates.len(), 2);
    }

    #[test]
    fn nested_occurrences_preserve_assembly_nodes_and_allow_part_mapping() {
        let (project, mut import, mut assembly) =
            fixture(b"same mesh", b"source", Transform::identity());
        assembly.definitions.push(ImportedDefinition {
            source_id: "assembly-definition".to_owned(),
            name: "Gearbox".to_owned(),
            kind: CadDefinitionKind::Assembly,
            geometry_part_index: None,
        });
        assembly.occurrences[0].parent_occurrence_id = Some("parent-occurrence".to_owned());
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "parent-occurrence".to_owned(),
            definition_id: "assembly-definition".to_owned(),
            name: "Gearbox instance".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [1.0, 0.0, 0.0],
                rotation_xyzw: [
                    0.0,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                ..Transform::identity()
            },
        });
        assembly.occurrences[0].transform.position_m = [2.0, 0.0, 0.0];
        assembly.occurrences.swap(0, 1);
        import.assembly = Some(assembly.clone());

        let result = preview(&project, &import, &assembly, &[]).unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode)
        );
        assert_eq!(
            result.entries[1].disposition,
            ReconciliationDisposition::Unresolved(UnresolvedReason::ConfirmUniqueGeometryCandidate)
        );
        assert!((result.entries[1].source_local_transform.position_m[0] - 2.0).abs() < 1.0e-12);
        assert!((result.entries[1].incoming_transform.position_m[0] - 1.0).abs() < 1.0e-12);
        assert!((result.entries[1].incoming_transform.position_m[1] - 2.0).abs() < 1.0e-12);
        let z = result.entries[1].incoming_transform.rotation_xyzw[2].abs();
        let w = result.entries[1].incoming_transform.rotation_xyzw[3].abs();
        assert!((z - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
        assert!((w - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);

        let mapped = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        assert_eq!(
            mapped.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode)
        );
        assert!(matches!(
            mapped.entries[1].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: 0
            })
        ));
    }
    #[test]
    fn duplicate_decisions_and_duplicate_component_targets_are_rejected() {
        let (project, import, assembly) = fixture(b"same mesh", b"source", Transform::identity());
        let duplicate = vec![
            decision(ReconciliationTarget::AddAsNew)[0].clone(),
            decision(ReconciliationTarget::AddAsNew)[0].clone(),
        ];
        assert!(matches!(
            preview(&project, &import, &assembly, &duplicate),
            Err(ReconciliationError::DuplicateDecision(_))
        ));

        let mut two_occurrences = assembly.clone();
        two_occurrences.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-2".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Incoming part 2".to_owned(),
            parent_occurrence_id: None,
            transform: Transform::identity(),
        });
        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "occurrence-1".to_owned(),
                target: ReconciliationTarget::ExistingComponent(project.components[0].id),
            },
            OccurrenceDecision {
                occurrence_id: "occurrence-2".to_owned(),
                target: ReconciliationTarget::ExistingComponent(project.components[0].id),
            },
        ];
        assert!(matches!(
            preview(&project, &import, &two_occurrences, &decisions),
            Err(ReconciliationError::ComponentSelectedMoreThanOnce(_))
        ));
    }

    #[test]
    fn quaternion_sign_flip_is_same_placement() {
        let (project, mut import, mut assembly) =
            fixture(b"same mesh", b"source", Transform::identity());
        import.parts[0].transform.rotation_xyzw = [0.0, 0.0, 0.0, -1.0];
        assembly.occurrences[0].transform.rotation_xyzw = [0.0, 0.0, 0.0, -1.0];
        let result = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .unwrap();
        assert_eq!(
            result.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::Keep {
                component_id: project.components[0].id
            })
        );
    }

    #[test]
    fn no_automatic_remove_action_exists() {
        let (project, import, assembly) = fixture(b"unmatched", b"source", Transform::identity());
        let result = preview(&project, &import, &assembly, &[]).unwrap();
        assert!(matches!(
            result.entries[0].disposition,
            ReconciliationDisposition::Unresolved(_)
        ));
        assert!(result.has_unresolved_entries());
    }

    fn apply(
        session: &mut DocumentSession,
        expected_revision: u64,
        import: &ImportResult,
        assembly: &ImportedAssembly,
        reviewed: &ReconciliationPreview,
    ) -> Result<ReconciliationApplyResult, ReconciliationError> {
        apply_reconciliation_preview(
            session,
            expected_revision,
            import,
            assembly,
            reviewed,
            "robot.step",
        )
    }

    #[test]
    fn flat_placement_update_preserves_existing_cad_source_provenance() {
        let (mut project, mut import, assembly) = fixture(
            b"same mesh",
            b"new flat source",
            Transform {
                position_m: [0.25, 0.0, 0.0],
                ..Transform::identity()
            },
        );
        let existing_mesh_sha256 = project.geometry_assets[0].mesh_sha256.clone();
        let old_cad_source = b"original CAD source";
        let cad_import_id = Uuid::new_v4();
        project.components[0].source_occurrence = Some(ComponentSourceOccurrence {
            cad_import_id,
            occurrence_source_id: "old-root/part-1".to_owned(),
        });
        project.cad_imports.push(CadImport {
            id: cad_import_id,
            source_file_name: "original.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: sha256_hex(old_cad_source),
            source_byte_length: old_cad_source.len() as u64,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "previous".to_owned(),
            warnings: Vec::new(),
            definitions: vec![CadDefinition {
                source_id: "old-part-definition".to_owned(),
                name: "Original part".to_owned(),
                kind: CadDefinitionKind::Part,
                geometry_sha256: Some(existing_mesh_sha256),
            }],
            occurrences: vec![CadOccurrence {
                source_id: "old-root/part-1".to_owned(),
                definition_id: "old-part-definition".to_owned(),
                parent_occurrence_id: None,
                name: "Original part occurrence".to_owned(),
                transform_local_to_parent: Transform::identity(),
            }],
        });

        // This geometry-only import contains no new CAD occurrence graph.
        // Its placement update must not erase the component's existing
        // source-CAD link.
        import.format = GeometryFormat::Obj;
        import.assembly = None;
        let component_id = project.components[0].id;
        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(component_id)),
        )
        .expect("flat geometry preview builds");
        assert!(matches!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::UpdatePlacement { .. })
        ));

        let original = project.clone();
        let mut session = DocumentSession::new_clean(project).unwrap();
        let result = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("flat placement update applies");
        assert_eq!(result.cad_import_id, None);
        assert_eq!(session.document().cad_imports.len(), 1);
        assert_eq!(
            session.document().components[0].source_occurrence,
            original.components[0].source_occurrence
        );
        assert_eq!(
            session.document().components[0].transform,
            Transform {
                position_m: [0.25, 0.0, 0.0],
                ..Transform::identity()
            }
        );

        session
            .undo(session.revision())
            .expect("undo flat placement update");
        assert_eq!(session.document(), &original);
    }

    #[test]
    fn add_commit_stages_assets_and_creates_grounded_body_and_origin_frame() {
        let empty_project = ProjectDocument::new("Empty import target");
        let (_, import, assembly) = fixture(b"new mesh", b"source bytes", Transform::identity());
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(empty_project).unwrap();

        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();
        assert!(result.receipt.changed);
        assert_eq!(result.receipt.revision, 1);
        assert_eq!(result.added_component_ids.len(), 1);
        assert!(result.updated_component_ids.is_empty());
        assert_eq!(result.staged_asset_objects.len(), 2);
        assert_eq!(session.document().components.len(), 1);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(session.document().bodies.len(), 1);
        assert!(session.document().bodies[0].grounded);
        assert_eq!(session.document().reference_frames.len(), 1);
        assert_eq!(
            session.document().reference_frames[0].body_id,
            session.document().bodies[0].id
        );

        session
            .undo(session.revision())
            .expect("the whole import should undo as one transaction");
        assert!(session.document().components.is_empty());
        assert!(session.document().geometry_assets.is_empty());
        assert!(session.document().bodies.is_empty());
        assert!(session.document().reference_frames.is_empty());
    }

    #[test]
    fn replacement_swaps_geometry_and_undo_restores_the_old_asset_record() {
        let (project, mut import, assembly) =
            fixture(b"original mesh", b"source bytes", Transform::identity());
        let original = project.clone();
        import.parts[0].mesh_bytes = canonical_mesh(b"revised mesh");
        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(project).unwrap();

        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();
        assert_eq!(
            result.updated_component_ids,
            vec![original.components[0].id]
        );
        assert_eq!(result.staged_asset_objects.len(), 2);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_ne!(
            session.document().components[0].geometry_asset_id,
            original.components[0].geometry_asset_id
        );
        assert_eq!(session.document().components[0].kind, ComponentKind::Part);

        session
            .undo(session.revision())
            .expect("replacement should restore the previous component and asset");
        assert_eq!(session.document(), &original);
    }

    #[test]
    fn mapping_geometry_bearing_reference_retypes_it_as_a_part_and_undo_restores_kind() {
        let (mut project, import, assembly) =
            fixture(b"same mesh", b"source bytes", Transform::identity());
        let original = project.components[0].clone();
        project.components[0].kind = ComponentKind::Reference;
        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(original.id)),
        )
        .expect("reference component can be explicitly mapped");
        assert!(matches!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
                placement_changed: false,
                ..
            })
        ));

        let mut session = DocumentSession::new_clean(project.clone()).unwrap();
        let applied = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("explicit mapping retypes the component transactionally");
        assert_eq!(session.document().components[0].kind, ComponentKind::Part);
        assert_eq!(session.document().components[0].id, original.id);

        session
            .undo(1)
            .expect("undo restores original component kind");
        assert_eq!(session.document(), &project);
        assert_eq!(project.components[0].kind, ComponentKind::Reference);
        assert_eq!(applied.updated_component_ids, vec![original.id]);
    }

    #[test]
    fn replacing_geometry_on_placeholder_undoes_back_to_no_geometry() {
        let placeholder = Component::placeholder("Placeholder");
        let mut project = ProjectDocument::new("Placeholder replacement");
        project.components.push(placeholder.clone());
        let (_, import, assembly) =
            fixture(b"new geometry", b"source bytes", Transform::identity());
        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(placeholder.id)),
        )
        .unwrap();
        assert!(matches!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry { .. })
        ));
        let mut session = DocumentSession::new_clean(project.clone()).unwrap();

        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();
        assert_eq!(result.updated_component_ids, vec![placeholder.id]);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert!(session.document().components[0].geometry_asset_id.is_some());

        session
            .undo(session.revision())
            .expect("placeholder geometry assignment should undo");
        assert_eq!(session.document(), &project);
    }

    #[test]
    fn mixed_replace_and_add_share_one_asset_record_and_undo_atomically() {
        let (project, mut import, mut assembly) =
            fixture(b"original mesh", b"source bytes", Transform::identity());
        import.parts[0].mesh_bytes = canonical_mesh(b"updated mesh");
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-2".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Incoming part 2".to_owned(),
            parent_occurrence_id: None,
            transform: Transform::identity(),
        });
        import.assembly = Some(assembly.clone());
        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "occurrence-1".to_owned(),
                target: ReconciliationTarget::ExistingComponent(project.components[0].id),
            },
            OccurrenceDecision {
                occurrence_id: "occurrence-2".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
        ];
        let reviewed = preview(&project, &import, &assembly, &decisions).unwrap();
        let original = project.clone();
        let mut session = DocumentSession::new_clean(project).unwrap();

        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();
        assert_eq!(result.staged_asset_objects.len(), 2);
        assert_eq!(session.document().components.len(), 2);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(
            session.document().components[0].geometry_asset_id,
            session.document().components[1].geometry_asset_id
        );
        assert_eq!(session.document().bodies.len(), 1);
        assert!(session.document().bodies[0].grounded);
        assert_eq!(result.added_component_ids.len(), 1);
        assert_eq!(result.updated_component_ids.len(), 1);

        session
            .undo(session.revision())
            .expect("mixed add/replace batch should undo atomically");
        assert_eq!(session.document(), &original);
    }

    #[test]
    fn repeated_new_occurrences_share_one_geometry_asset_and_one_ground() {
        let empty_project = ProjectDocument::new("Repeated part import");
        let (_, mut import, mut assembly) =
            fixture(b"repeated mesh", b"source bytes", Transform::identity());
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-2".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Incoming part 2".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [0.25, 0.0, 0.0],
                ..Transform::identity()
            },
        });
        import.assembly = Some(assembly.clone());
        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "occurrence-1".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
            OccurrenceDecision {
                occurrence_id: "occurrence-2".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
        ];
        let reviewed = preview(&empty_project, &import, &assembly, &decisions).unwrap();
        let mut session = DocumentSession::new_clean(empty_project).unwrap();

        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();
        assert_eq!(result.added_component_ids.len(), 2);
        assert_eq!(result.staged_asset_objects.len(), 2);
        assert_eq!(session.document().components.len(), 2);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(
            session.document().components[0].geometry_asset_id,
            session.document().components[1].geometry_asset_id
        );
        assert_eq!(session.document().bodies.len(), 2);
        assert_eq!(
            session
                .document()
                .bodies
                .iter()
                .filter(|body| body.grounded)
                .count(),
            1
        );
        assert_eq!(session.document().reference_frames.len(), 2);
    }

    #[test]
    fn nested_step_import_persists_local_hierarchy_and_composed_component_world_pose() {
        let empty_project = ProjectDocument::new("Nested gearbox import");
        let (_, mut import, mut assembly) =
            fixture(b"gear mesh", b"nested source bytes", Transform::identity());

        assembly.definitions.push(ImportedDefinition {
            source_id: "assembly-definition".to_owned(),
            name: "Gearbox".to_owned(),
            kind: CadDefinitionKind::Assembly,
            geometry_part_index: None,
        });
        assembly.occurrences[0].parent_occurrence_id = Some("gearbox-root".to_owned());
        assembly.occurrences[0].transform = Transform {
            position_m: [2.0, 0.0, 0.0],
            ..Transform::identity()
        };
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "gearbox-root".to_owned(),
            definition_id: "assembly-definition".to_owned(),
            name: "Gearbox instance".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [1.0, 0.0, 0.0],
                rotation_xyzw: [
                    0.0,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                scale: [1.0, 1.0, 1.0],
            },
        });
        // The child deliberately precedes its parent in the incoming array.
        // The resolver must follow parent IDs, not depend on record ordering.
        import.assembly = Some(assembly.clone());

        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .expect("nested STEP preview builds");
        assert_eq!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: 0
            })
        );
        assert_eq!(
            reviewed.entries[1].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode)
        );
        assert_eq!(
            reviewed.entries[0].source_local_transform.position_m,
            [2.0, 0.0, 0.0]
        );
        assert!((reviewed.entries[0].incoming_transform.position_m[0] - 1.0).abs() < 1.0e-12);
        assert!((reviewed.entries[0].incoming_transform.position_m[1] - 2.0).abs() < 1.0e-12);

        let mut session = DocumentSession::new_clean(empty_project.clone()).unwrap();
        let applied = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("nested STEP hierarchy applies as one transaction");
        assert_eq!(applied.added_component_ids.len(), 1);
        assert!(applied.cad_import_id.is_some());
        assert_eq!(applied.staged_asset_objects.len(), 2);

        let document = session.document().clone();
        assert_eq!(document.components.len(), 1);
        assert_eq!(document.bodies.len(), 1);
        assert_eq!(document.reference_frames.len(), 1);
        assert_eq!(document.geometry_assets.len(), 1);
        assert_eq!(document.cad_imports.len(), 1);
        assert_eq!(document.cad_imports[0].definitions.len(), 2);
        assert_eq!(document.cad_imports[0].occurrences.len(), 2);
        let component = &document.components[0];
        assert!((component.transform.position_m[0] - 1.0).abs() < 1.0e-12);
        assert!((component.transform.position_m[1] - 2.0).abs() < 1.0e-12);
        assert!(
            (component.transform.rotation_xyzw[2].abs() - std::f64::consts::FRAC_1_SQRT_2).abs()
                < 1.0e-12
        );
        assert_eq!(
            component.source_occurrence,
            Some(ComponentSourceOccurrence {
                cad_import_id: applied.cad_import_id.unwrap(),
                occurrence_source_id: "occurrence-1".to_owned(),
            })
        );
        assert_eq!(
            document.cad_imports[0]
                .occurrences
                .iter()
                .find(|occurrence| occurrence.source_id == "occurrence-1")
                .and_then(|occurrence| occurrence.parent_occurrence_id.as_deref()),
            Some("gearbox-root")
        );

        let path =
            std::env::temp_dir().join(format!("mechalab-nested-cad-{}.json", Uuid::new_v4()));
        mecha_project::save_project_with_assets(&path, &document, &applied.staged_asset_objects)
            .expect("persist CAD hierarchy and sidecar objects");
        assert_eq!(
            &mecha_project::load_project(&path).expect("reopen nested CAD document"),
            &document
        );

        let before_undo = document.clone();
        session.undo(1).expect("undo nested CAD import batch");
        assert_eq!(session.document(), &empty_project);
        session.redo(2).expect("redo nested CAD import batch");
        assert_eq!(session.document(), &before_undo);

        std::fs::remove_file(&path).unwrap();
        let _ = std::fs::remove_dir_all(mecha_project::asset_store_path(&path));
    }

    #[test]
    fn removing_linked_component_keeps_source_occurrence_and_undo_restores_link() {
        let empty_project = ProjectDocument::new("Unlink component from CAD source");
        let (_, mut import, mut assembly) =
            fixture(b"gear mesh", b"CAD source bytes", Transform::identity());
        assembly.definitions.push(ImportedDefinition {
            source_id: "assembly-definition".to_owned(),
            name: "Gearbox".to_owned(),
            kind: CadDefinitionKind::Assembly,
            geometry_part_index: None,
        });
        assembly.occurrences[0].parent_occurrence_id = Some("gearbox-root".to_owned());
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "gearbox-root".to_owned(),
            definition_id: "assembly-definition".to_owned(),
            name: "Gearbox".to_owned(),
            parent_occurrence_id: None,
            transform: Transform::identity(),
        });
        assembly.occurrences.swap(0, 1);
        import.assembly = Some(assembly.clone());

        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .expect("nested CAD source preview builds");
        let mut session = DocumentSession::new_clean(empty_project).unwrap();
        let applied = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("nested CAD source applies");
        let original = session.document().clone();
        let component_id = applied.added_component_ids[0];
        let cad_import_id = applied.cad_import_id.expect("CAD import record exists");

        session
            .execute(
                DocumentCommand::RemoveImportedGeometry { component_id },
                session.revision(),
            )
            .expect("remove component geometry and body");

        assert!(session.document().components.is_empty());
        assert!(session.document().geometry_assets.is_empty());
        assert!(session.document().bodies.is_empty());
        assert!(session.document().reference_frames.is_empty());
        let retained_source = session
            .document()
            .cad_imports
            .iter()
            .find(|record| record.id == cad_import_id)
            .expect("source CAD import remains after component removal");
        assert_eq!(retained_source.occurrences.len(), 2);
        assert!(
            retained_source
                .occurrences
                .iter()
                .any(|occurrence| occurrence.source_id == "occurrence-1")
        );

        session
            .undo(session.revision())
            .expect("undo restores linked component and geometry");
        assert_eq!(session.document(), &original);
        assert_eq!(
            session.document().components[0]
                .source_occurrence
                .as_ref()
                .expect("restored source link")
                .cad_import_id,
            cad_import_id
        );
    }

    #[test]
    fn repeated_nested_subassembly_instances_keep_distinct_children_and_share_definition_mesh() {
        let empty_project = ProjectDocument::new("Repeated nested subassemblies");
        let (_, mut import, mut assembly) = fixture(
            b"reused gear mesh",
            b"repeated subassembly source",
            Transform::identity(),
        );

        assembly.definitions = vec![
            ImportedDefinition {
                source_id: "definition:root".to_owned(),
                name: "Machine".to_owned(),
                kind: CadDefinitionKind::Assembly,
                geometry_part_index: None,
            },
            ImportedDefinition {
                source_id: "definition:gearbox".to_owned(),
                name: "Gearbox".to_owned(),
                kind: CadDefinitionKind::Assembly,
                geometry_part_index: None,
            },
            ImportedDefinition {
                source_id: "definition:gear".to_owned(),
                name: "Gear".to_owned(),
                kind: CadDefinitionKind::Part,
                geometry_part_index: Some(0),
            },
        ];
        let rotation_z_90 = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        assembly.occurrences = vec![
            ImportedOccurrence {
                source_id: "root".to_owned(),
                definition_id: "definition:root".to_owned(),
                name: "Machine".to_owned(),
                parent_occurrence_id: None,
                transform: Transform {
                    position_m: [1.0, 0.0, 0.0],
                    rotation_xyzw: rotation_z_90,
                    ..Transform::identity()
                },
            },
            ImportedOccurrence {
                source_id: "root/gearbox-A".to_owned(),
                definition_id: "definition:gearbox".to_owned(),
                name: "Gearbox A".to_owned(),
                parent_occurrence_id: Some("root".to_owned()),
                transform: Transform {
                    position_m: [1.0, 0.0, 0.0],
                    ..Transform::identity()
                },
            },
            ImportedOccurrence {
                source_id: "root/gearbox-B".to_owned(),
                definition_id: "definition:gearbox".to_owned(),
                name: "Gearbox B".to_owned(),
                parent_occurrence_id: Some("root".to_owned()),
                transform: Transform {
                    position_m: [0.0, 2.0, 0.0],
                    ..Transform::identity()
                },
            },
            ImportedOccurrence {
                source_id: "root/gearbox-A/gear".to_owned(),
                definition_id: "definition:gear".to_owned(),
                name: "Gear A".to_owned(),
                parent_occurrence_id: Some("root/gearbox-A".to_owned()),
                transform: Transform {
                    position_m: [0.0, 1.0, 0.0],
                    ..Transform::identity()
                },
            },
            ImportedOccurrence {
                source_id: "root/gearbox-B/gear".to_owned(),
                definition_id: "definition:gear".to_owned(),
                name: "Gear B".to_owned(),
                parent_occurrence_id: Some("root/gearbox-B".to_owned()),
                transform: Transform {
                    position_m: [0.0, 1.0, 0.0],
                    ..Transform::identity()
                },
            },
        ];
        assembly
            .validate(import.parts.len())
            .expect("valid reused assembly graph");
        import.assembly = Some(assembly.clone());

        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "root/gearbox-A/gear".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
            OccurrenceDecision {
                occurrence_id: "root/gearbox-B/gear".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
        ];
        let reviewed = preview(&empty_project, &import, &assembly, &decisions)
            .expect("repeated subassembly preview should be lossless");

        assert!(reviewed.entries[..3].iter().all(|entry| {
            entry.disposition
                == ReconciliationDisposition::Planned(ReconciliationAction::PreserveHierarchyNode)
        }));
        assert_eq!(
            reviewed.entries[3].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: 0,
            })
        );
        assert_eq!(
            reviewed.entries[4].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: 0,
            })
        );
        for (actual, expected) in reviewed.entries[3]
            .incoming_transform
            .position_m
            .into_iter()
            .zip([0.0, 1.0, 0.0])
        {
            assert!((actual - expected).abs() < 1.0e-12);
        }
        for (actual, expected) in reviewed.entries[4]
            .incoming_transform
            .position_m
            .into_iter()
            .zip([-2.0, 0.0, 0.0])
        {
            assert!((actual - expected).abs() < 1.0e-12);
        }

        let mut session = DocumentSession::new_clean(empty_project).unwrap();
        let applied = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("apply repeated nested occurrences atomically");
        let document = session.document().clone();
        let cad_import_id = applied
            .cad_import_id
            .expect("CAD source record was created");
        assert_eq!(document.cad_imports.len(), 1);
        assert_eq!(document.cad_imports[0].definitions.len(), 3);
        assert_eq!(document.cad_imports[0].occurrences.len(), 5);
        assert_eq!(document.components.len(), 2);
        assert_eq!(document.geometry_assets.len(), 1);
        assert_eq!(document.bodies.len(), 2);
        assert_eq!(
            document.bodies.iter().filter(|body| body.grounded).count(),
            1
        );
        assert_eq!(applied.staged_asset_objects.len(), 2);

        let mut linked_occurrences: Vec<_> = document
            .components
            .iter()
            .map(|component| {
                let source = component
                    .source_occurrence
                    .as_ref()
                    .expect("each component retains its source occurrence");
                assert_eq!(source.cad_import_id, cad_import_id);
                assert_eq!(
                    component.geometry_asset_id,
                    document.components[0].geometry_asset_id
                );
                (
                    source.occurrence_source_id.as_str(),
                    component.transform.position_m,
                )
            })
            .collect();
        linked_occurrences.sort_by(|left, right| left.0.cmp(right.0));
        assert_eq!(
            linked_occurrences
                .iter()
                .map(|(source_id, _)| *source_id)
                .collect::<Vec<_>>(),
            vec!["root/gearbox-A/gear", "root/gearbox-B/gear"]
        );
        let expected_world_positions = [[0.0, 1.0, 0.0], [-2.0, 0.0, 0.0]];
        for ((_, actual), expected) in linked_occurrences.iter().zip(expected_world_positions) {
            for (actual, expected) in actual.iter().zip(expected) {
                assert!((actual - expected).abs() < 1.0e-12);
            }
        }

        let source_children: Vec<_> = document.cad_imports[0]
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.definition_id == "definition:gearbox")
            .collect();
        assert_eq!(source_children.len(), 2);
        assert_ne!(source_children[0].source_id, source_children[1].source_id);
        assert!(
            source_children
                .iter()
                .all(|occurrence| occurrence.definition_id == "definition:gearbox")
        );
        let child_parts: Vec<_> = document.cad_imports[0]
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.definition_id == "definition:gear")
            .collect();
        assert_eq!(child_parts.len(), 2);
        assert_ne!(child_parts[0].source_id, child_parts[1].source_id);
        assert_eq!(
            child_parts
                .iter()
                .map(|occurrence| occurrence.parent_occurrence_id.as_deref())
                .collect::<HashSet<_>>(),
            HashSet::from([Some("root/gearbox-A"), Some("root/gearbox-B"),])
        );

        let path = std::env::temp_dir().join(format!(
            "mechalab-reused-subassemblies-{}.json",
            Uuid::new_v4()
        ));
        mecha_project::save_project_with_assets(&path, &document, &applied.staged_asset_objects)
            .expect("persist repeated nested subassemblies");
        assert_eq!(
            mecha_project::load_project(&path).expect("reopen repeated nested subassemblies"),
            document
        );
        session.undo(1).expect("undo full repeated import");
        assert!(session.document().components.is_empty());
        assert!(session.document().cad_imports.is_empty());
        session.redo(2).expect("redo full repeated import");
        assert_eq!(session.document(), &document);

        std::fs::remove_file(&path).unwrap();
        let _ = std::fs::remove_dir_all(mecha_project::asset_store_path(&path));
    }

    #[test]
    fn stale_revision_rejects_apply_without_mutation_or_returning_staged_objects() {
        let empty_project = ProjectDocument::new("Stale preview");
        let (_, import, assembly) = fixture(b"new mesh", b"source bytes", Transform::identity());
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(empty_project.clone()).unwrap();
        session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Temporary name".to_owned(),
                },
                0,
            )
            .unwrap();
        session.undo(1).unwrap();
        let revision_before = session.revision();

        let error = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect_err("a stale revision must not commit");
        assert!(matches!(
            error,
            ReconciliationError::Session(SessionError::StaleRevision { .. })
        ));
        assert_eq!(session.document(), &empty_project);
        assert_eq!(session.revision(), revision_before);
    }

    #[test]
    fn project_snapshot_mismatch_and_unresolved_preview_are_rejected() {
        let (project, import, assembly) =
            fixture(b"same mesh", b"source bytes", Transform::identity());
        let unresolved = preview(&project, &import, &assembly, &[]).unwrap();
        let mut session = DocumentSession::new_clean(project.clone()).unwrap();
        assert!(matches!(
            apply(&mut session, 0, &import, &assembly, &unresolved),
            Err(ReconciliationError::UnresolvedPreview(_))
        ));
        assert_eq!(session.revision(), 0);

        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        session
            .execute(
                DocumentCommand::RenameProject {
                    name: "Changed project".to_owned(),
                },
                0,
            )
            .unwrap();
        assert!(matches!(
            apply(&mut session, 1, &import, &assembly, &reviewed),
            Err(ReconciliationError::PreviewProjectMismatch)
        ));
        assert_eq!(session.document().name, "Changed project");
        assert_eq!(session.revision(), 1);
    }

    #[test]
    fn apply_rejects_a_supplied_assembly_that_differs_from_import_result() {
        let empty_project = ProjectDocument::new("Mismatched import assembly");
        let (_, import, mut assembly) =
            fixture(b"same mesh", b"source bytes", Transform::identity());
        assembly.occurrences[0].name = "Tampered occurrence name".to_owned();
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .expect("a read-only preview may inspect a caller-provided assembly");
        let mut session = DocumentSession::new_clean(empty_project.clone()).unwrap();

        assert!(matches!(
            apply(&mut session, 0, &import, &assembly, &reviewed),
            Err(ReconciliationError::PreviewMismatch(message))
                if message.contains("exact source assembly")
        ));
        assert_eq!(session.document(), &empty_project);
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn staged_objects_round_trip_through_the_project_sidecar_save_contract() {
        let empty_project = ProjectDocument::new("Sidecar apply test");
        let (_, import, assembly) =
            fixture(b"sidecar mesh", b"source bytes", Transform::identity());
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(empty_project).unwrap();
        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();

        let path = std::env::temp_dir().join(format!("mechalab-reconcile-{}.json", Uuid::new_v4()));
        mecha_project::save_project_with_assets(
            &path,
            session.document(),
            &result.staged_asset_objects,
        )
        .expect("apply result assets should satisfy manifest-last persistence");
        let loaded = mecha_project::load_project(&path).expect("saved project should reopen");
        assert_eq!(&loaded, session.document());

        std::fs::remove_file(&path).unwrap();
        let _ = std::fs::remove_dir_all(mecha_project::asset_store_path(&path));
    }

    #[test]
    fn corrupt_source_digest_and_path_like_source_names_are_rejected() {
        let empty_project = ProjectDocument::new("Invalid input test");
        let (_, mut import, assembly) =
            fixture(b"valid mesh", b"source bytes", Transform::identity());
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(empty_project.clone()).unwrap();
        import.source_bytes.push(b'!');
        assert!(matches!(
            apply(&mut session, 0, &import, &assembly, &reviewed),
            Err(ReconciliationError::SourceDigestMismatch)
        ));
        assert_eq!(session.document(), &empty_project);

        let (_, import, assembly) = fixture(b"valid mesh", b"source bytes", Transform::identity());
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        assert!(matches!(
            apply_reconciliation_preview(
                &mut session,
                0,
                &import,
                &assembly,
                &reviewed,
                "../outside.step",
            ),
            Err(ReconciliationError::InvalidSourceFileName)
        ));
        assert_eq!(session.revision(), 0);
    }

    #[test]
    fn malformed_canonical_mesh_payload_is_rejected_before_preview() {
        let (project, mut import, assembly) =
            fixture(b"valid mesh", b"source bytes", Transform::identity());
        import.parts[0].mesh_bytes[24..28].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(matches!(
            preview(&project, &import, &assembly, &[]),
            Err(ReconciliationError::InvalidMeshPayload(0))
        ));
    }
}
