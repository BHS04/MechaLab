//! Conservative, non-mutating reconciliation of an incoming CAD assembly
//! against an existing MechaLab project.
//!
//! Exact geometry hashes are candidate signals, not persistent source identity.
//! Schema v4 persists parent-component relationships and this module preserves
//! source parentage as a native component tree. Reparenting and destructive
//! removal still require explicit workflows; neither is inferred.

use crate::{
    CommandReceipt, DocumentCommand, DocumentSession, SessionError, commit_import_approval,
};
use mecha_domain::{
    AssemblyBody, Component, ComponentKind, GeometryAsset, GeometryCylindricalFeature,
    ImportEntityKind, ImportIdentityMapping, ImportIdentityStability, ImportLineage,
    ProjectDocument, ReferenceFrame, SourceFileLengthUnit, Transform,
};
use mecha_import::{
    AssemblyValidationError, ImportResult, ImportedAssembly, ImportedCylindricalFeature,
    ImportedDefinitionKind, sha256_hex,
};
use mecha_project::{AssetObject, ProjectError, validate_project};
use std::collections::{HashMap, HashSet};
use thiserror::Error;
use uuid::Uuid;

/// User-selected import lineage identity policy for an approved reconciliation.
///
/// The caller must explicitly select an existing lineage ID to update, or a
/// fresh UUID to create a separate lineage. The service never chooses a
/// lineage from a filename, display name, or geometry similarity.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportLineageApproval {
    pub lineage_id: Uuid,
    pub name: String,
    pub identity_namespace: String,
    pub identity_contract_version: String,
    pub identity_stability: ImportIdentityStability,
    /// Exact length-unit contexts reported by the source CAD file, if available.
    pub source_file_length_units: Vec<SourceFileLengthUnit>,
    /// Previously managed components explicitly detached from this lineage.
    /// They remain in the project with all bodies, frames, joints and geometry.
    pub detached_component_ids: Vec<Uuid>,
    /// False means future imports cannot infer removals from missing records.
    pub snapshot_complete: bool,
    /// Explicit timestamp supplied by the approving application/UI.
    pub approved_at_unix_ms: u64,
}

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
    /// The user explicitly chose to add a new component/assembly node.
    AddComponent {
        geometry_part_index: Option<usize>,
        parent_occurrence_id: Option<String>,
    },
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UnresolvedReason {
    /// A definition has no directly correlated geometry part.
    NoDirectGeometry,
    /// The source parent occurrence has no explicit reconciliation decision.
    ParentOccurrenceNotMapped,
    /// This child cannot be reused because its source parent is being created.
    ExistingComponentParentWillBeCreated,
    /// A selected existing component has a different parent than the source.
    ParentComponentMismatch,
    /// The selected existing component has a different part/assembly kind.
    ComponentKindMismatch,
    /// The source hierarchy points to a component that is not an assembly.
    ParentComponentNotAssembly,
    /// Geometry removal is not yet a supported reconciliation action.
    GeometryRemovalNotSupported,
    /// Retained for compatibility with callers that still report nested imports.
    NestedHierarchyNotRepresentable,
    /// No existing component references a byte-identical geometry asset.
    NoExactGeometryCandidate,
    /// One exact geometry candidate exists, but occurrence identity is not stored.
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

/// A prior source occurrence that the reviewed update no longer maps to its
/// managed project component. This is a provenance-detachment candidate, not
/// evidence that the source CAD document deleted that occurrence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ImportDetachmentCandidate {
    pub source_occurrence_id: String,
    pub component_id: Uuid,
    pub component_name: String,
    pub body_count: usize,
    pub frame_count: usize,
    pub joint_count: usize,
}

/// Return a deterministic, non-mutating list of components whose ownership
/// mapping would be removed by the reviewed occurrence decisions. A caller
/// must obtain explicit user approval before passing these IDs to
/// `commit_import_approval`.
#[must_use]
pub fn build_import_detachment_preview(
    project: &ProjectDocument,
    lineage_id: Uuid,
    retained_component_ids: &[Uuid],
) -> Vec<ImportDetachmentCandidate> {
    let Some(lineage) = project
        .import_lineages
        .iter()
        .find(|lineage| lineage.id == lineage_id)
    else {
        return Vec::new();
    };

    // Aggregate dependencies once, then project the counts onto each candidate.
    let mut body_counts: HashMap<Uuid, usize> = HashMap::new();
    let mut component_by_body: HashMap<Uuid, Uuid> = HashMap::new();
    for body in &project.bodies {
        *body_counts.entry(body.component_id).or_default() += 1;
        component_by_body.insert(body.id, body.component_id);
    }

    let mut frame_counts: HashMap<Uuid, usize> = HashMap::new();
    for frame in &project.reference_frames {
        if let Some(component_id) = component_by_body.get(&frame.body_id) {
            *frame_counts.entry(*component_id).or_default() += 1;
        }
    }

    let mut joint_counts: HashMap<Uuid, usize> = HashMap::new();
    for joint in &project.joints {
        let component_a = component_by_body.get(&joint.body_a_id).copied();
        let component_b = component_by_body.get(&joint.body_b_id).copied();
        if let Some(component_id) = component_a {
            *joint_counts.entry(component_id).or_default() += 1;
        }
        if let Some(component_id) = component_b
            && Some(component_id) != component_a
        {
            *joint_counts.entry(component_id).or_default() += 1;
        }
    }

    let components_by_id: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();

    let mut candidates = Vec::new();
    for mapping in lineage
        .mappings
        .iter()
        .filter(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence)
    {
        let Some(component_id) = mapping.component_id else {
            continue;
        };
        if retained_component_ids.contains(&component_id) {
            continue;
        }
        let Some(component) = components_by_id.get(&component_id) else {
            continue;
        };
        candidates.push(ImportDetachmentCandidate {
            source_occurrence_id: mapping.source_id.clone(),
            component_id,
            component_name: component.name.clone(),
            body_count: body_counts.get(&component_id).copied().unwrap_or(0),
            frame_count: frame_counts.get(&component_id).copied().unwrap_or(0),
            joint_count: joint_counts.get(&component_id).copied().unwrap_or(0),
        });
    }

    candidates.sort_by(|left, right| {
        left.source_occurrence_id
            .cmp(&right.source_occurrence_id)
            .then_with(|| left.component_id.cmp(&right.component_id))
    });
    candidates
}

impl ReconciliationPreview {
    #[must_use]
    pub fn has_unresolved_entries(&self) -> bool {
        self.entries
            .iter()
            .any(|entry| matches!(entry.disposition, ReconciliationDisposition::Unresolved(_)))
    }

    #[must_use]
    pub fn is_fully_resolved(&self) -> bool {
        !self.has_unresolved_entries()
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
    #[error("occurrence {0} is nested; the current project schema cannot preserve its parent")]
    NestedOccurrenceNotRepresentable(String),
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

    let occurrence_ids: HashSet<&str> = assembly
        .occurrences
        .iter()
        .map(|occurrence| occurrence.source_id.as_str())
        .collect();
    let mut decisions_by_occurrence = HashMap::with_capacity(decisions.len());
    for decision in decisions {
        if !occurrence_ids.contains(decision.occurrence_id.as_str()) {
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
    let occurrence_by_id: HashMap<&str, _> = assembly
        .occurrences
        .iter()
        .map(|occurrence| (occurrence.source_id.as_str(), occurrence))
        .collect();

    // A definition can have many occurrences; hash each imported geometry
    // part once rather than re-hashing the full mesh for every placement.
    let part_mesh_sha256: Vec<String> = import
        .parts
        .iter()
        .map(|part| sha256_hex(&part.mesh_bytes))
        .collect();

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
            .map(|mesh_sha256| {
                project
                    .components
                    .iter()
                    .filter(|component| {
                        component
                            .geometry_asset_id
                            .and_then(|asset_id| asset_by_id.get(&asset_id))
                            .is_some_and(|asset| asset.mesh_sha256 == mesh_sha256)
                    })
                    .map(|component| component.id)
                    .collect::<Vec<_>>()
            })
            .unwrap_or_default();

        let parent_decision = occurrence
            .parent_occurrence_id
            .as_deref()
            .and_then(|parent_id| decisions_by_occurrence.get(parent_id).copied());
        let parent_is_reconciled =
            occurrence.parent_occurrence_id.is_none() || parent_decision.is_some();

        let disposition = if let Some(target) = decisions_by_occurrence.get(&occurrence.source_id) {
            if !parent_is_reconciled {
                ReconciliationDisposition::Unresolved(UnresolvedReason::ParentOccurrenceNotMapped)
            } else {
                match target {
                    ReconciliationTarget::AddAsNew => {
                        let parent_is_valid =
                            match (occurrence.parent_occurrence_id.as_deref(), parent_decision) {
                                (None, None) => true,
                                (Some(_), Some(ReconciliationTarget::AddAsNew)) => true,
                                (
                                    Some(_),
                                    Some(ReconciliationTarget::ExistingComponent(parent_id)),
                                ) => {
                                    let parent = component_by_id
                                        .get(&parent_id)
                                        .ok_or(ReconciliationError::ComponentNotFound(parent_id))?;
                                    parent.kind == ComponentKind::Assembly
                                }
                                _ => false,
                            };
                        if !parent_is_valid {
                            ReconciliationDisposition::Unresolved(
                                UnresolvedReason::ParentComponentNotAssembly,
                            )
                        } else if definition.kind == ImportedDefinitionKind::Part
                            && geometry_part_index.is_none()
                        {
                            ReconciliationDisposition::Unresolved(
                                UnresolvedReason::NoDirectGeometry,
                            )
                        } else {
                            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                                geometry_part_index,
                                parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
                            })
                        }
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

                        let expected_kind = match definition.kind {
                            ImportedDefinitionKind::Part => ComponentKind::Part,
                            ImportedDefinitionKind::Assembly => ComponentKind::Assembly,
                        };
                        let expected_parent_component_id =
                            match (occurrence.parent_occurrence_id.as_deref(), parent_decision) {
                                (None, None) => Some(None),
                                (
                                    Some(_),
                                    Some(ReconciliationTarget::ExistingComponent(parent_id)),
                                ) => {
                                    let parent = component_by_id
                                        .get(&parent_id)
                                        .ok_or(ReconciliationError::ComponentNotFound(parent_id))?;
                                    if parent.kind == ComponentKind::Assembly {
                                        Some(Some(parent_id))
                                    } else {
                                        None
                                    }
                                }
                                // An existing child cannot be reparented implicitly
                                // beneath a parent that this same import will create.
                                (Some(_), Some(ReconciliationTarget::AddAsNew)) => None,
                                _ => None,
                            };

                        // A placeholder is an intentional empty native slot. An
                        // explicit user mapping may bind it to the imported definition;
                        // the approved action below upgrades it to the source kind.
                        if component.kind != expected_kind
                            && component.kind != ComponentKind::Placeholder
                        {
                            ReconciliationDisposition::Unresolved(
                                UnresolvedReason::ComponentKindMismatch,
                            )
                        } else if expected_parent_component_id.is_none() {
                            let reason = match parent_decision {
                                Some(ReconciliationTarget::AddAsNew) => {
                                    UnresolvedReason::ExistingComponentParentWillBeCreated
                                }
                                Some(ReconciliationTarget::ExistingComponent(parent_id))
                                    if component_by_id.get(&parent_id).is_some_and(|parent| {
                                        parent.kind != ComponentKind::Assembly
                                    }) =>
                                {
                                    UnresolvedReason::ParentComponentNotAssembly
                                }
                                _ => UnresolvedReason::ParentOccurrenceNotMapped,
                            };
                            ReconciliationDisposition::Unresolved(reason)
                        } else if component.parent_component_id
                            != expected_parent_component_id.expect("checked above")
                        {
                            ReconciliationDisposition::Unresolved(
                                UnresolvedReason::ParentComponentMismatch,
                            )
                        } else {
                            let existing_mesh_sha256 = component
                                .geometry_asset_id
                                .and_then(|asset_id| asset_by_id.get(&asset_id))
                                .map(|asset| asset.mesh_sha256.as_str());
                            let geometry_unchanged = match incoming_mesh_sha256 {
                                Some(incoming_hash) => existing_mesh_sha256 == Some(incoming_hash),
                                None => component.geometry_asset_id.is_none(),
                            };

                            if geometry_part_index.is_none()
                                && component.geometry_asset_id.is_some()
                            {
                                ReconciliationDisposition::Unresolved(
                                    UnresolvedReason::GeometryRemovalNotSupported,
                                )
                            } else {
                                let placement_unchanged = transforms_close(
                                    &component.transform,
                                    &occurrence.transform,
                                    tolerance,
                                );
                                let action = if geometry_unchanged && placement_unchanged {
                                    Some(ReconciliationAction::Keep {
                                        component_id: *component_id,
                                    })
                                } else if geometry_unchanged {
                                    Some(ReconciliationAction::UpdatePlacement {
                                        component_id: *component_id,
                                    })
                                } else {
                                    geometry_part_index.map(|geometry_part_index| {
                                        ReconciliationAction::ReplaceGeometry {
                                            component_id: *component_id,
                                            geometry_part_index,
                                            placement_changed: !placement_unchanged,
                                        }
                                    })
                                };
                                match action {
                                    Some(action) => ReconciliationDisposition::Planned(action),
                                    None => ReconciliationDisposition::Unresolved(
                                        UnresolvedReason::GeometryRemovalNotSupported,
                                    ),
                                }
                            }
                        }
                    }
                }
            }
        } else if occurrence.parent_occurrence_id.is_some() && !parent_is_reconciled {
            ReconciliationDisposition::Unresolved(UnresolvedReason::ParentOccurrenceNotMapped)
        } else if geometry_part_index.is_none() {
            ReconciliationDisposition::Unresolved(UnresolvedReason::NoDirectGeometry)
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
            display_name: occurrence.name.clone(),
            parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
            geometry_part_index,
            incoming_transform: occurrence.transform.clone(),
            exact_geometry_candidates,
            disposition,
        });
    }

    // Make the parent lookup explicit here too; ImportedAssembly validation
    // guarantees that all parent references exist and instantiate assemblies.
    let _ = occurrence_by_id;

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
    let entries_by_occurrence: HashMap<&str, &ReconciliationEntry> = preview
        .entries
        .iter()
        .map(|entry| (entry.occurrence_id.as_str(), entry))
        .collect();
    let occurrences_by_id: HashMap<&str, &mecha_import::ImportedOccurrence> = assembly
        .occurrences
        .iter()
        .map(|occurrence| (occurrence.source_id.as_str(), occurrence))
        .collect();
    let mut selected_components = HashSet::new();

    for (entry, occurrence) in preview.entries.iter().zip(&assembly.occurrences) {
        let definition = definitions_by_id
            .get(occurrence.definition_id.as_str())
            .expect("assembly validation guarantees referenced definitions exist");
        if entry.occurrence_id != occurrence.source_id
            || entry.definition_id != occurrence.definition_id
            || entry.parent_occurrence_id != occurrence.parent_occurrence_id
            || entry.geometry_part_index != definition.geometry_part_index
            || entry.display_name != occurrence.name
            || entry.incoming_transform != occurrence.transform
        {
            return Err(ReconciliationError::PreviewMismatch(format!(
                "occurrence {} metadata was changed after preview",
                occurrence.source_id
            )));
        }

        let expected_kind = match definition.kind {
            ImportedDefinitionKind::Part => ComponentKind::Part,
            ImportedDefinitionKind::Assembly => ComponentKind::Assembly,
        };
        let part_index = definition.geometry_part_index;
        match &entry.disposition {
            ReconciliationDisposition::Unresolved(reason) => {
                return Err(ReconciliationError::UnresolvedPreview(format!(
                    "{} ({reason:?})",
                    occurrence.source_id
                )));
            }
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index,
                parent_occurrence_id,
            }) => {
                if geometry_part_index != &part_index
                    || parent_occurrence_id != &occurrence.parent_occurrence_id
                    || (expected_kind == ComponentKind::Part && part_index.is_none())
                {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "add action for {} does not match its source definition or parent",
                        occurrence.source_id
                    )));
                }

                if let Some(parent_id) = parent_occurrence_id.as_deref() {
                    let parent_entry = entries_by_occurrence.get(parent_id).ok_or_else(|| {
                        ReconciliationError::PreviewMismatch(format!(
                            "add action for {} has no parent preview entry",
                            occurrence.source_id
                        ))
                    })?;
                    match &parent_entry.disposition {
                        ReconciliationDisposition::Planned(
                            ReconciliationAction::AddComponent { .. },
                        ) => {}
                        ReconciliationDisposition::Planned(
                            ReconciliationAction::Keep { component_id }
                            | ReconciliationAction::UpdatePlacement { component_id }
                            | ReconciliationAction::ReplaceGeometry { component_id, .. },
                        ) => {
                            let parent_component = components_by_id
                                .get(component_id)
                                .ok_or(ReconciliationError::ComponentNotFound(*component_id))?;
                            if parent_component.kind != ComponentKind::Assembly {
                                return Err(ReconciliationError::PreviewMismatch(format!(
                                    "source parent {} is not represented by an assembly component",
                                    parent_id
                                )));
                            }
                        }
                        ReconciliationDisposition::Unresolved(reason) => {
                            return Err(ReconciliationError::UnresolvedPreview(format!(
                                "parent {} ({reason:?})",
                                parent_id
                            )));
                        }
                    }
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
                if component.kind != expected_kind {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} has a different part/assembly kind"
                    )));
                }
                let expected_parent = existing_parent_component_id(
                    occurrence,
                    &entries_by_occurrence,
                    &components_by_id,
                )?;
                if component.parent_component_id != expected_parent {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} has a different parent than source occurrence {}",
                        occurrence.source_id
                    )));
                }
                let geometry_unchanged = match part_index {
                    Some(index) => {
                        let incoming_hash = sha256_hex(&import.parts[index].mesh_bytes);
                        let existing_hash = component
                            .geometry_asset_id
                            .and_then(|asset_id| assets_by_id.get(&asset_id))
                            .map(|asset| asset.mesh_sha256.as_str());
                        existing_hash == Some(incoming_hash.as_str())
                    }
                    None => component.geometry_asset_id.is_none(),
                };
                if !geometry_unchanged
                    || !transforms_close(
                        &component.transform,
                        &occurrence.transform,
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
                if component.kind != expected_kind {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} has a different part/assembly kind"
                    )));
                }
                let expected_parent = existing_parent_component_id(
                    occurrence,
                    &entries_by_occurrence,
                    &components_by_id,
                )?;
                if component.parent_component_id != expected_parent {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} has a different parent than source occurrence {}",
                        occurrence.source_id
                    )));
                }
                let geometry_unchanged = match part_index {
                    Some(index) => {
                        let incoming_hash = sha256_hex(&import.parts[index].mesh_bytes);
                        let existing_hash = component
                            .geometry_asset_id
                            .and_then(|asset_id| assets_by_id.get(&asset_id))
                            .map(|asset| asset.mesh_sha256.as_str());
                        existing_hash == Some(incoming_hash.as_str())
                    }
                    None => component.geometry_asset_id.is_none(),
                };
                if !geometry_unchanged
                    || transforms_close(
                        &component.transform,
                        &occurrence.transform,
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
                        "geometry replacement for {} is not a unique mapping to its source mesh",
                        occurrence.source_id
                    )));
                }
                if component.kind != expected_kind && component.kind != ComponentKind::Placeholder {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} has a different part/assembly kind"
                    )));
                }
                let expected_parent = existing_parent_component_id(
                    occurrence,
                    &entries_by_occurrence,
                    &components_by_id,
                )?;
                if component.parent_component_id != expected_parent {
                    return Err(ReconciliationError::PreviewMismatch(format!(
                        "component {component_id} has a different parent than source occurrence {}",
                        occurrence.source_id
                    )));
                }
                let incoming_hash = sha256_hex(&import.parts[*geometry_part_index].mesh_bytes);
                let existing_hash = component
                    .geometry_asset_id
                    .and_then(|asset_id| assets_by_id.get(&asset_id))
                    .map(|asset| asset.mesh_sha256.as_str());
                let actually_changed = existing_hash != Some(incoming_hash.as_str());
                let actually_moved = !transforms_close(
                    &component.transform,
                    &occurrence.transform,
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

    // Keep the occurrence map alive during validation so source-parent lookup
    // remains tied to the exact imported hierarchy rather than display names.
    let _ = occurrences_by_id;
    Ok(())
}

fn existing_parent_component_id(
    occurrence: &mecha_import::ImportedOccurrence,
    entries_by_occurrence: &HashMap<&str, &ReconciliationEntry>,
    components_by_id: &HashMap<Uuid, &Component>,
) -> Result<Option<Uuid>, ReconciliationError> {
    let Some(parent_occurrence_id) = occurrence.parent_occurrence_id.as_deref() else {
        return Ok(None);
    };
    let parent_entry = entries_by_occurrence
        .get(parent_occurrence_id)
        .ok_or_else(|| {
            ReconciliationError::PreviewMismatch(format!(
                "source occurrence {} has no parent preview entry",
                occurrence.source_id
            ))
        })?;
    let parent_component_id = match &parent_entry.disposition {
        ReconciliationDisposition::Planned(ReconciliationAction::Keep { component_id })
        | ReconciliationDisposition::Planned(ReconciliationAction::UpdatePlacement {
            component_id,
        })
        | ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
            component_id,
            ..
        }) => *component_id,
        ReconciliationDisposition::Planned(ReconciliationAction::AddComponent { .. }) => {
            return Err(ReconciliationError::PreviewMismatch(format!(
                "source parent {} is being created, so existing child {} cannot be reused",
                parent_occurrence_id, occurrence.source_id
            )));
        }
        ReconciliationDisposition::Unresolved(reason) => {
            return Err(ReconciliationError::UnresolvedPreview(format!(
                "parent {} ({reason:?})",
                parent_occurrence_id
            )));
        }
    };
    let parent_component = components_by_id
        .get(&parent_component_id)
        .ok_or(ReconciliationError::ComponentNotFound(parent_component_id))?;
    if parent_component.kind != ComponentKind::Assembly {
        return Err(ReconciliationError::PreviewMismatch(format!(
            "parent component {} is not an assembly",
            parent_component_id
        )));
    }
    Ok(Some(parent_component_id))
}

/// Apply a reviewed reconciliation as document commands without managing
/// persistent source lineage. Prefer
/// `apply_reconciliation_preview_with_lineage` for imports that should be
/// repeatable and traceable as a managed source.
pub fn apply_reconciliation_preview(
    session: &mut DocumentSession,
    expected_revision: u64,
    import: &ImportResult,
    assembly: &ImportedAssembly,
    preview: &ReconciliationPreview,
    source_file_name: &str,
) -> Result<ReconciliationApplyResult, ReconciliationError> {
    apply_reconciliation_preview_internal(
        session,
        expected_revision,
        import,
        assembly,
        preview,
        source_file_name,
        None,
    )
}

/// Apply the reviewed CAD changes and register/update source lineage in the
/// same atomic DocumentSession transaction. The supplied lineage UUID is an
/// explicit user choice; an existing ID updates only that lineage, while an
/// unused ID creates a new one.
pub fn apply_reconciliation_preview_with_lineage(
    session: &mut DocumentSession,
    expected_revision: u64,
    import: &ImportResult,
    assembly: &ImportedAssembly,
    preview: &ReconciliationPreview,
    source_file_name: &str,
    approval: ImportLineageApproval,
) -> Result<ReconciliationApplyResult, ReconciliationError> {
    apply_reconciliation_preview_internal(
        session,
        expected_revision,
        import,
        assembly,
        preview,
        source_file_name,
        Some(approval),
    )
}

fn apply_reconciliation_preview_internal(
    session: &mut DocumentSession,
    expected_revision: u64,
    import: &ImportResult,
    assembly: &ImportedAssembly,
    preview: &ReconciliationPreview,
    source_file_name: &str,
    lineage_approval: Option<ImportLineageApproval>,
) -> Result<ReconciliationApplyResult, ReconciliationError> {
    validate_import_result(import)?;
    validate_source_file_name(source_file_name)?;
    validate_project(session.document())?;
    assembly.validate(import.parts.len())?;
    validate_preview_for_apply(session.document(), import, assembly, preview)?;

    let project = session.document();
    let occurrences_by_id: HashMap<&str, &mecha_import::ImportedOccurrence> = assembly
        .occurrences
        .iter()
        .map(|occurrence| (occurrence.source_id.as_str(), occurrence))
        .collect();

    // Compute occurrence depths once. A source adapter may serialize a child
    // before its parent, but document commands must create parent assemblies
    // before adding children that reference them.
    let mut occurrence_depths: HashMap<&str, usize> =
        HashMap::with_capacity(assembly.occurrences.len());
    for occurrence in &assembly.occurrences {
        let mut path = Vec::new();
        let mut current = Some(occurrence.source_id.as_str());
        let mut next_depth = 0usize;
        while let Some(source_id) = current {
            if let Some(known_depth) = occurrence_depths.get(source_id) {
                next_depth = known_depth.saturating_add(1);
                break;
            }
            path.push(source_id);
            current = occurrences_by_id
                .get(source_id)
                .and_then(|node| node.parent_occurrence_id.as_deref());
        }
        for source_id in path.into_iter().rev() {
            occurrence_depths.insert(source_id, next_depth);
            next_depth = next_depth.saturating_add(1);
        }
    }

    let mut entries_in_parent_order: Vec<&ReconciliationEntry> = preview.entries.iter().collect();
    entries_in_parent_order.sort_by_key(|entry| {
        occurrence_depths
            .get(entry.occurrence_id.as_str())
            .copied()
            .unwrap_or(usize::MAX)
    });

    let definitions_by_id: HashMap<&str, _> = assembly
        .definitions
        .iter()
        .map(|definition| (definition.source_id.as_str(), definition))
        .collect();

    let mut required_part_indices = std::collections::BTreeSet::new();
    for entry in &entries_in_parent_order {
        match &entry.disposition {
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: Some(part_index),
                ..
            })
            | ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry {
                geometry_part_index: part_index,
                ..
            }) => {
                required_part_indices.insert(*part_index);
            }
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: None,
                ..
            })
            | ReconciliationDisposition::Planned(
                ReconciliationAction::Keep { .. } | ReconciliationAction::UpdatePlacement { .. },
            ) => {}
            ReconciliationDisposition::Unresolved(_) => {
                unreachable!("validate_preview_for_apply rejects unresolved entries")
            }
        }
    }

    let mut assets_by_part = HashMap::with_capacity(required_part_indices.len());
    let mut new_asset_parts = HashSet::new();
    let mut objects_by_hash = std::collections::BTreeMap::new();
    for part_index in &required_part_indices {
        let part = &import.parts[*part_index];
        let mesh_object = AssetObject::from_bytes(part.mesh_bytes.clone());
        let cylindrical_features: Vec<GeometryCylindricalFeature> = assembly
            .definitions
            .iter()
            .filter(|definition| definition.geometry_part_index == Some(*part_index))
            .flat_map(|definition| definition.cylindrical_features.iter())
            .map(
                |feature: &ImportedCylindricalFeature| GeometryCylindricalFeature {
                    source_id: feature.source_id.clone(),
                    axis_origin_m: feature.axis_origin_m,
                    axis_direction: feature.axis_direction,
                    radius_m: feature.radius_m,
                    axial_extent_m: feature.axial_extent_m,
                },
            )
            .collect();

        let face_appearances = part.face_appearances.clone();
        let same_mesh = |asset: &&GeometryAsset| {
            asset.mesh_sha256 == mesh_object.sha256
                && asset.mesh_byte_length == mesh_object.bytes.len() as u64
                && asset.vertex_count == part.vertex_count
                && asset.index_count == part.index_count
        };
        // Prefer exact analytic metadata. If this adapter cannot currently
        // recognize features on an otherwise byte-identical mesh, keep any
        // previously validated feature records rather than throwing them away.
        let existing = project.geometry_assets.iter().find(|asset| {
            same_mesh(asset)
                && (asset.cylindrical_features == cylindrical_features
                    || (cylindrical_features.is_empty() && !asset.cylindrical_features.is_empty()))
                && (asset.face_appearances == face_appearances
                    || (face_appearances.is_empty() && !asset.face_appearances.is_empty()))
        });
        if let Some(existing) = existing {
            assets_by_part.insert(*part_index, existing.clone());
            continue;
        }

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
            brep_sha256: None,
            brep_byte_length: None,
            brep_format: None,
            brep_kernel_id: None,
            brep_kernel_version: None,
            vertex_count: part.vertex_count,
            index_count: part.index_count,
            source_unit: import.source_unit,
            source_up_axis: import.source_up_axis,
            importer: import.importer.clone(),
            importer_version: import.importer_version.clone(),
            warnings,
            face_appearances,
            cylindrical_features,
        };
        objects_by_hash
            .entry(mesh_object.sha256.clone())
            .or_insert(mesh_object);
        new_asset_parts.insert(*part_index);
        assets_by_part.insert(*part_index, asset);
    }
    if !new_asset_parts.is_empty() || lineage_approval.is_some() {
        let source_object = AssetObject::from_bytes(import.source_bytes.clone());
        objects_by_hash.insert(source_object.sha256.clone(), source_object);
    }

    let mut registered_parts = HashSet::new();
    let mut commands = Vec::new();
    let mut added_component_ids = Vec::new();
    let mut updated_component_ids = Vec::new();
    let mut occurrence_components = HashMap::with_capacity(preview.entries.len());
    let mut occurrence_assets = HashMap::with_capacity(preview.entries.len());
    let mut grounded_available = project.bodies.is_empty();

    for entry in entries_in_parent_order {
        match &entry.disposition {
            ReconciliationDisposition::Planned(ReconciliationAction::Keep { component_id }) => {
                let component = project
                    .components
                    .iter()
                    .find(|component| component.id == *component_id)
                    .expect("preview validation guarantees mapped component exists");
                occurrence_components.insert(entry.occurrence_id.clone(), *component_id);
                occurrence_assets.insert(entry.occurrence_id.clone(), component.geometry_asset_id);
            }
            ReconciliationDisposition::Planned(ReconciliationAction::UpdatePlacement {
                component_id,
            }) => {
                commands.push(DocumentCommand::SetComponentTransform {
                    component_id: *component_id,
                    transform: entry.incoming_transform.clone(),
                });
                updated_component_ids.push(*component_id);
                occurrence_components.insert(entry.occurrence_id.clone(), *component_id);
                let existing_asset = project
                    .components
                    .iter()
                    .find(|component| component.id == *component_id)
                    .and_then(|component| component.geometry_asset_id);
                occurrence_assets.insert(entry.occurrence_id.clone(), existing_asset);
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
                let definition = definitions_by_id
                    .get(entry.definition_id.as_str())
                    .expect("preview validation guarantees source definition exists");
                component.kind = match definition.kind {
                    ImportedDefinitionKind::Part => ComponentKind::Part,
                    ImportedDefinitionKind::Assembly => ComponentKind::Assembly,
                };
                component.geometry_asset_id = Some(asset.id);
                component.transform = entry.incoming_transform.clone();
                component.appearance = definition.appearance;
                let asset_record = if project
                    .geometry_assets
                    .iter()
                    .any(|existing| existing.id == asset.id)
                {
                    None
                } else if registered_parts.insert(*geometry_part_index) {
                    Some(Box::new(asset.clone()))
                } else {
                    None
                };
                commands.push(DocumentCommand::SetComponentGeometry {
                    component: Box::new(component),
                    asset: asset_record,
                });
                updated_component_ids.push(*component_id);
                occurrence_components.insert(entry.occurrence_id.clone(), *component_id);
                occurrence_assets.insert(entry.occurrence_id.clone(), Some(asset.id));
            }
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index,
                parent_occurrence_id,
            }) => {
                let parent_component_id =
                    parent_occurrence_id
                        .as_deref()
                        .map(|parent_id| {
                            occurrence_components.get(parent_id).copied().ok_or_else(|| {
                                ReconciliationError::PreviewMismatch(format!(
                                    "parent occurrence {parent_id} has not been created or mapped"
                                ))
                            })
                        })
                        .transpose()?;
                let definition = definitions_by_id
                    .get(entry.definition_id.as_str())
                    .expect("preview validation guarantees source definition exists");
                let component_name = entry.display_name.trim();
                let component_name = if component_name.is_empty() {
                    definition.name.as_str()
                } else {
                    component_name
                };

                match definition.kind {
                    ImportedDefinitionKind::Assembly => {
                        let mut component =
                            Component::assembly(component_name, entry.incoming_transform.clone());
                        component.parent_component_id = parent_component_id;
                        component.appearance = definition.appearance;
                        let component_id = component.id;
                        commands.push(DocumentCommand::AddComponent {
                            component: component.clone(),
                            index: None,
                        });

                        let component_asset = if let Some(part_index) = geometry_part_index {
                            let asset = assets_by_part
                                .get(part_index)
                                .expect("required assembly display geometry is staged");
                            let asset_record = if project
                                .geometry_assets
                                .iter()
                                .any(|existing| existing.id == asset.id)
                            {
                                None
                            } else if registered_parts.insert(*part_index) {
                                Some(Box::new(asset.clone()))
                            } else {
                                None
                            };
                            component.geometry_asset_id = Some(asset.id);
                            commands.push(DocumentCommand::SetComponentGeometry {
                                component: Box::new(component),
                                asset: asset_record,
                            });
                            Some(asset.id)
                        } else {
                            None
                        };

                        added_component_ids.push(component_id);
                        occurrence_components.insert(entry.occurrence_id.clone(), component_id);
                        occurrence_assets.insert(entry.occurrence_id.clone(), component_asset);
                    }
                    ImportedDefinitionKind::Part => {
                        let part_index = geometry_part_index.ok_or_else(|| {
                            ReconciliationError::NoGeometryForDecision(entry.occurrence_id.clone())
                        })?;
                        let asset = assets_by_part
                            .get(&part_index)
                            .expect("required part geometry is staged");
                        let asset_record = if project
                            .geometry_assets
                            .iter()
                            .any(|existing| existing.id == asset.id)
                        {
                            None
                        } else if registered_parts.insert(part_index) {
                            Some(Box::new(asset.clone()))
                        } else {
                            None
                        };

                        let mut component = Component::imported_part(
                            component_name,
                            asset.id,
                            entry.incoming_transform.clone(),
                        );
                        component.parent_component_id = parent_component_id;
                        component.appearance = definition.appearance;
                        let body = AssemblyBody::new(
                            format!("{component_name} body"),
                            component.id,
                            grounded_available,
                        );
                        grounded_available = false;
                        let frame = ReferenceFrame::new("Origin", body.id, Transform::identity());
                        let component_id = component.id;
                        added_component_ids.push(component_id);
                        occurrence_components.insert(entry.occurrence_id.clone(), component_id);
                        occurrence_assets.insert(entry.occurrence_id.clone(), Some(asset.id));
                        commands.push(DocumentCommand::ImportGeometry {
                            component: Box::new(component),
                            asset: asset_record,
                            body: Box::new(body),
                            reference_frame: Box::new(frame),
                            index: None,
                        });
                    }
                }
            }
            ReconciliationDisposition::Unresolved(_) => {
                unreachable!("validate_preview_for_apply rejects unresolved entries")
            }
        }
    }

    let receipt = if let Some(approval) = lineage_approval {
        let mut mappings =
            Vec::with_capacity(assembly.definitions.len() + assembly.occurrences.len());

        for definition in &assembly.definitions {
            let mut mapped_asset = None;
            for occurrence in assembly
                .occurrences
                .iter()
                .filter(|occurrence| occurrence.definition_id == definition.source_id)
            {
                if let Some(Some(asset_id)) = occurrence_assets.get(&occurrence.source_id) {
                    match mapped_asset {
                        Some(existing) if existing != *asset_id => {
                            return Err(ReconciliationError::PreviewMismatch(format!(
                                "occurrences of definition {} resolve to different geometry assets",
                                definition.source_id
                            )));
                        }
                        _ => mapped_asset = Some(*asset_id),
                    }
                }
            }
            mappings.push(ImportIdentityMapping {
                source_id: definition.source_id.clone(),
                entity_kind: ImportEntityKind::Definition,
                definition_source_id: None,
                component_id: None,
                geometry_asset_id: mapped_asset,
            });
        }

        for occurrence in &assembly.occurrences {
            let component_id = occurrence_components
                .get(&occurrence.source_id)
                .copied()
                .ok_or_else(|| {
                    ReconciliationError::PreviewMismatch(format!(
                        "occurrence {} has no approved component mapping",
                        occurrence.source_id
                    ))
                })?;
            mappings.push(ImportIdentityMapping {
                source_id: occurrence.source_id.clone(),
                entity_kind: ImportEntityKind::Occurrence,
                definition_source_id: Some(occurrence.definition_id.clone()),
                component_id: Some(component_id),
                geometry_asset_id: None,
            });
        }

        let approved_revision = match project
            .import_lineages
            .iter()
            .find(|lineage| lineage.id == approval.lineage_id)
        {
            Some(lineage) => lineage.approved_revision.checked_add(1).ok_or_else(|| {
                ProjectError::InvalidProject(
                    "import lineage approval revision is exhausted".to_owned(),
                )
            })?,
            None => 1,
        };
        let lineage = ImportLineage {
            id: approval.lineage_id,
            name: approval.name,
            source_file_name: source_file_name.trim().to_owned(),
            source_format: import.format,
            source_sha256: import.source_sha256.clone(),
            source_byte_length: import.source_bytes.len() as u64,
            source_unit: import.source_unit,
            source_file_length_units: approval.source_file_length_units,
            source_up_axis: import.source_up_axis,
            source_document_id: assembly.source_document_id.clone(),
            importer: import.importer.clone(),
            importer_version: import.importer_version.clone(),
            identity_namespace: approval.identity_namespace,
            identity_contract_version: approval.identity_contract_version,
            identity_stability: approval.identity_stability,
            snapshot_complete: approval.snapshot_complete,
            approved_revision,
            approved_at_unix_ms: approval.approved_at_unix_ms,
            mappings,
        };
        commit_import_approval(
            session,
            expected_revision,
            commands,
            lineage,
            &approval.detached_component_ids,
        )?
    } else {
        session.execute_batch(commands, expected_revision)?
    };
    Ok(ReconciliationApplyResult {
        receipt,
        staged_asset_objects: objects_by_hash.into_values().collect(),
        added_component_ids,
        updated_component_ids,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{GeometryFormat, ImportIdentityStability, LengthUnit, UpAxis};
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
            brep_sha256: None,
            brep_byte_length: None,
            brep_format: None,
            brep_kernel_id: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let component =
            Component::imported_part("Existing component", asset.id, Transform::identity());
        project.geometry_assets.push(asset);
        project.components.push(component);

        let import = ImportResult {
            format: GeometryFormat::Step,
            source_bytes: source_bytes.to_vec(),
            source_sha256: sha256_hex(source_bytes),
            source_unit: LengthUnit::Meter,
            source_file_length_units: Vec::new(),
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
                face_appearances: Vec::new(),
                warnings: Vec::new(),
            }],
        };
        let assembly = ImportedAssembly {
            source_document_id: Some("source-doc-1".to_owned()),
            definitions: vec![ImportedDefinition {
                source_id: "definition-1".to_owned(),
                name: "Incoming part".to_owned(),
                kind: mecha_import::ImportedDefinitionKind::Part,
                geometry_part_index: Some(0),
                appearance: None,
                cylindrical_features: Vec::new(),
            }],
            occurrences: vec![ImportedOccurrence {
                source_id: "occurrence-1".to_owned(),
                definition_id: "definition-1".to_owned(),
                name: "Incoming part".to_owned(),
                parent_occurrence_id: None,
                transform,
            }],
        };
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
                geometry_part_index: Some(0),
                parent_occurrence_id: None,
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
    fn nested_assembly_components_are_created_parent_first_and_undo_as_one_transaction() {
        let (project, import, mut assembly) =
            fixture(b"same mesh", b"source", Transform::identity());
        assembly.definitions.push(ImportedDefinition {
            source_id: "assembly-definition".to_owned(),
            name: "Parent assembly".to_owned(),
            kind: ImportedDefinitionKind::Assembly,
            geometry_part_index: None,
            appearance: None,
            cylindrical_features: Vec::new(),
        });
        assembly.occurrences[0].parent_occurrence_id = Some("parent-occurrence".to_owned());
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "parent-occurrence".to_owned(),
            definition_id: "assembly-definition".to_owned(),
            name: "Parent assembly instance".to_owned(),
            parent_occurrence_id: None,
            transform: Transform::identity(),
        });
        // Keep child first to prove that apply order comes from parent links,
        // not from the order in which an adapter happened to serialize nodes.
        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "occurrence-1".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
            OccurrenceDecision {
                occurrence_id: "parent-occurrence".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
        ];

        let reviewed = preview(&project, &import, &assembly, &decisions).unwrap();
        assert_eq!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: Some(0),
                parent_occurrence_id: Some("parent-occurrence".to_owned()),
            })
        );
        assert_eq!(
            reviewed.entries[1].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent {
                geometry_part_index: None,
                parent_occurrence_id: None,
            })
        );

        let mut session = DocumentSession::new_clean(project).unwrap();
        let result = apply(&mut session, 0, &import, &assembly, &reviewed).unwrap();

        assert_eq!(result.added_component_ids.len(), 2);
        let parent = session
            .document()
            .components
            .iter()
            .find(|component| component.name == "Parent assembly instance")
            .expect("new assembly container exists");
        let child = session
            .document()
            .components
            .iter()
            .find(|component| component.name == "Incoming part")
            .expect("new part exists");
        assert_eq!(parent.kind, ComponentKind::Assembly);
        assert_eq!(parent.geometry_asset_id, None);
        assert_eq!(child.kind, ComponentKind::Part);
        assert_eq!(child.parent_component_id, Some(parent.id));
        assert_eq!(session.document().bodies.len(), 1);
        assert_eq!(session.document().bodies[0].component_id, child.id);
        assert!(session.document().bodies[0].grounded);
        assert_eq!(session.document().reference_frames.len(), 1);

        session
            .undo(session.revision())
            .expect("the entire nested import should undo atomically");
        assert_eq!(
            session.document().components.len(),
            1,
            "only the original fixture component should remain"
        );
        assert!(session.document().bodies.is_empty());
        assert!(session.document().reference_frames.is_empty());
        assert_eq!(
            session.document().geometry_assets.len(),
            1,
            "undo should retain the pre-existing content-addressed mesh asset"
        );
        assert_eq!(
            session.document().geometry_assets[0].mesh_sha256,
            sha256_hex(&import.parts[0].mesh_bytes)
        );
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
            name: "Second occurrence".to_owned(),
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
    fn keeping_existing_component_preserves_user_appearance_on_source_reimport() {
        let (mut project, import, mut assembly) =
            fixture(b"same mesh", b"source bytes", Transform::identity());
        let user_appearance = mecha_domain::ComponentAppearance {
            base_color_srgba: [0.9, 0.2, 0.1, 1.0],
        };
        let source_appearance = mecha_domain::ComponentAppearance {
            base_color_srgba: [0.2, 0.4, 0.8, 1.0],
        };
        project.components[0].appearance = Some(user_appearance);
        assembly.definitions[0].appearance = Some(source_appearance);

        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .expect("unchanged geometry should be reviewed as Keep");
        assert!(matches!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::Keep { .. })
        ));

        let mut session = DocumentSession::new_clean(project).unwrap();
        apply(&mut session, 0, &import, &assembly, &reviewed).expect("reviewed Keep should commit");
        assert_eq!(
            session.document().components[0].appearance,
            Some(user_appearance),
            "a Keep decision must not overwrite local display appearance"
        );
    }

    #[test]
    fn adding_new_component_applies_its_source_definition_appearance() {
        let (project, import, mut assembly) =
            fixture(b"new visual part", b"source bytes", Transform::identity());
        let source_appearance = mecha_domain::ComponentAppearance {
            base_color_srgba: [0.1, 0.6, 0.3, 0.75],
        };
        assembly.definitions[0].appearance = Some(source_appearance);

        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .expect("explicit Add should be planned");
        assert!(matches!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::AddComponent { .. })
        ));

        let mut session = DocumentSession::new_clean(project).unwrap();
        let result = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("new component with source appearance should commit");
        assert_eq!(result.added_component_ids.len(), 1);
        let added = session
            .document()
            .components
            .iter()
            .find(|component| result.added_component_ids.contains(&component.id))
            .expect("newly added source component");
        assert_eq!(added.appearance, Some(source_appearance));
        assert_eq!(
            added.geometry_asset_id,
            Some(session.document().geometry_assets[0].id)
        );
    }

    #[test]
    fn explicit_geometry_replacement_applies_source_appearance_and_undo_restores_user_appearance() {
        let (mut project, mut import, mut assembly) =
            fixture(b"original mesh", b"source bytes", Transform::identity());
        let user_appearance = mecha_domain::ComponentAppearance {
            base_color_srgba: [0.9, 0.2, 0.1, 1.0],
        };
        let source_appearance = mecha_domain::ComponentAppearance {
            base_color_srgba: [0.2, 0.4, 0.8, 1.0],
        };
        project.components[0].appearance = Some(user_appearance);
        import.parts[0].mesh_bytes = canonical_mesh(b"replacement geometry");
        assembly.definitions[0].appearance = Some(source_appearance);

        let reviewed = preview(
            &project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(
                project.components[0].id,
            )),
        )
        .expect("changed geometry should be reviewed as replacement");
        assert!(matches!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::ReplaceGeometry { .. })
        ));

        let original = project.clone();
        let mut session = DocumentSession::new_clean(project).unwrap();
        apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("explicit replacement should commit");
        assert_eq!(
            session.document().components[0].appearance,
            Some(source_appearance)
        );

        session
            .undo(session.revision())
            .expect("geometry and appearance replacement should undo together");
        assert_eq!(session.document(), &original);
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
            name: "Second occurrence".to_owned(),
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
    fn repeated_subassembly_instances_create_distinct_parented_parts_with_shared_geometry() {
        let (project, import, mut assembly) = fixture(
            b"one shared reusable part",
            b"reused-subassembly.step",
            Transform::identity(),
        );
        assembly.definitions.push(ImportedDefinition {
            source_id: "definition-reusable-subassembly".to_owned(),
            name: "Reusable gear module".to_owned(),
            kind: ImportedDefinitionKind::Assembly,
            geometry_part_index: None,
            appearance: None,
            cylindrical_features: Vec::new(),
        });

        let left_module_transform = Transform {
            position_m: [0.04, 0.0, 0.0],
            ..Transform::identity()
        };
        let right_module_transform = Transform {
            position_m: [-0.04, 0.0, 0.0],
            ..Transform::identity()
        };
        let shared_child_transform = Transform {
            position_m: [0.005, 0.0, 0.0],
            ..Transform::identity()
        };

        // Serialize children before their parents. Reconciliation must derive
        // creation order from the occurrence graph, not source array order.
        assembly.occurrences = vec![
            ImportedOccurrence {
                source_id: "occurrence-left-part".to_owned(),
                definition_id: "definition-1".to_owned(),
                name: "Left module pin".to_owned(),
                parent_occurrence_id: Some("occurrence-left-module".to_owned()),
                transform: shared_child_transform.clone(),
            },
            ImportedOccurrence {
                source_id: "occurrence-right-part".to_owned(),
                definition_id: "definition-1".to_owned(),
                name: "Right module pin".to_owned(),
                parent_occurrence_id: Some("occurrence-right-module".to_owned()),
                transform: shared_child_transform.clone(),
            },
            ImportedOccurrence {
                source_id: "occurrence-left-module".to_owned(),
                definition_id: "definition-reusable-subassembly".to_owned(),
                name: "Left gear module".to_owned(),
                parent_occurrence_id: None,
                transform: left_module_transform.clone(),
            },
            ImportedOccurrence {
                source_id: "occurrence-right-module".to_owned(),
                definition_id: "definition-reusable-subassembly".to_owned(),
                name: "Right gear module".to_owned(),
                parent_occurrence_id: None,
                transform: right_module_transform.clone(),
            },
        ];
        let decisions: Vec<_> = assembly
            .occurrences
            .iter()
            .map(|occurrence| OccurrenceDecision {
                occurrence_id: occurrence.source_id.clone(),
                target: ReconciliationTarget::AddAsNew,
            })
            .collect();

        let reviewed = preview(&project, &import, &assembly, &decisions).unwrap();
        assert!(reviewed.is_fully_resolved());
        let mut session = DocumentSession::new_clean(project).unwrap();
        let result = apply(&mut session, 0, &import, &assembly, &reviewed)
            .expect("repeated nested occurrences should reconcile atomically");

        assert_eq!(result.added_component_ids.len(), 4);
        assert_eq!(session.document().components.len(), 5);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(session.document().bodies.len(), 2);
        assert_eq!(session.document().reference_frames.len(), 2);
        assert_eq!(
            session
                .document()
                .bodies
                .iter()
                .filter(|body| body.grounded)
                .count(),
            1
        );

        let left_module = session
            .document()
            .components
            .iter()
            .find(|component| component.name == "Left gear module")
            .expect("left assembly occurrence exists");
        let right_module = session
            .document()
            .components
            .iter()
            .find(|component| component.name == "Right gear module")
            .expect("right assembly occurrence exists");
        let left_part = session
            .document()
            .components
            .iter()
            .find(|component| component.name == "Left module pin")
            .expect("left part occurrence exists");
        let right_part = session
            .document()
            .components
            .iter()
            .find(|component| component.name == "Right module pin")
            .expect("right part occurrence exists");

        assert_eq!(left_module.kind, ComponentKind::Assembly);
        assert_eq!(right_module.kind, ComponentKind::Assembly);
        assert_eq!(left_module.geometry_asset_id, None);
        assert_eq!(right_module.geometry_asset_id, None);
        assert_ne!(left_module.id, right_module.id);
        assert_eq!(left_module.transform, left_module_transform);
        assert_eq!(right_module.transform, right_module_transform);

        assert_eq!(left_part.kind, ComponentKind::Part);
        assert_eq!(right_part.kind, ComponentKind::Part);
        assert_eq!(left_part.parent_component_id, Some(left_module.id));
        assert_eq!(right_part.parent_component_id, Some(right_module.id));
        assert_ne!(left_part.id, right_part.id);
        assert_eq!(left_part.geometry_asset_id, right_part.geometry_asset_id);
        assert!(left_part.geometry_asset_id.is_some());
        assert_eq!(left_part.transform, shared_child_transform);
        assert_eq!(right_part.transform, shared_child_transform);

        // Parent placements remain on the parent instances; child placements
        // remain local to their own reusable subassembly instances.
        assert!(
            (left_module.transform.position_m[0] + left_part.transform.position_m[0] - 0.045).abs()
                < 1.0e-12
        );
        assert!(
            (right_module.transform.position_m[0] + right_part.transform.position_m[0] + 0.035)
                .abs()
                < 1.0e-12
        );

        session
            .undo(session.revision())
            .expect("nested repeated import is one undo step");
        assert_eq!(session.document().components.len(), 1);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert!(session.document().bodies.is_empty());
        assert!(session.document().reference_frames.is_empty());
    }

    #[test]
    fn repeated_new_occurrences_share_one_geometry_asset_and_one_ground() {
        let empty_project = ProjectDocument::new("Repeated part import");
        let (_, import, mut assembly) =
            fixture(b"repeated mesh", b"source bytes", Transform::identity());
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-2".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Second occurrence".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [0.25, 0.0, 0.0],
                ..Transform::identity()
            },
        });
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

    fn lineage_approval(lineage_id: Uuid, approved_at_unix_ms: u64) -> ImportLineageApproval {
        ImportLineageApproval {
            lineage_id,
            name: "Imported mechanism".to_owned(),
            identity_namespace: "test-adapter-occurrence-path".to_owned(),
            identity_contract_version: "1".to_owned(),
            identity_stability: ImportIdentityStability::SnapshotScoped,
            source_file_length_units: Vec::new(),
            detached_component_ids: Vec::new(),
            snapshot_complete: true,
            approved_at_unix_ms,
        }
    }

    #[test]
    fn import_detachment_preview_reports_only_unretained_managed_components_and_dependencies() {
        let mut project = ProjectDocument::new("Detachment preview");
        let detached_component = Component::placeholder("Detached pin");
        let retained_component = Component::placeholder("Retained gear");
        project
            .components
            .extend([detached_component.clone(), retained_component.clone()]);
        let detached_body = AssemblyBody::new("Pin body", detached_component.id, true);
        let retained_body = AssemblyBody::new("Gear body", retained_component.id, false);
        let detached_frame =
            ReferenceFrame::new("Pin datum", detached_body.id, Transform::identity());
        let retained_frame =
            ReferenceFrame::new("Gear datum", retained_body.id, Transform::identity());
        let joint = mecha_domain::AssemblyJoint::new(
            "Pin-to-gear revolute",
            mecha_domain::JointType::Revolute,
            detached_body.id,
            retained_body.id,
            detached_frame.id,
            retained_frame.id,
        );
        project.bodies.extend([detached_body, retained_body]);
        project
            .reference_frames
            .extend([detached_frame, retained_frame]);
        project.joints.push(joint);

        let lineage_id = Uuid::new_v4();
        project.import_lineages.push(ImportLineage {
            id: lineage_id,
            name: "Fixture lineage".to_owned(),
            source_file_name: "fixture.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: "a".repeat(64),
            source_byte_length: 1024,
            source_unit: LengthUnit::Millimeter,
            source_file_length_units: Vec::new(),
            source_up_axis: UpAxis::Z,
            source_document_id: Some("fixture-document".to_owned()),
            importer: "mecha-import".to_owned(),
            importer_version: "0.1.0".to_owned(),
            identity_namespace: "fixture-occurrence-path".to_owned(),
            identity_contract_version: "1".to_owned(),
            identity_stability: ImportIdentityStability::SnapshotScoped,
            snapshot_complete: false,
            approved_revision: 1,
            approved_at_unix_ms: 1,
            mappings: vec![
                ImportIdentityMapping {
                    source_id: "definition/gear".to_owned(),
                    entity_kind: ImportEntityKind::Definition,
                    definition_source_id: None,
                    component_id: None,
                    geometry_asset_id: None,
                },
                ImportIdentityMapping {
                    source_id: "occurrence/gear/pin".to_owned(),
                    entity_kind: ImportEntityKind::Occurrence,
                    definition_source_id: Some("definition/gear".to_owned()),
                    component_id: Some(detached_component.id),
                    geometry_asset_id: None,
                },
                ImportIdentityMapping {
                    source_id: "occurrence/gear/main".to_owned(),
                    entity_kind: ImportEntityKind::Occurrence,
                    definition_source_id: Some("definition/gear".to_owned()),
                    component_id: Some(retained_component.id),
                    geometry_asset_id: None,
                },
            ],
        });

        let candidates =
            build_import_detachment_preview(&project, lineage_id, &[retained_component.id]);
        assert_eq!(candidates.len(), 1);
        assert_eq!(candidates[0].source_occurrence_id, "occurrence/gear/pin");
        assert_eq!(candidates[0].component_id, detached_component.id);
        assert_eq!(candidates[0].component_name, "Detached pin");
        assert_eq!(candidates[0].body_count, 1);
        assert_eq!(candidates[0].frame_count, 1);
        assert_eq!(candidates[0].joint_count, 1);

        assert!(
            build_import_detachment_preview(
                &project,
                lineage_id,
                &[detached_component.id, retained_component.id]
            )
            .is_empty()
        );
        assert!(build_import_detachment_preview(&project, Uuid::new_v4(), &[]).is_empty());
    }

    #[test]
    fn lineage_aware_apply_registers_definition_and_distinct_occurrence_mappings_atomically() {
        let empty_project = ProjectDocument::new("Lineage import");
        let (_, mut import, mut assembly) =
            fixture(b"repeated mesh", b"source bytes", Transform::identity());
        import.source_file_length_units = vec![SourceFileLengthUnit {
            name: "INCH".to_owned(),
            meters_per_unit: 0.0254,
        }];
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-2".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Second occurrence".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [0.25, 0.0, 0.0],
                ..Transform::identity()
            },
        });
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
        let lineage_id = Uuid::new_v4();

        let mut approval = lineage_approval(lineage_id, 10);
        approval.source_file_length_units = import.source_file_length_units.clone();
        let result = apply_reconciliation_preview_with_lineage(
            &mut session,
            0,
            &import,
            &assembly,
            &reviewed,
            "mechanism.step",
            approval,
        )
        .expect("geometry and lineage should be one approved transaction");

        assert_eq!(result.receipt.revision, 1);
        assert_eq!(session.document().import_lineages.len(), 1);
        let lineage = &session.document().import_lineages[0];
        assert_eq!(lineage.id, lineage_id);
        assert_eq!(lineage.approved_revision, 1);
        assert_eq!(lineage.source_sha256, import.source_sha256);
        assert_eq!(lineage.source_byte_length, import.source_bytes.len() as u64);
        assert_eq!(lineage.source_file_name, "mechanism.step");
        assert_eq!(
            lineage.source_file_length_units,
            import.source_file_length_units
        );
        assert_eq!(lineage.mappings.len(), 3);

        let definition = lineage
            .mappings
            .iter()
            .find(|mapping| mapping.entity_kind == ImportEntityKind::Definition)
            .unwrap();
        assert_eq!(
            definition.geometry_asset_id,
            session.document().components[0].geometry_asset_id
        );
        assert_eq!(definition.component_id, None);

        let occurrence_mappings: Vec<_> = lineage
            .mappings
            .iter()
            .filter(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence)
            .collect();
        assert_eq!(occurrence_mappings.len(), 2);
        let mapped_components: HashSet<_> = occurrence_mappings
            .iter()
            .map(|mapping| mapping.component_id.unwrap())
            .collect();
        assert_eq!(mapped_components.len(), 2);
        assert_eq!(
            mapped_components,
            result.added_component_ids.iter().copied().collect()
        );

        // Import approval and project mutation are exactly one undo step.
        session.undo(session.revision()).unwrap();
        assert!(session.document().components.is_empty());
        assert!(session.document().import_lineages.is_empty());
        assert!(session.document().geometry_assets.is_empty());
    }

    #[test]
    fn reapproval_updates_only_the_explicit_lineage_and_advances_its_revision() {
        let empty_project = ProjectDocument::new("Lineage revision");
        let (_, import, assembly) =
            fixture(b"initial mesh", b"initial source", Transform::identity());
        let first_preview = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(empty_project).unwrap();
        let lineage_id = Uuid::new_v4();
        let first = apply_reconciliation_preview_with_lineage(
            &mut session,
            0,
            &import,
            &assembly,
            &first_preview,
            "revision.step",
            lineage_approval(lineage_id, 10),
        )
        .unwrap();
        let component_id = first.added_component_ids[0];

        let mut changed_import = import.clone();
        changed_import.source_bytes = b"updated source".to_vec();
        changed_import.source_sha256 = sha256_hex(&changed_import.source_bytes);
        changed_import.parts[0].mesh_bytes = canonical_mesh(b"updated mesh");
        let second_preview = preview(
            session.document(),
            &changed_import,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(component_id)),
        )
        .unwrap();
        let second_expected_revision = session.revision();
        let second = apply_reconciliation_preview_with_lineage(
            &mut session,
            second_expected_revision,
            &changed_import,
            &assembly,
            &second_preview,
            "revision.step",
            lineage_approval(lineage_id, 20),
        )
        .expect("explicitly selected lineage should advance");

        assert_eq!(second.receipt.revision, 2);
        assert_eq!(session.document().import_lineages.len(), 1);
        assert_eq!(session.document().import_lineages[0].id, lineage_id);
        assert_eq!(session.document().import_lineages[0].approved_revision, 2);
        assert_eq!(
            session.document().import_lineages[0].source_sha256,
            changed_import.source_sha256
        );
        assert_eq!(
            session.document().import_lineages[0].mappings[1].component_id,
            Some(component_id)
        );
    }

    #[test]
    fn source_snapshot_change_with_unchanged_geometry_updates_lineage_without_replacing_asset() {
        let empty_project = ProjectDocument::new("Source-only revision");
        let (_, import, assembly) = fixture(
            b"same geometry",
            b"first source snapshot",
            Transform::identity(),
        );
        let reviewed = preview(
            &empty_project,
            &import,
            &assembly,
            &decision(ReconciliationTarget::AddAsNew),
        )
        .unwrap();
        let mut session = DocumentSession::new_clean(empty_project).unwrap();
        let lineage_id = Uuid::new_v4();
        let first = apply_reconciliation_preview_with_lineage(
            &mut session,
            0,
            &import,
            &assembly,
            &reviewed,
            "assembly.step",
            lineage_approval(lineage_id, 10),
        )
        .unwrap();
        let component_id = first.added_component_ids[0];
        let existing_asset_id = session.document().components[0].geometry_asset_id;

        let mut changed_source = import.clone();
        changed_source.source_bytes = b"second source snapshot with unchanged geometry".to_vec();
        changed_source.source_sha256 = sha256_hex(&changed_source.source_bytes);
        let reviewed = preview(
            session.document(),
            &changed_source,
            &assembly,
            &decision(ReconciliationTarget::ExistingComponent(component_id)),
        )
        .unwrap();
        assert_eq!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::Keep { component_id })
        );

        let expected_revision = session.revision();
        let second = apply_reconciliation_preview_with_lineage(
            &mut session,
            expected_revision,
            &changed_source,
            &assembly,
            &reviewed,
            "assembly.step",
            lineage_approval(lineage_id, 20),
        )
        .expect("source-only snapshot revision should commit");

        assert_eq!(second.receipt.revision, 2);
        assert_eq!(second.staged_asset_objects.len(), 1);
        assert_eq!(
            second.staged_asset_objects[0].sha256,
            changed_source.source_sha256
        );
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(
            session.document().components[0].geometry_asset_id,
            existing_asset_id
        );
        assert_eq!(session.document().import_lineages[0].approved_revision, 2);
        assert_eq!(
            session.document().import_lineages[0].source_sha256,
            changed_source.source_sha256
        );
    }

    #[test]
    fn mixed_keep_and_add_occurrences_reuse_one_definition_asset() {
        let (project, import, mut assembly) = fixture(
            b"shared definition",
            b"new source bytes",
            Transform::identity(),
        );
        let existing_component_id = project.components[0].id;
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-2".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Second occurrence".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [0.5, 0.0, 0.0],
                ..Transform::identity()
            },
        });
        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "occurrence-1".to_owned(),
                target: ReconciliationTarget::ExistingComponent(existing_component_id),
            },
            OccurrenceDecision {
                occurrence_id: "occurrence-2".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
        ];
        let reviewed = preview(&project, &import, &assembly, &decisions).unwrap();
        assert_eq!(
            reviewed.entries[0].disposition,
            ReconciliationDisposition::Planned(ReconciliationAction::Keep {
                component_id: existing_component_id,
            })
        );

        let mut session = DocumentSession::new_clean(project).unwrap();
        let lineage_id = Uuid::new_v4();
        let result = apply_reconciliation_preview_with_lineage(
            &mut session,
            0,
            &import,
            &assembly,
            &reviewed,
            "shared.step",
            lineage_approval(lineage_id, 10),
        )
        .expect("mixed Keep/Add for one source definition should remain coherent");

        assert_eq!(result.added_component_ids.len(), 1);
        assert_eq!(result.staged_asset_objects.len(), 1);
        assert_eq!(session.document().components.len(), 2);
        assert_eq!(session.document().geometry_assets.len(), 1);
        assert_eq!(
            session.document().components[0].geometry_asset_id,
            session.document().components[1].geometry_asset_id
        );
        let lineage = &session.document().import_lineages[0];
        let definition = lineage
            .mappings
            .iter()
            .find(|mapping| mapping.entity_kind == ImportEntityKind::Definition)
            .unwrap();
        let occurrences: Vec<_> = lineage
            .mappings
            .iter()
            .filter(|mapping| mapping.entity_kind == ImportEntityKind::Occurrence)
            .collect();
        assert_eq!(
            definition.geometry_asset_id,
            session.document().components[0].geometry_asset_id
        );
        assert_eq!(occurrences.len(), 2);
        assert!(
            occurrences
                .iter()
                .all(|mapping| { mapping.definition_source_id.as_deref() == Some("definition-1") })
        );
    }

    #[test]
    fn persists_shared_definition_cylindrical_features_once_per_asset() {
        let empty_project = ProjectDocument::new("Analytic feature import");
        let (_, import, mut assembly) = fixture(
            b"cylindrical definition",
            b"cylindrical source",
            Transform::identity(),
        );
        assembly.definitions[0]
            .cylindrical_features
            .push(ImportedCylindricalFeature {
                source_id: "face:17".to_owned(),
                axis_origin_m: [0.0, 0.0, 0.012],
                axis_direction: [0.0, 0.0, 1.0],
                radius_m: 0.004,
                axial_extent_m: [0.0, 0.024],
            });
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "occurrence-second".to_owned(),
            definition_id: "definition-1".to_owned(),
            name: "Second pin".to_owned(),
            parent_occurrence_id: None,
            transform: Transform {
                position_m: [0.1, 0.0, 0.0],
                ..Transform::identity()
            },
        });
        let decisions = vec![
            OccurrenceDecision {
                occurrence_id: "occurrence-1".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
            OccurrenceDecision {
                occurrence_id: "occurrence-second".to_owned(),
                target: ReconciliationTarget::AddAsNew,
            },
        ];
        let reviewed = preview(&empty_project, &import, &assembly, &decisions).unwrap();
        let mut session = DocumentSession::new_clean(empty_project).unwrap();

        let result = apply_reconciliation_preview_with_lineage(
            &mut session,
            0,
            &import,
            &assembly,
            &reviewed,
            "analytic-pins.step",
            lineage_approval(Uuid::new_v4(), 50),
        )
        .expect("shared definition geometry and analytic metadata should commit atomically");

        assert_eq!(result.added_component_ids.len(), 2);
        assert_eq!(result.staged_asset_objects.len(), 2);
        assert_eq!(session.document().components.len(), 2);
        assert_eq!(session.document().geometry_assets.len(), 1);
        let first_asset_id = session.document().components[0]
            .geometry_asset_id
            .expect("first occurrence geometry");
        let second_asset_id = session.document().components[1]
            .geometry_asset_id
            .expect("second occurrence geometry");
        assert_eq!(first_asset_id, second_asset_id);

        let asset = &session.document().geometry_assets[0];
        assert_eq!(asset.id, first_asset_id);
        assert_eq!(asset.cylindrical_features.len(), 1);
        assert_eq!(asset.cylindrical_features[0].source_id, "face:17");
        assert_eq!(
            asset.cylindrical_features[0].axis_origin_m,
            [0.0, 0.0, 0.012]
        );
        assert_eq!(asset.cylindrical_features[0].radius_m, 0.004);
        assert_eq!(asset.cylindrical_features[0].axial_extent_m, [0.0, 0.024]);
        validate_project(session.document()).expect("persisted analytic asset should validate");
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
