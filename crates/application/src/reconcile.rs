//! Conservative, non-mutating reconciliation of an incoming CAD assembly
//! against an existing MechaLab project.
//!
//! Exact geometry hashes are candidate signals, not persistent source identity.
//! The project schema does not yet store CAD occurrence IDs or component parents,
//! so this module never auto-matches, never removes components, and refuses to
//! plan edits to nested occurrences that cannot be represented losslessly.

use crate::{CommandReceipt, DocumentCommand, DocumentSession, SessionError};
use mecha_domain::{
    AssemblyBody, Component, ComponentKind, GeometryAsset, ProjectDocument, ReferenceFrame,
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
    /// The current project schema cannot preserve this occurrence's parent.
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

        let disposition = if let Some(target) = decisions_by_occurrence.get(&occurrence.source_id) {
            if occurrence.parent_occurrence_id.is_some() {
                return Err(ReconciliationError::NestedOccurrenceNotRepresentable(
                    occurrence.source_id.clone(),
                ));
            }
            let part_index = geometry_part_index.ok_or_else(|| {
                ReconciliationError::NoGeometryForDecision(occurrence.source_id.clone())
            })?;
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
                    let geometry_unchanged = existing_mesh_sha256 == incoming_mesh_sha256;
                    let placement_unchanged =
                        transforms_close(&component.transform, &occurrence.transform, tolerance);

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
        } else if geometry_part_index.is_none() {
            ReconciliationDisposition::Unresolved(UnresolvedReason::NoDirectGeometry)
        } else if occurrence.parent_occurrence_id.is_some() {
            ReconciliationDisposition::Unresolved(UnresolvedReason::NestedHierarchyNotRepresentable)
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
            display_name: definition.name.clone(),
            parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
            geometry_part_index,
            incoming_transform: occurrence.transform.clone(),
            exact_geometry_candidates,
            disposition,
        });
    }

    Ok(ReconciliationPreview {
        base_project_sha256: project_fingerprint(project)?,
        source_sha256: import.source_sha256.clone(),
        source_document_id: assembly.source_document_id.clone(),
        entries,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{GeometryFormat, LengthUnit, UpAxis};
    use mecha_import::{ImportedDefinition, ImportedOccurrence, ImportedPart};

    fn fixture(
        mesh_bytes: &[u8],
        source_bytes: &[u8],
        transform: Transform,
    ) -> (ProjectDocument, ImportResult, ImportedAssembly) {
        let source_sha256 = sha256_hex(source_bytes);
        let mesh_sha256 = sha256_hex(mesh_bytes);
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

        let import = ImportResult {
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
                mesh_bytes: mesh_bytes.to_vec(),
                vertex_count: 3,
                index_count: 3,
                warnings: Vec::new(),
            }],
        };
        let assembly = ImportedAssembly {
            source_document_id: Some("source-doc-1".to_owned()),
            definitions: vec![ImportedDefinition {
                source_id: "definition-1".to_owned(),
                name: "Incoming part".to_owned(),
                geometry_part_index: Some(0),
            }],
            occurrences: vec![ImportedOccurrence {
                source_id: "occurrence-1".to_owned(),
                definition_id: "definition-1".to_owned(),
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
        import.parts[0].mesh_bytes = b"changed mesh".to_vec();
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
    fn nested_occurrences_are_never_flattened_into_root_components() {
        let (project, import, mut assembly) =
            fixture(b"same mesh", b"source", Transform::identity());
        assembly.occurrences[0].parent_occurrence_id = Some("parent-occurrence".to_owned());
        assembly.occurrences.push(ImportedOccurrence {
            source_id: "parent-occurrence".to_owned(),
            definition_id: "definition-1".to_owned(),
            parent_occurrence_id: None,
            transform: Transform::identity(),
        });
        assembly.occurrences.swap(0, 1);
        let result = preview(&project, &import, &assembly, &[]).unwrap();
        assert_eq!(
            result.entries[1].disposition,
            ReconciliationDisposition::Unresolved(
                UnresolvedReason::NestedHierarchyNotRepresentable
            )
        );
        assert!(matches!(
            preview(
                &project,
                &import,
                &assembly,
                &decision(ReconciliationTarget::AddAsNew)
            ),
            Err(ReconciliationError::NestedOccurrenceNotRepresentable(_))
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
}
