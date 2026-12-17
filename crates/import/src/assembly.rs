//! Format-neutral assembly structure returned by import adapters.
//!
//! Source identifiers are opaque and scoped to one source document. Geometry
//! indices refer to the corresponding `ImportResult.parts` entry. This model
//! intentionally carries no inferred mates or kinematic joints.

use mecha_domain::{ComponentAppearance, Transform};
use std::collections::{HashMap, HashSet};
use thiserror::Error;

/// Whether a source definition is a reusable part or an assembly container.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ImportedDefinitionKind {
    Part,
    Assembly,
}

/// A reusable source part or subassembly definition.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportedDefinition {
    /// Stable identifier assigned by the source format/document.
    pub source_id: String,
    pub name: String,
    pub kind: ImportedDefinitionKind,
    /// Index into the import result's parts, when this definition has geometry.
    /// Subassembly definitions normally have no direct geometry.
    pub geometry_part_index: Option<usize>,
    /// Optional uniform display color from the reusable source definition.
    /// Per-face and per-occurrence appearance overrides are not represented.
    pub appearance: Option<ComponentAppearance>,
    /// Analytic cylindrical face descriptors in definition-local coordinates.
    /// IDs are ephemeral and scoped to the exact source asset and definition.
    pub cylindrical_features: Vec<ImportedCylindricalFeature>,
}

/// Analytic cylinder evidence extracted from a solid CAD definition.
///
/// All dimensions are in meters. The axis origin and axial interval are
/// expressed in the reusable definition's local coordinate frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportedCylindricalFeature {
    pub source_id: String,
    pub axis_origin_m: [f64; 3],
    pub axis_direction: [f64; 3],
    pub radius_m: f64,
    pub axial_extent_m: [f64; 2],
}

/// One placed use of a definition. Repeated uses have different occurrence IDs
/// but may reference the same definition ID.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportedOccurrence {
    /// Stable occurrence identifier, not the definition identifier.
    pub source_id: String,
    pub definition_id: String,
    /// Source instance name, distinct from its reusable definition name.
    pub name: String,
    /// Parent occurrence ID; `None` marks a root occurrence.
    pub parent_occurrence_id: Option<String>,
    /// Maps occurrence-local coordinates into its parent occurrence frame.
    pub transform: Transform,
}

/// Hierarchy metadata from a CAD/robotics interchange adapter.
///
/// This is an import staging type, not a persisted project schema. Adapters
/// must establish exact geometry-to-definition correlation before assigning
/// `geometry_part_index`; matching by array order, display name, or centroid
/// is explicitly not an accepted correlation strategy.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ImportedAssembly {
    pub source_document_id: Option<String>,
    pub definitions: Vec<ImportedDefinition>,
    pub occurrences: Vec<ImportedOccurrence>,
}

#[derive(Clone, Debug, Eq, PartialEq, Error)]
pub enum AssemblyValidationError {
    #[error("assembly contains no occurrences")]
    NoOccurrences,
    #[error("definition source ID is empty")]
    EmptyDefinitionId,
    #[error("duplicate definition source ID: {0}")]
    DuplicateDefinitionId(String),
    #[error("occurrence source ID is empty")]
    EmptyOccurrenceId,
    #[error("duplicate occurrence source ID: {0}")]
    DuplicateOccurrenceId(String),
    #[error("occurrence {occurrence_id} references missing definition {definition_id}")]
    MissingDefinition {
        occurrence_id: String,
        definition_id: String,
    },
    #[error("definition {definition_id} has invalid display appearance metadata")]
    InvalidAppearance { definition_id: String },
    #[error("definition {definition_id} references missing geometry part index {part_index}")]
    GeometryPartOutOfRange {
        definition_id: String,
        part_index: usize,
    },
    #[error("definition {definition_id} has invalid cylindrical feature {feature_id}")]
    InvalidCylindricalFeature {
        definition_id: String,
        feature_id: String,
    },
    #[error("occurrence {occurrence_id} references missing parent occurrence {parent_id}")]
    MissingParent {
        occurrence_id: String,
        parent_id: String,
    },
    #[error(
        "occurrence {occurrence_id} has a parent that does not instantiate an assembly definition"
    )]
    ParentIsNotAssembly { occurrence_id: String },
    #[error("occurrence {0} cannot be its own parent")]
    SelfParent(String),
    #[error("occurrence hierarchy contains a cycle at {0}")]
    HierarchyCycle(String),
    #[error("occurrence {0} has a non-finite transform value")]
    NonFiniteTransform(String),
    #[error("occurrence {0} has a zero or non-normalized rotation quaternion")]
    InvalidRotation(String),
    #[error("occurrence {0} has a non-positive scale component")]
    NonPositiveScale(String),
}

impl ImportedAssembly {
    /// Validate references and hierarchy without mutating or repairing input.
    pub fn validate(&self, geometry_part_count: usize) -> Result<(), AssemblyValidationError> {
        if self.occurrences.is_empty() {
            return Err(AssemblyValidationError::NoOccurrences);
        }

        let mut definitions = HashSet::with_capacity(self.definitions.len());
        for definition in &self.definitions {
            if definition.source_id.trim().is_empty() {
                return Err(AssemblyValidationError::EmptyDefinitionId);
            }
            if !definitions.insert(definition.source_id.as_str()) {
                return Err(AssemblyValidationError::DuplicateDefinitionId(
                    definition.source_id.clone(),
                ));
            }
            if definition
                .appearance
                .is_some_and(|appearance| !appearance.is_valid())
            {
                return Err(AssemblyValidationError::InvalidAppearance {
                    definition_id: definition.source_id.clone(),
                });
            }
            if let Some(index) = definition.geometry_part_index
                && index >= geometry_part_count
            {
                return Err(AssemblyValidationError::GeometryPartOutOfRange {
                    definition_id: definition.source_id.clone(),
                    part_index: index,
                });
            }
            let mut feature_ids = HashSet::with_capacity(definition.cylindrical_features.len());
            for feature in &definition.cylindrical_features {
                let direction_length = feature
                    .axis_direction
                    .iter()
                    .map(|value| value * value)
                    .sum::<f64>()
                    .sqrt();
                let valid = !feature.source_id.trim().is_empty()
                    && feature.axis_origin_m.iter().all(|value| value.is_finite())
                    && feature.axis_direction.iter().all(|value| value.is_finite())
                    && (direction_length - 1.0).abs() <= 1.0e-6
                    && feature.radius_m.is_finite()
                    && feature.radius_m > 0.0
                    && feature.axial_extent_m.iter().all(|value| value.is_finite())
                    && feature.axial_extent_m[0] < feature.axial_extent_m[1]
                    && definition.geometry_part_index.is_some()
                    && definition.kind == ImportedDefinitionKind::Part
                    && feature_ids.insert(feature.source_id.as_str());
                if !valid {
                    return Err(AssemblyValidationError::InvalidCylindricalFeature {
                        definition_id: definition.source_id.clone(),
                        feature_id: feature.source_id.clone(),
                    });
                }
            }
        }

        let mut occurrences = HashMap::with_capacity(self.occurrences.len());
        for occurrence in &self.occurrences {
            if occurrence.source_id.trim().is_empty() {
                return Err(AssemblyValidationError::EmptyOccurrenceId);
            }
            if occurrence.name.trim().is_empty() {
                return Err(AssemblyValidationError::EmptyOccurrenceId);
            }
            if occurrences
                .insert(occurrence.source_id.as_str(), occurrence)
                .is_some()
            {
                return Err(AssemblyValidationError::DuplicateOccurrenceId(
                    occurrence.source_id.clone(),
                ));
            }
            if !definitions.contains(occurrence.definition_id.as_str()) {
                return Err(AssemblyValidationError::MissingDefinition {
                    occurrence_id: occurrence.source_id.clone(),
                    definition_id: occurrence.definition_id.clone(),
                });
            }
            validate_transform(&occurrence.source_id, &occurrence.transform)?;
            if occurrence.parent_occurrence_id.as_deref() == Some(occurrence.source_id.as_str()) {
                return Err(AssemblyValidationError::SelfParent(
                    occurrence.source_id.clone(),
                ));
            }
        }

        for occurrence in &self.occurrences {
            if let Some(parent_id) = occurrence.parent_occurrence_id.as_deref()
                && !occurrences.contains_key(parent_id)
            {
                return Err(AssemblyValidationError::MissingParent {
                    occurrence_id: occurrence.source_id.clone(),
                    parent_id: parent_id.to_owned(),
                });
            }
        }

        for occurrence in &self.occurrences {
            if let Some(parent_id) = occurrence.parent_occurrence_id.as_deref() {
                let parent = occurrences
                    .get(parent_id)
                    .expect("parent existence was checked above");
                let parent_definition = self
                    .definitions
                    .iter()
                    .find(|definition| definition.source_id == parent.definition_id)
                    .expect("occurrence definition was checked above");
                if parent_definition.kind != ImportedDefinitionKind::Assembly {
                    return Err(AssemblyValidationError::ParentIsNotAssembly {
                        occurrence_id: occurrence.source_id.clone(),
                    });
                }
            }
        }

        // Parent links form a forest. Walk each chain with a per-walk set;
        // source files can contain many occurrences, so memoize completed nodes.
        let mut complete = HashSet::with_capacity(self.occurrences.len());
        for occurrence in &self.occurrences {
            let mut active = HashSet::new();
            let mut current = Some(occurrence.source_id.as_str());
            while let Some(id) = current {
                if complete.contains(id) {
                    break;
                }
                if !active.insert(id) {
                    return Err(AssemblyValidationError::HierarchyCycle(id.to_owned()));
                }
                current = occurrences
                    .get(id)
                    .and_then(|node| node.parent_occurrence_id.as_deref());
            }
            complete.extend(active);
        }

        Ok(())
    }
}

fn validate_transform(
    occurrence_id: &str,
    transform: &Transform,
) -> Result<(), AssemblyValidationError> {
    if transform
        .position_m
        .iter()
        .chain(transform.rotation_xyzw.iter())
        .chain(transform.scale.iter())
        .any(|value| !value.is_finite())
    {
        return Err(AssemblyValidationError::NonFiniteTransform(
            occurrence_id.to_owned(),
        ));
    }

    let norm_squared: f64 = transform.rotation_xyzw.iter().map(|v| v * v).sum();
    if (norm_squared - 1.0).abs() > 1.0e-6 {
        return Err(AssemblyValidationError::InvalidRotation(
            occurrence_id.to_owned(),
        ));
    }
    if transform.scale.iter().any(|scale| *scale <= 0.0) {
        return Err(AssemblyValidationError::NonPositiveScale(
            occurrence_id.to_owned(),
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn occurrence(
        id: &str,
        definition: &str,
        parent: Option<&str>,
        transform: Transform,
    ) -> ImportedOccurrence {
        ImportedOccurrence {
            source_id: id.to_owned(),
            definition_id: definition.to_owned(),
            name: id.to_owned(),
            parent_occurrence_id: parent.map(str::to_owned),
            transform,
        }
    }

    fn valid_assembly() -> ImportedAssembly {
        ImportedAssembly {
            source_document_id: Some("fixture-document".to_owned()),
            definitions: vec![
                ImportedDefinition {
                    source_id: "subassembly-def".to_owned(),
                    name: "Gearbox".to_owned(),
                    kind: ImportedDefinitionKind::Assembly,
                    geometry_part_index: None,
                    appearance: None,
                    cylindrical_features: Vec::new(),
                },
                ImportedDefinition {
                    source_id: "gear-def".to_owned(),
                    name: "Gear".to_owned(),
                    kind: ImportedDefinitionKind::Part,
                    geometry_part_index: Some(0),
                    appearance: None,
                    cylindrical_features: Vec::new(),
                },
            ],
            occurrences: vec![
                occurrence("gearbox-1", "subassembly-def", None, Transform::identity()),
                occurrence(
                    "gear-left",
                    "gear-def",
                    Some("gearbox-1"),
                    Transform::identity(),
                ),
                occurrence(
                    "gear-right",
                    "gear-def",
                    Some("gearbox-1"),
                    Transform::identity(),
                ),
            ],
        }
    }

    #[test]
    fn repeated_occurrences_can_share_one_geometry_definition() {
        let assembly = valid_assembly();
        assembly.validate(1).expect("valid nested assembly");
        assert_eq!(
            assembly.occurrences[1].definition_id,
            assembly.occurrences[2].definition_id
        );
        assert_ne!(
            assembly.occurrences[1].source_id,
            assembly.occurrences[2].source_id
        );
    }

    #[test]
    fn missing_definition_is_rejected() {
        let mut assembly = valid_assembly();
        assembly.occurrences[0].definition_id = "missing".to_owned();
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::MissingDefinition { .. })
        ));
    }

    #[test]
    fn missing_parent_and_cycles_are_rejected() {
        let mut assembly = valid_assembly();
        assembly.occurrences[1].parent_occurrence_id = Some("absent".to_owned());
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::MissingParent { .. })
        ));

        // Make the would-be parent definitions assemblies so this fixture
        // isolates cycle detection instead of failing parent-kind validation.
        assembly.definitions[1].kind = ImportedDefinitionKind::Assembly;
        assembly.definitions[1].geometry_part_index = None;
        assembly.occurrences[1].parent_occurrence_id = Some("gear-right".to_owned());
        assembly.occurrences[2].parent_occurrence_id = Some("gear-left".to_owned());
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::HierarchyCycle(_))
        ));
    }

    #[test]
    fn parent_occurrence_must_instantiate_an_assembly_definition() {
        let mut assembly = valid_assembly();
        assembly.definitions[0].kind = ImportedDefinitionKind::Part;
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::ParentIsNotAssembly { .. })
        ));
    }

    #[test]
    fn out_of_range_geometry_mapping_is_rejected() {
        let mut assembly = valid_assembly();
        assembly.definitions[1].geometry_part_index = Some(1);
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::GeometryPartOutOfRange { .. })
        ));
    }

    #[test]
    fn non_finite_and_non_unit_transforms_are_rejected() {
        let mut assembly = valid_assembly();
        assembly.occurrences[0].transform.position_m[0] = f64::NAN;
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::NonFiniteTransform(_))
        ));

        assembly.occurrences[0].transform = Transform {
            rotation_xyzw: [0.0, 0.0, 0.0, 2.0],
            ..Transform::identity()
        };
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::InvalidRotation(_))
        ));
    }

    #[test]
    fn non_positive_scale_is_rejected() {
        let mut assembly = valid_assembly();
        assembly.occurrences[0].transform.scale[1] = 0.0;
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::NonPositiveScale(_))
        ));

        assembly.occurrences[0].transform.scale[1] = -1.0;
        assert!(matches!(
            assembly.validate(1),
            Err(AssemblyValidationError::NonPositiveScale(_))
        ));
    }
}
