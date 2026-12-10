//! Stable, backend-independent engineering domain types.

use serde::{Deserialize, Serialize};
use std::time::{SystemTime, UNIX_EPOCH};
use uuid::Uuid;

/// The on-disk format identifier for a MechaLab project document.
pub const PROJECT_FORMAT: &str = "mechalab-project";

/// The newest project schema understood by this build.
///
/// This is an integer schema generation, independent of the application
/// release version (for example, application 0.1.0 uses schema 1).
pub const CURRENT_SCHEMA_VERSION: u32 = 1;

/// A persistent project document.
///
/// Schema v1 deliberately stores only the project identity, metadata, and a
/// flat collection of component records. Definitions/instances, assets,
/// documents, joints, ports, and simulation models are future schema work.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProjectDocument {
    pub format: String,
    pub schema_version: u32,
    pub project_id: Uuid,
    pub name: String,
    pub created_at_unix_ms: u64,
    pub components: Vec<Component>,
}

impl ProjectDocument {
    /// Create a new, empty project with a stable identity.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let supplied_name = name.into();
        let name = if supplied_name.trim().is_empty() {
            "Untitled Project".to_owned()
        } else {
            supplied_name.trim().to_owned()
        };

        let created_at_unix_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_millis()
            .try_into()
            .unwrap_or(u64::MAX);

        Self {
            format: PROJECT_FORMAT.to_owned(),
            schema_version: CURRENT_SCHEMA_VERSION,
            project_id: Uuid::new_v4(),
            name,
            created_at_unix_ms,
            components: Vec::new(),
        }
    }
}

/// A component record stored directly in the project document.
///
/// In schema v1 this is not yet a reusable component definition/instance
/// relationship, and it does not imply that geometry is present.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    pub id: Uuid,
    pub name: String,
    pub kind: ComponentKind,
    pub transform: Transform,
}

impl Component {
    /// Create a component record with an identity transform and no geometry.
    #[must_use]
    pub fn placeholder(name: impl Into<String>) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            kind: ComponentKind::Placeholder,
            transform: Transform::identity(),
        }
    }
}

/// Component categories supported by schema v1.
///
/// The serialized values are exactly: `placeholder`, `part`, `assembly`,
/// and `reference`. `placeholder` is an editor placeholder, not CAD geometry.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComponentKind {
    Placeholder,
    Part,
    Assembly,
    Reference,
}

/// Canonical placement record for schema v1.
///
/// - Position is in meters in the project world frame.
/// - The project world is right-handed, with +Z up.
/// - Rotation is a unit quaternion in [x, y, z, w] order. It represents the
///   active rotation from component-local axes into the project world frame.
/// - Scale is dimensionless, positive, and applied on component-local axes
///   before rotation.
///
/// Point transformation semantics are: p_world = position + R(rotation) *
/// (scale component-wise multiplied by p_local). Transform math and geometry
/// operations must be covered by their own numerical tests before use by a
/// geometry backend.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transform {
    pub position_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
    pub scale: [f64; 3],
}

impl Transform {
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            position_m: [0.0, 0.0, 0.0],
            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
            scale: [1.0, 1.0, 1.0],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_project_has_stable_identity_and_current_schema() {
        let project = ProjectDocument::new("Rover");

        assert_eq!(project.format, PROJECT_FORMAT);
        assert_eq!(project.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(project.name, "Rover");
        assert!(project.components.is_empty());
    }

    #[test]
    fn blank_project_name_uses_a_safe_default() {
        let project = ProjectDocument::new("   ");
        assert_eq!(project.name, "Untitled Project");
    }

    #[test]
    fn placeholder_uses_identity_transform() {
        let component = Component::placeholder("Chassis");

        assert_eq!(component.name, "Chassis");
        assert_eq!(component.kind, ComponentKind::Placeholder);
        assert_eq!(component.transform, Transform::identity());
    }

    #[test]
    fn component_kinds_serialize_with_the_v1_wire_names() {
        assert_eq!(
            serde_json::to_string(&ComponentKind::Placeholder).unwrap(),
            "\"placeholder\""
        );
        assert_eq!(
            serde_json::to_string(&ComponentKind::Part).unwrap(),
            "\"part\""
        );
        assert_eq!(
            serde_json::to_string(&ComponentKind::Assembly).unwrap(),
            "\"assembly\""
        );
        assert_eq!(
            serde_json::to_string(&ComponentKind::Reference).unwrap(),
            "\"reference\""
        );
    }
}
