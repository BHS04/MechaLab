//! Stable, backend-independent engineering domain types.

use serde::{Deserialize, Serialize};
use std::time::{SystemTime, UNIX_EPOCH};
use uuid::Uuid;

/// The on-disk format identifier for a MechaLab project document.
pub const PROJECT_FORMAT: &str = "mechalab-project";

/// The newest project schema understood by this build.
pub const CURRENT_SCHEMA_VERSION: u32 = 1;

/// A persistent project document.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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

/// A component occurrence in a project.
///
/// Geometry and simulation models are intentionally references to be added
/// later; this first slice does not pretend that a placeholder is CAD geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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

/// Current component categories. This enum is intentionally small in v0.1.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComponentKind {
    Placeholder,
    Part,
    Assembly,
    Reference,
}

/// Canonical transform for the first project schema.
///
/// Coordinates are meters in a right-handed, Z-up world. Quaternions are
/// serialized in [x, y, z, w] order. Scale is dimensionless.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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
}
