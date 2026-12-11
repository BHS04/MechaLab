//! Stable, backend-independent engineering domain types.

use serde::{Deserialize, Serialize};
use std::time::{SystemTime, UNIX_EPOCH};
use uuid::Uuid;

pub const PROJECT_FORMAT: &str = "mechalab-project";
pub const CURRENT_SCHEMA_VERSION: u32 = 3;

/// A persistent project document. Schema v2 adds explicit geometry references
/// and a rigid-body assembly graph; schema v3 adds the source CAD provenance
/// graph while preserving the existing world-space component transform contract.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProjectDocument {
    pub format: String,
    pub schema_version: u32,
    pub project_id: Uuid,
    pub name: String,
    pub created_at_unix_ms: u64,
    pub components: Vec<Component>,
    #[serde(default)]
    pub geometry_assets: Vec<GeometryAsset>,
    #[serde(default)]
    pub bodies: Vec<AssemblyBody>,
    #[serde(default)]
    pub reference_frames: Vec<ReferenceFrame>,
    #[serde(default)]
    pub joints: Vec<AssemblyJoint>,
    /// Source CAD structure and occurrence provenance, independent of the
    /// currently flat engineering component/body graph.
    #[serde(default)]
    pub cad_imports: Vec<CadImport>,
}

impl ProjectDocument {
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
            geometry_assets: Vec::new(),
            bodies: Vec::new(),
            reference_frames: Vec::new(),
            joints: Vec::new(),
            cad_imports: Vec::new(),
        }
    }
}

/// An engineering component occurrence. Geometry is an immutable external
/// asset referenced by UUID; it is not embedded in the component record.
/// The transform is stored in project world coordinates for the current flat
/// component/body model. CAD source-local hierarchy is stored separately in
/// ProjectDocument::cad_imports and linked through source_occurrence.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    pub id: Uuid,
    pub name: String,
    pub kind: ComponentKind,
    pub transform: Transform,
    #[serde(default)]
    pub geometry_asset_id: Option<Uuid>,
    /// Optional provenance link to the source CAD occurrence represented by
    /// this component. Component transforms remain world-space.
    #[serde(default)]
    pub source_occurrence: Option<ComponentSourceOccurrence>,
}

impl Component {
    #[must_use]
    pub fn placeholder(name: impl Into<String>) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            kind: ComponentKind::Placeholder,
            transform: Transform::identity(),
            geometry_asset_id: None,
            source_occurrence: None,
        }
    }

    #[must_use]
    pub fn imported_part(
        name: impl Into<String>,
        geometry_asset_id: Uuid,
        transform: Transform,
    ) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            kind: ComponentKind::Part,
            transform,
            geometry_asset_id: Some(geometry_asset_id),
            source_occurrence: None,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComponentKind {
    Placeholder,
    Part,
    Assembly,
    Reference,
}

/// Stable source/derived-geometry metadata. Binary objects are stored outside
/// the JSON manifest under SHA-256-derived object keys.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryAsset {
    pub id: Uuid,
    pub name: String,
    pub source_file_name: String,
    pub source_format: GeometryFormat,
    pub source_sha256: String,
    pub source_byte_length: u64,
    pub mesh_sha256: String,
    pub mesh_byte_length: u64,
    pub vertex_count: u64,
    pub index_count: u64,
    pub source_unit: LengthUnit,
    pub source_up_axis: UpAxis,
    pub importer: String,
    pub importer_version: String,
    pub warnings: Vec<String>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GeometryFormat {
    Step,
    Stl,
    Obj,
    Gltf,
    Glb,
}

/// Source-side CAD import record. The original document bytes are kept
/// as an immutable content-addressed sidecar object, referenced by SHA-256.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CadImport {
    pub id: Uuid,
    pub source_file_name: String,
    pub source_format: GeometryFormat,
    pub source_sha256: String,
    pub source_byte_length: u64,
    pub source_unit: LengthUnit,
    pub source_up_axis: UpAxis,
    pub importer: String,
    pub importer_version: String,
    pub warnings: Vec<String>,
    pub definitions: Vec<CadDefinition>,
    pub occurrences: Vec<CadOccurrence>,
}

/// A reusable source CAD definition. A definition may be referenced by many
/// occurrences. The mesh hash, when present, identifies the exact local mesh
/// emitted from that definition by the importer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CadDefinition {
    pub source_id: String,
    pub name: String,
    pub kind: CadDefinitionKind,
    #[serde(default)]
    pub geometry_sha256: Option<String>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CadDefinitionKind {
    Part,
    Assembly,
}

/// One placed use of a CAD definition. Its transform is local to its parent
/// occurrence; root transforms are relative to the project world frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CadOccurrence {
    pub source_id: String,
    pub definition_id: String,
    #[serde(default)]
    pub parent_occurrence_id: Option<String>,
    pub name: String,
    pub transform_local_to_parent: Transform,
}

/// Component-to-source-occurrence provenance. Source IDs are scoped to the
/// referenced CadImport and are not persistent engineering UUIDs.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ComponentSourceOccurrence {
    pub cad_import_id: Uuid,
    pub occurrence_source_id: String,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LengthUnit {
    Unknown,
    Meter,
    Millimeter,
    Centimeter,
    Inch,
    Foot,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UpAxis {
    X,
    Y,
    Z,
}

/// One rigid body in an assembly. Its placement is owned by its linked
/// component; grounded fixes that component's placement for mobility analysis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AssemblyBody {
    pub id: Uuid,
    pub name: String,
    pub component_id: Uuid,
    pub grounded: bool,
}

impl AssemblyBody {
    #[must_use]
    pub fn new(name: impl Into<String>, component_id: Uuid, grounded: bool) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            component_id,
            grounded,
        }
    }
}

/// A named frame rigidly attached to one body. The transform maps frame-local
/// coordinates into the owning body's local coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReferenceFrame {
    pub id: Uuid,
    pub name: String,
    pub body_id: Uuid,
    pub transform: Transform,
}

impl ReferenceFrame {
    #[must_use]
    pub fn new(name: impl Into<String>, body_id: Uuid, transform: Transform) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            body_id,
            transform,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointType {
    Fixed,
    Revolute,
    Prismatic,
    Cylindrical,
    Universal,
    Spherical,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointLimits {
    /// SI units: radians for revolute, meters for prismatic joints.
    pub minimum: f64,
    pub maximum: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AssemblyJoint {
    pub id: Uuid,
    pub name: String,
    pub kind: JointType,
    pub body_a_id: Uuid,
    pub body_b_id: Uuid,
    pub frame_a_id: Uuid,
    pub frame_b_id: Uuid,
    #[serde(default)]
    pub limits: Option<JointLimits>,
}

impl AssemblyJoint {
    #[must_use]
    pub fn new(
        name: impl Into<String>,
        kind: JointType,
        body_a_id: Uuid,
        body_b_id: Uuid,
        frame_a_id: Uuid,
        frame_b_id: Uuid,
    ) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            kind,
            body_a_id,
            body_b_id,
            frame_a_id,
            frame_b_id,
            limits: None,
        }
    }
}

/// Canonical placement record.
///
/// - Position is in meters.
/// - The project world is right-handed, +Z-up.
/// - Rotation is an active local-to-parent quaternion in [x, y, z, w] order.
/// - Scale is dimensionless and applied on local axes before rotation.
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
        assert!(project.geometry_assets.is_empty());
        assert!(project.bodies.is_empty());
        assert!(project.reference_frames.is_empty());
        assert!(project.joints.is_empty());
        assert!(project.cad_imports.is_empty());
    }

    #[test]
    fn blank_project_name_uses_a_safe_default() {
        assert_eq!(ProjectDocument::new("   ").name, "Untitled Project");
    }

    #[test]
    fn placeholder_uses_identity_transform_and_no_geometry() {
        let component = Component::placeholder("Chassis");
        assert_eq!(component.kind, ComponentKind::Placeholder);
        assert_eq!(component.transform, Transform::identity());
        assert_eq!(component.geometry_asset_id, None);
    }

    #[test]
    fn component_kinds_serialize_with_the_wire_names() {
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

    #[test]
    fn v1_component_without_geometry_reference_still_deserializes() {
        let json = r#"{
            "id":"00000000-0000-4000-8000-000000000002",
            "name":"Chassis",
            "kind":"placeholder",
            "transform":{
                "position_m":[0.0,0.0,0.0],
                "rotation_xyzw":[0.0,0.0,0.0,1.0],
                "scale":[1.0,1.0,1.0]
            }
        }"#;
        let component: Component =
            serde_json::from_str(json).expect("v1 component remains readable");
        assert_eq!(component.geometry_asset_id, None);
    }
}
