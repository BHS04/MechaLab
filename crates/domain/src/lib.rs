//! Stable, backend-independent engineering domain types.

use serde::{Deserialize, Serialize};
use std::time::{SystemTime, UNIX_EPOCH};
use uuid::Uuid;

pub const PROJECT_FORMAT: &str = "mechalab-project";
pub const CURRENT_SCHEMA_VERSION: u32 = 15;

/// A persistent project document. Schema v2 adds explicit geometry references
/// and a rigid-body assembly graph; schema v9 adds native planar sketches,
/// Schema v10 adds optional persistent native BREP objects; schema v11 adds
/// persistent parametric extrusion feature records; schema v12 records the
/// owning kernel independently from the native BREP serialization format;
/// schema v13 enables persistent Pocket Boolean operations; schema v14 adds generated-geometry provenance; schema v15 separates generated assets from imported assets. Earlier schema
/// migrations remain deterministic and preserve stable IDs.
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
    /// Approved source-import snapshots and source-to-project identity mappings.
    /// Added in schema v3; empty for projects that have no managed imports.
    #[serde(default)]
    pub import_lineages: Vec<ImportLineage>,
    /// Native planar sketches attached to a body-local reference frame or the
    /// global XY plane. Added in schema v9.
    #[serde(default)]
    pub sketches: Vec<Sketch>,
    /// Required persistent feature-history records in schema v11.
    pub extrude_features: Vec<ExtrudeFeature>,
    /// Links immutable feature-generated geometry to its producing feature and
    /// exact evaluation inputs. Empty for imported-only and pre-v14 projects.
    #[serde(default)]
    pub generated_geometry_assets: Vec<GeneratedGeometryAsset>,
    #[serde(default)]
    pub generated_geometry_provenance: Vec<GeneratedGeometryProvenance>,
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
            import_lineages: Vec::new(),
            sketches: Vec::new(),
            extrude_features: Vec::new(),
            generated_geometry_assets: Vec::new(),
            generated_geometry_provenance: Vec::new(),
        }
    }
}

/// A component occurrence. Geometry is an immutable external asset referenced
/// by UUID; it is not embedded in the component record.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    pub id: Uuid,
    pub name: String,
    pub kind: ComponentKind,
    /// Transform relative to the immediate parent component, or project space
    /// when this is a root component.
    pub transform: Transform,
    #[serde(default)]
    pub parent_component_id: Option<Uuid>,
    #[serde(default)]
    pub geometry_asset_id: Option<Uuid>,
    /// Per-instance display appearance. This is intentionally separate from
    /// shared geometry assets because repeated occurrences may be styled
    /// independently in a later editing workflow.
    #[serde(default)]
    pub appearance: Option<ComponentAppearance>,
}

impl Component {
    #[must_use]
    pub fn placeholder(name: impl Into<String>) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            kind: ComponentKind::Placeholder,
            transform: Transform::identity(),
            parent_component_id: None,
            geometry_asset_id: None,
            appearance: None,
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
            parent_component_id: None,
            geometry_asset_id: Some(geometry_asset_id),
            appearance: None,
        }
    }

    #[must_use]
    pub fn assembly(name: impl Into<String>, transform: Transform) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            kind: ComponentKind::Assembly,
            transform,
            parent_component_id: None,
            geometry_asset_id: None,
            appearance: None,
        }
    }
}

/// Display-only appearance currently imported from uniform XCAF definition
/// colors. Values are normalized sRGB channels in [0, 1], including alpha.
/// This is not a physical material, texture, or per-face appearance model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ComponentAppearance {
    pub base_color_srgba: [f32; 4],
}

impl ComponentAppearance {
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.base_color_srgba
            .iter()
            .all(|channel| channel.is_finite() && (0.0..=1.0).contains(channel))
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
    /// Optional immutable native boundary-representation object in the project sidecar.
    /// The display mesh remains a separate, independently verifiable asset.
    #[serde(default)]
    pub brep_sha256: Option<String>,
    #[serde(default)]
    pub brep_byte_length: Option<u64>,
    /// Stable backend identifier, e.g. `occt` or `truck`.
    /// Added in schema v12; independent from the serialization format.
    #[serde(default)]
    pub brep_kernel_id: Option<String>,
    /// Versioned serialization contract, e.g. `occt-brep-v1` or `truck-brep-v1`.
    #[serde(default)]
    pub brep_format: Option<String>,
    /// Kernel build/version used to create the serialized BREP.
    #[serde(default)]
    pub brep_kernel_version: Option<String>,
    pub vertex_count: u64,
    pub index_count: u64,
    pub source_unit: LengthUnit,
    pub source_up_axis: UpAxis,
    pub importer: String,
    pub importer_version: String,
    pub warnings: Vec<String>,
    /// Definition-local face styling ranges into the immutable mesh index
    /// buffer. Ranges are triangle-aligned and remain independent of
    /// per-component uniform appearance overrides.
    #[serde(default)]
    pub face_appearances: Vec<GeometryFaceAppearance>,
    /// Analytic, definition-local geometry descriptors extracted from the
    /// immutable source shape. These are reusable with this mesh asset across
    /// every placed component occurrence.
    #[serde(default)]
    pub cylindrical_features: Vec<GeometryCylindricalFeature>,
}


/// Immutable geometry produced by a native parametric feature evaluator.
///
/// Unlike GeometryAsset, this record deliberately contains no external source
/// filename, source digest, importer, or import-unit metadata.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeneratedGeometryAsset {
    pub id: Uuid,
    pub name: String,
    pub mesh_sha256: String,
    pub mesh_byte_length: u64,
    #[serde(default)]
    pub brep_sha256: Option<String>,
    #[serde(default)]
    pub brep_byte_length: Option<u64>,
    #[serde(default)]
    pub brep_kernel_id: Option<String>,
    #[serde(default)]
    pub brep_format: Option<String>,
    #[serde(default)]
    pub brep_kernel_version: Option<String>,
    pub vertex_count: u64,
    pub index_count: u64,
    #[serde(default)]
    pub face_appearances: Vec<GeometryFaceAppearance>,
    #[serde(default)]
    pub cylindrical_features: Vec<GeometryCylindricalFeature>,
}

/// One contiguous triangle-index range belonging to one source face.
///
/// `first_index` and `index_count` address the geometry asset's index buffer;
/// they are not vertex offsets or persistent face identities across edits.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryFaceAppearance {
    pub source_id: String,
    pub first_index: u64,
    pub index_count: u64,
    pub base_color_srgba: [f32; 4],
}

impl GeometryFaceAppearance {
    #[must_use]
    pub fn is_valid(&self, mesh_index_count: u64) -> bool {
        self.source_id.len() <= 4096
            && !self.source_id.trim().is_empty()
            && self.index_count > 0
            && self.first_index.is_multiple_of(3)
            && self.index_count.is_multiple_of(3)
            && self
                .first_index
                .checked_add(self.index_count)
                .is_some_and(|end| end <= mesh_index_count)
            && self
                .base_color_srgba
                .iter()
                .all(|channel| channel.is_finite() && (0.0..=1.0).contains(channel))
    }
}

/// One validated analytic cylindrical surface in definition-local SI units.
/// This is geometric metadata, not a kinematic joint or a guaranteed mating
/// interface; engineering tools must still validate fit, direction and intent.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryCylindricalFeature {
    pub source_id: String,
    pub axis_origin_m: [f64; 3],
    pub axis_direction: [f64; 3],
    pub radius_m: f64,
    pub axial_extent_m: [f64; 2],
}

impl GeometryCylindricalFeature {
    #[must_use]
    pub fn is_valid(&self) -> bool {
        let direction_norm = self
            .axis_direction
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        !self.source_id.trim().is_empty()
            && self.source_id.len() <= 4096
            && self.axis_origin_m.iter().all(|value| value.is_finite())
            && self.axis_direction.iter().all(|value| value.is_finite())
            && (direction_norm - 1.0).abs() <= 1.0e-6
            && self.radius_m.is_finite()
            && self.radius_m > 0.0
            && self.axial_extent_m.iter().all(|value| value.is_finite())
            && self.axial_extent_m[0] < self.axial_extent_m[1]
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GeometryFormat {
    Step,
    Iges,
    Stl,
    Obj,
    Gltf,
    Glb,
    ThreeMf,
}

/// One approved import snapshot. This is provenance and identity state, not a
/// replacement for native components, geometry assets, or assembly topology.
///
/// A lineage owns only the source occurrences explicitly mapped to its
/// components. It never implies ownership of nearby or user-created records.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImportLineage {
    pub id: Uuid,
    pub name: String,
    pub source_file_name: String,
    pub source_format: GeometryFormat,
    pub source_sha256: String,
    pub source_byte_length: u64,
    /// Summary unit for the original file when its unit contexts are uniform
    /// and recognized by MechaLab; Unknown when the source declares multiple or
    /// unsupported units.
    pub source_unit: LengthUnit,
    /// Full source-file length-unit contexts reported by the interchange reader.
    /// This is distinct from any normalized document unit used for tessellation.
    pub source_file_length_units: Vec<SourceFileLengthUnit>,
    pub source_up_axis: UpAxis,
    /// Adapter-provided source document identifier, scoped by the snapshot
    /// unless the identity contract explicitly guarantees stronger stability.
    #[serde(default)]
    pub source_document_id: Option<String>,
    pub importer: String,
    pub importer_version: String,
    /// Namespaces the meaning and uniqueness scope of every source_id below.
    pub identity_namespace: String,
    pub identity_contract_version: String,
    pub identity_stability: ImportIdentityStability,
    /// False means absent records cannot safely be classified as removals.
    pub snapshot_complete: bool,
    /// Monotonic approval counter within this lineage, starting at one.
    pub approved_revision: u64,
    pub approved_at_unix_ms: u64,
    #[serde(default)]
    pub mappings: Vec<ImportIdentityMapping>,
}

/// One length-unit context declared by the original CAD interchange file.
///
/// The factor is expressed in meters per source unit. A STEP file may contain
/// more than one length-unit context; the list is retained for provenance even
/// when `source_unit` must be summarized as `Unknown`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceFileLengthUnit {
    pub name: String,
    pub meters_per_unit: f64,
}

/// Whether adapter source IDs can be compared across different source files.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ImportIdentityStability {
    /// The ID is meaningful only inside this exact source snapshot.
    SnapshotScoped,
    /// The adapter contract guarantees that the ID survives source revisions.
    StableAcrossRevisions,
}

/// Kind of source entity represented by an import identity mapping.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ImportEntityKind {
    Definition,
    Occurrence,
}

/// Maps an adapter source ID to one native MechaLab identity.
///
/// Definitions may map to geometry assets (or have no geometry when they are
/// subassembly containers). Occurrences must map to a unique project component.
/// Source IDs are deliberately not used as native UUIDs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImportIdentityMapping {
    pub source_id: String,
    pub entity_kind: ImportEntityKind,
    /// For an occurrence, the reusable definition source ID it instantiates.
    /// Definitions themselves must leave this unset.
    #[serde(default)]
    pub definition_source_id: Option<String>,
    #[serde(default)]
    pub component_id: Option<Uuid>,
    #[serde(default)]
    pub geometry_asset_id: Option<Uuid>,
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

/// A planar parametric sketch persisted in local SI coordinates.
///
/// A missing reference frame means the global XY plane. A present frame ID
/// anchors the sketch to a body-local reference frame and follows that body.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sketch {
    pub id: Uuid,
    pub name: String,
    #[serde(default)]
    pub reference_frame_id: Option<Uuid>,
    #[serde(default)]
    pub entities: Vec<SketchEntity>,
    #[serde(default)]
    pub constraints: Vec<SketchConstraint>,
}

impl Sketch {
    #[must_use]
    pub fn new(name: impl Into<String>, reference_frame_id: Option<Uuid>) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            reference_frame_id,
            entities: Vec::new(),
            constraints: Vec::new(),
        }
    }
}

/// Persistent extrusion design intent. The resulting native BREP is an immutable
/// geometry asset; the feature record remains the editable source of truth.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtrudeFeature {
    pub id: Uuid,
    pub name: String,
    pub source_sketch_id: Uuid,
    /// Captured from the source sketch so the feature's placement dependency is explicit.
    #[serde(default)]
    pub source_reference_frame_id: Option<Uuid>,
    /// Stable source entity IDs participating in the selected closed profile.
    /// The profile signature additionally captures deterministic loop ordering/orientation.
    pub profile_entity_ids: Vec<Uuid>,
    pub profile_signature_sha256: String,
    /// Extrusion length in SI metres. Positive values extend along the sketch normal.
    pub distance_m: f64,
    pub direction: ExtrudeDirection,
    pub operation: ExtrudeOperation,
    pub state: ExtrudeFeatureState,
    /// Last successfully generated native solid, retained when a later recompute fails.
    #[serde(default)]
    pub result_geometry_asset_id: Option<Uuid>,
    #[serde(default)]
    pub input_fingerprint_sha256: Option<String>,
    #[serde(default)]
    pub evaluator_version: Option<String>,
    #[serde(default)]
    pub last_error: Option<String>,
}

impl ExtrudeFeature {
    #[must_use]
    pub fn new(
        name: impl Into<String>,
        source_sketch_id: Uuid,
        source_reference_frame_id: Option<Uuid>,
        profile_entity_ids: Vec<Uuid>,
        profile_signature_sha256: impl Into<String>,
        distance_m: f64,
    ) -> Self {
        Self {
            id: Uuid::new_v4(),
            name: name.into(),
            source_sketch_id,
            source_reference_frame_id,
            profile_entity_ids,
            profile_signature_sha256: profile_signature_sha256.into(),
            distance_m,
            direction: ExtrudeDirection::SketchNormalPositive,
            operation: ExtrudeOperation::NewSolid,
            state: ExtrudeFeatureState::NeedsRecompute,
            result_geometry_asset_id: None,
            input_fingerprint_sha256: None,
            evaluator_version: None,
            last_error: None,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExtrudeDirection {
    SketchNormalPositive,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExtrudeOperation {
    /// Create a new independent solid from the sketch profile.
    NewSolid,
    /// Remove the extruded sketch volume from the result of an upstream feature.
    /// The target is a persistent feature ID, never a transient kernel handle.
    Pocket { target_feature_id: Uuid },
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExtrudeFeatureState {
    NeedsRecompute,
    UpToDate,
    Stale,
    Failed,
}

/// Provenance for an immutable geometry asset produced by parametric feature evaluation.
///
/// This is deliberately separate from import lineage: generated geometry has no
/// external source file or importer. The asset remains the shared content-addressed
/// mesh/BREP payload, while this record explains how the feature result was made.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeneratedGeometryProvenance {
    pub geometry_asset_id: Uuid,
    pub feature_id: Uuid,
    pub input_fingerprint_sha256: String,
    pub evaluator_version: String,
    #[serde(default)]
    pub upstream_geometry_asset_id: Option<Uuid>,
    #[serde(default)]
    pub upstream_feature_id: Option<Uuid>,
}

/// One persistent sketch primitive. Coordinates and radii are in metres.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchEntity {
    pub id: Uuid,
    pub construction: bool,
    pub geometry: SketchGeometry,
}

impl SketchEntity {
    #[must_use]
    pub fn new(geometry: SketchGeometry) -> Self {
        Self {
            id: Uuid::new_v4(),
            construction: false,
            geometry,
        }
    }
}

/// Initial native 2D sketch geometry. Arc sweep is signed and measured in
/// radians; circles are represented separately rather than by a 2π arc.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SketchGeometry {
    Point {
        position_m: [f64; 2],
    },
    LineSegment {
        start_m: [f64; 2],
        end_m: [f64; 2],
    },
    Circle {
        center_m: [f64; 2],
        radius_m: f64,
    },
    Arc {
        center_m: [f64; 2],
        radius_m: f64,
        start_angle_rad: f64,
        sweep_angle_rad: f64,
    },
}

/// A named point on a sketch entity used by dimensional/geometric constraints.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SketchPointAnchor {
    Point,
    Start,
    End,
    Center,
    ArcStart,
    ArcEnd,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchPointReference {
    pub entity_id: Uuid,
    pub anchor: SketchPointAnchor,
}

/// A persistent geometric/dimensional relation between sketch entities.
///
/// This records engineering intent only. Solving, residual evaluation and
/// degree-of-freedom analysis are separate deterministic application services.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SketchConstraintKind {
    Coincident {
        first: SketchPointReference,
        second: SketchPointReference,
    },
    Horizontal {
        entity_id: Uuid,
    },
    Vertical {
        entity_id: Uuid,
    },
    Parallel {
        first_entity_id: Uuid,
        second_entity_id: Uuid,
    },
    Perpendicular {
        first_entity_id: Uuid,
        second_entity_id: Uuid,
    },
    Equal {
        first_entity_id: Uuid,
        second_entity_id: Uuid,
    },
    Angle {
        first_entity_id: Uuid,
        second_entity_id: Uuid,
        angle_rad: f64,
    },
    Distance {
        first: SketchPointReference,
        second: SketchPointReference,
        distance_m: f64,
    },
    HorizontalDistance {
        first: SketchPointReference,
        second: SketchPointReference,
        distance_m: f64,
    },
    VerticalDistance {
        first: SketchPointReference,
        second: SketchPointReference,
        distance_m: f64,
    },
    Radius {
        entity_id: Uuid,
        radius_m: f64,
    },
    Fixed {
        entity_id: Uuid,
        /// Geometry snapshot captured when the fixed relation is created.
        reference_geometry: SketchGeometry,
    },
}

/// One persistent sketch constraint with a stable project-wide ID.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchConstraint {
    pub id: Uuid,
    pub definition: SketchConstraintKind,
}

impl SketchConstraint {
    #[must_use]
    pub fn new(definition: SketchConstraintKind) -> Self {
        Self {
            id: Uuid::new_v4(),
            definition,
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
        assert!(project.import_lineages.is_empty());
        assert!(project.sketches.is_empty());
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
