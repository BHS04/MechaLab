//! Project validation, schema migration, and durable geometry sidecar storage.

use mecha_domain::{
    CURRENT_SCHEMA_VERSION, Component, ExtrudeFeatureState, ExtrudeOperation,
    GeneratedGeometryAsset, GeometryAsset, ImportEntityKind, PROJECT_FORMAT, ProjectDocument,
    SketchConstraintKind, SketchGeometry, SketchPointAnchor, SketchPointReference, Transform,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    ffi::OsString,
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    path::{Path, PathBuf},
};
use thiserror::Error;
use uuid::Uuid;

const MAX_MANIFEST_BYTES: u64 = 64 * 1024 * 1024;
const MAX_TRANSACTION_JOURNAL_BYTES: u64 = 128 * 1024 * 1024;

#[derive(Debug, Error)]
pub enum ProjectError {
    #[error("I/O error at {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("Project JSON is invalid: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Unsupported project format: {0}")]
    UnsupportedFormat(String),
    #[error(
        "Unsupported project schema version {found}; this build supports versions 1 through {supported}"
    )]
    UnsupportedSchema { found: u32, supported: u32 },
    #[error("Invalid project: {0}")]
    InvalidProject(String),
    #[error("Geometry asset object is missing: {0}")]
    MissingAssetObject(String),
    #[error("geometry asset {0} has no persistent native BREP")]
    GeometryBrepNotFound(Uuid),
    #[error("Geometry asset {0} is not present in the current project")]
    GeometryAssetNotFound(Uuid),
    #[error("selected mesh data exceeds the snapshot byte budget of {limit_bytes} bytes")]
    MeshSnapshotLimit { limit_bytes: u64 },
    #[error("Geometry asset object hash mismatch: expected {expected}, got {actual}")]
    AssetHashMismatch { expected: String, actual: String },
    #[error("project is already being read or written by another process: {0}")]
    ProjectBusy(String),
    #[error(
        "project manifest changed since it was inspected (expected {expected:?}, found {actual:?}); reload before saving"
    )]
    ExternalModification {
        expected: Option<String>,
        actual: Option<String>,
    },
    #[error("project save recovery found a manifest conflict for transaction {0}")]
    RecoveryConflict(String),
}

fn io_error(path: &Path, source: std::io::Error) -> ProjectError {
    ProjectError::Io {
        path: path.to_path_buf(),
        source,
    }
}

/// Expected target-manifest state for an optimistic project save.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ManifestExpectation {
    /// Unconditional save for compatibility or explicit administrative use.
    Any,
    /// The target must not exist yet (first save or a newly selected Save As path).
    Missing,
    /// The target must still have exactly this manifest fingerprint.
    Sha256(String),
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssetObject {
    pub sha256: String,
    pub bytes: Vec<u8>,
}

/// Result of a conservative content-addressed sidecar collection pass.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct AssetCollectionReport {
    pub objects_removed: usize,
    pub bytes_removed: u64,
}

/// Durable lifecycle state for an import parser transaction. This journal is
/// intentionally separate from the manifest-last project save journal:
/// parser progress never mutates the active project document.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ImportTransactionStage {
    Preparing,
    Parsing,
    AwaitingApproval,
    AppliedUnsaved,
    Interrupted,
    Failed,
    Cancelled,
    Committed,
}

/// Public, path-free view of a durable import transaction.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ImportTransactionRecord {
    pub schema_version: u32,
    pub transaction_id: Uuid,
    /// Basename only; absolute source paths are never persisted.
    pub source_file_name: String,
    pub source_sha256: String,
    pub source_byte_length: u64,
    pub stage: ImportTransactionStage,
    pub created_at_unix_ms: u64,
    pub updated_at_unix_ms: u64,
    pub detail: Option<String>,
}

/// A project save journal is written and synced before any sidecar object is
/// published. The target reference set protects pre-existing objects during
/// recovery; created_objects allows safe rollback of objects created by this
/// transaction when the manifest was not committed.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct SaveTransactionJournal {
    schema_version: u32,
    transaction_id: Uuid,
    manifest_file_name: String,
    previous_manifest_sha256: Option<String>,
    target_manifest_sha256: String,
    manifest_temp_file_name: String,
    protected_objects: Vec<JournalObject>,
    created_objects: Vec<JournalObject>,
}

#[derive(Clone, Debug, Deserialize, Serialize, Eq, PartialEq)]
#[serde(deny_unknown_fields)]
struct JournalObject {
    sha256: String,
    byte_length: u64,
}

struct ProjectWriteLock {
    file: File,
}

impl Drop for ProjectWriteLock {
    fn drop(&mut self) {
        // Unix flock belongs to the open file description and can outlive
        // a close while a concurrent fork still holds a descriptor. Release
        // it at the end of our critical section; never unlink the lockfile.
        // Closing the file still provides the fallback if unlocking fails.
        let _ = self.file.unlock();
    }
}

impl ProjectWriteLock {
    fn acquire(path: &Path) -> Result<Self, ProjectError> {
        let lock_path = project_lock_path(path);
        let parent = lock_path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;
        let file = OpenOptions::new()
            .create(true)
            .truncate(false)
            .read(true)
            .write(true)
            .open(&lock_path)
            .map_err(|source| io_error(&lock_path, source))?;
        match file.try_lock() {
            Ok(()) => Ok(Self { file }),
            Err(std::fs::TryLockError::WouldBlock) => {
                Err(ProjectError::ProjectBusy(path.display().to_string()))
            }
            Err(std::fs::TryLockError::Error(source)) => Err(io_error(&lock_path, source)),
        }
    }
}

fn acquire_project_locks(paths: &[&Path]) -> Result<Vec<ProjectWriteLock>, ProjectError> {
    let unique_paths: BTreeMap<PathBuf, PathBuf> = paths
        .iter()
        .map(|path| (project_lock_path(path), (*path).to_path_buf()))
        .collect();
    let mut locks = Vec::with_capacity(unique_paths.len());
    // Stable acquisition order prevents deadlock when Save As reads one
    // project while publishing another.
    for project_path in unique_paths.values() {
        locks.push(ProjectWriteLock::acquire(project_path)?);
    }
    Ok(locks)
}

fn project_lock_path(manifest_path: &Path) -> PathBuf {
    let mut name = manifest_path.as_os_str().to_owned();
    name.push(".lock");
    PathBuf::from(name)
}

impl AssetObject {
    #[must_use]
    pub fn from_bytes(bytes: Vec<u8>) -> Self {
        let sha256 = sha256_hex(&bytes);
        Self { sha256, bytes }
    }
}

fn sha256_file(path: &Path) -> Result<(String, u64), ProjectError> {
    let mut file = File::open(path).map_err(|source| io_error(path, source))?;
    let mut hasher = Sha256::new();
    let mut buffer = [0_u8; 64 * 1024];
    let mut byte_length = 0_u64;
    loop {
        let count = file
            .read(&mut buffer)
            .map_err(|source| io_error(path, source))?;
        if count == 0 {
            break;
        }
        byte_length = byte_length.checked_add(count as u64).ok_or_else(|| {
            ProjectError::InvalidProject(format!(
                "object {} exceeds the supported byte length",
                path.display()
            ))
        })?;
        hasher.update(&buffer[..count]);
    }
    let digest = format!("{:x}", hasher.finalize());
    Ok((digest, byte_length))
}

#[must_use]
pub fn sha256_hex(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    let mut output = String::with_capacity(64);
    for byte in digest {
        use std::fmt::Write as _;
        let _ = write!(output, "{byte:02x}");
    }
    output
}

fn is_sha256(value: &str) -> bool {
    value.len() == 64
        && value
            .as_bytes()
            .iter()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(byte))
}

fn is_kernel_identifier(value: &str) -> bool {
    let bytes = value.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 96
        && bytes[0].is_ascii_lowercase()
        && bytes
            .iter()
            .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"._-".contains(byte))
}

fn validate_transform(transform: &Transform, context: &str) -> Result<(), ProjectError> {
    let finite = transform
        .position_m
        .iter()
        .chain(transform.rotation_xyzw.iter())
        .chain(transform.scale.iter())
        .all(|value| value.is_finite());
    if !finite {
        return Err(ProjectError::InvalidProject(format!(
            "{context} has a non-finite transform"
        )));
    }
    let [x, y, z, w] = transform.rotation_xyzw;
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    if (norm - 1.0).abs() > 1.0e-3 {
        return Err(ProjectError::InvalidProject(format!(
            "{context} has a non-normalized quaternion"
        )));
    }
    if transform.scale.iter().any(|scale| *scale <= 0.0) {
        return Err(ProjectError::InvalidProject(format!(
            "{context} must have positive scale"
        )));
    }
    Ok(())
}

fn migrate_v1_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 1 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v1 contains an unknown field".to_owned(),
        ));
    }

    let components = object
        .get_mut("components")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| ProjectError::InvalidProject("components must be an array".to_owned()))?;
    for component in components {
        let item = component.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("component must be an object".to_owned())
        })?;
        const COMPONENT_FIELDS: &[&str] = &["id", "name", "kind", "transform"];
        if item
            .keys()
            .any(|key| !COMPONENT_FIELDS.contains(&key.as_str()))
        {
            return Err(ProjectError::InvalidProject(
                "schema v1 component contains an unknown field".to_owned(),
            ));
        }
        item.insert("geometry_asset_id".to_owned(), Value::Null);
    }

    object.insert("schema_version".to_owned(), Value::from(2));
    for field in ["geometry_assets", "bodies", "reference_frames", "joints"] {
        object.insert(field.to_owned(), Value::Array(Vec::new()));
    }
    Ok(value)
}

/// Upgrade the strict schema-v2 manifest to schema v3 without changing any
/// existing project, component, asset, body, frame, or joint identity.
fn migrate_v2_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 2 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V2: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V2.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v2 contains an unknown field".to_owned(),
        ));
    }

    object.insert("schema_version".to_owned(), Value::from(3));
    object.insert("import_lineages".to_owned(), Value::Array(Vec::new()));
    Ok(value)
}

/// Upgrade the strict schema-v3 manifest to schema v4. Existing components
/// remain roots; the new parent reference is explicitly null for every record.
fn migrate_v3_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 3 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V3: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V3.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v3 contains an unknown field".to_owned(),
        ));
    }

    let components = object
        .get_mut("components")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v3 components must be an array".to_owned())
        })?;
    for component in components {
        let component = component.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v3 component must be an object".to_owned())
        })?;
        if component.contains_key("parent_component_id") {
            return Err(ProjectError::InvalidProject(
                "schema v3 component contains a schema-v4 parent reference".to_owned(),
            ));
        }
        component.insert("parent_component_id".to_owned(), Value::Null);
    }

    object.insert("schema_version".to_owned(), Value::from(4));
    Ok(value)
}

fn migrate_v4_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 4 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V4: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V4.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v4 contains an unknown field".to_owned(),
        ));
    }

    let lineages = object
        .get_mut("import_lineages")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v4 import_lineages must be an array".to_owned())
        })?;
    for lineage in lineages {
        let lineage = lineage.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v4 import lineage must be an object".to_owned())
        })?;
        if lineage.contains_key("source_file_length_units") {
            return Err(ProjectError::InvalidProject(
                "schema v4 lineage contains schema-v5 source unit metadata".to_owned(),
            ));
        }
        lineage.insert(
            "source_file_length_units".to_owned(),
            Value::Array(Vec::new()),
        );
    }

    object.insert("schema_version".to_owned(), Value::from(5));
    Ok(value)
}

fn migrate_v5_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 5 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V5: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V5.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v5 contains an unknown field".to_owned(),
        ));
    }

    let components = object
        .get_mut("components")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v5 components must be an array".to_owned())
        })?;
    for component in components {
        let component = component.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v5 component must be an object".to_owned())
        })?;
        if component.contains_key("appearance") {
            return Err(ProjectError::InvalidProject(
                "schema v5 component contains schema-v6 appearance metadata".to_owned(),
            ));
        }
        component.insert("appearance".to_owned(), Value::Null);
    }

    object.insert("schema_version".to_owned(), Value::from(6));
    Ok(value)
}

/// Upgrade the strict schema-v6 manifest to schema v7 by adding an empty
/// analytic-feature list to each geometry asset. Existing mesh and component
/// identities remain unchanged; no feature geometry is inferred during migration.
fn migrate_v6_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 6 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V6: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V6.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v6 contains an unknown field".to_owned(),
        ));
    }

    let assets = object
        .get_mut("geometry_assets")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v6 geometry_assets must be an array".to_owned())
        })?;
    for asset in assets {
        let asset = asset.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v6 geometry asset must be an object".to_owned())
        })?;
        if asset.contains_key("cylindrical_features") {
            return Err(ProjectError::InvalidProject(
                "schema v6 geometry asset contains schema-v7 cylindrical feature metadata"
                    .to_owned(),
            ));
        }
        asset.insert("cylindrical_features".to_owned(), Value::Array(Vec::new()));
    }

    object.insert("schema_version".to_owned(), Value::from(7));
    Ok(value)
}

/// Upgrade a strict schema-v7 manifest by adding an empty per-face appearance
/// list to each geometry asset. Existing mesh hashes, IDs, and component
/// appearance remain unchanged; no face color is inferred during migration.
fn migrate_v7_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 7 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V7: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V7.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v7 contains an unknown field".to_owned(),
        ));
    }

    const ASSET_FIELDS_V7: &[&str] = &[
        "id",
        "name",
        "source_file_name",
        "source_format",
        "source_sha256",
        "source_byte_length",
        "mesh_sha256",
        "mesh_byte_length",
        "vertex_count",
        "index_count",
        "source_unit",
        "source_up_axis",
        "importer",
        "importer_version",
        "warnings",
        "cylindrical_features",
    ];
    let assets = object
        .get_mut("geometry_assets")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v7 geometry_assets must be an array".to_owned())
        })?;
    for asset in assets {
        let asset = asset.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v7 geometry asset must be an object".to_owned())
        })?;
        if asset
            .keys()
            .any(|key| !ASSET_FIELDS_V7.contains(&key.as_str()))
        {
            return Err(ProjectError::InvalidProject(
                "schema v7 geometry asset contains an unknown field".to_owned(),
            ));
        }
        asset.insert("face_appearances".to_owned(), Value::Array(Vec::new()));
    }

    object.insert("schema_version".to_owned(), Value::from(8));
    Ok(value)
}

/// Upgrade a strict schema-v8 manifest by adding the empty native sketch
/// collection. Existing project and geometry identity remains unchanged.
fn migrate_v8_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 8 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V8: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V8.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v8 contains an unknown field".to_owned(),
        ));
    }

    object.insert("sketches".to_owned(), Value::Array(Vec::new()));
    object.insert("schema_version".to_owned(), Value::from(9));
    Ok(value)
}

/// Upgrade a strict schema-v9 manifest with optional native BREP object metadata.
fn migrate_v9_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 9 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }
    const PROJECT_FIELDS_V9: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
        "sketches",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V9.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v9 contains an unknown field".to_owned(),
        ));
    }
    const ASSET_FIELDS_V9: &[&str] = &[
        "id",
        "name",
        "source_file_name",
        "source_format",
        "source_sha256",
        "source_byte_length",
        "mesh_sha256",
        "mesh_byte_length",
        "vertex_count",
        "index_count",
        "source_unit",
        "source_up_axis",
        "importer",
        "importer_version",
        "warnings",
        "face_appearances",
        "cylindrical_features",
    ];
    let assets = object
        .get_mut("geometry_assets")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v9 geometry_assets must be an array".to_owned())
        })?;
    for asset in assets {
        let asset = asset.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v9 geometry asset must be an object".to_owned())
        })?;
        if asset
            .keys()
            .any(|key| !ASSET_FIELDS_V9.contains(&key.as_str()))
        {
            return Err(ProjectError::InvalidProject(
                "schema v9 geometry asset contains an unknown field".to_owned(),
            ));
        }
        asset.insert("brep_sha256".to_owned(), Value::Null);
        asset.insert("brep_byte_length".to_owned(), Value::Null);
        asset.insert("brep_format".to_owned(), Value::Null);
        asset.insert("brep_kernel_version".to_owned(), Value::Null);
    }
    object.insert("schema_version".to_owned(), Value::from(10));
    Ok(value)
}

/// Upgrade a strict schema-v10 manifest with an initially empty feature history.
fn migrate_v10_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 10 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }
    const PROJECT_FIELDS_V10: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
        "sketches",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V10.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v10 contains an unknown field".to_owned(),
        ));
    }
    object.insert("extrude_features".to_owned(), Value::Array(Vec::new()));
    object.insert("schema_version".to_owned(), Value::from(11));
    Ok(value)
}

/// Upgrade a strict schema-v11 manifest by recording the owner of any
/// already-persisted native BREP. Schema v11 only allowed OCCT BREP payloads,
/// so this migration can identify the legacy backend without guessing.
fn migrate_v11_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 11 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }
    const PROJECT_FIELDS_V11: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
        "sketches",
        "extrude_features",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V11.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v11 contains an unknown field".to_owned(),
        ));
    }
    if !object.contains_key("extrude_features") {
        return Err(ProjectError::InvalidProject(
            "schema v11 is missing required extrude_features".to_owned(),
        ));
    }
    const ASSET_FIELDS_V11: &[&str] = &[
        "id",
        "name",
        "source_file_name",
        "source_format",
        "source_sha256",
        "source_byte_length",
        "mesh_sha256",
        "mesh_byte_length",
        "brep_sha256",
        "brep_byte_length",
        "brep_format",
        "brep_kernel_version",
        "vertex_count",
        "index_count",
        "source_unit",
        "source_up_axis",
        "importer",
        "importer_version",
        "warnings",
        "face_appearances",
        "cylindrical_features",
    ];
    let assets = object
        .get_mut("geometry_assets")
        .and_then(Value::as_array_mut)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v11 geometry_assets must be an array".to_owned())
        })?;
    for asset in assets {
        let asset = asset.as_object_mut().ok_or_else(|| {
            ProjectError::InvalidProject("schema v11 geometry asset must be an object".to_owned())
        })?;
        if asset
            .keys()
            .any(|key| !ASSET_FIELDS_V11.contains(&key.as_str()))
        {
            return Err(ProjectError::InvalidProject(
                "schema v11 geometry asset contains an unknown field".to_owned(),
            ));
        }
        let backend_id = match asset.get("brep_format") {
            Some(Value::String(format)) if format == "occt-brep-v1" => {
                Value::String("occt".to_owned())
            }
            Some(Value::Null) | None => Value::Null,
            _ => Value::Null,
        };
        asset.insert("brep_kernel_id".to_owned(), backend_id);
    }
    object.insert("schema_version".to_owned(), Value::from(12));
    Ok(value)
}

/// Upgrade a strict schema-v12 manifest to schema v13. The feature record
/// shape is unchanged; v13 formally enables the Pocket operation variant.
fn migrate_v12_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 12 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }

    const PROJECT_FIELDS_V12: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
        "sketches",
        "extrude_features",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V12.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v12 contains an unknown field".to_owned(),
        ));
    }

    let features = object
        .get("extrude_features")
        .and_then(Value::as_array)
        .ok_or_else(|| {
            ProjectError::InvalidProject("schema v12 extrude_features must be an array".to_owned())
        })?;
    for feature in features {
        let operation = feature
            .as_object()
            .and_then(|record| record.get("operation"))
            .and_then(Value::as_str);
        if operation != Some("new_solid") {
            return Err(ProjectError::InvalidProject(
                "schema v12 contains an unsupported feature operation".to_owned(),
            ));
        }
    }

    object.insert("schema_version".to_owned(), Value::from(13));
    Ok(value)
}

/// Upgrade a strict schema-v13 manifest with an empty generated-geometry
/// provenance collection. Existing v13 geometry remains imported; no origin is
/// inferred from names, importer strings, or feature references.
fn migrate_v13_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| ProjectError::InvalidProject("project root must be an object".to_owned()))?;
    let version = object
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing numeric schema_version".to_owned()))?;
    if version != 13 {
        return Err(ProjectError::UnsupportedSchema {
            found: u32::try_from(version).unwrap_or(u32::MAX),
            supported: CURRENT_SCHEMA_VERSION,
        });
    }
    const PROJECT_FIELDS_V13: &[&str] = &[
        "format",
        "schema_version",
        "project_id",
        "name",
        "created_at_unix_ms",
        "components",
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "import_lineages",
        "sketches",
        "extrude_features",
    ];
    if object
        .keys()
        .any(|key| !PROJECT_FIELDS_V13.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v13 contains an unknown field".to_owned(),
        ));
    }
    object.insert(
        "generated_geometry_provenance".to_owned(),
        Value::Array(Vec::new()),
    );
    object.insert("schema_version".to_owned(), Value::from(14));
    Ok(value)
}

/// Upgrade schema v14 by introducing a distinct generated-geometry asset collection.
fn migrate_v14_value(mut value: Value) -> Result<Value, ProjectError> {
    let object = value.as_object_mut().ok_or_else(|| {
        ProjectError::InvalidProject("schema v14 project must be an object".to_owned())
    })?;
    if object.contains_key("generated_geometry_assets") {
        return Err(ProjectError::InvalidProject(
            "schema v14 contains schema-v15 generated geometry assets".to_owned(),
        ));
    }
    object.insert(
        "generated_geometry_assets".to_owned(),
        Value::Array(Vec::new()),
    );
    object.insert("schema_version".to_owned(), Value::from(15));
    Ok(value)
}

/// Parse schema v1-v15 data and return a current schema-v15 in-memory project.
pub fn deserialize_project(contents: &str) -> Result<ProjectDocument, ProjectError> {
    let value: Value = serde_json::from_str(contents)?;
    let version = value
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing schema_version".to_owned()))?;
    let value = match version {
        1 => migrate_v8_value(migrate_v7_value(migrate_v6_value(migrate_v5_value(
            migrate_v4_value(migrate_v3_value(migrate_v2_value(migrate_v1_value(
                value,
            )?)?)?)?,
        )?)?)?)?,
        2 => migrate_v8_value(migrate_v7_value(migrate_v6_value(migrate_v5_value(
            migrate_v4_value(migrate_v3_value(migrate_v2_value(value)?)?)?,
        )?)?)?)?,
        3 => migrate_v8_value(migrate_v7_value(migrate_v6_value(migrate_v5_value(
            migrate_v4_value(migrate_v3_value(value)?)?,
        )?)?)?)?,
        4 => migrate_v8_value(migrate_v7_value(migrate_v6_value(migrate_v5_value(
            migrate_v4_value(value)?,
        )?)?)?)?,
        5 => migrate_v8_value(migrate_v7_value(migrate_v6_value(migrate_v5_value(
            value,
        )?)?)?)?,
        6 => migrate_v8_value(migrate_v7_value(migrate_v6_value(value)?)?)?,
        7 => migrate_v8_value(migrate_v7_value(value)?)?,
        8 => migrate_v8_value(value)?,
        9 => value,
        10 => value,
        11 => value,
        12 => value,
        13 => value,
        14 => value,
        15 => value,
        other => {
            return Err(ProjectError::UnsupportedSchema {
                found: u32::try_from(other).unwrap_or(u32::MAX),
                supported: CURRENT_SCHEMA_VERSION,
            });
        }
    };
    let value = if version < 10 {
        migrate_v9_value(value)?
    } else {
        value
    };
    let value = if version < 11 {
        migrate_v10_value(value)?
    } else {
        value
    };
    let value = if version < 12 {
        migrate_v11_value(value)?
    } else {
        value
    };
    let value = if version < 13 {
        migrate_v12_value(value)?
    } else {
        value
    };
    let value = if version < 14 {
        migrate_v13_value(value)?
    } else {
        value
    };
    let value = if version < 15 {
        migrate_v14_value(value)?
    } else {
        value
    };
    let project: ProjectDocument = serde_json::from_value(value)?;
    validate_project(&project)?;
    Ok(project)
}

fn validate_name(name: &str, kind: &str) -> Result<(), ProjectError> {
    if name.trim().is_empty() {
        return Err(ProjectError::InvalidProject(format!(
            "{kind} name cannot be empty"
        )));
    }
    Ok(())
}

fn insert_id(ids: &mut HashSet<Uuid>, id: Uuid) -> Result<(), ProjectError> {
    if !ids.insert(id) {
        return Err(ProjectError::InvalidProject(format!(
            "duplicate persistent ID {id}"
        )));
    }
    Ok(())
}

const MAX_SKETCHES_PER_PROJECT: usize = 10_000;
const MAX_SKETCH_RECORDS: usize = 100_000;
const MAX_SKETCH_COORDINATE_METERS: f64 = 1.0e12;
const MAX_SKETCH_ARC_SWEEP_RADIANS: f64 = std::f64::consts::TAU;

fn finite_sketch_point(point: [f64; 2]) -> bool {
    point
        .iter()
        .all(|value| value.is_finite() && value.abs() <= MAX_SKETCH_COORDINATE_METERS)
}

fn valid_sketch_geometry(geometry: &SketchGeometry) -> bool {
    match geometry {
        SketchGeometry::Point { position_m } => finite_sketch_point(*position_m),
        SketchGeometry::LineSegment { start_m, end_m } => {
            finite_sketch_point(*start_m)
                && finite_sketch_point(*end_m)
                && (end_m[0] - start_m[0]).hypot(end_m[1] - start_m[1]) > 1.0e-12
        }
        SketchGeometry::Circle { center_m, radius_m } => {
            finite_sketch_point(*center_m)
                && radius_m.is_finite()
                && *radius_m > 1.0e-12
                && *radius_m <= MAX_SKETCH_COORDINATE_METERS
        }
        SketchGeometry::Arc {
            center_m,
            radius_m,
            start_angle_rad,
            sweep_angle_rad,
        } => {
            finite_sketch_point(*center_m)
                && radius_m.is_finite()
                && *radius_m > 1.0e-12
                && *radius_m <= MAX_SKETCH_COORDINATE_METERS
                && start_angle_rad.is_finite()
                && sweep_angle_rad.is_finite()
                && sweep_angle_rad.abs() > 1.0e-12
                && sweep_angle_rad.abs() <= MAX_SKETCH_ARC_SWEEP_RADIANS
        }
    }
}

fn sketch_anchor_matches(
    reference: SketchPointReference,
    geometry_by_id: &HashMap<Uuid, &SketchGeometry>,
) -> bool {
    let Some(geometry) = geometry_by_id.get(&reference.entity_id) else {
        return false;
    };
    matches!(
        (geometry, reference.anchor),
        (SketchGeometry::Point { .. }, SketchPointAnchor::Point)
            | (SketchGeometry::LineSegment { .. }, SketchPointAnchor::Start)
            | (SketchGeometry::LineSegment { .. }, SketchPointAnchor::End)
            | (SketchGeometry::Circle { .. }, SketchPointAnchor::Center)
            | (SketchGeometry::Arc { .. }, SketchPointAnchor::Center)
            | (SketchGeometry::Arc { .. }, SketchPointAnchor::ArcStart)
            | (SketchGeometry::Arc { .. }, SketchPointAnchor::ArcEnd)
    )
}

fn sketch_constraint_references_valid(
    constraint: &SketchConstraintKind,
    geometry_by_id: &HashMap<Uuid, &SketchGeometry>,
) -> bool {
    let is_line = |id: &Uuid| {
        matches!(
            geometry_by_id.get(id),
            Some(SketchGeometry::LineSegment { .. })
        )
    };
    let is_circle_or_arc = |id: &Uuid| {
        matches!(
            geometry_by_id.get(id),
            Some(SketchGeometry::Circle { .. } | SketchGeometry::Arc { .. })
        )
    };
    let valid_point_pair = |first: SketchPointReference, second: SketchPointReference| {
        sketch_anchor_matches(first, geometry_by_id)
            && sketch_anchor_matches(second, geometry_by_id)
            && (first.entity_id != second.entity_id || first.anchor != second.anchor)
    };
    match constraint {
        SketchConstraintKind::Coincident { first, second } => valid_point_pair(*first, *second),
        SketchConstraintKind::Horizontal { entity_id }
        | SketchConstraintKind::Vertical { entity_id } => is_line(entity_id),
        SketchConstraintKind::Parallel {
            first_entity_id,
            second_entity_id,
        }
        | SketchConstraintKind::Perpendicular {
            first_entity_id,
            second_entity_id,
        }
        | SketchConstraintKind::Equal {
            first_entity_id,
            second_entity_id,
        } => {
            first_entity_id != second_entity_id
                && is_line(first_entity_id)
                && is_line(second_entity_id)
        }
        SketchConstraintKind::Angle {
            first_entity_id,
            second_entity_id,
            angle_rad,
        } => {
            first_entity_id != second_entity_id
                && is_line(first_entity_id)
                && is_line(second_entity_id)
                && angle_rad.is_finite()
                && *angle_rad > 1.0e-12
                && *angle_rad <= std::f64::consts::PI
        }
        SketchConstraintKind::Distance {
            first,
            second,
            distance_m,
        } => {
            valid_point_pair(*first, *second)
                && distance_m.is_finite()
                && *distance_m > 0.0
                && *distance_m <= MAX_SKETCH_COORDINATE_METERS
        }
        SketchConstraintKind::HorizontalDistance {
            first,
            second,
            distance_m,
        }
        | SketchConstraintKind::VerticalDistance {
            first,
            second,
            distance_m,
        } => {
            valid_point_pair(*first, *second)
                && distance_m.is_finite()
                && distance_m.abs() <= MAX_SKETCH_COORDINATE_METERS
        }
        SketchConstraintKind::Radius {
            entity_id,
            radius_m,
        } => {
            is_circle_or_arc(entity_id)
                && radius_m.is_finite()
                && *radius_m > 0.0
                && *radius_m <= MAX_SKETCH_COORDINATE_METERS
        }
        SketchConstraintKind::Fixed {
            entity_id,
            reference_geometry,
        } => geometry_by_id.get(entity_id).is_some_and(|current| {
            valid_sketch_geometry(reference_geometry)
                && std::mem::discriminant(*current) == std::mem::discriminant(reference_geometry)
        }),
    }
}

/// Validate identities, references, asset metadata, body graph, frames, joints,
/// and all persisted transforms.
pub fn validate_project(project: &ProjectDocument) -> Result<(), ProjectError> {
    if project.format != PROJECT_FORMAT {
        return Err(ProjectError::UnsupportedFormat(project.format.clone()));
    }
    if project.schema_version != CURRENT_SCHEMA_VERSION {
        return Err(ProjectError::UnsupportedSchema {
            found: project.schema_version,
            supported: CURRENT_SCHEMA_VERSION,
        });
    }
    validate_name(&project.name, "project")?;

    let mut ids = HashSet::new();
    ids.insert(project.project_id);
    let mut component_ids = HashSet::new();
    let mut asset_ids = HashSet::new();

    for component in &project.components {
        validate_name(&component.name, "component")?;
        insert_id(&mut ids, component.id)?;
        component_ids.insert(component.id);
        validate_transform(&component.transform, &format!("component {}", component.id))?;
        if component
            .appearance
            .is_some_and(|appearance| !appearance.is_valid())
        {
            return Err(ProjectError::InvalidProject(format!(
                "component {} has an invalid sRGB appearance color",
                component.id
            )));
        }
    }

    let components_by_id: HashMap<Uuid, &Component> = project
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    for component in &project.components {
        if let Some(parent_id) = component.parent_component_id {
            if parent_id == component.id {
                return Err(ProjectError::InvalidProject(format!(
                    "component {} cannot be its own parent",
                    component.id
                )));
            }
            let parent = components_by_id.get(&parent_id).ok_or_else(|| {
                ProjectError::InvalidProject(format!(
                    "component {} references missing parent component {}",
                    component.id, parent_id
                ))
            })?;
            if parent.kind != mecha_domain::ComponentKind::Assembly {
                return Err(ProjectError::InvalidProject(format!(
                    "component {} parent {} is not an assembly component",
                    component.id, parent_id
                )));
            }
        }
    }

    // Every component belongs to a forest rooted at parentless components.
    // Detect cycles by following the single-parent chain from each node.
    for component in &project.components {
        let mut visited_ancestors = HashSet::new();
        let mut ancestor_id = component.parent_component_id;
        while let Some(parent_id) = ancestor_id {
            if parent_id == component.id || !visited_ancestors.insert(parent_id) {
                return Err(ProjectError::InvalidProject(format!(
                    "component hierarchy contains a cycle involving {}",
                    component.id
                )));
            }
            ancestor_id = components_by_id
                .get(&parent_id)
                .and_then(|parent| parent.parent_component_id);
        }
    }

    for asset in &project.geometry_assets {
        validate_name(&asset.name, "geometry asset")?;
        validate_name(&asset.source_file_name, "geometry source filename")?;
        validate_name(&asset.importer, "geometry importer")?;
        validate_name(&asset.importer_version, "geometry importer version")?;
        insert_id(&mut ids, asset.id)?;
        asset_ids.insert(asset.id);
        if !is_sha256(&asset.source_sha256) || !is_sha256(&asset.mesh_sha256) {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} has invalid SHA-256 metadata",
                asset.id
            )));
        }
        let brep_metadata_present = asset.brep_sha256.is_some()
            && asset.brep_byte_length.is_some()
            && asset.brep_kernel_id.is_some()
            && asset.brep_format.is_some()
            && asset.brep_kernel_version.is_some();
        let brep_metadata_absent = asset.brep_sha256.is_none()
            && asset.brep_byte_length.is_none()
            && asset.brep_kernel_id.is_none()
            && asset.brep_format.is_none()
            && asset.brep_kernel_version.is_none();
        if !brep_metadata_present && !brep_metadata_absent {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} has incomplete native BREP metadata",
                asset.id
            )));
        }
        if let (
            Some(digest),
            Some(byte_length),
            Some(kernel_id),
            Some(format),
            Some(kernel_version),
        ) = (
            &asset.brep_sha256,
            asset.brep_byte_length,
            &asset.brep_kernel_id,
            &asset.brep_format,
            &asset.brep_kernel_version,
        ) && (!is_sha256(digest)
            || byte_length == 0
            || !is_kernel_identifier(kernel_id)
            || !is_kernel_identifier(format)
            || kernel_version.trim().is_empty()
            || kernel_version.len() > 128)
        {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} has invalid native BREP metadata",
                asset.id
            )));
        }
        if asset.source_byte_length == 0
            || asset.mesh_byte_length == 0
            || asset.vertex_count == 0
            || asset.index_count == 0
            || asset.index_count % 3 != 0
        {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} has invalid byte or mesh counts",
                asset.id
            )));
        }
        if asset.face_appearances.len() > 100_000 {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} exceeds the face appearance limit",
                asset.id
            )));
        }
        let mut face_ids = HashSet::with_capacity(asset.face_appearances.len());
        let mut previous_face_end = 0_u64;
        for face in &asset.face_appearances {
            if !face.is_valid(asset.index_count)
                || face.first_index < previous_face_end
                || !face_ids.insert(face.source_id.as_str())
            {
                return Err(ProjectError::InvalidProject(format!(
                    "asset {} has invalid, overlapping, or duplicate face appearance {}",
                    asset.id, face.source_id
                )));
            }
            previous_face_end = face.first_index + face.index_count;
        }
        if asset.cylindrical_features.len() > 4096 {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} exceeds the cylindrical feature limit",
                asset.id
            )));
        }
        let mut feature_ids = HashSet::with_capacity(asset.cylindrical_features.len());
        for feature in &asset.cylindrical_features {
            if !feature.is_valid() || !feature_ids.insert(feature.source_id.as_str()) {
                return Err(ProjectError::InvalidProject(format!(
                    "asset {} has invalid or duplicate cylindrical feature {}",
                    asset.id, feature.source_id
                )));
            }
        }
    }

    if project.generated_geometry_assets.len() > 100_000 {
        return Err(ProjectError::InvalidProject(
            "project exceeds the generated geometry asset limit".to_owned(),
        ));
    }
    for asset in &project.generated_geometry_assets {
        validate_name(&asset.name, "generated geometry asset")?;
        insert_id(&mut ids, asset.id)?;
        asset_ids.insert(asset.id);
        if !is_sha256(&asset.mesh_sha256)
            || asset.mesh_byte_length == 0
            || asset.vertex_count == 0
            || asset.index_count == 0
            || asset.index_count % 3 != 0
        {
            return Err(ProjectError::InvalidProject(format!(
                "generated asset {} has invalid mesh metadata",
                asset.id
            )));
        }
        let brep_metadata_present = asset.brep_sha256.is_some()
            && asset.brep_byte_length.is_some()
            && asset.brep_kernel_id.is_some()
            && asset.brep_format.is_some()
            && asset.brep_kernel_version.is_some();
        let brep_metadata_absent = asset.brep_sha256.is_none()
            && asset.brep_byte_length.is_none()
            && asset.brep_kernel_id.is_none()
            && asset.brep_format.is_none()
            && asset.brep_kernel_version.is_none();
        if !brep_metadata_present && !brep_metadata_absent {
            return Err(ProjectError::InvalidProject(format!(
                "generated asset {} has incomplete native BREP metadata",
                asset.id
            )));
        }
        if let (Some(digest), Some(length), Some(kernel), Some(format), Some(version)) = (
            &asset.brep_sha256,
            asset.brep_byte_length,
            &asset.brep_kernel_id,
            &asset.brep_format,
            &asset.brep_kernel_version,
        ) && (!is_sha256(digest)
            || length == 0
            || !is_kernel_identifier(kernel)
            || !is_kernel_identifier(format)
            || version.trim().is_empty()
            || version.len() > 128)
        {
            return Err(ProjectError::InvalidProject(format!(
                "generated asset {} has invalid native BREP metadata",
                asset.id
            )));
        }
        if asset.face_appearances.len() > 100_000 {
            return Err(ProjectError::InvalidProject(format!(
                "generated asset {} exceeds the face appearance limit",
                asset.id
            )));
        }
        let mut face_ids = HashSet::with_capacity(asset.face_appearances.len());
        let mut previous_face_end = 0_u64;
        for face in &asset.face_appearances {
            if !face.is_valid(asset.index_count)
                || face.first_index < previous_face_end
                || !face_ids.insert(face.source_id.as_str())
            {
                return Err(ProjectError::InvalidProject(format!(
                    "generated asset {} has invalid, overlapping, or duplicate face appearance {}",
                    asset.id, face.source_id
                )));
            }
            previous_face_end = face.first_index + face.index_count;
        }
        if asset.cylindrical_features.len() > 4096 {
            return Err(ProjectError::InvalidProject(format!(
                "generated asset {} exceeds the cylindrical feature limit",
                asset.id
            )));
        }
        let mut cylindrical_ids = HashSet::with_capacity(asset.cylindrical_features.len());
        for feature in &asset.cylindrical_features {
            if !feature.is_valid() || !cylindrical_ids.insert(feature.source_id.as_str()) {
                return Err(ProjectError::InvalidProject(format!(
                    "generated asset {} has invalid or duplicate cylindrical feature {}",
                    asset.id, feature.source_id
                )));
            }
        }
    }

    let mut referenced_assets = HashSet::new();
    for component in &project.components {
        if let Some(asset_id) = component.geometry_asset_id {
            if !asset_ids.contains(&asset_id) {
                return Err(ProjectError::InvalidProject(format!(
                    "component {} references missing geometry asset {asset_id}",
                    component.id
                )));
            }
            referenced_assets.insert(asset_id);
        }
    }
    for feature in &project.extrude_features {
        if let Some(asset_id) = feature.result_geometry_asset_id {
            if !asset_ids.contains(&asset_id) {
                return Err(ProjectError::InvalidProject(format!(
                    "extrude feature {} references missing result geometry asset {asset_id}",
                    feature.id
                )));
            }
            referenced_assets.insert(asset_id);
        }
    }
    for asset_id in project.geometry_assets.iter().map(|asset| asset.id).chain(
        project
            .generated_geometry_assets
            .iter()
            .map(|asset| asset.id),
    ) {
        if !referenced_assets.contains(&asset_id) {
            return Err(ProjectError::InvalidProject(format!(
                "asset {asset_id} is unreferenced"
            )));
        }
    }

    let grounded_count = project.bodies.iter().filter(|body| body.grounded).count();
    if !project.bodies.is_empty() && grounded_count != 1 {
        return Err(ProjectError::InvalidProject(format!(
            "assembly requires exactly one grounded body; found {grounded_count}"
        )));
    }

    let mut body_ids = HashSet::new();
    let mut body_components = HashSet::new();
    for body in &project.bodies {
        validate_name(&body.name, "assembly body")?;
        insert_id(&mut ids, body.id)?;
        if !component_ids.contains(&body.component_id) {
            return Err(ProjectError::InvalidProject(format!(
                "body {} references missing component {}",
                body.id, body.component_id
            )));
        }
        if !body_components.insert(body.component_id) {
            return Err(ProjectError::InvalidProject(format!(
                "component {} is linked to multiple rigid bodies",
                body.component_id
            )));
        }
        body_ids.insert(body.id);
    }

    let mut frame_ids = HashSet::new();
    for frame in &project.reference_frames {
        validate_name(&frame.name, "reference frame")?;
        insert_id(&mut ids, frame.id)?;
        if !body_ids.contains(&frame.body_id) {
            return Err(ProjectError::InvalidProject(format!(
                "frame {} references missing body {}",
                frame.id, frame.body_id
            )));
        }
        validate_transform(&frame.transform, &format!("frame {}", frame.id))?;
        frame_ids.insert(frame.id);
    }

    if project.sketches.len() > MAX_SKETCHES_PER_PROJECT {
        return Err(ProjectError::InvalidProject(format!(
            "project exceeds the sketch limit of {MAX_SKETCHES_PER_PROJECT}"
        )));
    }
    for sketch in &project.sketches {
        validate_name(&sketch.name, "sketch")?;
        insert_id(&mut ids, sketch.id)?;
        if let Some(frame_id) = sketch.reference_frame_id
            && !frame_ids.contains(&frame_id)
        {
            return Err(ProjectError::InvalidProject(format!(
                "sketch {} references missing workplane frame {}",
                sketch.id, frame_id
            )));
        }
        if sketch.entities.len() > MAX_SKETCH_RECORDS
            || sketch.constraints.len() > MAX_SKETCH_RECORDS
        {
            return Err(ProjectError::InvalidProject(format!(
                "sketch {} exceeds the entity or constraint limit",
                sketch.id
            )));
        }

        let mut geometry_by_id = HashMap::with_capacity(sketch.entities.len());
        for entity in &sketch.entities {
            insert_id(&mut ids, entity.id)?;
            if !valid_sketch_geometry(&entity.geometry) {
                return Err(ProjectError::InvalidProject(format!(
                    "sketch {} has invalid geometry entity {}",
                    sketch.id, entity.id
                )));
            }
            geometry_by_id.insert(entity.id, &entity.geometry);
        }
        for constraint in &sketch.constraints {
            insert_id(&mut ids, constraint.id)?;
            if !sketch_constraint_references_valid(&constraint.definition, &geometry_by_id) {
                return Err(ProjectError::InvalidProject(format!(
                    "sketch {} has invalid references or parameters in constraint {}",
                    sketch.id, constraint.id
                )));
            }
        }
    }

    if project.extrude_features.len() > MAX_SKETCHES_PER_PROJECT {
        return Err(ProjectError::InvalidProject(format!(
            "project exceeds the extrude feature limit of {MAX_SKETCHES_PER_PROJECT}"
        )));
    }
    let sketches_by_id: HashMap<Uuid, &mecha_domain::Sketch> = project
        .sketches
        .iter()
        .map(|sketch| (sketch.id, sketch))
        .collect();
    let extrude_features_by_id: HashMap<Uuid, &mecha_domain::ExtrudeFeature> = project
        .extrude_features
        .iter()
        .map(|feature| (feature.id, feature))
        .collect();
    for feature in &project.extrude_features {
        validate_name(&feature.name, "extrude feature")?;
        insert_id(&mut ids, feature.id)?;
        let sketch = sketches_by_id
            .get(&feature.source_sketch_id)
            .ok_or_else(|| {
                ProjectError::InvalidProject(format!(
                    "extrude feature {} references missing sketch {}",
                    feature.id, feature.source_sketch_id
                ))
            })?;
        if feature.source_reference_frame_id != sketch.reference_frame_id {
            return Err(ProjectError::InvalidProject(format!(
                "extrude feature {} has a stale sketch reference-frame dependency",
                feature.id
            )));
        }
        if let ExtrudeOperation::Pocket { target_feature_id } = feature.operation {
            // Each feature must match its own sketch frame. Placed cutters
            // and targets resolve independently into project coordinates.
            if target_feature_id == feature.id
                || !extrude_features_by_id.contains_key(&target_feature_id)
            {
                return Err(ProjectError::InvalidProject(format!(
                    "pocket feature {} references a missing or self-referential target feature {}",
                    feature.id, target_feature_id
                )));
            }
        }
        if feature.profile_entity_ids.len() < 3
            || feature.profile_entity_ids.len() > MAX_SKETCH_RECORDS
            || !is_sha256(&feature.profile_signature_sha256)
            || !feature.distance_m.is_finite()
            || feature.distance_m <= 1.0e-12
            || feature.distance_m > MAX_SKETCH_COORDINATE_METERS
        {
            return Err(ProjectError::InvalidProject(format!(
                "extrude feature {} has invalid profile or extrusion parameters",
                feature.id
            )));
        }
        let mut selected_ids = HashSet::new();
        for entity_id in &feature.profile_entity_ids {
            let profile_entity_exists = sketch.entities.iter().any(|entity| {
                entity.id == *entity_id
                    && !entity.construction
                    && !matches!(&entity.geometry, SketchGeometry::Point { .. })
            });
            if !selected_ids.insert(*entity_id)
                || (!profile_entity_exists && feature.state != ExtrudeFeatureState::Failed)
            {
                return Err(ProjectError::InvalidProject(format!(
                    "extrude feature {} has duplicate or missing profile entity {}",
                    feature.id, entity_id
                )));
            }
        }
        if let Some(asset_id) = feature.result_geometry_asset_id
            && !asset_ids.contains(&asset_id)
        {
            return Err(ProjectError::InvalidProject(format!(
                "extrude feature {} references missing result geometry asset {}",
                feature.id, asset_id
            )));
        }
        if feature
            .input_fingerprint_sha256
            .as_ref()
            .is_some_and(|digest| !is_sha256(digest))
        {
            return Err(ProjectError::InvalidProject(format!(
                "extrude feature {} has an invalid input fingerprint",
                feature.id
            )));
        }
        if feature
            .evaluator_version
            .as_ref()
            .is_some_and(|version| version.trim().is_empty() || version.len() > 128)
            || feature
                .last_error
                .as_ref()
                .is_some_and(|error| error.len() > 4096)
        {
            return Err(ProjectError::InvalidProject(format!(
                "extrude feature {} has invalid evaluator diagnostics",
                feature.id
            )));
        }
        match feature.state {
            ExtrudeFeatureState::UpToDate
                if feature.result_geometry_asset_id.is_none()
                    || feature.input_fingerprint_sha256.is_none()
                    || feature.evaluator_version.is_none()
                    || feature
                        .result_geometry_asset_id
                        .and_then(|asset_id| {
                            project
                                .generated_geometry_assets
                                .iter()
                                .find(|asset| asset.id == asset_id)
                                .map(|asset| asset.brep_sha256.is_some())
                                .or_else(|| {
                                    project
                                        .geometry_assets
                                        .iter()
                                        .find(|asset| asset.id == asset_id)
                                        .map(|asset| asset.brep_sha256.is_some())
                                })
                        })
                        .is_none_or(|has_brep| !has_brep) =>
            {
                return Err(ProjectError::InvalidProject(format!(
                    "up-to-date extrude feature {} is missing its result or evaluation fingerprint",
                    feature.id
                )));
            }
            ExtrudeFeatureState::Failed if feature.last_error.is_none() => {
                return Err(ProjectError::InvalidProject(format!(
                    "failed extrude feature {} must retain a diagnostic",
                    feature.id
                )));
            }
            _ => {}
        }
    }

    // Pocket operations form a single-parent feature dependency chain.
    // Resolve each node at most once so validation remains linear in feature count.
    let mut completed_features = HashSet::with_capacity(project.extrude_features.len());
    for feature in &project.extrude_features {
        let mut path = Vec::new();
        let mut path_features = HashSet::new();
        let mut current_id = feature.id;
        loop {
            if completed_features.contains(&current_id) {
                break;
            }
            if !path_features.insert(current_id) {
                return Err(ProjectError::InvalidProject(format!(
                    "parametric feature dependency cycle contains {}",
                    current_id
                )));
            }
            path.push(current_id);
            let Some(current) = extrude_features_by_id.get(&current_id) else {
                break;
            };
            match current.operation {
                ExtrudeOperation::NewSolid => break,
                ExtrudeOperation::Pocket { target_feature_id } => current_id = target_feature_id,
            }
        }
        completed_features.extend(path);
    }

    for joint in &project.joints {
        validate_name(&joint.name, "joint")?;
        insert_id(&mut ids, joint.id)?;
        if joint.body_a_id == joint.body_b_id
            || !body_ids.contains(&joint.body_a_id)
            || !body_ids.contains(&joint.body_b_id)
        {
            return Err(ProjectError::InvalidProject(format!(
                "joint {} has invalid body endpoints",
                joint.id
            )));
        }
        let frame_a = project
            .reference_frames
            .iter()
            .find(|frame| frame.id == joint.frame_a_id);
        let frame_b = project
            .reference_frames
            .iter()
            .find(|frame| frame.id == joint.frame_b_id);
        if frame_a.is_none_or(|frame| frame.body_id != joint.body_a_id)
            || frame_b.is_none_or(|frame| frame.body_id != joint.body_b_id)
            || !frame_ids.contains(&joint.frame_a_id)
            || !frame_ids.contains(&joint.frame_b_id)
        {
            return Err(ProjectError::InvalidProject(format!(
                "joint {} has missing or incorrectly owned mating frames",
                joint.id
            )));
        }
        if let Some(limits) = &joint.limits
            && (!limits.minimum.is_finite()
                || !limits.maximum.is_finite()
                || limits.minimum > limits.maximum)
        {
            return Err(ProjectError::InvalidProject(format!(
                "joint {} has invalid limits",
                joint.id
            )));
        }
    }

    // Import lineage IDs share the project-wide UUID namespace. Occurrence
    // mappings establish import ownership of components; one component cannot
    // be silently claimed by two independent source lineages.
    let mut mapped_component_ids = HashSet::new();
    for lineage in &project.import_lineages {
        validate_name(&lineage.name, "import lineage")?;
        validate_name(&lineage.source_file_name, "import source filename")?;
        validate_name(&lineage.importer, "importer")?;
        validate_name(&lineage.importer_version, "importer version")?;
        validate_name(&lineage.identity_namespace, "identity namespace")?;
        validate_name(
            &lineage.identity_contract_version,
            "identity contract version",
        )?;
        if lineage.source_file_name.contains('/')
            || lineage.source_file_name.contains(char::from(92))
            || lineage.source_file_name == "."
            || lineage.source_file_name == ".."
        {
            return Err(ProjectError::InvalidProject(format!(
                "import lineage {} source filename must be a basename",
                lineage.id
            )));
        }
        insert_id(&mut ids, lineage.id)?;
        if !is_sha256(&lineage.source_sha256) || lineage.source_byte_length == 0 {
            return Err(ProjectError::InvalidProject(format!(
                "import lineage {} has invalid source snapshot metadata",
                lineage.id
            )));
        }
        if lineage.approved_revision == 0 || lineage.approved_at_unix_ms == 0 {
            return Err(ProjectError::InvalidProject(format!(
                "import lineage {} has no valid approved snapshot revision",
                lineage.id
            )));
        }
        if lineage
            .source_document_id
            .as_ref()
            .is_some_and(|source_id| source_id.trim().is_empty())
        {
            return Err(ProjectError::InvalidProject(format!(
                "import lineage {} has an empty source document ID",
                lineage.id
            )));
        }
        if lineage.source_file_length_units.len() > 256 {
            return Err(ProjectError::InvalidProject(format!(
                "import lineage {} has too many source-file length-unit contexts",
                lineage.id
            )));
        }
        for unit in &lineage.source_file_length_units {
            if unit.name.trim().is_empty()
                || unit.name.len() > 128
                || !unit.meters_per_unit.is_finite()
                || unit.meters_per_unit <= 0.0
            {
                return Err(ProjectError::InvalidProject(format!(
                    "import lineage {} has invalid source-file length-unit metadata",
                    lineage.id
                )));
            }
        }

        let mut source_keys = HashSet::new();
        let mut definition_assets = HashMap::new();
        let mut occurrence_definitions = Vec::new();
        for mapping in &lineage.mappings {
            if mapping.source_id.trim().is_empty() || mapping.source_id.len() > 4096 {
                return Err(ProjectError::InvalidProject(format!(
                    "import lineage {} has an empty or oversized source identity",
                    lineage.id
                )));
            }
            if !source_keys.insert((mapping.entity_kind, mapping.source_id.as_str())) {
                return Err(ProjectError::InvalidProject(format!(
                    "import lineage {} has duplicate {:?} source identity {}",
                    lineage.id, mapping.entity_kind, mapping.source_id
                )));
            }

            match mapping.entity_kind {
                ImportEntityKind::Definition => {
                    if mapping.component_id.is_some() || mapping.definition_source_id.is_some() {
                        return Err(ProjectError::InvalidProject(format!(
                            "definition mapping {} must not reference a component or parent definition",
                            mapping.source_id
                        )));
                    }
                    if let Some(asset_id) = mapping.geometry_asset_id
                        && !asset_ids.contains(&asset_id)
                    {
                        return Err(ProjectError::InvalidProject(format!(
                            "definition mapping {} references missing geometry asset {}",
                            mapping.source_id, asset_id
                        )));
                    }
                    definition_assets.insert(mapping.source_id.as_str(), mapping.geometry_asset_id);
                }
                ImportEntityKind::Occurrence => {
                    let definition_source_id = mapping
                        .definition_source_id
                        .as_deref()
                        .filter(|value| !value.trim().is_empty())
                        .ok_or_else(|| {
                            ProjectError::InvalidProject(format!(
                                "occurrence mapping {} has no source definition reference",
                                mapping.source_id
                            ))
                        })?;
                    let component_id = mapping.component_id.ok_or_else(|| {
                        ProjectError::InvalidProject(format!(
                            "occurrence mapping {} has no target component",
                            mapping.source_id
                        ))
                    })?;
                    if mapping.geometry_asset_id.is_some() {
                        return Err(ProjectError::InvalidProject(format!(
                            "occurrence mapping {} must reference geometry through its definition",
                            mapping.source_id
                        )));
                    }
                    if !component_ids.contains(&component_id) {
                        return Err(ProjectError::InvalidProject(format!(
                            "occurrence mapping {} references missing component {}",
                            mapping.source_id, component_id
                        )));
                    }
                    if !mapped_component_ids.insert(component_id) {
                        return Err(ProjectError::InvalidProject(format!(
                            "component {} is claimed by multiple import occurrence mappings",
                            component_id
                        )));
                    }
                    occurrence_definitions.push((mapping, component_id, definition_source_id));
                }
            }
        }

        for (mapping, component_id, definition_source_id) in occurrence_definitions {
            let definition_asset_id =
                definition_assets.get(definition_source_id).ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "occurrence mapping {} references missing source definition {}",
                        mapping.source_id, definition_source_id
                    ))
                })?;
            let component_asset_id = project
                .components
                .iter()
                .find(|component| component.id == component_id)
                .and_then(|component| component.geometry_asset_id);
            if component_asset_id != *definition_asset_id {
                return Err(ProjectError::InvalidProject(format!(
                    "occurrence mapping {} component geometry does not match source definition {}",
                    mapping.source_id, definition_source_id
                )));
            }
        }
    }

    // Generated feature results carry their own provenance. Imported geometry
    // intentionally has no such record and retains its original import lineage.
    let mut generated_asset_ids = HashSet::new();
    for provenance in &project.generated_geometry_provenance {
        if !generated_asset_ids.insert(provenance.geometry_asset_id) {
            return Err(ProjectError::InvalidProject(format!(
                "geometry asset {} has duplicate generated provenance",
                provenance.geometry_asset_id
            )));
        }
        let asset = project
            .generated_geometry_assets
            .iter()
            .find(|asset| asset.id == provenance.geometry_asset_id);
        let feature = project
            .extrude_features
            .iter()
            .find(|feature| feature.id == provenance.feature_id);
        if asset.is_none() || feature.is_none() {
            return Err(ProjectError::InvalidProject(format!(
                "generated geometry provenance references a missing asset or feature ({}, {})",
                provenance.geometry_asset_id, provenance.feature_id
            )));
        }
        if !is_sha256(&provenance.input_fingerprint_sha256)
            || provenance.evaluator_version.trim().is_empty()
            || provenance.evaluator_version.len() > 128
        {
            return Err(ProjectError::InvalidProject(format!(
                "generated geometry provenance for asset {} has invalid evaluation metadata",
                provenance.geometry_asset_id
            )));
        }
        let feature = feature.expect("checked above");
        if feature.result_geometry_asset_id != Some(provenance.geometry_asset_id)
            || feature.input_fingerprint_sha256.as_deref()
                != Some(provenance.input_fingerprint_sha256.as_str())
            || feature.evaluator_version.as_deref() != Some(provenance.evaluator_version.as_str())
        {
            return Err(ProjectError::InvalidProject(format!(
                "generated geometry provenance does not match feature {} result and evaluation inputs",
                provenance.feature_id
            )));
        }
        match (
            provenance.upstream_geometry_asset_id,
            provenance.upstream_feature_id,
        ) {
            (None, None) => {}
            (Some(upstream_asset_id), Some(upstream_feature_id)) => {
                let upstream_feature = project
                    .extrude_features
                    .iter()
                    .find(|item| item.id == upstream_feature_id);
                if !asset_ids.contains(&upstream_asset_id)
                    || upstream_feature
                        .is_none_or(|item| item.result_geometry_asset_id != Some(upstream_asset_id))
                {
                    return Err(ProjectError::InvalidProject(format!(
                        "generated geometry provenance for asset {} has an invalid upstream result",
                        provenance.geometry_asset_id
                    )));
                }
            }
            _ => {
                return Err(ProjectError::InvalidProject(format!(
                    "generated geometry provenance for asset {} must provide both upstream references or neither",
                    provenance.geometry_asset_id
                )));
            }
        }
    }

    Ok(())
}

/// Add .json when missing and reject unrelated extensions.
pub fn normalize_project_path(mut path: PathBuf) -> Result<PathBuf, ProjectError> {
    match path.extension().and_then(|extension| extension.to_str()) {
        None => {
            path.set_extension("json");
        }
        Some(extension) if extension.eq_ignore_ascii_case("json") => {}
        Some(extension) => {
            return Err(ProjectError::InvalidProject(format!(
                "unsupported project extension .{extension}; MechaLab projects currently use .json"
            )));
        }
    }
    Ok(path)
}

#[must_use]
pub fn asset_store_path(manifest_path: &Path) -> PathBuf {
    let mut name: OsString = manifest_path.as_os_str().to_owned();
    name.push(".assets");
    PathBuf::from(name)
}

fn object_path(store: &Path, digest: &str) -> PathBuf {
    store.join("sha256").join(&digest[..2]).join(digest)
}

fn transaction_directory(manifest_path: &Path) -> PathBuf {
    asset_store_path(manifest_path).join("transactions")
}

fn journal_path(manifest_path: &Path, transaction_id: Uuid) -> PathBuf {
    transaction_directory(manifest_path).join(format!("{transaction_id}.json"))
}

fn sync_directory(path: &Path) -> Result<(), ProjectError> {
    match File::open(path) {
        Ok(directory) => directory
            .sync_all()
            .map_err(|source| io_error(path, source)),
        Err(error) if error.kind() == std::io::ErrorKind::PermissionDenied => Ok(()),
        Err(source) => Err(io_error(path, source)),
    }
}

fn write_journal_atomic(path: &Path, journal: &SaveTransactionJournal) -> Result<(), ProjectError> {
    let parent = path.parent().ok_or_else(|| {
        ProjectError::InvalidProject("transaction journal path has no parent".to_owned())
    })?;
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;
    let bytes = serde_json::to_vec_pretty(journal)?;
    if bytes.len() as u64 > MAX_TRANSACTION_JOURNAL_BYTES {
        return Err(ProjectError::InvalidProject(format!(
            "save transaction journal exceeds {} MiB",
            MAX_TRANSACTION_JOURNAL_BYTES / (1024 * 1024)
        )));
    }
    let mut temporary_name = path.as_os_str().to_owned();
    temporary_name.push(format!(".{}.tmp", Uuid::new_v4()));
    let temporary = PathBuf::from(temporary_name);
    let result = (|| -> Result<(), ProjectError> {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
            .map_err(|source| io_error(&temporary, source))?;
        file.write_all(&bytes)
            .map_err(|source| io_error(&temporary, source))?;
        file.sync_all()
            .map_err(|source| io_error(&temporary, source))?;
        fs::rename(&temporary, path).map_err(|source| io_error(path, source))?;
        sync_directory(parent)
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

fn remove_journal(path: &Path) -> Result<(), ProjectError> {
    match fs::remove_file(path) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(source) => return Err(io_error(path, source)),
    }
    if let Some(parent) = path.parent() {
        sync_directory(parent)?;
    }
    Ok(())
}

fn manifest_sha256_if_present(path: &Path) -> Result<Option<String>, ProjectError> {
    let metadata = match fs::metadata(path) {
        Ok(metadata) => metadata,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(source) => return Err(io_error(path, source)),
    };
    if metadata.len() > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB".to_owned(),
        ));
    }
    let bytes = fs::read(path).map_err(|source| io_error(path, source))?;
    if bytes.len() as u64 != metadata.len() {
        return Err(ProjectError::InvalidProject(
            "manifest changed while its save fingerprint was being read".to_owned(),
        ));
    }
    Ok(Some(sha256_hex(&bytes)))
}

fn project_object_references(project: &ProjectDocument) -> Vec<JournalObject> {
    let mut objects = BTreeMap::<String, u64>::new();
    for asset in &project.geometry_assets {
        objects.insert(asset.source_sha256.clone(), asset.source_byte_length);
        objects.insert(asset.mesh_sha256.clone(), asset.mesh_byte_length);
        if let (Some(digest), Some(byte_length)) = (&asset.brep_sha256, asset.brep_byte_length) {
            objects.insert(digest.clone(), byte_length);
        }
    }
    for asset in &project.generated_geometry_assets {
        objects.insert(asset.mesh_sha256.clone(), asset.mesh_byte_length);
        if let (Some(digest), Some(byte_length)) = (&asset.brep_sha256, asset.brep_byte_length) {
            objects.insert(digest.clone(), byte_length);
        }
    }
    for lineage in &project.import_lineages {
        objects.insert(lineage.source_sha256.clone(), lineage.source_byte_length);
    }
    objects
        .into_iter()
        .map(|(sha256, byte_length)| JournalObject {
            sha256,
            byte_length,
        })
        .collect()
}

fn validate_journal(
    journal_path: &Path,
    journal: &SaveTransactionJournal,
) -> Result<(), ProjectError> {
    if journal.schema_version != 1
        || !is_sha256(&journal.target_manifest_sha256)
        || journal
            .previous_manifest_sha256
            .as_deref()
            .is_some_and(|digest| !is_sha256(digest))
    {
        return Err(ProjectError::InvalidProject(format!(
            "save transaction journal {} has invalid version or digest metadata",
            journal_path.display()
        )));
    }

    let expected_name = format!("{}.json", journal.transaction_id);
    if journal_path.file_name().and_then(|name| name.to_str()) != Some(expected_name.as_str()) {
        return Err(ProjectError::InvalidProject(format!(
            "save transaction journal {} has a mismatched transaction ID",
            journal_path.display()
        )));
    }

    let expected_temp_name = format!(".mechalab-{}.tmp", journal.transaction_id);
    if journal.manifest_temp_file_name != expected_temp_name {
        return Err(ProjectError::InvalidProject(format!(
            "save transaction journal {} contains an unexpected temporary manifest name",
            journal_path.display()
        )));
    }
    for basename in [
        &journal.manifest_file_name,
        &journal.manifest_temp_file_name,
    ] {
        let path = Path::new(basename);
        if basename.trim().is_empty()
            || basename == "."
            || basename == ".."
            || path.components().count() != 1
            || path.file_name().and_then(|name| name.to_str()) != Some(basename.as_str())
        {
            return Err(ProjectError::InvalidProject(format!(
                "save transaction journal {} contains a non-basename path",
                journal_path.display()
            )));
        }
    }

    let mut protected = HashMap::<&str, u64>::new();
    for object in &journal.protected_objects {
        if !is_sha256(&object.sha256)
            || protected
                .insert(object.sha256.as_str(), object.byte_length)
                .is_some()
        {
            return Err(ProjectError::InvalidProject(format!(
                "save transaction journal {} contains invalid or duplicate protected objects",
                journal_path.display()
            )));
        }
    }

    let mut created = HashSet::new();
    for object in &journal.created_objects {
        if !is_sha256(&object.sha256)
            || !created.insert(object.sha256.as_str())
            || protected.get(object.sha256.as_str()) != Some(&object.byte_length)
        {
            return Err(ProjectError::InvalidProject(format!(
                "save transaction journal {} contains invalid created-object metadata",
                journal_path.display()
            )));
        }
    }
    Ok(())
}
fn read_transaction_journals(
    manifest_path: &Path,
) -> Result<Vec<(PathBuf, SaveTransactionJournal)>, ProjectError> {
    let directory = transaction_directory(manifest_path);
    let entries = match fs::read_dir(&directory) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(source) => return Err(io_error(&directory, source)),
    };
    let mut journals = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|source| io_error(&directory, source))?;
        let path = entry.path();
        if path.extension().and_then(|value| value.to_str()) != Some("json") {
            continue;
        }
        let metadata = fs::symlink_metadata(&path).map_err(|source| io_error(&path, source))?;
        if !metadata.is_file()
            || metadata.file_type().is_symlink()
            || metadata.len() > MAX_TRANSACTION_JOURNAL_BYTES
        {
            return Err(ProjectError::InvalidProject(format!(
                "save transaction journal {} is not a small regular file",
                path.display()
            )));
        }
        let bytes = fs::read(&path).map_err(|source| io_error(&path, source))?;
        let journal: SaveTransactionJournal = serde_json::from_slice(&bytes)?;
        validate_journal(&path, &journal)?;
        if path.file_name().and_then(|name| name.to_str())
            != Some(format!("{}.json", journal.transaction_id).as_str())
        {
            return Err(ProjectError::InvalidProject(format!(
                "save transaction journal {} has a mismatched filename",
                path.display()
            )));
        }
        if path.parent() != Some(directory.as_path()) {
            return Err(ProjectError::InvalidProject(
                "save transaction journal escaped its transaction directory".to_owned(),
            ));
        }
        if manifest_path.file_name().and_then(|name| name.to_str())
            != Some(journal.manifest_file_name.as_str())
        {
            return Err(ProjectError::InvalidProject(format!(
                "save transaction journal {} belongs to another manifest",
                path.display()
            )));
        }
        journals.push((path, journal));
    }
    journals.sort_by(|left, right| left.0.cmp(&right.0));
    Ok(journals)
}

fn referenced_objects_from_manifest(path: &Path) -> Result<HashSet<String>, ProjectError> {
    let metadata = match fs::metadata(path) {
        Ok(metadata) => metadata,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(HashSet::new()),
        Err(source) => return Err(io_error(path, source)),
    };
    if metadata.len() > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB during save recovery".to_owned(),
        ));
    }
    let bytes = fs::read(path).map_err(|source| io_error(path, source))?;
    if bytes.len() as u64 != metadata.len() {
        return Err(ProjectError::InvalidProject(
            "manifest changed while recovery was reading its references".to_owned(),
        ));
    }
    let contents = std::str::from_utf8(&bytes).map_err(|error| {
        ProjectError::InvalidProject(format!(
            "current manifest {} is not UTF-8 during recovery: {error}",
            path.display()
        ))
    })?;
    let project = deserialize_project(contents)?;
    Ok(project_object_references(&project)
        .into_iter()
        .map(|object| object.sha256)
        .collect())
}

/// Recover interrupted saves while the caller owns the manifest writer lock.
fn recover_project_transactions_locked(path: &Path) -> Result<usize, ProjectError> {
    let journals = read_transaction_journals(path)?;
    if journals.is_empty() {
        return Ok(0);
    }

    let current_digest = manifest_sha256_if_present(path)?;
    let current_references = referenced_objects_from_manifest(path)?;
    let mut recovered = 0;
    for (journal_file, journal) in &journals {
        if current_digest.as_deref() == Some(journal.target_manifest_sha256.as_str()) {
            let current = load_manifest_without_recovery(path)?;
            verify_project_objects(path, &current)?;
            for object in &journal.protected_objects {
                verify_object(&asset_store_path(path), &object.sha256, object.byte_length)?;
            }
            remove_manifest_temp_if_safe(path, &journal.manifest_temp_file_name)?;
            remove_journal(journal_file)?;
            recovered += 1;
            continue;
        }

        if current_digest == journal.previous_manifest_sha256 {
            remove_manifest_temp_if_safe(path, &journal.manifest_temp_file_name)?;
            let protected_by_other_journals: HashSet<&str> = journals
                .iter()
                .filter(|(other_path, _)| other_path != journal_file)
                .flat_map(|(_, other)| {
                    other
                        .protected_objects
                        .iter()
                        .map(|item| item.sha256.as_str())
                })
                .collect();
            for object in &journal.created_objects {
                if current_references.contains(&object.sha256)
                    || protected_by_other_journals.contains(object.sha256.as_str())
                {
                    continue;
                }
                let object_file = object_path(&asset_store_path(path), &object.sha256);
                match fs::symlink_metadata(&object_file) {
                    Ok(metadata) if metadata.is_file() && !metadata.file_type().is_symlink() => {
                        let (digest, byte_length) = sha256_file(&object_file)?;
                        if byte_length == object.byte_length && digest == object.sha256 {
                            fs::remove_file(&object_file)
                                .map_err(|source| io_error(&object_file, source))?;
                            if let Some(parent) = object_file.parent() {
                                sync_directory(parent)?;
                            }
                        }
                    }
                    // Missing, symlinked, non-file, or mismatching content is
                    // never deleted during rollback.
                    Ok(_) => {}
                    Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
                    Err(source) => return Err(io_error(&object_file, source)),
                }
            }
            remove_journal(journal_file)?;
            recovered += 1;
            continue;
        }

        return Err(ProjectError::RecoveryConflict(
            journal.transaction_id.to_string(),
        ));
    }

    Ok(recovered)
}

fn remove_manifest_temp_if_safe(path: &Path, basename: &str) -> Result<(), ProjectError> {
    let temp = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."))
        .join(basename);
    if temp == path {
        return Err(ProjectError::InvalidProject(
            "save transaction journal points its temporary manifest at the live manifest"
                .to_owned(),
        ));
    }
    match fs::remove_file(&temp) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(source) => return Err(io_error(&temp, source)),
    }
    if let Some(parent) = temp.parent() {
        sync_directory(parent)?;
    }
    Ok(())
}

fn load_manifest_without_recovery(path: &Path) -> Result<ProjectDocument, ProjectError> {
    let metadata = fs::metadata(path).map_err(|source| io_error(path, source))?;
    if metadata.len() > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB".to_owned(),
        ));
    }
    let contents = fs::read_to_string(path).map_err(|source| io_error(path, source))?;
    deserialize_project(&contents)
}

fn write_object(store: &Path, object: &AssetObject) -> Result<bool, ProjectError> {
    let actual = sha256_hex(&object.bytes);
    if !is_sha256(&object.sha256) || actual != object.sha256 {
        return Err(ProjectError::AssetHashMismatch {
            expected: object.sha256.clone(),
            actual,
        });
    }
    let destination = object_path(store, &object.sha256);
    if destination.exists() {
        let metadata =
            fs::symlink_metadata(&destination).map_err(|source| io_error(&destination, source))?;
        if !metadata.is_file() || metadata.file_type().is_symlink() {
            return Err(ProjectError::InvalidProject(format!(
                "asset object path {} is not a regular file",
                destination.display()
            )));
        }
        if metadata.len() != object.bytes.len() as u64 {
            return Err(ProjectError::InvalidProject(format!(
                "existing object {} has length {}, expected {}",
                object.sha256,
                metadata.len(),
                object.bytes.len()
            )));
        }
        let (actual, _) = sha256_file(&destination)?;
        if actual != object.sha256 {
            return Err(ProjectError::AssetHashMismatch {
                expected: object.sha256.clone(),
                actual,
            });
        }
        return Ok(false);
    }

    let parent = destination.parent().expect("object path has parent");
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;
    let mut temp_name = destination.as_os_str().to_owned();
    temp_name.push(format!(".{}.tmp", Uuid::new_v4()));
    let temporary = PathBuf::from(temp_name);
    let result = (|| -> Result<(), ProjectError> {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
            .map_err(|source| io_error(&temporary, source))?;
        file.write_all(&object.bytes)
            .map_err(|source| io_error(&temporary, source))?;
        file.sync_all()
            .map_err(|source| io_error(&temporary, source))?;
        fs::rename(&temporary, &destination).map_err(|source| io_error(&destination, source))?;
        sync_directory(parent)?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result.map(|()| true)
}

fn copy_object_for_transaction(
    destination_store: &Path,
    source_store: &Path,
    digest: &str,
    byte_length: u64,
    journal_file: &Path,
    journal: &mut SaveTransactionJournal,
) -> Result<(), ProjectError> {
    let destination = object_path(destination_store, digest);
    if destination.exists() {
        verify_object(destination_store, digest, byte_length)?;
        return Ok(());
    }

    verify_object(source_store, digest, byte_length)?;
    let parent = destination.parent().expect("object path has parent");
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;
    let source = object_path(source_store, digest);
    let mut temporary_name = destination.as_os_str().to_owned();
    temporary_name.push(format!(".{}.tmp", Uuid::new_v4()));
    let temporary = PathBuf::from(temporary_name);

    let copy_result = (|| -> Result<(), ProjectError> {
        let mut input =
            File::open(&source).map_err(|source_error| io_error(&source, source_error))?;
        let mut output = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
            .map_err(|source_error| io_error(&temporary, source_error))?;
        let copied = std::io::copy(&mut input, &mut output)
            .map_err(|source_error| io_error(&temporary, source_error))?;
        if copied != byte_length {
            return Err(ProjectError::InvalidProject(format!(
                "source object {digest} changed length while copying: expected {byte_length}, copied {copied}"
            )));
        }
        output
            .sync_all()
            .map_err(|source_error| io_error(&temporary, source_error))?;
        drop(output);

        let (actual_digest, actual_length) = sha256_file(&temporary)?;
        if actual_digest != digest || actual_length != byte_length {
            return Err(ProjectError::AssetHashMismatch {
                expected: digest.to_owned(),
                actual: actual_digest,
            });
        }
        fs::rename(&temporary, &destination)
            .map_err(|source_error| io_error(&destination, source_error))?;
        sync_directory(parent)?;
        Ok(())
    })();

    if copy_result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    copy_result?;

    journal.created_objects.push(JournalObject {
        sha256: digest.to_owned(),
        byte_length,
    });
    write_journal_atomic(journal_file, journal)
}

fn write_object_for_transaction(
    store: &Path,
    object: &AssetObject,
    journal_file: &Path,
    journal: &mut SaveTransactionJournal,
) -> Result<(), ProjectError> {
    if write_object(store, object)? {
        journal.created_objects.push(JournalObject {
            sha256: object.sha256.clone(),
            byte_length: object.bytes.len() as u64,
        });
        write_journal_atomic(journal_file, journal)?;
    }
    Ok(())
}

fn verify_object(store: &Path, digest: &str, expected_length: u64) -> Result<(), ProjectError> {
    let path = object_path(store, digest);
    let metadata = fs::symlink_metadata(&path).map_err(|error| {
        if error.kind() == std::io::ErrorKind::NotFound {
            ProjectError::MissingAssetObject(digest.to_owned())
        } else {
            io_error(&path, error)
        }
    })?;
    if !metadata.is_file() || metadata.file_type().is_symlink() {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} is not a regular sidecar file"
        )));
    }
    if metadata.len() != expected_length {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} has length {}, expected {expected_length}",
            metadata.len()
        )));
    }
    let (actual, actual_length) = sha256_file(&path)?;
    if actual_length != expected_length {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} changed length while it was being verified"
        )));
    }
    if actual != digest {
        return Err(ProjectError::AssetHashMismatch {
            expected: digest.to_owned(),
            actual,
        });
    }
    Ok(())
}

fn read_verified_object(
    store: &Path,
    digest: &str,
    expected_length: u64,
) -> Result<AssetObject, ProjectError> {
    if !is_sha256(digest) {
        return Err(ProjectError::InvalidProject(format!(
            "invalid content-addressed object digest {digest:?}"
        )));
    }
    let path = object_path(store, digest);
    let metadata = fs::symlink_metadata(&path).map_err(|error| {
        if error.kind() == std::io::ErrorKind::NotFound {
            ProjectError::MissingAssetObject(digest.to_owned())
        } else {
            io_error(&path, error)
        }
    })?;
    if !metadata.is_file() || metadata.file_type().is_symlink() {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} is not a regular sidecar file"
        )));
    }
    if metadata.len() != expected_length {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} has length {}, expected {expected_length}",
            metadata.len()
        )));
    }

    let mut bytes = Vec::new();
    File::open(&path)
        .map_err(|source| io_error(&path, source))?
        .take(expected_length.saturating_add(1))
        .read_to_end(&mut bytes)
        .map_err(|source| io_error(&path, source))?;
    if bytes.len() as u64 != expected_length {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} changed length while it was being read"
        )));
    }
    let actual = sha256_hex(&bytes);
    if actual != digest {
        return Err(ProjectError::AssetHashMismatch {
            expected: digest.to_owned(),
            actual,
        });
    }
    Ok(AssetObject {
        sha256: digest.to_owned(),
        bytes,
    })
}

fn verify_project_objects(path: &Path, project: &ProjectDocument) -> Result<(), ProjectError> {
    let store = asset_store_path(path);
    for GeometryAsset {
        source_sha256,
        source_byte_length,
        mesh_sha256,
        mesh_byte_length,
        brep_sha256,
        brep_byte_length,
        ..
    } in &project.geometry_assets
    {
        verify_object(&store, source_sha256, *source_byte_length)?;
        verify_object(&store, mesh_sha256, *mesh_byte_length)?;
        if let (Some(digest), Some(byte_length)) = (brep_sha256, brep_byte_length) {
            verify_object(&store, digest, *byte_length)?;
        }
    }
    for asset in &project.generated_geometry_assets {
        verify_object(&store, &asset.mesh_sha256, asset.mesh_byte_length)?;
        if let (Some(digest), Some(byte_length)) = (&asset.brep_sha256, asset.brep_byte_length) {
            verify_object(&store, digest, byte_length)?;
        }
    }
    for lineage in &project.import_lineages {
        verify_object(&store, &lineage.source_sha256, lineage.source_byte_length)?;
    }
    Ok(())
}

/// Publish immutable source/mesh objects first and commit the JSON manifest last.
pub fn save_project_with_assets(
    path: &Path,
    project: &ProjectDocument,
    objects: &[AssetObject],
) -> Result<(), ProjectError> {
    save_project_with_assets_from(path, project, objects, None)
}

/// Save a manifest and staged objects, copying any still-referenced immutable
/// objects from an existing project sidecar when creating a Save As copy.
pub fn save_project_with_assets_from(
    path: &Path,
    project: &ProjectDocument,
    objects: &[AssetObject],
    source_project: Option<&Path>,
) -> Result<(), ProjectError> {
    save_project_with_assets_from_checked(
        path,
        project,
        objects,
        source_project,
        ManifestExpectation::Any,
    )
    .map(|_| ())
}

/// Save the project only if the current target manifest matches the state that
/// the caller last observed. This protects separate MechaLab processes from
/// overwriting newer work with a stale in-memory document.
pub fn save_project_with_assets_from_checked(
    path: &Path,
    project: &ProjectDocument,
    objects: &[AssetObject],
    source_project: Option<&Path>,
    expected_manifest: ManifestExpectation,
) -> Result<String, ProjectError> {
    validate_project(project)?;
    let parent = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;

    // Validate every staged object before writing a journal. This ensures a
    // malformed in-memory staging buffer cannot leave an unrecoverable journal.
    for object in objects {
        let actual = sha256_hex(&object.bytes);
        if !is_sha256(&object.sha256) || actual != object.sha256 {
            return Err(ProjectError::AssetHashMismatch {
                expected: object.sha256.clone(),
                actual,
            });
        }
    }

    let mut lock_paths = vec![path];
    if let Some(source_path) = source_project
        && source_path != path
    {
        lock_paths.push(source_path);
    }
    let _locks = acquire_project_locks(&lock_paths)?;
    recover_project_transactions_locked(path)?;
    if let Some(source_path) = source_project
        && source_path != path
    {
        recover_project_transactions_locked(source_path)?;
    }

    let serialized = serde_json::to_vec_pretty(project)?;
    if serialized.len() as u64 > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB".to_owned(),
        ));
    }
    let target_manifest_sha256 = sha256_hex(&serialized);
    let manifest_file_name = path
        .file_name()
        .and_then(|name| name.to_str())
        .ok_or_else(|| {
            ProjectError::InvalidProject(
                "project filename must be valid UTF-8 for transaction recovery".to_owned(),
            )
        })?
        .to_owned();
    let transaction_id = Uuid::new_v4();
    let manifest_temp_file_name = format!(".mechalab-{transaction_id}.tmp");
    let manifest_temp_path = parent.join(&manifest_temp_file_name);
    let previous_manifest_sha256 = manifest_sha256_if_present(path)?;
    match &expected_manifest {
        ManifestExpectation::Any => {}
        ManifestExpectation::Missing if previous_manifest_sha256.is_none() => {}
        ManifestExpectation::Sha256(expected)
            if is_sha256(expected)
                && previous_manifest_sha256.as_deref() == Some(expected.as_str()) => {}
        ManifestExpectation::Missing => {
            return Err(ProjectError::ExternalModification {
                expected: None,
                actual: previous_manifest_sha256,
            });
        }
        ManifestExpectation::Sha256(expected) => {
            return Err(ProjectError::ExternalModification {
                expected: Some(expected.clone()),
                actual: previous_manifest_sha256,
            });
        }
    }

    let protected_by_digest: BTreeMap<String, u64> = project_object_references(project)
        .into_iter()
        .map(|object| (object.sha256, object.byte_length))
        .collect();
    for object in objects {
        if let Some(expected_length) = protected_by_digest.get(&object.sha256)
            && *expected_length != object.bytes.len() as u64
        {
            return Err(ProjectError::InvalidProject(format!(
                "staged object {} has length {}, but the target manifest expects {}",
                object.sha256,
                object.bytes.len(),
                expected_length
            )));
        }
    }
    let journal = SaveTransactionJournal {
        schema_version: 1,
        transaction_id,
        manifest_file_name,
        previous_manifest_sha256,
        target_manifest_sha256: target_manifest_sha256.clone(),
        manifest_temp_file_name,
        protected_objects: protected_by_digest
            .iter()
            .map(|(sha256, byte_length)| JournalObject {
                sha256: sha256.clone(),
                byte_length: *byte_length,
            })
            .collect(),
        created_objects: Vec::new(),
    };
    let journal_file = journal_path(path, transaction_id);
    // The journal itself is durable before the first content-addressed object
    // can be published. A crash before this point cannot leave untracked writes.
    write_journal_atomic(&journal_file, &journal)?;

    let store = asset_store_path(path);
    let mut journal = journal;
    let save_result = (|| -> Result<(), ProjectError> {
        for object in objects {
            if protected_by_digest.contains_key(&object.sha256) {
                write_object_for_transaction(&store, object, &journal_file, &mut journal)?;
            }
        }

        if let Some(source_path) = source_project {
            let source_store = asset_store_path(source_path);
            for asset in &project.geometry_assets {
                for (digest, byte_length) in [
                    (&asset.source_sha256, asset.source_byte_length),
                    (&asset.mesh_sha256, asset.mesh_byte_length),
                ] {
                    let destination = object_path(&store, digest);
                    if !destination.exists() {
                        copy_object_for_transaction(
                            &store,
                            &source_store,
                            digest,
                            byte_length,
                            &journal_file,
                            &mut journal,
                        )?;
                    }
                }
                if let (Some(digest), Some(byte_length)) =
                    (&asset.brep_sha256, asset.brep_byte_length)
                {
                    let destination = object_path(&store, digest);
                    if !destination.exists() {
                        copy_object_for_transaction(
                            &store,
                            &source_store,
                            digest,
                            byte_length,
                            &journal_file,
                            &mut journal,
                        )?;
                    }
                }
            }
            for asset in &project.generated_geometry_assets {
                let (digest, byte_length) = (&asset.mesh_sha256, asset.mesh_byte_length);
                let destination = object_path(&store, digest);
                if !destination.exists() {
                    copy_object_for_transaction(
                        &store,
                        &source_store,
                        digest,
                        byte_length,
                        &journal_file,
                        &mut journal,
                    )?;
                }
                if let (Some(digest), Some(byte_length)) =
                    (&asset.brep_sha256, asset.brep_byte_length)
                {
                    let destination = object_path(&store, digest);
                    if !destination.exists() {
                        copy_object_for_transaction(
                            &store,
                            &source_store,
                            digest,
                            byte_length,
                            &journal_file,
                            &mut journal,
                        )?;
                    }
                }
            }
            for lineage in &project.import_lineages {
                let digest = &lineage.source_sha256;
                let destination = object_path(&store, digest);
                if !destination.exists() {
                    copy_object_for_transaction(
                        &store,
                        &source_store,
                        digest,
                        lineage.source_byte_length,
                        &journal_file,
                        &mut journal,
                    )?;
                }
            }
        }
        verify_project_objects(path, project)?;

        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&manifest_temp_path)
            .map_err(|source| io_error(&manifest_temp_path, source))?;
        file.write_all(&serialized)
            .map_err(|source| io_error(&manifest_temp_path, source))?;
        file.sync_all()
            .map_err(|source| io_error(&manifest_temp_path, source))?;
        fs::rename(&manifest_temp_path, path).map_err(|source| io_error(path, source))?;
        sync_directory(parent)?;
        Ok(())
    })();

    match save_result {
        Ok(()) => {
            // If journal deletion itself fails, the new manifest is already
            // durable. Leave the journal for the next load/save to recognize
            // as committed and clean up; do not report a false save failure.
            let _ = remove_journal(&journal_file);
            Ok(target_manifest_sha256)
        }
        Err(error) => {
            // Preserve the journal for deterministic recovery on the next
            // project open. The old manifest remains authoritative unless
            // its digest is exactly the new target digest.
            Err(error)
        }
    }
}
pub fn save_project(path: &Path, project: &ProjectDocument) -> Result<(), ProjectError> {
    save_project_with_assets(path, project, &[])
}

/// Recover any interrupted manifest-last save while holding the project
/// writer lock. The returned count is the number of transaction journals
/// completed or rolled back.
pub fn recover_project_transactions(path: &Path) -> Result<usize, ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)
}

fn import_transaction_directory(manifest_path: &Path) -> PathBuf {
    asset_store_path(manifest_path).join("import-transactions")
}

fn import_transaction_path(manifest_path: &Path, transaction_id: Uuid) -> PathBuf {
    import_transaction_directory(manifest_path).join(format!("{transaction_id}.json"))
}

fn unix_time_ms() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
        .min(u128::from(u64::MAX)) as u64
}

fn valid_import_source_file_name(value: &str) -> bool {
    use std::path::Component;
    !value.trim().is_empty()
        && value != "."
        && value != ".."
        && !value.contains('/')
        && !value.contains(char::from(92))
        && matches!(
            Path::new(value).components().collect::<Vec<_>>().as_slice(),
            [Component::Normal(_)]
        )
}

fn validate_import_transaction_record(
    journal_path: &Path,
    record: &ImportTransactionRecord,
) -> Result<(), ProjectError> {
    if record.schema_version != 1
        || !valid_import_source_file_name(&record.source_file_name)
        || !is_sha256(&record.source_sha256)
        || record.source_byte_length == 0
        || record.source_byte_length > 512 * 1024 * 1024
        || record.created_at_unix_ms == 0
        || record.updated_at_unix_ms < record.created_at_unix_ms
        || record
            .detail
            .as_ref()
            .is_some_and(|detail| detail.len() > 4096)
    {
        return Err(ProjectError::InvalidProject(format!(
            "import transaction journal {} contains invalid metadata",
            journal_path.display()
        )));
    }
    let expected_name = format!("{}.json", record.transaction_id);
    if journal_path.file_name().and_then(|name| name.to_str()) != Some(expected_name.as_str()) {
        return Err(ProjectError::InvalidProject(format!(
            "import transaction journal {} has a mismatched filename",
            journal_path.display()
        )));
    }
    Ok(())
}

fn read_import_transactions_locked(
    manifest_path: &Path,
) -> Result<Vec<(PathBuf, ImportTransactionRecord)>, ProjectError> {
    let directory = import_transaction_directory(manifest_path);
    let entries = match fs::read_dir(&directory) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(source) => return Err(io_error(&directory, source)),
    };
    let mut records = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|source| io_error(&directory, source))?;
        let path = entry.path();
        if path.extension().and_then(|value| value.to_str()) != Some("json") {
            continue;
        }
        let metadata = fs::symlink_metadata(&path).map_err(|source| io_error(&path, source))?;
        if !metadata.is_file() || metadata.file_type().is_symlink() || metadata.len() > 64 * 1024 {
            return Err(ProjectError::InvalidProject(format!(
                "import transaction journal {} is not a small regular file",
                path.display()
            )));
        }
        let bytes = fs::read(&path).map_err(|source| io_error(&path, source))?;
        if bytes.len() as u64 != metadata.len() {
            return Err(ProjectError::InvalidProject(format!(
                "import transaction journal {} changed while being read",
                path.display()
            )));
        }
        let record: ImportTransactionRecord = serde_json::from_slice(&bytes)?;
        validate_import_transaction_record(&path, &record)?;
        if path.parent() != Some(directory.as_path()) {
            return Err(ProjectError::InvalidProject(
                "import transaction journal escaped its transaction directory".to_owned(),
            ));
        }
        records.push((path, record));
    }
    records.sort_by_key(|record| record.1.created_at_unix_ms);
    Ok(records)
}

fn write_import_transaction_atomic(
    path: &Path,
    record: &ImportTransactionRecord,
) -> Result<(), ProjectError> {
    let parent = path.parent().ok_or_else(|| {
        ProjectError::InvalidProject("import transaction journal has no parent".to_owned())
    })?;
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;
    validate_import_transaction_record(path, record)?;
    let bytes = serde_json::to_vec_pretty(record)?;
    if bytes.len() > 64 * 1024 {
        return Err(ProjectError::InvalidProject(
            "import transaction journal exceeds 64 KiB".to_owned(),
        ));
    }
    let mut temporary_name = path.as_os_str().to_owned();
    temporary_name.push(format!(".{}.tmp", Uuid::new_v4()));
    let temporary = PathBuf::from(temporary_name);
    let result = (|| -> Result<(), ProjectError> {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temporary)
            .map_err(|source| io_error(&temporary, source))?;
        file.write_all(&bytes)
            .map_err(|source| io_error(&temporary, source))?;
        file.sync_all()
            .map_err(|source| io_error(&temporary, source))?;
        fs::rename(&temporary, path).map_err(|source| io_error(path, source))?;
        sync_directory(parent)
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

fn import_stage_transition_is_valid(
    current: ImportTransactionStage,
    next: ImportTransactionStage,
) -> bool {
    use ImportTransactionStage as Stage;
    current == next
        || matches!(
            (current, next),
            (
                Stage::Preparing,
                Stage::Parsing | Stage::Failed | Stage::Cancelled | Stage::Interrupted,
            ) | (
                Stage::Parsing,
                Stage::AwaitingApproval | Stage::Failed | Stage::Cancelled | Stage::Interrupted,
            ) | (
                Stage::AwaitingApproval,
                Stage::AppliedUnsaved | Stage::Failed | Stage::Cancelled | Stage::Interrupted,
            ) | (
                Stage::AppliedUnsaved,
                Stage::Committed | Stage::Failed | Stage::Cancelled | Stage::Interrupted,
            ) | (
                Stage::Interrupted,
                Stage::Parsing | Stage::Failed | Stage::Cancelled,
            )
        )
}

/// Persist the exact source snapshot and create an independent import-progress
/// record. The record is synced before the content-addressed snapshot is
/// published, so a crash can leave a detectable incomplete import but cannot
/// leave an untracked parser snapshot.
pub fn begin_import_transaction(
    manifest_path: &Path,
    source_file_name: &str,
    source_snapshot: &AssetObject,
) -> Result<ImportTransactionRecord, ProjectError> {
    if !valid_import_source_file_name(source_file_name) {
        return Err(ProjectError::InvalidProject(
            "import source filename must be a basename".to_owned(),
        ));
    }
    let actual = sha256_hex(&source_snapshot.bytes);
    if !is_sha256(&source_snapshot.sha256) || actual != source_snapshot.sha256 {
        return Err(ProjectError::AssetHashMismatch {
            expected: source_snapshot.sha256.clone(),
            actual,
        });
    }
    if source_snapshot.bytes.is_empty() || source_snapshot.bytes.len() as u64 > 512 * 1024 * 1024 {
        return Err(ProjectError::InvalidProject(
            "import source snapshot is empty or exceeds 512 MiB".to_owned(),
        ));
    }

    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    recover_project_transactions_locked(manifest_path)?;
    let now = unix_time_ms().max(1);
    let record = ImportTransactionRecord {
        schema_version: 1,
        transaction_id: Uuid::new_v4(),
        source_file_name: source_file_name.to_owned(),
        source_sha256: source_snapshot.sha256.clone(),
        source_byte_length: source_snapshot.bytes.len() as u64,
        stage: ImportTransactionStage::Preparing,
        created_at_unix_ms: now,
        updated_at_unix_ms: now,
        detail: None,
    };
    let journal_path = import_transaction_path(manifest_path, record.transaction_id);
    write_import_transaction_atomic(&journal_path, &record)?;
    write_object(&asset_store_path(manifest_path), source_snapshot)?;
    let mut record = record;
    record.stage = ImportTransactionStage::Parsing;
    record.updated_at_unix_ms = unix_time_ms().max(record.updated_at_unix_ms);
    write_import_transaction_atomic(&journal_path, &record)?;
    Ok(record)
}

/// Update a durable import transaction after a parser or reconciliation state
/// transition. Invalid/terminal transitions are rejected.
pub fn update_import_transaction(
    manifest_path: &Path,
    transaction_id: Uuid,
    next_stage: ImportTransactionStage,
    detail: Option<String>,
) -> Result<ImportTransactionRecord, ProjectError> {
    if detail.as_ref().is_some_and(|text| text.len() > 4096) {
        return Err(ProjectError::InvalidProject(
            "import transaction detail exceeds 4096 bytes".to_owned(),
        ));
    }
    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    let path = import_transaction_path(manifest_path, transaction_id);
    let metadata = fs::symlink_metadata(&path).map_err(|source| io_error(&path, source))?;
    if !metadata.is_file() || metadata.file_type().is_symlink() || metadata.len() > 64 * 1024 {
        return Err(ProjectError::InvalidProject(
            "import transaction journal is not a regular bounded file".to_owned(),
        ));
    }
    let bytes = fs::read(&path).map_err(|source| io_error(&path, source))?;
    let mut record: ImportTransactionRecord = serde_json::from_slice(&bytes)?;
    validate_import_transaction_record(&path, &record)?;
    if !import_stage_transition_is_valid(record.stage, next_stage) {
        return Err(ProjectError::InvalidProject(format!(
            "invalid import transaction stage transition: {:?} -> {:?}",
            record.stage, next_stage
        )));
    }
    record.stage = next_stage;
    record.updated_at_unix_ms = unix_time_ms().max(record.updated_at_unix_ms);
    record.detail = detail;
    write_import_transaction_atomic(&path, &record)?;
    Ok(record)
}

/// Read and hash-verify the immutable source snapshot retained for a parser
/// transaction. The caller can use it to offer retry after an interrupted parse.
pub fn read_import_transaction_snapshot(
    manifest_path: &Path,
    transaction_id: Uuid,
) -> Result<AssetObject, ProjectError> {
    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    let path = import_transaction_path(manifest_path, transaction_id);
    let metadata = fs::symlink_metadata(&path).map_err(|source| io_error(&path, source))?;
    if !metadata.is_file() || metadata.file_type().is_symlink() || metadata.len() > 64 * 1024 {
        return Err(ProjectError::InvalidProject(
            "import transaction journal is not a regular bounded file".to_owned(),
        ));
    }
    let bytes = fs::read(&path).map_err(|source| io_error(&path, source))?;
    let record: ImportTransactionRecord = serde_json::from_slice(&bytes)?;
    validate_import_transaction_record(&path, &record)?;
    read_verified_object(
        &asset_store_path(manifest_path),
        &record.source_sha256,
        record.source_byte_length,
    )
}

/// Mark unfinished parser/review transactions as interrupted after process
/// restart. If an AppliedUnsaved source is already referenced by the committed
/// manifest, recovery recognizes it as committed instead of reporting a false
/// interrupted import.
pub fn recover_import_transactions(
    manifest_path: &Path,
) -> Result<Vec<ImportTransactionRecord>, ProjectError> {
    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    recover_project_transactions_locked(manifest_path)?;
    let referenced: HashSet<String> = if manifest_sha256_if_present(manifest_path)?.is_some() {
        project_object_references(&load_manifest_without_recovery(manifest_path)?)
            .into_iter()
            .map(|object| object.sha256)
            .collect()
    } else {
        HashSet::new()
    };
    let records = read_import_transactions_locked(manifest_path)?;
    let mut recovered = Vec::with_capacity(records.len());
    for (path, mut record) in records {
        let has_source_snapshot = match read_verified_object(
            &asset_store_path(manifest_path),
            &record.source_sha256,
            record.source_byte_length,
        ) {
            Ok(_) => true,
            Err(
                ProjectError::MissingAssetObject(_)
                | ProjectError::AssetHashMismatch { .. }
                | ProjectError::InvalidProject(_),
            ) => false,
            Err(error) => return Err(error),
        };
        let next_stage = if record.stage == ImportTransactionStage::AppliedUnsaved
            && referenced.contains(&record.source_sha256)
            && has_source_snapshot
        {
            Some(ImportTransactionStage::Committed)
        } else if matches!(
            record.stage,
            ImportTransactionStage::Preparing
                | ImportTransactionStage::Parsing
                | ImportTransactionStage::AwaitingApproval
                | ImportTransactionStage::AppliedUnsaved
        ) {
            Some(if has_source_snapshot {
                ImportTransactionStage::Interrupted
            } else {
                ImportTransactionStage::Failed
            })
        } else {
            None
        };
        if let Some(stage) = next_stage {
            record.stage = stage;
            record.updated_at_unix_ms = unix_time_ms().max(record.updated_at_unix_ms);
            record.detail = Some(match stage {
                ImportTransactionStage::Committed => {
                    "Import source is referenced by the committed project manifest.".to_owned()
                }
                ImportTransactionStage::Interrupted => {
                    "The application stopped before import approval was saved. The exact source snapshot is retained for retry.".to_owned()
                }
                _ => "The parser source snapshot is missing or failed integrity verification.".to_owned(),
            });
            write_import_transaction_atomic(&path, &record)?;
        }
        recovered.push(record);
    }
    Ok(recovered)
}

/// Finalize import transactions whose approved source snapshot is now
/// referenced by the committed manifest. Unlike restart recovery, this does
/// not change Preparing/Parsing/AwaitingApproval records while the application
/// is still running.
pub fn finalize_committed_import_transactions(
    manifest_path: &Path,
) -> Result<Vec<ImportTransactionRecord>, ProjectError> {
    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    recover_project_transactions_locked(manifest_path)?;
    let referenced: HashSet<String> = if manifest_sha256_if_present(manifest_path)?.is_some() {
        project_object_references(&load_manifest_without_recovery(manifest_path)?)
            .into_iter()
            .map(|object| object.sha256)
            .collect()
    } else {
        HashSet::new()
    };
    let records = read_import_transactions_locked(manifest_path)?;
    let mut committed = Vec::new();
    for (path, mut record) in records {
        if record.stage == ImportTransactionStage::AppliedUnsaved
            && referenced.contains(&record.source_sha256)
        {
            verify_object(
                &asset_store_path(manifest_path),
                &record.source_sha256,
                record.source_byte_length,
            )?;
            record.stage = ImportTransactionStage::Committed;
            record.updated_at_unix_ms = unix_time_ms().max(record.updated_at_unix_ms);
            record.detail =
                Some("Import source is referenced by the committed project manifest.".to_owned());
            write_import_transaction_atomic(&path, &record)?;
            committed.push(record);
        }
    }
    Ok(committed)
}

/// List import transaction records without changing their lifecycle state.
/// Use this for UI refreshes; call `recover_import_transactions` when opening a
/// project after a process restart.
pub fn list_import_transactions(
    manifest_path: &Path,
) -> Result<Vec<ImportTransactionRecord>, ProjectError> {
    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    Ok(read_import_transactions_locked(manifest_path)?
        .into_iter()
        .map(|(_, record)| record)
        .collect())
}

/// Remove a transaction record after the user has discarded it or after its
/// committed source is safely represented by the project manifest. The source
/// object is left for explicit, hash-verified sidecar collection.
pub fn remove_import_transaction(
    manifest_path: &Path,
    transaction_id: Uuid,
) -> Result<(), ProjectError> {
    let _lock = ProjectWriteLock::acquire(manifest_path)?;
    let path = import_transaction_path(manifest_path, transaction_id);
    match fs::remove_file(&path) {
        Ok(()) => {}
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(source) => return Err(io_error(&path, source)),
    }
    if let Some(parent) = path.parent() {
        sync_directory(parent)?;
    }
    Ok(())
}

/// Load one referenced geometry mesh object from the project's content-addressed
/// sidecar. The project lock is held for lookup and read, the asset ID must be
/// present in the current manifest, and the returned bytes are re-hashed before
/// they are exposed to a renderer or other consumer. This is intentionally
/// lazy: opening a large project does not require loading every mesh into RAM.
pub fn load_project_geometry_mesh(
    path: &Path,
    asset_id: Uuid,
) -> Result<(GeometryAsset, AssetObject), ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let project = load_manifest_without_recovery(path)?;
    validate_project(&project)?;

    let asset = project
        .geometry_assets
        .iter()
        .find(|asset| asset.id == asset_id)
        .cloned()
        .ok_or(ProjectError::GeometryAssetNotFound(asset_id))?;
    let object = read_verified_object(
        &asset_store_path(path),
        &asset.mesh_sha256,
        asset.mesh_byte_length,
    )?;
    Ok((asset, object))
}

/// Lazily load and verify a native BREP object referenced by a geometry asset.
/// The serialized BREP is kept separate from the display mesh and is never
/// silently reconstructed from tessellation when absent.
pub fn load_project_geometry_brep(
    path: &Path,
    asset_id: Uuid,
) -> Result<(GeometryAsset, AssetObject), ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let project = load_manifest_without_recovery(path)?;
    validate_project(&project)?;
    let asset = project
        .geometry_assets
        .iter()
        .find(|asset| asset.id == asset_id)
        .cloned()
        .ok_or(ProjectError::GeometryAssetNotFound(asset_id))?;
    let (digest, byte_length) = match (&asset.brep_sha256, asset.brep_byte_length) {
        (Some(digest), Some(byte_length)) => (digest, byte_length),
        _ => return Err(ProjectError::GeometryBrepNotFound(asset_id)),
    };
    let object = read_verified_object(&asset_store_path(path), digest, byte_length)?;
    Ok((asset, object))
}

/// Load one generated geometry mesh object from the project's content-addressed sidecar.
pub fn load_project_generated_geometry_mesh(
    path: &Path,
    asset_id: Uuid,
) -> Result<(GeneratedGeometryAsset, AssetObject), ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let project = load_manifest_without_recovery(path)?;
    validate_project(&project)?;
    let asset = project
        .generated_geometry_assets
        .iter()
        .find(|asset| asset.id == asset_id)
        .cloned()
        .ok_or(ProjectError::GeometryAssetNotFound(asset_id))?;
    let object = read_verified_object(
        &asset_store_path(path),
        &asset.mesh_sha256,
        asset.mesh_byte_length,
    )?;
    Ok((asset, object))
}

/// Load and verify a generated native BREP without reconstructing it from a mesh.
pub fn load_project_generated_geometry_brep(
    path: &Path,
    asset_id: Uuid,
) -> Result<(GeneratedGeometryAsset, AssetObject), ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let project = load_manifest_without_recovery(path)?;
    validate_project(&project)?;
    let asset = project
        .generated_geometry_assets
        .iter()
        .find(|asset| asset.id == asset_id)
        .cloned()
        .ok_or(ProjectError::GeometryAssetNotFound(asset_id))?;
    let (digest, byte_length) = match (&asset.brep_sha256, asset.brep_byte_length) {
        (Some(digest), Some(byte_length)) => (digest, byte_length),
        _ => return Err(ProjectError::GeometryBrepNotFound(asset_id)),
    };
    let object = read_verified_object(&asset_store_path(path), digest, byte_length)?;
    Ok((asset, object))
}

/// Load and verify a project while excluding concurrent writers. Incomplete
/// transactions are resolved before the manifest is exposed to the caller.
/// Inspect the target manifest under lock and return the state a later
/// optimistic save must still observe.
pub fn manifest_expectation(path: &Path) -> Result<ManifestExpectation, ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    Ok(match manifest_sha256_if_present(path)? {
        Some(digest) => ManifestExpectation::Sha256(digest),
        None => ManifestExpectation::Missing,
    })
}

/// Load and verify a project plus the exact manifest fingerprint from the same
/// locked read. The fingerprint is the optimistic-concurrency token for saves.
pub fn load_project_with_fingerprint(
    path: &Path,
) -> Result<(ProjectDocument, String), ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let metadata = fs::metadata(path).map_err(|source| io_error(path, source))?;
    if metadata.len() > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB".to_owned(),
        ));
    }
    let contents = fs::read(path).map_err(|source| io_error(path, source))?;
    if contents.len() as u64 != metadata.len() {
        return Err(ProjectError::InvalidProject(
            "manifest changed while it was being loaded".to_owned(),
        ));
    }
    let fingerprint = sha256_hex(&contents);
    let text = std::str::from_utf8(&contents).map_err(|error| {
        ProjectError::InvalidProject(format!("project manifest is not UTF-8: {error}"))
    })?;
    let project = deserialize_project(text)?;
    verify_project_objects(path, &project)?;
    Ok((project, fingerprint))
}

#[derive(Debug)]
pub struct VerifiedMeshSnapshot {
    pub vertex_count: u64,
    pub index_count: u64,
    pub object: AssetObject,
}

/// Read explicitly selected meshes from one saved document version under the
/// project lock. Validate all selections and their total byte budget before
/// loading any sidecar bytes. This returns objects in the supplied ID order.
pub fn load_selected_mesh_snapshot(
    path: &Path,
    expected_manifest_sha256: &str,
    asset_ids: &[Uuid],
    max_bytes: u64,
) -> Result<Vec<VerifiedMeshSnapshot>, ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let check_manifest = || {
        let actual = manifest_sha256_if_present(path)?;
        if actual.as_deref() != Some(expected_manifest_sha256) {
            return Err(ProjectError::ExternalModification {
                expected: Some(expected_manifest_sha256.to_owned()),
                actual,
            });
        }
        Ok(())
    };
    check_manifest()?;
    let project = load_manifest_without_recovery(path)?;
    validate_project(&project)?;
    let assets: HashMap<_, _> = project
        .geometry_assets
        .iter()
        .map(|a| {
            (
                a.id,
                (
                    &a.mesh_sha256,
                    a.mesh_byte_length,
                    a.vertex_count,
                    a.index_count,
                ),
            )
        })
        .chain(project.generated_geometry_assets.iter().map(|a| {
            (
                a.id,
                (
                    &a.mesh_sha256,
                    a.mesh_byte_length,
                    a.vertex_count,
                    a.index_count,
                ),
            )
        }))
        .collect();
    let mut total = 0_u64;
    let mut seen = HashSet::new();
    let mut selection = Vec::new();
    for id in asset_ids {
        if !seen.insert(id) {
            return Err(ProjectError::InvalidProject(format!(
                "duplicate selected mesh {id}"
            )));
        }
        let &(digest, bytes, vertices, indices) = assets
            .get(id)
            .ok_or(ProjectError::GeometryAssetNotFound(*id))?;
        total = total
            .checked_add(bytes)
            .filter(|total| *total <= max_bytes)
            .ok_or(ProjectError::MeshSnapshotLimit {
                limit_bytes: max_bytes,
            })?;
        selection.push((digest, bytes, vertices, indices));
    }
    let store = asset_store_path(path);
    let result = selection
        .into_iter()
        .map(|(digest, bytes, vertex_count, index_count)| {
            let object = read_verified_object(&store, digest, bytes)?;
            Ok(VerifiedMeshSnapshot {
                vertex_count,
                index_count,
                object,
            })
        })
        .collect::<Result<Vec<_>, ProjectError>>()?;
    check_manifest()?;
    Ok(result)
}

/// Load and verify a project while excluding concurrent writers.
pub fn load_project(path: &Path) -> Result<ProjectDocument, ProjectError> {
    load_project_with_fingerprint(path).map(|(project, _)| project)
}

/// Delete only well-formed, hash-verified sidecar objects that are not
/// referenced by the current manifest or any outstanding transaction journal.
/// Malformed files, temporary files, mismatching objects and unknown directory
/// entries are deliberately retained.
pub fn collect_unreferenced_project_assets(
    path: &Path,
) -> Result<AssetCollectionReport, ProjectError> {
    let _lock = ProjectWriteLock::acquire(path)?;
    recover_project_transactions_locked(path)?;
    let project = load_manifest_without_recovery(path)?;
    verify_project_objects(path, &project)?;

    let mut protected: HashSet<String> = project_object_references(&project)
        .into_iter()
        .map(|object| object.sha256)
        .collect();
    for (_, journal) in read_transaction_journals(path)? {
        protected.extend(
            journal
                .protected_objects
                .into_iter()
                .map(|object| object.sha256),
        );
    }
    // Parser snapshots are not yet referenced by the committed manifest while
    // an import is running or awaiting approval. Keep them until their import
    // transaction is explicitly removed.
    for (_, transaction) in read_import_transactions_locked(path)? {
        protected.insert(transaction.source_sha256);
    }

    let sha_root = asset_store_path(path).join("sha256");
    let shards = match fs::read_dir(&sha_root) {
        Ok(shards) => shards,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            return Ok(AssetCollectionReport::default());
        }
        Err(source) => return Err(io_error(&sha_root, source)),
    };
    let mut report = AssetCollectionReport::default();
    for shard in shards {
        let shard = shard.map_err(|source| io_error(&sha_root, source))?;
        let shard_path = shard.path();
        let shard_name = shard.file_name();
        let Some(shard_name) = shard_name.to_str() else {
            continue;
        };
        if shard_name.len() != 2
            || !shard_name
                .as_bytes()
                .iter()
                .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(byte))
        {
            continue;
        }
        let metadata =
            fs::symlink_metadata(&shard_path).map_err(|source| io_error(&shard_path, source))?;
        if !metadata.is_dir() {
            continue;
        }
        let files = fs::read_dir(&shard_path).map_err(|source| io_error(&shard_path, source))?;
        let mut removed_from_shard = false;
        for entry in files {
            let entry = entry.map_err(|source| io_error(&shard_path, source))?;
            let object_path = entry.path();
            let Some(digest) = entry.file_name().to_str().map(str::to_owned) else {
                continue;
            };
            if !is_sha256(&digest) || !digest.starts_with(shard_name) || protected.contains(&digest)
            {
                continue;
            }
            let metadata = fs::symlink_metadata(&object_path)
                .map_err(|source| io_error(&object_path, source))?;
            if !metadata.is_file() || metadata.file_type().is_symlink() {
                continue;
            }
            let (actual, byte_length) = sha256_file(&object_path)?;
            if actual != digest || byte_length != metadata.len() {
                continue;
            }
            fs::remove_file(&object_path).map_err(|source| io_error(&object_path, source))?;
            report.objects_removed += 1;
            report.bytes_removed = report.bytes_removed.saturating_add(metadata.len());
            removed_from_shard = true;
        }
        if removed_from_shard {
            sync_directory(&shard_path)?;
            let _ = fs::remove_dir(&shard_path);
        }
    }
    sync_directory(&sha_root)?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, AssemblyJoint, Component, GeometryAsset, GeometryCylindricalFeature,
        GeometryFormat, JointType, LengthUnit, ReferenceFrame, UpAxis,
    };

    fn temp_path() -> PathBuf {
        std::env::temp_dir().join(format!("mechalab-{}.json", Uuid::new_v4()))
    }

    fn remove_brep_fields_from_legacy_manifest(value: &mut Value) {
        if let Some(assets) = value
            .get_mut("geometry_assets")
            .and_then(Value::as_array_mut)
        {
            for asset in assets {
                if let Some(object) = asset.as_object_mut() {
                    for field in [
                        "brep_sha256",
                        "brep_byte_length",
                        "brep_format",
                        "brep_kernel_id",
                        "brep_kernel_version",
                    ] {
                        object.remove(field);
                    }
                }
            }
        }
    }

    fn cleanup_project(path: &Path) {
        let _ = fs::remove_file(path);
        let _ = fs::remove_file(project_lock_path(path));
        let _ = fs::remove_dir_all(asset_store_path(path));
    }

    fn asset_fixture() -> (GeometryAsset, Vec<AssetObject>) {
        let source = AssetObject::from_bytes(b"source-data".to_vec());
        let mesh = AssetObject::from_bytes(b"mesh-data".to_vec());
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Part".into(),
            source_file_name: "part.obj".into(),
            source_format: GeometryFormat::Obj,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            brep_sha256: None,
            brep_byte_length: None,
            brep_format: None,
            brep_kernel_id: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".into(),
            importer_version: "0.1.0".into(),
            warnings: vec![],
            face_appearances: vec![],
            cylindrical_features: vec![GeometryCylindricalFeature {
                source_id: "face:1".to_owned(),
                axis_origin_m: [0.0, 0.0, 0.01],
                axis_direction: [0.0, 0.0, 1.0],
                radius_m: 0.005,
                axial_extent_m: [0.0, 0.02],
            }],
        };
        (asset, vec![source, mesh])
    }

    #[test]
    fn v1_migration_preserves_ids_and_reaches_current_schema() {
        let project_id = Uuid::new_v4();
        let component_id = Uuid::new_v4();
        let json = format!(
            r#"{{"format":"mechalab-project","schema_version":1,"project_id":"{project_id}","name":"Legacy","created_at_unix_ms":1,"components":[{{"id":"{component_id}","name":"Base","kind":"placeholder","transform":{{"position_m":[0,0,0],"rotation_xyzw":[0,0,0,1],"scale":[1,1,1]}}}}]}}"#
        );
        let project = deserialize_project(&json).expect("migrate v1");
        assert_eq!(project.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(project.project_id, project_id);
        assert_eq!(project.components[0].id, component_id);
        assert_eq!(project.components[0].parent_component_id, None);
        assert!(project.bodies.is_empty());
        assert!(project.geometry_assets.is_empty());
        assert!(project.import_lineages.is_empty());
    }

    #[test]
    fn v2_migration_reaches_current_schema_and_preserves_existing_records() {
        let project_id = Uuid::new_v4();
        let component_id = Uuid::new_v4();
        let json = format!(
            r#"{{"format":"mechalab-project","schema_version":2,"project_id":"{project_id}","name":"V2","created_at_unix_ms":1,"components":[{{"id":"{component_id}","name":"Base","kind":"placeholder","transform":{{"position_m":[0,0,0],"rotation_xyzw":[0,0,0,1],"scale":[1,1,1]}},"geometry_asset_id":null}}],"geometry_assets":[],"bodies":[],"reference_frames":[],"joints":[]}}"#
        );
        let project = deserialize_project(&json).expect("migrate v2");
        assert_eq!(project.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(project.project_id, project_id);
        assert_eq!(project.components[0].id, component_id);
        assert_eq!(project.components[0].parent_component_id, None);
        assert!(project.import_lineages.is_empty());
    }

    #[test]
    fn v3_migration_adds_root_parent_references_and_reaches_current_schema() {
        let project_id = Uuid::new_v4();
        let component_id = Uuid::new_v4();
        let json = format!(
            r#"{{"format":"mechalab-project","schema_version":3,"project_id":"{project_id}","name":"V3","created_at_unix_ms":1,"components":[{{"id":"{component_id}","name":"Base","kind":"placeholder","transform":{{"position_m":[0,0,0],"rotation_xyzw":[0,0,0,1],"scale":[1,1,1]}},"geometry_asset_id":null}}],"geometry_assets":[],"bodies":[],"reference_frames":[],"joints":[],"import_lineages":[]}}"#
        );
        let project = deserialize_project(&json).expect("migrate v3");
        assert_eq!(project.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(project.project_id, project_id);
        assert_eq!(project.components[0].id, component_id);
        assert_eq!(project.components[0].parent_component_id, None);
    }

    #[test]
    fn v4_migration_adds_empty_source_file_unit_metadata() {
        let project_id = Uuid::new_v4();
        let json = format!(
            r#"{{"format":"mechalab-project","schema_version":4,"project_id":"{project_id}","name":"V4","created_at_unix_ms":1,"components":[],"geometry_assets":[],"bodies":[],"reference_frames":[],"joints":[],"import_lineages":[{{"id":"00000000-0000-4000-8000-000000000001","name":"Legacy import","source_file_name":"legacy.step","source_format":"step","source_sha256":"{}","source_byte_length":10,"source_unit":"millimeter","source_up_axis":"z","source_document_id":null,"importer":"legacy","importer_version":"1","identity_namespace":"snapshot","identity_contract_version":"1","identity_stability":"snapshot_scoped","snapshot_complete":false,"approved_revision":1,"approved_at_unix_ms":1,"mappings":[]}}]}}"#,
            "a".repeat(64)
        );
        let project = deserialize_project(&json).expect("migrate schema v4");
        assert_eq!(project.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(project.import_lineages.len(), 1);
        assert!(
            project.import_lineages[0]
                .source_file_length_units
                .is_empty()
        );
        validate_project(&project).expect("migrated schema v8 project validates");
    }

    fn remove_schema_v14_v15_fields(value: &mut Value) {
        let object = value.as_object_mut().expect("legacy project object");
        object.remove("generated_geometry_provenance");
        object.remove("generated_geometry_assets");
    }

    #[test]
    fn v13_migration_preserves_imported_asset_identity_and_hashes() {
        let (asset, _) = asset_fixture();
        let asset_id = asset.id;
        let source_hash = asset.source_sha256.clone();
        let mesh_hash = asset.mesh_sha256.clone();
        let mut project = ProjectDocument::new("Legacy schema v13 asset");
        project.components.push(Component::imported_part(
            "Imported part",
            asset_id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset);

        let mut value = serde_json::to_value(&project).expect("serialize v13 fixture");
        value["schema_version"] = Value::from(13);
        remove_schema_v14_v15_fields(&mut value);
        let migrated =
            deserialize_project(&serde_json::to_string(&value).expect("encode v13 manifest"))
                .expect("migrate v13");

        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(migrated.geometry_assets[0].id, asset_id);
        assert_eq!(migrated.geometry_assets[0].source_sha256, source_hash);
        assert_eq!(migrated.geometry_assets[0].mesh_sha256, mesh_hash);
        assert!(migrated.generated_geometry_provenance.is_empty());
        validate_project(&migrated).expect("migrated imported asset remains valid");
    }

    #[test]
    fn schema_v14_migrates_to_separate_generated_asset_collection() {
        let project = ProjectDocument::new("Generated geometry migration");
        let mut legacy = serde_json::to_value(&project).expect("serialize current project");
        legacy["schema_version"] = Value::from(14);
        legacy
            .as_object_mut()
            .expect("project object")
            .remove("generated_geometry_assets");

        let migrated = deserialize_project(
            &serde_json::to_string(&legacy).expect("encode schema-v14 project"),
        )
        .expect("migrate schema v14");

        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert!(migrated.generated_geometry_assets.is_empty());
        assert!(migrated.generated_geometry_provenance.is_empty());
    }

    #[test]
    fn generated_asset_serialization_has_no_import_only_metadata() {
        let asset = GeneratedGeometryAsset {
            id: Uuid::new_v4(),
            name: "Extrude result".to_owned(),
            mesh_sha256: "a".repeat(64),
            mesh_byte_length: 96,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 8,
            index_count: 36,
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let value = serde_json::to_value(&asset).expect("serialize generated asset");
        assert!(value.get("source_file_name").is_none());
        assert!(value.get("source_sha256").is_none());
        assert!(value.get("importer").is_none());
        let decoded: GeneratedGeometryAsset =
            serde_json::from_value(value).expect("deserialize generated asset");
        assert_eq!(decoded, asset);
    }

    #[test]
    fn generated_geometry_mesh_and_brep_roundtrip_through_sidecar_store() {
        let mesh = AssetObject::from_bytes(b"generated-mesh-payload".to_vec());
        let brep = AssetObject::from_bytes(b"generated-native-brep".to_vec());
        let asset = GeneratedGeometryAsset {
            id: Uuid::new_v4(),
            name: "Generated plate".to_owned(),
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            brep_sha256: Some(brep.sha256.clone()),
            brep_byte_length: Some(brep.bytes.len() as u64),
            brep_kernel_id: Some("truck".to_owned()),
            brep_format: Some("truck-solid-json-v1".to_owned()),
            brep_kernel_version: Some("truck-test".to_owned()),
            vertex_count: 3,
            index_count: 3,
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let mut project = ProjectDocument::new("Generated asset sidecar");
        project.components.push(Component::imported_part(
            "Generated part",
            asset.id,
            Transform::identity(),
        ));
        project.generated_geometry_assets.push(asset.clone());

        let path = temp_path();
        let (imported, mut objects) = asset_fixture();
        project.components.push(Component::imported_part(
            "Imported part",
            imported.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(imported.clone());
        objects.extend([mesh.clone(), brep.clone()]);
        save_project_with_assets(&path, &project, &objects).expect("save mixed sidecar objects");
        let reopened = load_project(&path).expect("reopen mixed project");
        assert_eq!(reopened.components, project.components);
        assert_eq!(reopened.geometry_assets, project.geometry_assets);
        assert_eq!(
            reopened.generated_geometry_assets,
            project.generated_geometry_assets
        );
        let (loaded, _) = load_project_geometry_mesh(&path, imported.id).unwrap();
        assert_eq!(loaded, imported);
        assert!(load_project_geometry_mesh(&path, asset.id).is_err());
        assert!(load_project_generated_geometry_mesh(&path, imported.id).is_err());
        let (loaded_asset, loaded_mesh) = load_project_generated_geometry_mesh(&path, asset.id)
            .expect("load generated display mesh");
        assert_eq!(loaded_asset, asset);
        assert_eq!(loaded_mesh.sha256, mesh.sha256);
        assert_eq!(loaded_mesh.bytes, mesh.bytes);

        let (loaded_asset, loaded_brep) = load_project_generated_geometry_brep(&path, asset.id)
            .expect("load generated native BREP");
        assert_eq!(loaded_asset, asset);
        assert_eq!(loaded_brep.sha256, brep.sha256);
        assert_eq!(loaded_brep.bytes, brep.bytes);
        cleanup_project(&path);
    }

    #[test]
    fn geometry_asset_rejects_invalid_or_duplicate_cylindrical_features() {
        let (asset, _) = asset_fixture();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let mut project = ProjectDocument::new("Cylindrical feature validation");
        project.components.push(component);
        project.geometry_assets.push(asset.clone());
        validate_project(&project).expect("valid analytic feature should validate");

        project.geometry_assets[0].cylindrical_features[0].radius_m = 0.0;
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid or duplicate cylindrical feature")
        ));

        project.geometry_assets[0].cylindrical_features[0].radius_m = 0.005;
        let duplicate = project.geometry_assets[0].cylindrical_features[0].clone();
        project.geometry_assets[0]
            .cylindrical_features
            .push(duplicate);
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid or duplicate cylindrical feature")
        ));
    }

    #[test]
    fn geometry_asset_rejects_invalid_or_overlapping_face_appearance_ranges() {
        let (mut asset, _) = asset_fixture();
        asset.face_appearances = vec![mecha_domain::GeometryFaceAppearance {
            source_id: "face:1".to_owned(),
            first_index: 0,
            index_count: 3,
            base_color_srgba: [1.0, 0.0, 0.0, 1.0],
        }];
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let mut project = ProjectDocument::new("Face appearance validation");
        project.components.push(component);
        project.geometry_assets.push(asset);
        validate_project(&project).expect("valid face appearance range should validate");

        project.geometry_assets[0].face_appearances[0].base_color_srgba[1] = f32::NAN;
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid, overlapping, or duplicate face appearance")
        ));

        project.geometry_assets[0].face_appearances[0].base_color_srgba = [1.0, 0.0, 0.0, 1.0];
        project.geometry_assets[0].face_appearances[0].first_index = 1;
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid, overlapping, or duplicate face appearance")
        ));

        project.geometry_assets[0].face_appearances[0].first_index = 0;
        project.geometry_assets[0]
            .face_appearances
            .push(mecha_domain::GeometryFaceAppearance {
                source_id: "face:2".to_owned(),
                first_index: 0,
                index_count: 3,
                base_color_srgba: [0.0, 1.0, 0.0, 1.0],
            });
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid, overlapping, or duplicate face appearance")
        ));
    }

    #[test]
    fn v7_migration_adds_empty_face_appearances_without_changing_asset_identity() {
        let (asset, _) = asset_fixture();
        let asset_id = asset.id;
        let source_hash = asset.source_sha256.clone();
        let mesh_hash = asset.mesh_sha256.clone();
        let mut project = ProjectDocument::new("Legacy schema v7 asset");
        let component = Component::imported_part("Legacy part", asset_id, Transform::identity());
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.schema_version = 7;

        let mut value = serde_json::to_value(&project).expect("serialize schema-v7 fixture");
        value["schema_version"] = Value::from(7);
        remove_schema_v14_v15_fields(&mut value);
        value
            .as_object_mut()
            .expect("schema-v7 project object")
            .remove("sketches");
        value
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        remove_brep_fields_from_legacy_manifest(&mut value);
        let assets = value["geometry_assets"]
            .as_array_mut()
            .expect("geometry asset array");
        for asset in assets {
            asset
                .as_object_mut()
                .expect("geometry asset object")
                .remove("face_appearances");
        }

        let contents = serde_json::to_string(&value).expect("encode schema-v7 manifest");
        let migrated = deserialize_project(&contents).expect("migrate schema v7");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(migrated.geometry_assets[0].id, asset_id);
        assert_eq!(migrated.geometry_assets[0].source_sha256, source_hash);
        assert_eq!(migrated.geometry_assets[0].mesh_sha256, mesh_hash);
        assert!(
            migrated.geometry_assets[0].face_appearances.is_empty(),
            "schema-v7 migration must not invent source face styles"
        );
        validate_project(&migrated).expect("migrated schema-v9 project validates");
    }

    #[test]
    fn v7_migration_rejects_schema_v8_face_appearance_fields() {
        let (asset, _) = asset_fixture();
        let mut project = ProjectDocument::new("Invalid schema v7");
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.schema_version = 7;

        let mut value = serde_json::to_value(&project).expect("encode fixture");
        remove_schema_v14_v15_fields(&mut value);
        value
            .as_object_mut()
            .expect("schema-v7 project object")
            .remove("sketches");
        value
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        remove_brep_fields_from_legacy_manifest(&mut value);
        let contents = serde_json::to_string(&value).expect("encode schema-v7 fixture");
        assert!(matches!(
            deserialize_project(&contents),
            Err(ProjectError::InvalidProject(message))
                if message.contains("schema v7 geometry asset contains an unknown field")
        ));
    }

    #[test]
    fn v6_migration_adds_empty_analytic_features_without_changing_asset_identity() {
        let (asset, _) = asset_fixture();
        let asset_id = asset.id;
        let mut project = ProjectDocument::new("Legacy schema v6 asset");
        let component = Component::imported_part("Legacy part", asset_id, Transform::identity());
        let component_id = component.id;
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.schema_version = 6;

        let mut value = serde_json::to_value(&project).expect("serialize schema-v6 fixture");
        value["schema_version"] = Value::from(6);
        remove_schema_v14_v15_fields(&mut value);
        value
            .as_object_mut()
            .expect("schema-v6 project object")
            .remove("sketches");
        value
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        remove_brep_fields_from_legacy_manifest(&mut value);
        let assets = value["geometry_assets"]
            .as_array_mut()
            .expect("geometry asset array");
        for asset in assets {
            let asset = asset.as_object_mut().expect("geometry asset object");
            asset.remove("cylindrical_features");
            asset.remove("face_appearances");
        }

        let contents = serde_json::to_string(&value).expect("encode schema-v6 manifest");
        let migrated = deserialize_project(&contents).expect("migrate schema v6");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(migrated.project_id, project.project_id);
        assert_eq!(migrated.components[0].id, component_id);
        assert_eq!(migrated.components[0].geometry_asset_id, Some(asset_id));
        assert_eq!(migrated.geometry_assets[0].id, asset_id);
        assert!(
            migrated.geometry_assets[0].cylindrical_features.is_empty(),
            "legacy schema v6 migration must not invent analytic feature metadata"
        );
        validate_project(&migrated).expect("migrated schema-v7 project validates");
    }

    #[test]
    fn v6_migration_rejects_schema_v7_feature_fields_in_legacy_manifests() {
        let (asset, _) = asset_fixture();
        let mut project = ProjectDocument::new("Invalid schema v6");
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.schema_version = 6;

        let mut value = serde_json::to_value(&project).expect("encode fixture");
        remove_schema_v14_v15_fields(&mut value);
        value
            .as_object_mut()
            .expect("schema-v6 project object")
            .remove("sketches");
        value
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        remove_brep_fields_from_legacy_manifest(&mut value);
        let contents = serde_json::to_string(&value).expect("encode schema-v6 fixture");
        assert!(matches!(
            deserialize_project(&contents),
            Err(ProjectError::InvalidProject(message))
                if message.contains("schema-v7 cylindrical feature metadata")
        ));
    }

    #[test]
    fn persistent_extrude_feature_roundtrips_and_up_to_date_requires_native_brep() {
        use mecha_domain::{
            ExtrudeFeature, ExtrudeFeatureState, GeneratedGeometryProvenance, Sketch, SketchEntity,
            SketchGeometry,
        };

        let (import_asset, mut objects) = asset_fixture();
        let mut asset = GeneratedGeometryAsset {
            id: import_asset.id,
            name: "Persistent plate result".to_owned(),
            mesh_sha256: import_asset.mesh_sha256.clone(),
            mesh_byte_length: import_asset.mesh_byte_length,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: import_asset.vertex_count,
            index_count: import_asset.index_count,
            face_appearances: import_asset.face_appearances.clone(),
            cylindrical_features: import_asset.cylindrical_features.clone(),
        };
        let mut sketch = Sketch::new("Feature profile", None);
        let points = [[0.0, 0.0], [0.03, 0.0], [0.03, 0.02], [0.0, 0.02]];
        for (start_m, end_m) in points
            .iter()
            .copied()
            .zip(points.iter().copied().cycle().skip(1))
            .take(points.len())
        {
            sketch
                .entities
                .push(SketchEntity::new(SketchGeometry::LineSegment {
                    start_m,
                    end_m,
                }));
        }
        let profile_ids = sketch
            .entities
            .iter()
            .map(|entity| entity.id)
            .collect::<Vec<_>>();
        let mut feature = ExtrudeFeature::new(
            "Persistent plate",
            sketch.id,
            None,
            profile_ids,
            "a".repeat(64),
            0.01,
        );
        feature.state = ExtrudeFeatureState::UpToDate;
        feature.result_geometry_asset_id = Some(asset.id);
        feature.input_fingerprint_sha256 = Some("b".repeat(64));
        feature.evaluator_version = Some("mechalab-occt-prism-v1".to_owned());

        let mut project = ProjectDocument::new("Feature persistence");
        project.sketches.push(sketch);
        project.generated_geometry_assets.push(asset.clone());
        project.extrude_features.push(feature.clone());

        assert!(
            validate_project(&project).is_err(),
            "an up-to-date feature must not point at a mesh-only asset"
        );

        let brep = AssetObject::from_bytes(b"native-brep-fixture".to_vec());
        objects.push(brep.clone());
        asset.brep_sha256 = Some(brep.sha256);
        asset.brep_byte_length = Some(brep.bytes.len() as u64);
        asset.brep_format = Some("occt-brep-v1".to_owned());
        asset.brep_kernel_id = Some("occt".to_owned());
        asset.brep_kernel_version = Some("OCCT-test".to_owned());
        project.generated_geometry_assets[0] = asset.clone();
        project
            .generated_geometry_provenance
            .push(GeneratedGeometryProvenance {
                geometry_asset_id: asset.id,
                feature_id: feature.id,
                input_fingerprint_sha256: "b".repeat(64),
                evaluator_version: "mechalab-occt-prism-v1".to_owned(),
                upstream_geometry_asset_id: None,
                upstream_feature_id: None,
            });
        validate_project(&project).expect("feature with a native BREP result validates");

        let encoded = serde_json::to_string(&project).expect("serialize feature document");
        let decoded = deserialize_project(&encoded).expect("reload feature document");
        assert_eq!(decoded.extrude_features, vec![feature.clone()]);
        assert_eq!(decoded.sketches.len(), 1);

        let path = temp_path();
        save_project_with_assets(&path, &project, &objects)
            .expect("persist feature document and its native result");
        let reopened = load_project(&path).expect("reopen feature document");
        assert_eq!(reopened.extrude_features, vec![feature]);
        cleanup_project(&path);
    }

    #[test]
    fn schema_v12_requires_the_extrude_feature_history_field() {
        let mut value = serde_json::to_value(ProjectDocument::new("Missing feature history"))
            .expect("serialize current project");
        value
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        assert!(
            deserialize_project(&value.to_string()).is_err(),
            "schema v12 must not silently invent a missing feature-history field"
        );
    }

    #[test]
    fn schema_v11_migrates_occt_brep_metadata_to_backend_neutral_identity() {
        let (mut asset, _) = asset_fixture();
        let brep = AssetObject::from_bytes(b"legacy occt brep".to_vec());
        asset.brep_sha256 = Some(brep.sha256);
        asset.brep_byte_length = Some(brep.bytes.len() as u64);
        asset.brep_format = Some("occt-brep-v1".to_owned());
        asset.brep_kernel_version = Some("OCCT-legacy".to_owned());
        let mut project = ProjectDocument::new("Legacy schema eleven");
        project.components.push(Component::imported_part(
            "Part",
            asset.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset);
        let mut legacy = serde_json::to_value(project).expect("serialize project");
        legacy["schema_version"] = Value::from(11);
        remove_schema_v14_v15_fields(&mut legacy);
        for asset in legacy["geometry_assets"].as_array_mut().unwrap() {
            asset.as_object_mut().unwrap().remove("brep_kernel_id");
        }
        let migrated = deserialize_project(&legacy.to_string()).expect("migrate schema v11");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(
            migrated.geometry_assets[0].brep_kernel_id.as_deref(),
            Some("occt")
        );
        assert_eq!(
            migrated.geometry_assets[0].brep_format.as_deref(),
            Some("occt-brep-v1")
        );
    }

    #[test]
    fn schema_v10_migrates_to_v12_with_empty_extrude_history() {
        let mut legacy = serde_json::to_value(ProjectDocument::new("Legacy schema ten"))
            .expect("serialize current project");
        legacy["schema_version"] = Value::from(10);
        remove_schema_v14_v15_fields(&mut legacy);
        legacy
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        for asset in legacy["geometry_assets"].as_array_mut().unwrap() {
            asset.as_object_mut().unwrap().remove("brep_kernel_id");
        }
        let migrated = deserialize_project(&legacy.to_string()).expect("migrate schema v10");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert!(migrated.extrude_features.is_empty());
    }

    #[test]
    fn schema_v9_migrates_geometry_assets_without_inventing_native_brep() {
        let (asset, _) = asset_fixture();
        let mut project = ProjectDocument::new("Legacy schema nine");
        project.components.push(Component::imported_part(
            "Part",
            asset.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset);
        let mut legacy = serde_json::to_value(project).expect("serialize current project");
        legacy["schema_version"] = Value::from(9);
        remove_schema_v14_v15_fields(&mut legacy);
        legacy
            .as_object_mut()
            .expect("schema-v9 project object")
            .remove("extrude_features");
        let asset = legacy["geometry_assets"][0]
            .as_object_mut()
            .expect("asset object");
        for field in [
            "brep_sha256",
            "brep_byte_length",
            "brep_format",
            "brep_kernel_id",
            "brep_kernel_version",
        ] {
            asset.remove(field);
        }
        let migrated = deserialize_project(&legacy.to_string()).expect("migrate schema v9");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert!(migrated.geometry_assets[0].brep_sha256.is_none());
        assert!(migrated.geometry_assets[0].brep_byte_length.is_none());
    }

    #[test]
    fn v2_unknown_field_is_rejected() {
        let json = r#"{"format":"mechalab-project","schema_version":2,"project_id":"00000000-0000-4000-8000-000000000001","name":"Legacy","created_at_unix_ms":1,"components":[],"geometry_assets":[],"bodies":[],"reference_frames":[],"joints":[],"future":true}"#;
        assert!(deserialize_project(json).is_err());
    }

    #[test]
    fn v1_unknown_field_is_rejected() {
        let json = r#"{"format":"mechalab-project","schema_version":1,"project_id":"00000000-0000-4000-8000-000000000001","name":"Legacy","created_at_unix_ms":1,"components":[],"future":true}"#;
        assert!(deserialize_project(json).is_err());
    }

    #[test]
    fn assembly_validation_requires_ground_and_owned_reference_frames() {
        let mut project = ProjectDocument::new("Rover");
        let a = Component::placeholder("Ground");
        let b = Component::placeholder("Link");
        let body_a = AssemblyBody::new("Ground", a.id, true);
        let body_b = AssemblyBody::new("Link", b.id, false);
        let frame_a = ReferenceFrame::new("A", body_a.id, Transform::identity());
        let frame_b = ReferenceFrame::new("B", body_b.id, Transform::identity());
        let joint = AssemblyJoint::new(
            "Hinge",
            JointType::Revolute,
            body_a.id,
            body_b.id,
            frame_a.id,
            frame_b.id,
        );
        project.components.extend([a, b]);
        project.bodies.extend([body_a, body_b]);
        project.reference_frames.extend([frame_a, frame_b]);
        project.joints.push(joint);
        validate_project(&project).expect("valid assembly graph");
    }

    #[test]
    fn sidecar_assets_round_trip_and_hashes_are_checked() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Asset test");
        let (asset, objects) = asset_fixture();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let body = AssemblyBody::new("Part", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset.clone());
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));
        save_project_with_assets(&path, &project, &objects).expect("save assets");
        assert_eq!(load_project(&path).expect("load assets"), project);

        let (loaded_asset, mesh_object) =
            load_project_geometry_mesh(&path, asset.id).expect("load one verified mesh");
        assert_eq!(loaded_asset, asset);
        assert_eq!(mesh_object.sha256, asset.mesh_sha256);
        assert_eq!(mesh_object.bytes, b"mesh-data");
        assert!(matches!(
            load_project_geometry_mesh(&path, Uuid::new_v4()),
            Err(ProjectError::GeometryAssetNotFound(_))
        ));

        let object = object_path(&asset_store_path(&path), &asset.mesh_sha256);
        fs::write(&object, vec![b'x'; asset.mesh_byte_length as usize])
            .expect("tamper with same-length mesh content");
        assert!(matches!(
            load_project_geometry_mesh(&path, asset.id),
            Err(ProjectError::AssetHashMismatch { .. })
        ));
        assert!(matches!(
            load_project(&path),
            Err(ProjectError::AssetHashMismatch { .. })
        ));
        cleanup_project(&path);
    }

    #[test]
    fn selected_mesh_snapshot_checks_version_and_byte_budget() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Snapshot test");
        let (asset, objects) = asset_fixture();
        project.components.push(Component::imported_part(
            "Snapshot part",
            asset.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset.clone());
        save_project_with_assets(&path, &project, &objects).unwrap();
        let (_, version) = load_project_with_fingerprint(&path).unwrap();
        assert!(matches!(
            load_selected_mesh_snapshot(&path, &version, &[asset.id], asset.mesh_byte_length - 1),
            Err(ProjectError::MeshSnapshotLimit { .. })
        ));
        assert!(matches!(
            load_selected_mesh_snapshot(&path, &version, &[asset.id, asset.id], u64::MAX),
            Err(ProjectError::InvalidProject(_))
        ));
        let meshes =
            load_selected_mesh_snapshot(&path, &version, &[asset.id], asset.mesh_byte_length)
                .unwrap();
        assert_eq!(meshes[0].object.sha256, asset.mesh_sha256);
        assert_eq!(meshes[0].index_count, asset.index_count);
        project.name = "New version".to_owned();
        save_project_with_assets(&path, &project, &objects).unwrap();
        assert!(matches!(
            load_selected_mesh_snapshot(&path, &version, &[asset.id], u64::MAX),
            Err(ProjectError::ExternalModification { .. })
        ));
        cleanup_project(&path);
    }

    #[test]
    fn truck_native_brep_metadata_is_backend_neutral_and_persistent() {
        let path = temp_path();
        let (mut asset, mut objects) = asset_fixture();
        let brep = AssetObject::from_bytes(b"truck-native-brep-fixture".to_vec());
        asset.brep_sha256 = Some(brep.sha256.clone());
        asset.brep_byte_length = Some(brep.bytes.len() as u64);
        asset.brep_kernel_id = Some("truck".to_owned());
        asset.brep_format = Some("truck-brep-v1".to_owned());
        asset.brep_kernel_version = Some("0.6.0".to_owned());
        objects.push(brep.clone());

        let mut project = ProjectDocument::new("Backend-neutral native shape");
        project.components.push(Component::imported_part(
            "Truck solid",
            asset.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset.clone());
        validate_project(&project).expect("Truck metadata is valid without loading Truck");

        save_project_with_assets(&path, &project, &objects)
            .expect("save project with Truck native payload");
        let (loaded_asset, loaded_brep) =
            load_project_geometry_brep(&path, asset.id).expect("load opaque native payload");
        assert_eq!(loaded_asset.brep_kernel_id.as_deref(), Some("truck"));
        assert_eq!(loaded_asset.brep_format.as_deref(), Some("truck-brep-v1"));
        assert_eq!(loaded_brep.sha256, brep.sha256);
        assert_eq!(loaded_brep.bytes, brep.bytes);
        cleanup_project(&path);
    }

    #[test]
    fn native_brep_sidecar_round_trip_is_lazy_and_hash_verified() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Native BREP persistence");
        let (mut asset, mut objects) = asset_fixture();
        let brep = AssetObject::from_bytes(b"DBRep_DrawableShape native-brep fixture".to_vec());
        asset.brep_sha256 = Some(brep.sha256.clone());
        asset.brep_byte_length = Some(brep.bytes.len() as u64);
        asset.brep_format = Some("occt-brep-v1".to_owned());
        asset.brep_kernel_id = Some("occt".to_owned());
        asset.brep_kernel_version = Some("OCCT-test-fixture".to_owned());
        objects.push(brep.clone());
        project.components.push(Component::imported_part(
            "Native solid",
            asset.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset.clone());

        save_project_with_assets(&path, &project, &objects).expect("save native BREP");
        assert_eq!(load_project(&path).expect("reload project"), project);

        let (loaded_asset, loaded_brep) =
            load_project_geometry_brep(&path, asset.id).expect("reload native BREP");
        assert_eq!(loaded_asset, asset);
        assert_eq!(loaded_brep.sha256, brep.sha256);
        assert_eq!(loaded_brep.bytes, brep.bytes);

        let object_path = object_path(&asset_store_path(&path), &brep.sha256);
        fs::write(&object_path, vec![b'x'; brep.bytes.len()])
            .expect("tamper native BREP object with same-length content");
        assert!(matches!(
            load_project_geometry_brep(&path, asset.id),
            Err(ProjectError::AssetHashMismatch { .. })
        ));
        assert!(matches!(
            load_project(&path),
            Err(ProjectError::AssetHashMismatch { .. })
        ));
        cleanup_project(&path);
    }

    #[test]
    fn geometry_asset_without_native_brep_reports_not_found() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Mesh-only asset");
        let (asset, objects) = asset_fixture();
        project.components.push(Component::imported_part(
            "Mesh only",
            asset.id,
            Transform::identity(),
        ));
        project.geometry_assets.push(asset.clone());
        save_project_with_assets(&path, &project, &objects).expect("save mesh-only project");
        assert!(matches!(
            load_project_geometry_brep(&path, asset.id),
            Err(ProjectError::GeometryBrepNotFound(id)) if id == asset.id
        ));
        cleanup_project(&path);
    }

    #[test]
    fn lazy_geometry_mesh_load_requires_a_current_asset_and_verifies_bytes() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Lazy mesh read");
        let (asset, objects) = asset_fixture();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        project.components.push(component);
        project.geometry_assets.push(asset.clone());
        save_project_with_assets(&path, &project, &objects).expect("save geometry objects");

        let (loaded_asset, mesh) =
            load_project_geometry_mesh(&path, asset.id).expect("load referenced mesh");
        assert_eq!(loaded_asset, asset);
        assert_eq!(mesh.sha256, asset.mesh_sha256);
        assert_eq!(mesh.bytes, b"mesh-data");

        assert!(matches!(
            load_project_geometry_mesh(&path, Uuid::new_v4()),
            Err(ProjectError::GeometryAssetNotFound(_))
        ));

        let object = object_path(&asset_store_path(&path), &asset.mesh_sha256);
        fs::write(&object, b"changed!!").expect("tamper mesh with same byte length");
        assert!(matches!(
            load_project_geometry_mesh(&path, asset.id),
            Err(ProjectError::AssetHashMismatch { .. })
        ));
        cleanup_project(&path);
    }

    #[test]
    fn manifest_is_not_created_when_sidecar_objects_are_missing() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Missing object");
        let (asset, _) = asset_fixture();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let body = AssemblyBody::new("Part", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));
        assert!(matches!(
            save_project(&path, &project),
            Err(ProjectError::MissingAssetObject(_))
        ));
        assert!(!path.exists());
        assert_eq!(
            recover_project_transactions(&path).expect("rollback interrupted first save"),
            1
        );
        assert!(
            read_transaction_journals(&path)
                .expect("read transaction journal directory")
                .is_empty()
        );
        cleanup_project(&path);
    }

    #[cfg(unix)]
    #[test]
    fn project_guard_releases_lock_even_while_a_duplicate_descriptor_lives() {
        let path = temp_path();
        let guard = ProjectWriteLock::acquire(&path).expect("first writer holds the lock");
        // A Unix fork duplicates the same open file description. A cloned
        // descriptor makes that lifetime deterministic, without a timing race.
        let inherited = guard.file.try_clone().expect("duplicate descriptor");
        assert!(matches!(
            ProjectWriteLock::acquire(&path),
            Err(ProjectError::ProjectBusy(_))
        ));
        drop(guard);
        let reopened =
            ProjectWriteLock::acquire(&path).expect("dropping guard unlocks the open description");
        assert!(matches!(
            ProjectWriteLock::acquire(&path),
            Err(ProjectError::ProjectBusy(_))
        ));
        drop(inherited);
        drop(reopened);
        cleanup_project(&path);
    }

    #[test]
    fn project_writer_lock_rejects_a_second_writer_and_releases_on_drop() {
        let path = temp_path();
        let first = ProjectWriteLock::acquire(&path).expect("first writer lock");
        assert!(matches!(
            ProjectWriteLock::acquire(&path),
            Err(ProjectError::ProjectBusy(_))
        ));
        drop(first);
        let second = ProjectWriteLock::acquire(&path).expect("lock should release on drop");
        drop(second);
        cleanup_project(&path);
    }

    #[test]
    fn recovery_rolls_back_only_objects_created_by_an_uncommitted_save() {
        let path = temp_path();
        let project = ProjectDocument::new("Recovery rollback");
        save_project(&path, &project).expect("create previous committed manifest");
        let previous_manifest_sha256 =
            manifest_sha256_if_present(&path).expect("hash previous manifest");

        let orphan = AssetObject::from_bytes(b"newly published unreferenced mesh".to_vec());
        assert!(write_object(&asset_store_path(&path), &orphan).expect("publish orphan object"));
        let object = JournalObject {
            sha256: orphan.sha256.clone(),
            byte_length: orphan.bytes.len() as u64,
        };
        let transaction_id = Uuid::new_v4();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        let journal = SaveTransactionJournal {
            schema_version: 1,
            transaction_id,
            manifest_file_name: name.clone(),
            previous_manifest_sha256,
            target_manifest_sha256: sha256_hex(b"uncommitted future manifest"),
            manifest_temp_file_name: format!(".mechalab-{transaction_id}.tmp"),
            protected_objects: vec![object.clone()],
            created_objects: vec![object],
        };
        let journal_path = journal_path(&path, transaction_id);
        write_journal_atomic(&journal_path, &journal).expect("persist pending journal");
        assert!(object_path(&asset_store_path(&path), &orphan.sha256).exists());

        let loaded = load_project(&path).expect("load should recover previous manifest");
        assert_eq!(loaded, project);
        assert!(!object_path(&asset_store_path(&path), &orphan.sha256).exists());
        assert!(!journal_path.exists());
        cleanup_project(&path);
    }

    #[test]
    fn recovery_recognizes_a_committed_manifest_and_keeps_its_objects() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Committed recovery");
        let (asset, objects) = asset_fixture();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let body = AssemblyBody::new("Part", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));
        save_project_with_assets(&path, &project, &objects).expect("save committed project");
        let manifest_digest = manifest_sha256_if_present(&path).unwrap().unwrap();
        let referenced = project_object_references(&project);
        let transaction_id = Uuid::new_v4();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        let journal = SaveTransactionJournal {
            schema_version: 1,
            transaction_id,
            manifest_file_name: name.clone(),
            previous_manifest_sha256: Some("a".repeat(64)),
            target_manifest_sha256: manifest_digest,
            manifest_temp_file_name: format!(".mechalab-{transaction_id}.tmp"),
            protected_objects: referenced.clone(),
            created_objects: Vec::new(),
        };
        let journal_file = journal_path(&path, transaction_id);
        write_journal_atomic(&journal_file, &journal).expect("persist post-commit journal");

        assert_eq!(load_project(&path).unwrap(), project);
        assert!(!journal_file.exists());
        for object in referenced {
            verify_object(&asset_store_path(&path), &object.sha256, object.byte_length)
                .expect("committed source and mesh objects must remain");
        }
        cleanup_project(&path);
    }

    #[test]
    fn explicit_asset_collection_removes_only_unreferenced_hash_verified_objects() {
        let path = temp_path();
        let mut project = ProjectDocument::new("Asset collection");
        let (asset, objects) = asset_fixture();
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let body = AssemblyBody::new("Part", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset.clone());
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));
        save_project_with_assets(&path, &project, &objects).expect("save referenced assets");

        let orphan = AssetObject::from_bytes(b"orphaned prior mesh".to_vec());
        assert!(write_object(&asset_store_path(&path), &orphan).unwrap());
        let invalid_digest = "f".repeat(64);
        let invalid_path = object_path(&asset_store_path(&path), &invalid_digest);
        fs::create_dir_all(invalid_path.parent().unwrap()).unwrap();
        fs::write(&invalid_path, b"not the digest content").unwrap();

        let report =
            collect_unreferenced_project_assets(&path).expect("collect unreachable assets");
        assert_eq!(report.objects_removed, 1);
        assert_eq!(report.bytes_removed, orphan.bytes.len() as u64);
        assert!(!object_path(&asset_store_path(&path), &orphan.sha256).exists());
        assert!(
            invalid_path.exists(),
            "mismatching content must be retained"
        );
        assert_eq!(load_project(&path).unwrap(), project);
        cleanup_project(&path);
    }

    #[test]
    fn import_transaction_persists_source_snapshot_and_recovers_interrupted_parse() {
        let path = temp_path();
        save_project(&path, &ProjectDocument::new("Import journal"))
            .expect("save project before starting import");
        let snapshot =
            AssetObject::from_bytes(b"exact source bytes for interrupted parser".to_vec());
        let record = begin_import_transaction(&path, "gearbox.step", &snapshot)
            .expect("begin durable parser transaction");
        assert_eq!(record.stage, ImportTransactionStage::Parsing);
        assert_eq!(record.source_sha256, snapshot.sha256);
        assert_eq!(record.source_byte_length, snapshot.bytes.len() as u64);
        assert_eq!(
            read_import_transaction_snapshot(&path, record.transaction_id)
                .expect("read staged source snapshot"),
            snapshot
        );

        let awaiting = update_import_transaction(
            &path,
            record.transaction_id,
            ImportTransactionStage::AwaitingApproval,
            None,
        )
        .expect("record parser completion before review");
        assert_eq!(awaiting.stage, ImportTransactionStage::AwaitingApproval);

        let recovered = recover_import_transactions(&path)
            .expect("recover import journal after simulated process restart");
        assert_eq!(recovered.len(), 1);
        assert_eq!(recovered[0].transaction_id, record.transaction_id);
        assert_eq!(recovered[0].stage, ImportTransactionStage::Interrupted);
        assert!(
            recovered[0]
                .detail
                .as_deref()
                .is_some_and(|detail| detail.contains("source snapshot is retained"))
        );
        assert_eq!(
            read_import_transaction_snapshot(&path, record.transaction_id)
                .expect("interrupted source must remain retryable"),
            snapshot
        );

        let journal = fs::read_to_string(import_transaction_path(&path, record.transaction_id))
            .expect("read durable journal");
        assert!(journal.contains("gearbox.step"));
        assert!(!journal.contains(&std::env::current_dir().unwrap().display().to_string()));
        cleanup_project(&path);
    }

    #[test]
    fn import_transaction_rejects_invalid_transitions_and_collection_protects_snapshot() {
        let path = temp_path();
        save_project(&path, &ProjectDocument::new("Import collection"))
            .expect("save project before import");
        let snapshot = AssetObject::from_bytes(b"source retained during parse".to_vec());
        let record = begin_import_transaction(&path, "assembly.iges", &snapshot)
            .expect("begin parser transaction");

        let error = update_import_transaction(
            &path,
            record.transaction_id,
            ImportTransactionStage::Committed,
            None,
        )
        .expect_err("a parsing import cannot jump directly to committed");
        assert!(
            matches!(error, ProjectError::InvalidProject(message) if message.contains("invalid import transaction stage transition"))
        );

        let orphan = AssetObject::from_bytes(b"unreferenced stale mesh".to_vec());
        write_object(&asset_store_path(&path), &orphan).expect("publish unrelated orphan");
        let report = collect_unreferenced_project_assets(&path)
            .expect("collect only unprotected content-addressed objects");
        assert_eq!(report.objects_removed, 1);
        assert_eq!(report.bytes_removed, orphan.bytes.len() as u64);
        assert!(
            object_path(&asset_store_path(&path), &snapshot.sha256).exists(),
            "the import journal protects its staged source snapshot"
        );
        assert!(!object_path(&asset_store_path(&path), &orphan.sha256).exists());

        remove_import_transaction(&path, record.transaction_id)
            .expect("discard parser transaction explicitly");
        let report = collect_unreferenced_project_assets(&path)
            .expect("collect source snapshot after journal removal");
        assert_eq!(report.objects_removed, 1);
        assert_eq!(report.bytes_removed, snapshot.bytes.len() as u64);
        assert!(!object_path(&asset_store_path(&path), &snapshot.sha256).exists());
        cleanup_project(&path);
    }

    #[test]
    fn import_recovery_marks_missing_source_snapshots_failed_without_guessing() {
        let path = temp_path();
        save_project(&path, &ProjectDocument::new("Missing parser snapshot"))
            .expect("save project before import");
        let snapshot = AssetObject::from_bytes(b"source that will disappear".to_vec());
        let record = begin_import_transaction(&path, "part.step", &snapshot)
            .expect("begin parser transaction");
        let source_path = object_path(&asset_store_path(&path), &snapshot.sha256);
        fs::remove_file(&source_path)
            .expect("simulate crash before snapshot publication completed");

        let recovered = recover_import_transactions(&path)
            .expect("missing staged source should be reflected as failed recovery");
        assert_eq!(recovered.len(), 1);
        assert_eq!(recovered[0].transaction_id, record.transaction_id);
        assert_eq!(recovered[0].stage, ImportTransactionStage::Failed);
        assert!(
            recovered[0]
                .detail
                .as_deref()
                .is_some_and(|detail| detail.contains("snapshot is missing"))
        );
        cleanup_project(&path);
    }

    #[test]
    fn project_writer_lock_supports_a_relative_manifest_path() {
        let path = PathBuf::from(format!("mechalab-relative-{}.json", Uuid::new_v4()));
        let first = ProjectWriteLock::acquire(&path).expect("relative writer lock");
        assert!(matches!(
            ProjectWriteLock::acquire(&path),
            Err(ProjectError::ProjectBusy(_))
        ));
        drop(first);
        let second = ProjectWriteLock::acquire(&path).expect("relative lock releases");
        drop(second);
        cleanup_project(&path);
    }

    #[test]
    fn recovery_fails_closed_when_manifest_matches_neither_transaction_version() {
        let path = temp_path();
        let previous = ProjectDocument::new("Previous version");
        save_project(&path, &previous).expect("save previous version");
        let previous_digest = manifest_sha256_if_present(&path).unwrap().unwrap();

        let orphan = AssetObject::from_bytes(b"must remain during conflict".to_vec());
        write_object(&asset_store_path(&path), &orphan).expect("publish transaction object");
        let object = JournalObject {
            sha256: orphan.sha256.clone(),
            byte_length: orphan.bytes.len() as u64,
        };
        let transaction_id = Uuid::new_v4();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        let journal = SaveTransactionJournal {
            schema_version: 1,
            transaction_id,
            manifest_file_name: name.clone(),
            previous_manifest_sha256: Some(previous_digest),
            target_manifest_sha256: sha256_hex(b"expected next manifest"),
            manifest_temp_file_name: format!(".mechalab-{transaction_id}.tmp"),
            protected_objects: vec![object.clone()],
            created_objects: vec![object],
        };
        let journal_file = journal_path(&path, transaction_id);
        write_journal_atomic(&journal_file, &journal).expect("persist conflicting journal");

        // Simulate an external writer that ignored the project lock and
        // replaced the manifest with a third, valid document.
        let external = ProjectDocument::new("Unexpected external version");
        let external_bytes = serde_json::to_vec_pretty(&external).unwrap();
        fs::write(&path, &external_bytes).expect("replace manifest outside transaction API");

        assert!(matches!(
            recover_project_transactions(&path),
            Err(ProjectError::RecoveryConflict(_))
        ));
        assert!(
            journal_file.exists(),
            "conflicting journal must be retained"
        );
        assert!(
            object_path(&asset_store_path(&path), &orphan.sha256).exists(),
            "recovery must not delete objects when manifest ownership is ambiguous"
        );
        cleanup_project(&path);
    }

    #[cfg(unix)]
    #[test]
    fn save_rejects_non_utf8_project_filenames_before_creating_a_journal() {
        use std::os::unix::ffi::OsStringExt;

        let name = OsString::from_vec(vec![b'm', 0xff, b'.', b'j', b's', b'o', b'n']);
        let path = std::env::temp_dir().join(name);
        assert!(matches!(
            save_project(&path, &ProjectDocument::new("Non UTF-8 name")),
            Err(ProjectError::InvalidProject(message))
                if message.contains("filename must be valid UTF-8")
        ));
        assert!(!path.exists());
        cleanup_project(&path);
    }

    #[test]
    fn save_as_stream_copies_large_referenced_objects_into_an_independent_project() {
        let source_path = temp_path();
        let target_path = temp_path();
        let source_object = AssetObject::from_bytes(vec![b's'; 2 * 1024 * 1024]);
        let mesh_object = AssetObject::from_bytes(vec![b'm'; 8 * 1024 * 1024]);
        let brep_object = AssetObject::from_bytes(vec![b'b'; 1024 * 1024]);
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Large streamed part".to_owned(),
            source_file_name: "large-part.obj".to_owned(),
            source_format: GeometryFormat::Obj,
            source_sha256: source_object.sha256.clone(),
            source_byte_length: source_object.bytes.len() as u64,
            mesh_sha256: mesh_object.sha256.clone(),
            mesh_byte_length: mesh_object.bytes.len() as u64,
            brep_sha256: Some(brep_object.sha256.clone()),
            brep_byte_length: Some(brep_object.bytes.len() as u64),
            brep_format: Some("occt-brep-v1".to_owned()),
            brep_kernel_id: Some("occt".to_owned()),
            brep_kernel_version: Some("OCCT-test-fixture".to_owned()),
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "fixture".to_owned(),
            importer_version: "1".to_owned(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        };
        let mut project = ProjectDocument::new("Streamed Save As source");
        let component = Component::imported_part("Part", asset.id, Transform::identity());
        let body = AssemblyBody::new("Part", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset.clone());
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));

        save_project_with_assets(
            &source_path,
            &project,
            &[
                source_object.clone(),
                mesh_object.clone(),
                brep_object.clone(),
            ],
        )
        .expect("save source project");

        project.name = "Independent Save As copy".to_owned();
        save_project_with_assets_from_checked(
            &target_path,
            &project,
            &[],
            Some(&source_path),
            ManifestExpectation::Missing,
        )
        .expect("stream source assets into Save As target");

        assert_eq!(
            load_project(&target_path).expect("load copied project"),
            project
        );
        verify_object(
            &asset_store_path(&target_path),
            &source_object.sha256,
            source_object.bytes.len() as u64,
        )
        .expect("source object copied");
        verify_object(
            &asset_store_path(&target_path),
            &mesh_object.sha256,
            mesh_object.bytes.len() as u64,
        )
        .expect("mesh object copied");
        let (_, copied_brep) = load_project_geometry_brep(&target_path, asset.id)
            .expect("native BREP copied and reloadable");
        assert_eq!(copied_brep.bytes, brep_object.bytes);

        cleanup_project(&source_path);
        assert_eq!(
            load_project(&target_path).expect("Save As copy is independent of source"),
            project
        );
        cleanup_project(&target_path);
    }

    #[test]
    fn save_does_not_publish_staged_objects_not_referenced_by_the_target_document() {
        let path = temp_path();
        let project = ProjectDocument::new("No geometry references");
        let orphan = AssetObject::from_bytes(b"staged but intentionally unused".to_vec());

        save_project_with_assets_from_checked(
            &path,
            &project,
            std::slice::from_ref(&orphan),
            None,
            ManifestExpectation::Missing,
        )
        .expect("save should ignore unreferenced staged data");

        assert_eq!(load_project(&path).expect("load empty document"), project);
        assert!(
            !object_path(&asset_store_path(&path), &orphan.sha256).exists(),
            "unused staging objects must not be published"
        );
        cleanup_project(&path);
    }

    #[test]
    fn optimistic_save_rejects_a_stale_manifest_without_replacing_newer_work() {
        let path = temp_path();
        let initial = ProjectDocument::new("Initial version");
        save_project(&path, &initial).expect("write initial project");
        let (loaded, fingerprint) =
            load_project_with_fingerprint(&path).expect("load with fingerprint");
        assert_eq!(loaded, initial);
        assert_eq!(
            manifest_expectation(&path).expect("inspect manifest"),
            ManifestExpectation::Sha256(fingerprint.clone())
        );

        let mut newer = initial.clone();
        newer.name = "Newer version".to_owned();
        let new_fingerprint = save_project_with_assets_from_checked(
            &path,
            &newer,
            &[],
            None,
            ManifestExpectation::Sha256(fingerprint.clone()),
        )
        .expect("first writer should advance the manifest");

        let mut stale = initial;
        stale.name = "Stale process version".to_owned();
        assert!(matches!(
            save_project_with_assets_from_checked(
                &path,
                &stale,
                &[],
                None,
                ManifestExpectation::Sha256(fingerprint.clone()),
            ),
            Err(ProjectError::ExternalModification {
                expected: Some(expected),
                actual: Some(actual),
            }) if expected == fingerprint && actual == new_fingerprint
        ));

        let (on_disk, on_disk_fingerprint) =
            load_project_with_fingerprint(&path).expect("load latest version");
        assert_eq!(on_disk, newer);
        assert_eq!(on_disk_fingerprint, new_fingerprint);
        cleanup_project(&path);
    }

    #[test]
    fn optimistic_save_to_a_missing_target_rejects_a_file_created_after_save_as_selection() {
        let path = temp_path();
        assert_eq!(
            manifest_expectation(&path).expect("new target expectation"),
            ManifestExpectation::Missing
        );

        let external = ProjectDocument::new("Created by another process");
        save_project(&path, &external).expect("simulate external file creation");

        let stale_save = ProjectDocument::new("Old Save As snapshot");
        assert!(matches!(
            save_project_with_assets_from_checked(
                &path,
                &stale_save,
                &[],
                None,
                ManifestExpectation::Missing,
            ),
            Err(ProjectError::ExternalModification {
                expected: None,
                actual: Some(_),
            })
        ));
        assert_eq!(
            load_project(&path).expect("load external version"),
            external
        );
        cleanup_project(&path);
    }

    fn sketch_project_with_reference_frame() -> (ProjectDocument, Uuid) {
        let mut project = ProjectDocument::new("Sketch validation");
        let component = Component::placeholder("Grounded part");
        let component_id = component.id;
        project.components.push(component);
        let body = mecha_domain::AssemblyBody::new("Grounded body", component_id, true);
        let body_id = body.id;
        project.bodies.push(body);
        let frame =
            mecha_domain::ReferenceFrame::new("Sketch plane", body_id, Transform::identity());
        let frame_id = frame.id;
        project.reference_frames.push(frame);
        (project, frame_id)
    }

    #[test]
    fn v8_migration_adds_empty_sketches_without_changing_existing_identity() {
        let mut project = ProjectDocument::new("Legacy schema v8");
        let project_id = project.project_id;
        project.schema_version = 8;
        let mut value = serde_json::to_value(&project).expect("serialize schema-v8 fixture");
        value["schema_version"] = Value::from(8);
        remove_schema_v14_v15_fields(&mut value);
        value
            .as_object_mut()
            .expect("project object")
            .remove("sketches");
        value
            .as_object_mut()
            .expect("project object")
            .remove("extrude_features");
        remove_brep_fields_from_legacy_manifest(&mut value);
        let contents = serde_json::to_string(&value).expect("encode schema-v8 manifest");

        let migrated = deserialize_project(&contents).expect("migrate schema v8");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(migrated.project_id, project_id);
        assert!(migrated.sketches.is_empty());
    }

    #[test]
    fn v8_migration_rejects_sketch_data_from_a_future_schema() {
        let project = ProjectDocument::new("Invalid schema v8");
        let mut value = serde_json::to_value(&project).expect("serialize fixture");
        value["schema_version"] = Value::from(8);
        let contents = serde_json::to_string(&value).expect("encode fixture");

        assert!(matches!(
            deserialize_project(&contents),
            Err(ProjectError::InvalidProject(message))
                if message.contains("schema v8 contains an unknown field")
        ));
    }

    #[test]
    fn project_accepts_a_valid_persistent_sketch_and_horizontal_constraint() {
        let (mut project, frame_id) = sketch_project_with_reference_frame();
        let mut sketch = mecha_domain::Sketch::new("Base profile", Some(frame_id));
        let line = mecha_domain::SketchEntity::new(mecha_domain::SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.0],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch.constraints.push(mecha_domain::SketchConstraint::new(
            SketchConstraintKind::Horizontal { entity_id: line_id },
        ));
        project.sketches.push(sketch);

        validate_project(&project).expect("valid persistent sketch");
    }

    #[test]
    fn project_rejects_sketches_with_missing_frames_or_invalid_constraint_anchors() {
        let (mut project, frame_id) = sketch_project_with_reference_frame();
        let mut sketch = mecha_domain::Sketch::new("Invalid profile", Some(Uuid::new_v4()));
        let line = mecha_domain::SketchEntity::new(mecha_domain::SketchGeometry::LineSegment {
            start_m: [0.0, 0.0],
            end_m: [0.05, 0.0],
        });
        let line_id = line.id;
        sketch.entities.push(line);
        sketch.constraints.push(mecha_domain::SketchConstraint::new(
            SketchConstraintKind::Coincident {
                first: SketchPointReference {
                    entity_id: line_id,
                    anchor: SketchPointAnchor::Center,
                },
                second: SketchPointReference {
                    entity_id: line_id,
                    anchor: SketchPointAnchor::Start,
                },
            },
        ));
        project.sketches.push(sketch);

        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("missing workplane frame")
        ));

        project.sketches[0].reference_frame_id = Some(frame_id);
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid references or parameters")
        ));
    }

    #[test]
    fn project_rejects_degenerate_sketch_geometry_and_duplicate_sketch_ids() {
        let (mut project, frame_id) = sketch_project_with_reference_frame();
        let mut sketch = mecha_domain::Sketch::new("Degenerate profile", Some(frame_id));
        let line = mecha_domain::SketchEntity::new(mecha_domain::SketchGeometry::LineSegment {
            start_m: [1.0, 1.0],
            end_m: [1.0, 1.0],
        });
        sketch.entities.push(line);
        project.sketches.push(sketch);

        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("invalid geometry entity")
        ));

        project.sketches[0].entities.clear();
        let sketch_id = project.sketches[0].id;
        project.sketches[0]
            .entities
            .push(mecha_domain::SketchEntity {
                id: sketch_id,
                construction: false,
                geometry: mecha_domain::SketchGeometry::Point {
                    position_m: [0.0, 0.0],
                },
            });
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("duplicate persistent ID")
        ));
    }

    #[test]
    fn v1_starter_project_migrates() {
        let contents = include_str!("../../../examples/desktop-foundation/sample-project.json");
        let project = deserialize_project(contents).expect("migrate starter");
        assert_eq!(project.schema_version, CURRENT_SCHEMA_VERSION);
        assert_eq!(project.name, "Starter Rover");
    }
}
