//! Project validation, schema migration, and durable geometry sidecar storage.

use mecha_domain::{
    CURRENT_SCHEMA_VERSION, CadDefinitionKind, ComponentKind, GeometryAsset, PROJECT_FORMAT,
    ProjectDocument, Transform,
};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    collections::{HashMap, HashSet},
    ffi::OsString,
    fs::{self, File, OpenOptions},
    io::Write,
    path::{Path, PathBuf},
};
use thiserror::Error;
use uuid::Uuid;

const MAX_MANIFEST_BYTES: u64 = 64 * 1024 * 1024;
const MAX_CAD_IMPORTS: usize = 4096;
const MAX_CAD_DEFINITIONS_PER_IMPORT: usize = 100_000;
const MAX_CAD_OCCURRENCES_PER_IMPORT: usize = 1_000_000;
const MAX_CAD_OCCURRENCE_DEPTH: usize = 512;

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
    #[error("Geometry asset object hash mismatch: expected {expected}, got {actual}")]
    AssetHashMismatch { expected: String, actual: String },
}

fn io_error(path: &Path, source: std::io::Error) -> ProjectError {
    ProjectError::Io {
        path: path.to_path_buf(),
        source,
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssetObject {
    pub sha256: String,
    pub bytes: Vec<u8>,
}

impl AssetObject {
    #[must_use]
    pub fn from_bytes(bytes: Vec<u8>) -> Self {
        let sha256 = sha256_hex(&bytes);
        Self { sha256, bytes }
    }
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
        item.insert("source_occurrence".to_owned(), Value::Null);
    }

    object.insert(
        "schema_version".to_owned(),
        Value::from(CURRENT_SCHEMA_VERSION),
    );
    for field in [
        "geometry_assets",
        "bodies",
        "reference_frames",
        "joints",
        "cad_imports",
    ] {
        object.insert(field.to_owned(), Value::Array(Vec::new()));
    }
    Ok(value)
}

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

    const PROJECT_FIELDS: &[&str] = &[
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
        .any(|key| !PROJECT_FIELDS.contains(&key.as_str()))
    {
        return Err(ProjectError::InvalidProject(
            "schema v2 contains an unknown field".to_owned(),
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
        const COMPONENT_FIELDS: &[&str] = &["id", "name", "kind", "transform", "geometry_asset_id"];
        if item
            .keys()
            .any(|key| !COMPONENT_FIELDS.contains(&key.as_str()))
        {
            return Err(ProjectError::InvalidProject(
                "schema v2 component contains an unknown field".to_owned(),
            ));
        }
        item.insert("source_occurrence".to_owned(), Value::Null);
    }

    object.insert(
        "schema_version".to_owned(),
        Value::from(CURRENT_SCHEMA_VERSION),
    );
    object.insert("cad_imports".to_owned(), Value::Array(Vec::new()));
    Ok(value)
}

/// Parse schema v1/v2/v3 data and return a schema-v3 in-memory project.
pub fn deserialize_project(contents: &str) -> Result<ProjectDocument, ProjectError> {
    let value: Value = serde_json::from_str(contents)?;
    let version = value
        .get("schema_version")
        .and_then(Value::as_u64)
        .ok_or_else(|| ProjectError::InvalidProject("missing schema_version".to_owned()))?;
    let value = match version {
        1 => migrate_v1_value(value)?,
        2 => migrate_v2_value(value)?,
        3 => value,
        other => {
            return Err(ProjectError::UnsupportedSchema {
                found: u32::try_from(other).unwrap_or(u32::MAX),
                supported: CURRENT_SCHEMA_VERSION,
            });
        }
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
    for asset in &project.geometry_assets {
        if !referenced_assets.contains(&asset.id) {
            return Err(ProjectError::InvalidProject(format!(
                "asset {} is unreferenced",
                asset.id
            )));
        }
    }

    if project.cad_imports.len() > MAX_CAD_IMPORTS {
        return Err(ProjectError::InvalidProject(format!(
            "project exceeds the {MAX_CAD_IMPORTS} CAD import limit"
        )));
    }
    let mut cad_imports_by_id = HashMap::with_capacity(project.cad_imports.len());
    for cad_import in &project.cad_imports {
        validate_name(&cad_import.source_file_name, "CAD source filename")?;
        validate_name(&cad_import.importer, "CAD importer")?;
        validate_name(&cad_import.importer_version, "CAD importer version")?;
        if cad_import.source_file_name == "."
            || cad_import.source_file_name == ".."
            || cad_import.source_file_name.contains('/')
            || cad_import.source_file_name.contains('\\')
            || cad_import.source_file_name.chars().any(char::is_control)
        {
            return Err(ProjectError::InvalidProject(format!(
                "CAD import {} has an unsafe source filename",
                cad_import.id
            )));
        }
        insert_id(&mut ids, cad_import.id)?;
        if cad_import.definitions.is_empty() || cad_import.occurrences.is_empty() {
            return Err(ProjectError::InvalidProject(format!(
                "CAD import {} has no definition/occurrence hierarchy",
                cad_import.id
            )));
        }
        if cad_import.definitions.len() > MAX_CAD_DEFINITIONS_PER_IMPORT
            || cad_import.occurrences.len() > MAX_CAD_OCCURRENCES_PER_IMPORT
        {
            return Err(ProjectError::InvalidProject(format!(
                "CAD import {} exceeds the definition or occurrence resource limit",
                cad_import.id
            )));
        }
        if !is_sha256(&cad_import.source_sha256) || cad_import.source_byte_length == 0 {
            return Err(ProjectError::InvalidProject(format!(
                "CAD import {} has invalid source object metadata",
                cad_import.id
            )));
        }

        let mut definitions = HashMap::with_capacity(cad_import.definitions.len());
        for definition in &cad_import.definitions {
            if definition.source_id.trim().is_empty() {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD import {} contains an empty definition ID",
                    cad_import.id
                )));
            }
            validate_name(&definition.name, "CAD definition")?;
            if definitions
                .insert(definition.source_id.as_str(), definition)
                .is_some()
            {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD import {} has duplicate definition ID {}",
                    cad_import.id, definition.source_id
                )));
            }
            if definition
                .geometry_sha256
                .as_ref()
                .is_some_and(|digest| !is_sha256(digest))
            {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD definition {} has an invalid geometry hash",
                    definition.source_id
                )));
            }
            if definition.kind == CadDefinitionKind::Assembly
                && definition.geometry_sha256.is_some()
            {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD assembly definition {} unexpectedly references a part mesh",
                    definition.source_id
                )));
            }
        }

        let mut occurrences = HashMap::with_capacity(cad_import.occurrences.len());
        for occurrence in &cad_import.occurrences {
            if occurrence.source_id.trim().is_empty() {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD import {} contains an empty occurrence ID",
                    cad_import.id
                )));
            }
            validate_name(&occurrence.name, "CAD occurrence")?;
            validate_transform(
                &occurrence.transform_local_to_parent,
                &format!("CAD occurrence {}", occurrence.source_id),
            )?;
            if occurrence
                .transform_local_to_parent
                .scale
                .iter()
                .any(|scale| (*scale - 1.0).abs() > 1.0e-9)
            {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD occurrence {} has a non-rigid scale",
                    occurrence.source_id
                )));
            }
            if !definitions.contains_key(occurrence.definition_id.as_str()) {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD occurrence {} references missing definition {}",
                    occurrence.source_id, occurrence.definition_id
                )));
            }
            if occurrence.parent_occurrence_id.as_deref() == Some(occurrence.source_id.as_str()) {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD occurrence {} is its own parent",
                    occurrence.source_id
                )));
            }
            if occurrences
                .insert(occurrence.source_id.as_str(), occurrence)
                .is_some()
            {
                return Err(ProjectError::InvalidProject(format!(
                    "CAD import {} has duplicate occurrence ID {}",
                    cad_import.id, occurrence.source_id
                )));
            }
        }

        for occurrence in &cad_import.occurrences {
            if let Some(parent_id) = occurrence.parent_occurrence_id.as_deref() {
                let parent = occurrences.get(parent_id).ok_or_else(|| {
                    ProjectError::InvalidProject(format!(
                        "CAD occurrence {} references missing parent {}",
                        occurrence.source_id, parent_id
                    ))
                })?;
                let parent_definition = definitions
                    .get(parent.definition_id.as_str())
                    .expect("validated parent occurrence definition exists");
                if parent_definition.kind != CadDefinitionKind::Assembly {
                    return Err(ProjectError::InvalidProject(format!(
                        "CAD occurrence {} has a non-assembly parent {}",
                        occurrence.source_id, parent_id
                    )));
                }
            }
        }

        let mut depths: HashMap<&str, usize> = HashMap::with_capacity(occurrences.len());
        for occurrence in &cad_import.occurrences {
            // Resolve each parent chain iteratively. Memoized node depths keep
            // validation linear even when children appear before their parents.
            let mut path = Vec::new();
            let mut active = HashSet::new();
            let mut current = Some(occurrence.source_id.as_str());
            let mut depth = 0_usize;
            while let Some(source_id) = current {
                if let Some(known_depth) = depths.get(source_id) {
                    depth = *known_depth;
                    break;
                }
                if !active.insert(source_id) {
                    return Err(ProjectError::InvalidProject(format!(
                        "CAD import {} contains a hierarchy cycle at {}",
                        cad_import.id, source_id
                    )));
                }
                path.push(source_id);
                current = occurrences
                    .get(source_id)
                    .and_then(|node| node.parent_occurrence_id.as_deref());
            }
            for source_id in path.into_iter().rev() {
                depth += 1;
                if depth > MAX_CAD_OCCURRENCE_DEPTH {
                    return Err(ProjectError::InvalidProject(format!(
                        "CAD import {} exceeds the maximum hierarchy depth of {}",
                        cad_import.id, MAX_CAD_OCCURRENCE_DEPTH
                    )));
                }
                depths.insert(source_id, depth);
            }
        }

        cad_imports_by_id.insert(cad_import.id, (cad_import, definitions, occurrences));
    }

    let mut linked_occurrences = HashSet::new();
    for component in &project.components {
        let Some(source_ref) = &component.source_occurrence else {
            continue;
        };
        let (cad_import, definitions, occurrences) = cad_imports_by_id
            .get(&source_ref.cad_import_id)
            .ok_or_else(|| {
                ProjectError::InvalidProject(format!(
                    "component {} references missing CAD import {}",
                    component.id, source_ref.cad_import_id
                ))
            })?;
        let occurrence = occurrences
            .get(source_ref.occurrence_source_id.as_str())
            .ok_or_else(|| {
                ProjectError::InvalidProject(format!(
                    "component {} references missing CAD occurrence {}",
                    component.id, source_ref.occurrence_source_id
                ))
            })?;
        let definition = definitions
            .get(occurrence.definition_id.as_str())
            .expect("validated CAD occurrence definition exists");
        if component.kind != ComponentKind::Part {
            return Err(ProjectError::InvalidProject(format!(
                "component {} links to a CAD part occurrence but is not a part component",
                component.id
            )));
        }
        let geometry_asset_id = component.geometry_asset_id.ok_or_else(|| {
            ProjectError::InvalidProject(format!(
                "component {} links to CAD provenance but has no geometry asset",
                component.id
            ))
        })?;
        let geometry_asset = project
            .geometry_assets
            .iter()
            .find(|asset| asset.id == geometry_asset_id)
            .expect("component geometry references were validated above");
        if definition.kind != CadDefinitionKind::Part
            || definition.geometry_sha256.as_deref() != Some(geometry_asset.mesh_sha256.as_str())
        {
            return Err(ProjectError::InvalidProject(format!(
                "component {} geometry does not match its linked CAD occurrence definition",
                component.id
            )));
        }
        if !linked_occurrences.insert((cad_import.id, source_ref.occurrence_source_id.as_str())) {
            return Err(ProjectError::InvalidProject(format!(
                "CAD occurrence {} is linked to more than one component",
                source_ref.occurrence_source_id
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

fn write_object(store: &Path, object: &AssetObject) -> Result<(), ProjectError> {
    let actual = sha256_hex(&object.bytes);
    if !is_sha256(&object.sha256) || actual != object.sha256 {
        return Err(ProjectError::AssetHashMismatch {
            expected: object.sha256.clone(),
            actual,
        });
    }
    let destination = object_path(store, &object.sha256);
    if destination.exists() {
        let existing = fs::read(&destination).map_err(|source| io_error(&destination, source))?;
        let actual = sha256_hex(&existing);
        if actual != object.sha256 {
            return Err(ProjectError::AssetHashMismatch {
                expected: object.sha256.clone(),
                actual,
            });
        }
        return Ok(());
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
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

fn verify_object(store: &Path, digest: &str, expected_length: u64) -> Result<(), ProjectError> {
    let path = object_path(store, digest);
    let metadata = fs::metadata(&path).map_err(|error| {
        if error.kind() == std::io::ErrorKind::NotFound {
            ProjectError::MissingAssetObject(digest.to_owned())
        } else {
            io_error(&path, error)
        }
    })?;
    if metadata.len() != expected_length {
        return Err(ProjectError::InvalidProject(format!(
            "object {digest} has length {}, expected {expected_length}",
            metadata.len()
        )));
    }
    let bytes = fs::read(&path).map_err(|source| io_error(&path, source))?;
    let actual = sha256_hex(&bytes);
    if actual != digest {
        return Err(ProjectError::AssetHashMismatch {
            expected: digest.to_owned(),
            actual,
        });
    }
    Ok(())
}

fn verify_project_objects(path: &Path, project: &ProjectDocument) -> Result<(), ProjectError> {
    let store = asset_store_path(path);
    for GeometryAsset {
        source_sha256,
        source_byte_length,
        mesh_sha256,
        mesh_byte_length,
        ..
    } in &project.geometry_assets
    {
        verify_object(&store, source_sha256, *source_byte_length)?;
        verify_object(&store, mesh_sha256, *mesh_byte_length)?;
    }
    for cad_import in &project.cad_imports {
        verify_object(
            &store,
            &cad_import.source_sha256,
            cad_import.source_byte_length,
        )?;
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
    validate_project(project)?;
    let parent = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent).map_err(|source| io_error(parent, source))?;

    let store = asset_store_path(path);
    for object in objects {
        write_object(&store, object)?;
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
                    verify_object(&source_store, digest, byte_length)?;
                    let bytes = fs::read(object_path(&source_store, digest))
                        .map_err(|source| io_error(&object_path(&source_store, digest), source))?;
                    write_object(
                        &store,
                        &AssetObject {
                            sha256: digest.clone(),
                            bytes,
                        },
                    )?;
                }
            }
        }
        for cad_import in &project.cad_imports {
            let digest = &cad_import.source_sha256;
            let destination = object_path(&store, digest);
            if !destination.exists() {
                verify_object(&source_store, digest, cad_import.source_byte_length)?;
                let bytes = fs::read(object_path(&source_store, digest))
                    .map_err(|source| io_error(&object_path(&source_store, digest), source))?;
                write_object(
                    &store,
                    &AssetObject {
                        sha256: digest.clone(),
                        bytes,
                    },
                )?;
            }
        }
    }
    verify_project_objects(path, project)?;

    let serialized = serde_json::to_vec_pretty(project)?;
    if serialized.len() as u64 > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB".to_owned(),
        ));
    }
    let name = path
        .file_name()
        .ok_or_else(|| ProjectError::InvalidProject("project path has no file name".to_owned()))?
        .to_string_lossy();
    let temp_path = parent.join(format!(".{name}.{}.tmp", Uuid::new_v4()));
    let result = (|| -> Result<(), ProjectError> {
        let mut file = File::create(&temp_path).map_err(|source| io_error(&temp_path, source))?;
        file.write_all(&serialized)
            .map_err(|source| io_error(&temp_path, source))?;
        file.sync_all()
            .map_err(|source| io_error(&temp_path, source))?;
        fs::rename(&temp_path, path).map_err(|source| io_error(path, source))?;
        if let Ok(directory) = File::open(parent) {
            directory
                .sync_all()
                .map_err(|source| io_error(parent, source))?;
        }
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temp_path);
    }
    result
}
pub fn save_project(path: &Path, project: &ProjectDocument) -> Result<(), ProjectError> {
    save_project_with_assets(path, project, &[])
}

pub fn load_project(path: &Path) -> Result<ProjectDocument, ProjectError> {
    let metadata = fs::metadata(path).map_err(|source| io_error(path, source))?;
    if metadata.len() > MAX_MANIFEST_BYTES {
        return Err(ProjectError::InvalidProject(
            "manifest exceeds 64 MiB".to_owned(),
        ));
    }
    let contents = fs::read_to_string(path).map_err(|source| io_error(path, source))?;
    let project = deserialize_project(&contents)?;
    verify_project_objects(path, &project)?;
    Ok(project)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{
        AssemblyBody, AssemblyJoint, CadDefinition, CadDefinitionKind, CadImport, CadOccurrence,
        Component, ComponentKind, ComponentSourceOccurrence, GeometryAsset, GeometryFormat,
        JointType, LengthUnit, ReferenceFrame, UpAxis,
    };

    fn temp_path() -> PathBuf {
        std::env::temp_dir().join(format!("mechalab-{}.json", Uuid::new_v4()))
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
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".into(),
            importer_version: "0.1.0".into(),
            warnings: vec![],
        };
        (asset, vec![source, mesh])
    }

    #[test]
    fn v1_migration_preserves_ids_and_adds_empty_v3_records() {
        let project_id = Uuid::new_v4();
        let component_id = Uuid::new_v4();
        let json = format!(
            r#"{{"format":"mechalab-project","schema_version":1,"project_id":"{project_id}","name":"Legacy","created_at_unix_ms":1,"components":[{{"id":"{component_id}","name":"Base","kind":"placeholder","transform":{{"position_m":[0,0,0],"rotation_xyzw":[0,0,0,1],"scale":[1,1,1]}}}}]}}"#
        );
        let project = deserialize_project(&json).expect("migrate v1");
        assert_eq!(project.schema_version, 3);
        assert_eq!(project.project_id, project_id);
        assert_eq!(project.components[0].id, component_id);
        assert!(project.bodies.is_empty());
        assert!(project.geometry_assets.is_empty());
        assert!(project.cad_imports.is_empty());
        assert_eq!(project.components[0].source_occurrence, None);
    }

    #[test]
    fn v2_migration_adds_empty_cad_import_registry_without_changing_component_ids() {
        let project_id = Uuid::new_v4();
        let component_id = Uuid::new_v4();
        let json = format!(
            r#"{{"format":"mechalab-project","schema_version":2,"project_id":"{project_id}","name":"Legacy v2","created_at_unix_ms":2,"components":[{{"id":"{component_id}","name":"Base","kind":"placeholder","transform":{{"position_m":[0,0,0],"rotation_xyzw":[0,0,0,1],"scale":[1,1,1]}},"geometry_asset_id":null}}],"geometry_assets":[],"bodies":[],"reference_frames":[],"joints":[]}}"#
        );
        let project = deserialize_project(&json).expect("migrate v2");
        assert_eq!(project.schema_version, 3);
        assert_eq!(project.project_id, project_id);
        assert_eq!(project.components[0].id, component_id);
        assert_eq!(project.components[0].source_occurrence, None);
        assert!(project.cad_imports.is_empty());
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

        let object = object_path(&asset_store_path(&path), &asset.source_sha256);
        fs::write(&object, vec![b'x'; asset.source_byte_length as usize])
            .expect("tamper with same-length content");
        assert!(matches!(
            load_project(&path),
            Err(ProjectError::AssetHashMismatch { .. })
        ));
        fs::remove_file(&path).unwrap();
        let _ = fs::remove_dir_all(asset_store_path(&path));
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
        let _ = fs::remove_dir_all(asset_store_path(&path));
    }

    #[test]
    fn v1_starter_project_migrates() {
        let contents = include_str!("../../../examples/desktop-foundation/sample-project.json");
        let project = deserialize_project(contents).expect("migrate starter");
        assert_eq!(project.schema_version, 3);
        assert_eq!(project.name, "Starter Rover");
    }

    #[test]
    fn cad_import_hierarchy_and_component_links_round_trip() {
        let path = temp_path();
        let source = AssetObject::from_bytes(b"step source bytes".to_vec());
        let mesh = AssetObject::from_bytes(b"local mesh bytes".to_vec());
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Gear".to_owned(),
            source_file_name: "gearbox.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
        };
        let cad_import_id = Uuid::new_v4();
        let mut component = Component::imported_part("Gear", asset.id, Transform::identity());
        component.source_occurrence = Some(ComponentSourceOccurrence {
            cad_import_id,
            occurrence_source_id: "root/gear-instance".to_owned(),
        });
        let cad_import = CadImport {
            id: cad_import_id,
            source_file_name: "gearbox.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: vec!["Source mates are not imported".to_owned()],
            definitions: vec![
                CadDefinition {
                    source_id: "assembly:root".to_owned(),
                    name: "Gearbox".to_owned(),
                    kind: CadDefinitionKind::Assembly,
                    geometry_sha256: None,
                },
                CadDefinition {
                    source_id: "definition:gear".to_owned(),
                    name: "Gear".to_owned(),
                    kind: CadDefinitionKind::Part,
                    geometry_sha256: Some(mesh.sha256.clone()),
                },
            ],
            occurrences: vec![
                CadOccurrence {
                    source_id: "root".to_owned(),
                    definition_id: "assembly:root".to_owned(),
                    parent_occurrence_id: None,
                    name: "Gearbox".to_owned(),
                    transform_local_to_parent: Transform::identity(),
                },
                CadOccurrence {
                    source_id: "root/gear-instance".to_owned(),
                    definition_id: "definition:gear".to_owned(),
                    parent_occurrence_id: Some("root".to_owned()),
                    name: "Gear instance".to_owned(),
                    transform_local_to_parent: Transform {
                        position_m: [0.01, 0.0, 0.0],
                        ..Transform::identity()
                    },
                },
            ],
        };

        let mut project = ProjectDocument::new("CAD hierarchy");
        let body = AssemblyBody::new("Gear body", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));
        project.cad_imports.push(cad_import);
        let objects = vec![source, mesh];

        save_project_with_assets(&path, &project, &objects).expect("save source hierarchy");
        let loaded = load_project(&path).expect("reopen source hierarchy");
        assert_eq!(loaded, project);
        assert_eq!(loaded.cad_imports[0].occurrences.len(), 2);
        assert_eq!(
            loaded.components[0]
                .source_occurrence
                .as_ref()
                .expect("component source link")
                .occurrence_source_id,
            "root/gear-instance"
        );

        let copy = temp_path();
        save_project_with_assets_from(&copy, &loaded, &[], Some(&path))
            .expect("Save As copies CAD source and geometry objects");
        assert_eq!(load_project(&copy).expect("load Save As copy"), loaded);

        for project_path in [&path, &copy] {
            fs::remove_file(project_path).unwrap();
            let _ = fs::remove_dir_all(asset_store_path(project_path));
        }
    }

    #[test]
    fn cad_import_hierarchy_cycles_and_bad_component_links_are_rejected() {
        let source = AssetObject::from_bytes(b"step source".to_vec());
        let mesh = AssetObject::from_bytes(b"mesh".to_vec());
        let mut project = ProjectDocument::new("Invalid CAD hierarchy");
        let asset = GeometryAsset {
            id: Uuid::new_v4(),
            name: "Part".to_owned(),
            source_file_name: "part.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
        };
        let mut component = Component::imported_part("Part", asset.id, Transform::identity());
        let cad_import_id = Uuid::new_v4();
        component.source_occurrence = None;
        let mut cad_import = CadImport {
            id: cad_import_id,
            source_file_name: "part.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
            definitions: vec![
                CadDefinition {
                    source_id: "assembly-def".to_owned(),
                    name: "Assembly".to_owned(),
                    kind: CadDefinitionKind::Assembly,
                    geometry_sha256: None,
                },
                CadDefinition {
                    source_id: "part-def".to_owned(),
                    name: "Part".to_owned(),
                    kind: CadDefinitionKind::Part,
                    geometry_sha256: Some(mesh.sha256.clone()),
                },
            ],
            occurrences: vec![
                CadOccurrence {
                    source_id: "assembly-1".to_owned(),
                    definition_id: "assembly-def".to_owned(),
                    parent_occurrence_id: Some("assembly-2".to_owned()),
                    name: "Assembly 1".to_owned(),
                    transform_local_to_parent: Transform::identity(),
                },
                CadOccurrence {
                    source_id: "assembly-2".to_owned(),
                    definition_id: "assembly-def".to_owned(),
                    parent_occurrence_id: Some("assembly-1".to_owned()),
                    name: "Assembly 2".to_owned(),
                    transform_local_to_parent: Transform::identity(),
                },
                CadOccurrence {
                    source_id: "part-1".to_owned(),
                    definition_id: "part-def".to_owned(),
                    parent_occurrence_id: None,
                    name: "Part 1".to_owned(),
                    transform_local_to_parent: Transform::identity(),
                },
            ],
        };
        let body = AssemblyBody::new("Part", component.id, true);
        project.components.push(component);
        project.geometry_assets.push(asset);
        project.bodies.push(body.clone());
        project.reference_frames.push(ReferenceFrame::new(
            "Origin",
            body.id,
            Transform::identity(),
        ));
        project.cad_imports.push(cad_import.clone());
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message)) if message.contains("cycle")
        ));

        cad_import.occurrences.truncate(1);
        cad_import.occurrences[0].parent_occurrence_id = None;
        project.components[0].source_occurrence = Some(ComponentSourceOccurrence {
            cad_import_id,
            occurrence_source_id: "part-1".to_owned(),
        });
        project.cad_imports[0] = cad_import.clone();
        project.components[0]
            .source_occurrence
            .as_mut()
            .unwrap()
            .occurrence_source_id = "missing".to_owned();
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message)) if message.contains("missing CAD occurrence")
        ));

        cad_import.definitions = vec![CadDefinition {
            source_id: "part-def".to_owned(),
            name: "Part".to_owned(),
            kind: CadDefinitionKind::Part,
            geometry_sha256: Some(mesh.sha256.clone()),
        }];
        cad_import.occurrences = vec![CadOccurrence {
            source_id: "part-1".to_owned(),
            definition_id: "part-def".to_owned(),
            parent_occurrence_id: None,
            name: "Part 1".to_owned(),
            transform_local_to_parent: Transform {
                scale: [2.0, 1.0, 1.0],
                ..Transform::identity()
            },
        }];
        project.components[0]
            .source_occurrence
            .as_mut()
            .unwrap()
            .occurrence_source_id = "part-1".to_owned();
        project.cad_imports[0] = cad_import.clone();
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message)) if message.contains("non-rigid scale")
        ));

        cad_import.occurrences[0].transform_local_to_parent = Transform::identity();
        project.cad_imports[0] = cad_import.clone();
        project.components[0].kind = ComponentKind::Placeholder;
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message)) if message.contains("not a part component")
        ));

        project.components[0].kind = ComponentKind::Part;
        cad_import.occurrences.clear();
        project.cad_imports[0] = cad_import;
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message)) if message.contains("no definition/occurrence hierarchy")
        ));
    }

    #[test]
    fn cad_import_hierarchy_depth_is_bounded() {
        let mut project = ProjectDocument::new("Bounded CAD hierarchy");
        let mut occurrences = Vec::with_capacity(MAX_CAD_OCCURRENCE_DEPTH);
        for index in 0..MAX_CAD_OCCURRENCE_DEPTH {
            occurrences.push(CadOccurrence {
                source_id: format!("assembly-{index}"),
                definition_id: "assembly-definition".to_owned(),
                parent_occurrence_id: (index > 0).then(|| format!("assembly-{}", index - 1)),
                name: format!("Assembly {index}"),
                transform_local_to_parent: Transform::identity(),
            });
        }
        project.cad_imports.push(CadImport {
            id: Uuid::new_v4(),
            source_file_name: "nested.step".to_owned(),
            source_format: GeometryFormat::Step,
            source_sha256: "a".repeat(64),
            source_byte_length: 1,
            source_unit: LengthUnit::Millimeter,
            source_up_axis: UpAxis::Z,
            importer: "mecha-import".to_owned(),
            importer_version: "test".to_owned(),
            warnings: Vec::new(),
            definitions: vec![CadDefinition {
                source_id: "assembly-definition".to_owned(),
                name: "Assembly".to_owned(),
                kind: CadDefinitionKind::Assembly,
                geometry_sha256: None,
            }],
            occurrences,
        });

        // Reverse the records so parent entries appear after their children;
        // depth validation must not depend on source record ordering.
        project.cad_imports[0].occurrences.reverse();
        validate_project(&project).expect("the configured maximum hierarchy depth is accepted");
        project.cad_imports[0].occurrences.push(CadOccurrence {
            source_id: format!("assembly-{MAX_CAD_OCCURRENCE_DEPTH}"),
            definition_id: "assembly-definition".to_owned(),
            parent_occurrence_id: Some(format!("assembly-{}", MAX_CAD_OCCURRENCE_DEPTH - 1)),
            name: "Over-depth assembly".to_owned(),
            transform_local_to_parent: Transform::identity(),
        });
        assert!(matches!(
            validate_project(&project),
            Err(ProjectError::InvalidProject(message))
                if message.contains("maximum hierarchy depth")
        ));
    }

}
