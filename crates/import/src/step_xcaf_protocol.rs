//! Bounded decoder for the versioned STEP/XCAF helper protocol.
//!
//! This module decodes and validates the versioned response from the
//! MechaLab XCAF helper before the STEP adapter constructs an import model.

use serde::Deserialize;
use std::collections::{HashMap, HashSet};
use thiserror::Error;

const MAGIC: &[u8; 8] = b"MLXCAF01";
const PROTOCOL_VERSION: u32 = 1;
const MESH_MAGIC: &[u8; 8] = b"MLMESH01";
const MESH_HEADER_BYTES: usize = 24;

#[derive(Clone, Copy, Debug)]
pub struct StepXcafProtocolLimits {
    pub max_manifest_bytes: usize,
    pub max_definitions: usize,
    pub max_occurrences: usize,
    pub max_hierarchy_depth: usize,
    pub max_geometry_records: usize,
    pub max_record_id_bytes: usize,
    pub max_mesh_record_bytes: usize,
    pub max_total_payload_bytes: usize,
}

impl Default for StepXcafProtocolLimits {
    fn default() -> Self {
        Self {
            max_manifest_bytes: 64 * 1024 * 1024,
            max_definitions: 100_000,
            max_occurrences: 1_000_000,
            max_hierarchy_depth: 512,
            max_geometry_records: 100_000,
            max_record_id_bytes: 4096,
            max_mesh_record_bytes: 512 * 1024 * 1024,
            max_total_payload_bytes: 2 * 1024 * 1024 * 1024,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct StepXcafBundle {
    pub manifest: StepXcafManifest,
    pub geometry: Vec<StepXcafGeometryPayload>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StepXcafGeometryPayload {
    pub record_id: String,
    pub mesh_bytes: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafManifest {
    pub protocol_version: u32,
    pub source_document_sha256: String,
    pub backend: StepXcafBackend,
    pub step_schema: Option<String>,
    /// Units declared by the source STEP representation contexts.
    pub file_length_units: Vec<StepXcafFileUnit>,
    /// Label for the internal OCCT coordinate unit used after transfer.
    pub document_length_unit: String,
    /// Meters per internal OCCT document unit, distinct from source STEP units.
    pub document_meters_per_unit: Option<f64>,
    pub coordinate_convention: String,
    pub definitions: Vec<StepXcafDefinition>,
    pub occurrences: Vec<StepXcafOccurrence>,
    pub diagnostics: Vec<StepXcafDiagnostic>,
    pub geometry_records: Vec<StepXcafGeometryRecord>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafBackend {
    pub occt_version: String,
    pub helper_version: String,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafFileUnit {
    pub name: String,
    pub meters_per_unit: Option<f64>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StepXcafDefinitionKind {
    Part,
    Assembly,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StepXcafAppearanceStatus {
    Preserved,
    PartiallyPreserved,
    NotSupported,
    NotPresent,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafDefinition {
    pub source_id: String,
    pub name: String,
    pub kind: StepXcafDefinitionKind,
    pub geometry_record_id: Option<String>,
    pub appearance_status: StepXcafAppearanceStatus,
    pub source_label: String,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StepXcafPlacementStatus {
    Resolved,
    Unresolved,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafOccurrence {
    pub source_id: String,
    pub definition_id: String,
    pub parent_occurrence_id: Option<String>,
    pub name: String,
    /// Row-major affine matrix multiplying column vectors.
    pub transform_local_to_parent: [[f64; 4]; 4],
    pub placement_status: StepXcafPlacementStatus,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafDiagnostic {
    pub code: String,
    pub message: String,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafGeometryRecord {
    pub record_id: String,
    pub definition_id: String,
    pub mesh_encoding: String,
    pub vertex_count: u64,
    pub index_count: u64,
    pub payload_byte_length: u64,
}

#[derive(Clone, Debug, Eq, PartialEq, Error)]
pub enum StepXcafProtocolError {
    #[error("STEP/XCAF protocol frame is truncated")]
    Truncated,
    #[error("STEP/XCAF protocol magic is invalid")]
    InvalidMagic,
    #[error("unsupported STEP/XCAF protocol version {0}")]
    UnsupportedVersion(u32),
    #[error("STEP/XCAF manifest exceeds the configured limit")]
    ManifestTooLarge,
    #[error("STEP/XCAF geometry-record count exceeds the configured limit")]
    TooManyGeometryRecords,
    #[error("STEP/XCAF record ID length is invalid")]
    InvalidRecordIdLength,
    #[error("STEP/XCAF record ID is not valid UTF-8")]
    InvalidRecordIdEncoding,
    #[error("STEP/XCAF geometry record exceeds the configured limit")]
    MeshTooLarge,
    #[error("STEP/XCAF payload exceeds the configured aggregate limit")]
    TotalPayloadTooLarge,
    #[error("STEP/XCAF frame has trailing bytes")]
    TrailingBytes,
    #[error("STEP/XCAF manifest JSON is invalid: {0}")]
    InvalidManifest(String),
    #[error("STEP/XCAF manifest version does not match the frame version")]
    ManifestVersionMismatch,
    #[error("STEP/XCAF source document SHA-256 is invalid or does not match the input")]
    SourceDigestMismatch,
    #[error("STEP/XCAF manifest field is invalid: {0}")]
    InvalidField(&'static str),
    #[error("STEP/XCAF definition ID is empty or duplicated: {0}")]
    DuplicateDefinitionId(String),
    #[error("STEP/XCAF occurrence ID is empty or duplicated: {0}")]
    DuplicateOccurrenceId(String),
    #[error("STEP/XCAF occurrence references missing definition: {0}")]
    MissingDefinition(String),
    #[error("STEP/XCAF occurrence references missing parent: {0}")]
    MissingParent(String),
    #[error("STEP/XCAF occurrence hierarchy contains a cycle at: {0}")]
    HierarchyCycle(String),
    #[error("STEP/XCAF occurrence hierarchy exceeds the configured depth")]
    HierarchyTooDeep,
    #[error("STEP/XCAF occurrence transform is not a finite rigid transform: {0}")]
    InvalidTransform(String),
    #[error("STEP/XCAF geometry record ID is empty or duplicated: {0}")]
    DuplicateGeometryRecordId(String),
    #[error("STEP/XCAF geometry record references missing definition: {0}")]
    GeometryMissingDefinition(String),
    #[error("STEP/XCAF geometry record mapping is inconsistent: {0}")]
    GeometryMappingMismatch(String),
    #[error("STEP/XCAF geometry payload is invalid: {0}")]
    InvalidMesh(String),
}

#[derive(Clone, Copy)]
struct FrameCursor<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> FrameCursor<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, offset: 0 }
    }

    fn take(&mut self, length: usize) -> Result<&'a [u8], StepXcafProtocolError> {
        let end = self
            .offset
            .checked_add(length)
            .ok_or(StepXcafProtocolError::Truncated)?;
        let value = self
            .bytes
            .get(self.offset..end)
            .ok_or(StepXcafProtocolError::Truncated)?;
        self.offset = end;
        Ok(value)
    }

    fn u32(&mut self) -> Result<u32, StepXcafProtocolError> {
        let bytes: [u8; 4] = self
            .take(4)?
            .try_into()
            .map_err(|_| StepXcafProtocolError::Truncated)?;
        Ok(u32::from_le_bytes(bytes))
    }

    fn u64(&mut self) -> Result<u64, StepXcafProtocolError> {
        let bytes: [u8; 8] = self
            .take(8)?
            .try_into()
            .map_err(|_| StepXcafProtocolError::Truncated)?;
        Ok(u64::from_le_bytes(bytes))
    }

    fn finished(self) -> bool {
        self.offset == self.bytes.len()
    }
}

/// Decode and validate one complete helper response.
///
/// The expected digest must be computed by MechaLab from the original source
/// file bytes. The helper's digest is not trusted as an independent source of
/// truth.
pub fn decode_step_xcaf_bundle(
    bytes: &[u8],
    expected_source_sha256: &str,
    limits: StepXcafProtocolLimits,
) -> Result<StepXcafBundle, StepXcafProtocolError> {
    let mut cursor = FrameCursor::new(bytes);
    if cursor.take(MAGIC.len())? != MAGIC {
        return Err(StepXcafProtocolError::InvalidMagic);
    }
    let version = cursor.u32()?;
    if version != PROTOCOL_VERSION {
        return Err(StepXcafProtocolError::UnsupportedVersion(version));
    }
    let manifest_length =
        usize::try_from(cursor.u64()?).map_err(|_| StepXcafProtocolError::ManifestTooLarge)?;
    if manifest_length > limits.max_manifest_bytes {
        return Err(StepXcafProtocolError::ManifestTooLarge);
    }
    let manifest_bytes = cursor.take(manifest_length)?;
    let manifest: StepXcafManifest = serde_json::from_slice(manifest_bytes)
        .map_err(|error| StepXcafProtocolError::InvalidManifest(error.to_string()))?;
    if manifest.protocol_version != version {
        return Err(StepXcafProtocolError::ManifestVersionMismatch);
    }
    validate_manifest(&manifest, expected_source_sha256, limits)?;

    let geometry_count = usize::try_from(cursor.u32()?)
        .map_err(|_| StepXcafProtocolError::TooManyGeometryRecords)?;
    if geometry_count > limits.max_geometry_records
        || geometry_count != manifest.geometry_records.len()
    {
        return Err(StepXcafProtocolError::TooManyGeometryRecords);
    }

    let mut expected_records = HashMap::with_capacity(manifest.geometry_records.len());
    for record in &manifest.geometry_records {
        expected_records.insert(record.record_id.as_str(), record);
    }

    let mut geometry = Vec::with_capacity(geometry_count);
    let mut seen = HashSet::with_capacity(geometry_count);
    let mut total_payload_bytes = manifest_length;
    for _ in 0..geometry_count {
        let id_length = usize::try_from(cursor.u32()?)
            .map_err(|_| StepXcafProtocolError::InvalidRecordIdLength)?;
        if id_length == 0 || id_length > limits.max_record_id_bytes {
            return Err(StepXcafProtocolError::InvalidRecordIdLength);
        }
        let record_id = std::str::from_utf8(cursor.take(id_length)?)
            .map_err(|_| StepXcafProtocolError::InvalidRecordIdEncoding)?
            .to_owned();
        if !seen.insert(record_id.clone()) {
            return Err(StepXcafProtocolError::DuplicateGeometryRecordId(record_id));
        }
        let payload_length =
            usize::try_from(cursor.u64()?).map_err(|_| StepXcafProtocolError::MeshTooLarge)?;
        if payload_length > limits.max_mesh_record_bytes {
            return Err(StepXcafProtocolError::MeshTooLarge);
        }
        total_payload_bytes = total_payload_bytes
            .checked_add(id_length)
            .and_then(|value| value.checked_add(payload_length))
            .ok_or(StepXcafProtocolError::TotalPayloadTooLarge)?;
        if total_payload_bytes > limits.max_total_payload_bytes {
            return Err(StepXcafProtocolError::TotalPayloadTooLarge);
        }
        let mesh_bytes = cursor.take(payload_length)?.to_vec();
        let record = expected_records
            .get(record_id.as_str())
            .ok_or_else(|| StepXcafProtocolError::GeometryMappingMismatch(record_id.clone()))?;
        if u64::try_from(payload_length).ok() != Some(record.payload_byte_length) {
            return Err(StepXcafProtocolError::GeometryMappingMismatch(
                record_id.clone(),
            ));
        }
        validate_mesh_payload(&record_id, record, &mesh_bytes)?;
        geometry.push(StepXcafGeometryPayload {
            record_id,
            mesh_bytes,
        });
    }
    if !cursor.finished() {
        return Err(StepXcafProtocolError::TrailingBytes);
    }
    if seen.len() != expected_records.len() {
        return Err(StepXcafProtocolError::GeometryMappingMismatch(
            "not all declared geometry records were supplied".to_owned(),
        ));
    }

    Ok(StepXcafBundle { manifest, geometry })
}

fn valid_sha256(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn validate_manifest(
    manifest: &StepXcafManifest,
    expected_source_sha256: &str,
    limits: StepXcafProtocolLimits,
) -> Result<(), StepXcafProtocolError> {
    if manifest.protocol_version != PROTOCOL_VERSION {
        return Err(StepXcafProtocolError::ManifestVersionMismatch);
    }
    if !valid_sha256(&manifest.source_document_sha256)
        || !valid_sha256(expected_source_sha256)
        || !manifest
            .source_document_sha256
            .eq_ignore_ascii_case(expected_source_sha256)
    {
        return Err(StepXcafProtocolError::SourceDigestMismatch);
    }
    if manifest.backend.occt_version.trim().is_empty()
        || manifest.backend.helper_version.trim().is_empty()
        || manifest.document_length_unit.trim().is_empty()
        || manifest.coordinate_convention.trim().is_empty()
        || manifest
            .document_meters_per_unit
            .is_some_and(|scale| !scale.is_finite() || scale <= 0.0)
    {
        return Err(StepXcafProtocolError::InvalidField(
            "backend/unit/convention",
        ));
    }
    if manifest.definitions.is_empty()
        || manifest.definitions.len() > limits.max_definitions
        || manifest.occurrences.is_empty()
        || manifest.occurrences.len() > limits.max_occurrences
    {
        return Err(StepXcafProtocolError::InvalidField(
            "definition/occurrence count",
        ));
    }
    for unit in &manifest.file_length_units {
        if unit.name.trim().is_empty()
            || unit
                .meters_per_unit
                .is_some_and(|scale| !scale.is_finite() || scale <= 0.0)
        {
            return Err(StepXcafProtocolError::InvalidField("file length unit"));
        }
    }

    let mut definitions = HashMap::with_capacity(manifest.definitions.len());
    for definition in &manifest.definitions {
        if definition.source_id.trim().is_empty()
            || definition.name.trim().is_empty()
            || definition.source_label.trim().is_empty()
        {
            return Err(StepXcafProtocolError::InvalidField(
                "definition identity/name",
            ));
        }
        if definitions
            .insert(definition.source_id.as_str(), definition)
            .is_some()
        {
            return Err(StepXcafProtocolError::DuplicateDefinitionId(
                definition.source_id.clone(),
            ));
        }
    }

    let mut occurrences = HashMap::with_capacity(manifest.occurrences.len());
    for occurrence in &manifest.occurrences {
        if occurrence.source_id.trim().is_empty() || occurrence.name.trim().is_empty() {
            return Err(StepXcafProtocolError::InvalidField(
                "occurrence identity/name",
            ));
        }
        if occurrences
            .insert(occurrence.source_id.as_str(), occurrence)
            .is_some()
        {
            return Err(StepXcafProtocolError::DuplicateOccurrenceId(
                occurrence.source_id.clone(),
            ));
        }
        if !definitions.contains_key(occurrence.definition_id.as_str()) {
            return Err(StepXcafProtocolError::MissingDefinition(
                occurrence.definition_id.clone(),
            ));
        }
        if occurrence.placement_status != StepXcafPlacementStatus::Resolved {
            return Err(StepXcafProtocolError::InvalidTransform(
                occurrence.source_id.clone(),
            ));
        }
        if !is_rigid_transform(&occurrence.transform_local_to_parent) {
            return Err(StepXcafProtocolError::InvalidTransform(
                occurrence.source_id.clone(),
            ));
        }
    }
    for occurrence in &manifest.occurrences {
        if let Some(parent_id) = occurrence.parent_occurrence_id.as_deref() {
            let parent = occurrences
                .get(parent_id)
                .ok_or_else(|| StepXcafProtocolError::MissingParent(parent_id.to_owned()))?;
            let parent_definition =
                definitions
                    .get(parent.definition_id.as_str())
                    .ok_or_else(|| {
                        StepXcafProtocolError::MissingDefinition(parent.definition_id.clone())
                    })?;
            if parent_definition.kind != StepXcafDefinitionKind::Assembly {
                return Err(StepXcafProtocolError::InvalidField(
                    "parent occurrence does not reference an assembly definition",
                ));
            }
        }
    }

    if manifest.geometry_records.len() > limits.max_geometry_records {
        return Err(StepXcafProtocolError::TooManyGeometryRecords);
    }
    validate_hierarchy(&manifest.occurrences, limits.max_hierarchy_depth)?;
    validate_geometry_mappings(manifest, &definitions)?;
    Ok(())
}

fn validate_hierarchy(
    occurrences: &[StepXcafOccurrence],
    max_depth: usize,
) -> Result<(), StepXcafProtocolError> {
    let parents: HashMap<&str, Option<&str>> = occurrences
        .iter()
        .map(|occurrence| {
            (
                occurrence.source_id.as_str(),
                occurrence.parent_occurrence_id.as_deref(),
            )
        })
        .collect();
    let mut depths = HashMap::with_capacity(occurrences.len());
    let mut root_count = 0;
    for occurrence in occurrences {
        if occurrence.parent_occurrence_id.is_none() {
            root_count += 1;
        }

        // Resolve each parent chain iteratively. Memoized depths keep this
        // linear even when the source lists children before their parents.
        let mut path = Vec::new();
        let mut active = HashSet::new();
        let mut current = Some(occurrence.source_id.as_str());
        let mut depth = 0;
        while let Some(id) = current {
            if let Some(known_depth) = depths.get(id) {
                depth = *known_depth;
                break;
            }
            if !active.insert(id) {
                return Err(StepXcafProtocolError::HierarchyCycle(id.to_owned()));
            }
            path.push(id);
            current = parents
                .get(id)
                .copied()
                .ok_or_else(|| StepXcafProtocolError::MissingParent(id.to_owned()))?;
        }
        for id in path.into_iter().rev() {
            depth += 1;
            if depth > max_depth {
                return Err(StepXcafProtocolError::HierarchyTooDeep);
            }
            depths.insert(id, depth);
        }
    }
    if root_count == 0 {
        return Err(StepXcafProtocolError::InvalidField(
            "occurrence hierarchy has no roots",
        ));
    }
    Ok(())
}

fn validate_geometry_mappings(
    manifest: &StepXcafManifest,
    definitions: &HashMap<&str, &StepXcafDefinition>,
) -> Result<(), StepXcafProtocolError> {
    let mut geometry_by_id = HashMap::with_capacity(manifest.geometry_records.len());
    let mut definitions_with_geometry = HashSet::with_capacity(manifest.geometry_records.len());
    for record in &manifest.geometry_records {
        if record.record_id.trim().is_empty()
            || record.definition_id.trim().is_empty()
            || record.mesh_encoding != "MLMESH01"
            || record.vertex_count == 0
            || record.index_count == 0
            || !record.index_count.is_multiple_of(3)
            || record.payload_byte_length < MESH_HEADER_BYTES as u64
        {
            return Err(StepXcafProtocolError::InvalidField(
                "geometry record metadata",
            ));
        }
        if geometry_by_id
            .insert(record.record_id.as_str(), record)
            .is_some()
        {
            return Err(StepXcafProtocolError::DuplicateGeometryRecordId(
                record.record_id.clone(),
            ));
        }
        let definition = definitions
            .get(record.definition_id.as_str())
            .ok_or_else(|| {
                StepXcafProtocolError::GeometryMissingDefinition(record.definition_id.clone())
            })?;
        if definition.geometry_record_id.as_deref() != Some(record.record_id.as_str()) {
            return Err(StepXcafProtocolError::GeometryMappingMismatch(
                record.record_id.clone(),
            ));
        }
        if !definitions_with_geometry.insert(record.definition_id.as_str()) {
            return Err(StepXcafProtocolError::GeometryMappingMismatch(
                record.definition_id.clone(),
            ));
        }
    }
    for definition in &manifest.definitions {
        if let Some(record_id) = definition.geometry_record_id.as_deref() {
            let record = geometry_by_id.get(record_id).ok_or_else(|| {
                StepXcafProtocolError::GeometryMappingMismatch(definition.source_id.clone())
            })?;
            if record.definition_id != definition.source_id {
                return Err(StepXcafProtocolError::GeometryMappingMismatch(
                    definition.source_id.clone(),
                ));
            }
        }
    }
    Ok(())
}

fn is_rigid_transform(matrix: &[[f64; 4]; 4]) -> bool {
    if matrix.iter().flatten().any(|value| !value.is_finite()) {
        return false;
    }
    let tolerance = 1.0e-8;
    if matrix[3][0].abs() > tolerance
        || matrix[3][1].abs() > tolerance
        || matrix[3][2].abs() > tolerance
        || (matrix[3][3] - 1.0).abs() > tolerance
    {
        return false;
    }
    for row_a in 0..3 {
        for row_b in 0..3 {
            let dot: f64 = (0..3)
                .map(|column| matrix[row_a][column] * matrix[row_b][column])
                .sum();
            let expected = if row_a == row_b { 1.0 } else { 0.0 };
            if (dot - expected).abs() > tolerance {
                return false;
            }
        }
    }
    let a = matrix[0];
    let b = matrix[1];
    let c = matrix[2];
    let determinant = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0]);
    (determinant - 1.0).abs() <= tolerance
}

fn validate_mesh_payload(
    record_id: &str,
    record: &StepXcafGeometryRecord,
    bytes: &[u8],
) -> Result<(), StepXcafProtocolError> {
    if bytes.len() < MESH_HEADER_BYTES || bytes.get(..8) != Some(MESH_MAGIC) {
        return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()));
    }
    let vertex_count = u64::from_le_bytes(
        bytes[8..16]
            .try_into()
            .map_err(|_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?,
    );
    let index_count = u64::from_le_bytes(
        bytes[16..24]
            .try_into()
            .map_err(|_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?,
    );
    if vertex_count != record.vertex_count
        || index_count != record.index_count
        || vertex_count == 0
        || index_count == 0
        || !index_count.is_multiple_of(3)
        || vertex_count > 20_000_000
        || index_count > 60_000_000
    {
        return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()));
    }
    let vertex_bytes = vertex_count
        .checked_mul(12)
        .and_then(|value| usize::try_from(value).ok())
        .ok_or_else(|| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?;
    let index_bytes = index_count
        .checked_mul(4)
        .and_then(|value| usize::try_from(value).ok())
        .ok_or_else(|| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?;
    let expected_length = MESH_HEADER_BYTES
        .checked_add(vertex_bytes)
        .and_then(|value| value.checked_add(index_bytes))
        .ok_or_else(|| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?;
    if bytes.len() != expected_length
        || u64::try_from(bytes.len()).ok() != Some(record.payload_byte_length)
    {
        return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()));
    }
    let vertex_end = MESH_HEADER_BYTES + vertex_bytes;
    for chunk in bytes[MESH_HEADER_BYTES..vertex_end].chunks_exact(4) {
        let value = f32::from_le_bytes(
            chunk
                .try_into()
                .map_err(|_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?,
        );
        if !value.is_finite() {
            return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()));
        }
    }
    for chunk in bytes[vertex_end..].chunks_exact(4) {
        let index = u32::from_le_bytes(
            chunk
                .try_into()
                .map_err(|_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?,
        );
        if u64::from(index) >= vertex_count {
            return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh_bytes() -> Vec<u8> {
        let mut bytes = Vec::new();
        bytes.extend_from_slice(MESH_MAGIC);
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for vertex in [
            [0.0_f32, 0.0, 0.0],
            [1.0_f32, 0.0, 0.0],
            [0.0_f32, 1.0, 0.0],
        ] {
            for value in vertex {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        bytes
    }

    fn manifest_json(source_sha256: &str, payload_length: usize) -> Vec<u8> {
        format!(
            r#"{{
                "protocol_version":1,
                "source_document_sha256":"{source_sha256}",
                "backend":{{"occt_version":"7.8.1","helper_version":"mecha-xcaf-1"}},
                "step_schema":"AP214",
                "file_length_units":[{{"name":"CENTI_METRE","meters_per_unit":0.01}}],
                "document_length_unit":"occt_document_unit",
                "document_meters_per_unit":0.001,
                "coordinate_convention":"right_handed_z_up",
                "definitions":[
                    {{"source_id":"root-def","name":"Gearbox","kind":"assembly","geometry_record_id":null,"appearance_status":"not_present","source_label":"0:1"}},
                    {{"source_id":"gear-def","name":"Gear","kind":"part","geometry_record_id":"mesh-gear","appearance_status":"not_supported","source_label":"0:1:1"}}
                ],
                "occurrences":[
                    {{"source_id":"root-occ","definition_id":"root-def","parent_occurrence_id":null,"name":"Gearbox","transform_local_to_parent":[[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"placement_status":"resolved"}},
                    {{"source_id":"gear-left","definition_id":"gear-def","parent_occurrence_id":"root-occ","name":"Gear left","transform_local_to_parent":[[1.0,0.0,0.0,0.01],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"placement_status":"resolved"}},
                    {{"source_id":"gear-right","definition_id":"gear-def","parent_occurrence_id":"root-occ","name":"Gear right","transform_local_to_parent":[[1.0,0.0,0.0,-0.01],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"placement_status":"resolved"}}
                ],
                "diagnostics":[],
                "geometry_records":[{{"record_id":"mesh-gear","definition_id":"gear-def","mesh_encoding":"MLMESH01","vertex_count":3,"index_count":3,"payload_byte_length":{payload_length}}}]
            }}"#
        )
        .into_bytes()
    }

    fn wire(source_sha256: &str) -> Vec<u8> {
        let mesh = mesh_bytes();
        let manifest = manifest_json(source_sha256, mesh.len());
        let mut frame = Vec::new();
        frame.extend_from_slice(MAGIC);
        frame.extend_from_slice(&PROTOCOL_VERSION.to_le_bytes());
        frame.extend_from_slice(&(manifest.len() as u64).to_le_bytes());
        frame.extend_from_slice(&manifest);
        frame.extend_from_slice(&1_u32.to_le_bytes());
        frame.extend_from_slice(&(b"mesh-gear".len() as u32).to_le_bytes());
        frame.extend_from_slice(b"mesh-gear");
        frame.extend_from_slice(&(mesh.len() as u64).to_le_bytes());
        frame.extend_from_slice(&mesh);
        frame
    }

    const SOURCE_SHA: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    #[test]
    fn decodes_repeated_instances_sharing_one_definition_geometry() {
        let result = decode_step_xcaf_bundle(
            &wire(SOURCE_SHA),
            SOURCE_SHA,
            StepXcafProtocolLimits::default(),
        )
        .expect("valid XCAF helper response");

        assert_eq!(result.manifest.definitions.len(), 2);
        assert_eq!(result.manifest.occurrences.len(), 3);
        assert_eq!(result.manifest.file_length_units[0].name, "CENTI_METRE");
        assert_eq!(
            result.manifest.file_length_units[0].meters_per_unit,
            Some(0.01)
        );
        assert_eq!(result.manifest.document_meters_per_unit, Some(0.001));
        assert_eq!(
            result.manifest.occurrences[1].definition_id,
            result.manifest.occurrences[2].definition_id
        );
        assert_ne!(
            result.manifest.occurrences[1].source_id,
            result.manifest.occurrences[2].source_id
        );
        assert_eq!(result.geometry.len(), 1);
        assert_eq!(result.geometry[0].record_id, "mesh-gear");
    }

    #[test]
    fn rejects_wrong_magic_version_digest_and_trailing_bytes() {
        let mut frame = wire(SOURCE_SHA);
        frame[0] = b'X';
        assert_eq!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default())
                .unwrap_err(),
            StepXcafProtocolError::InvalidMagic
        );

        let mut frame = wire(SOURCE_SHA);
        frame[8..12].copy_from_slice(&2_u32.to_le_bytes());
        assert_eq!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default())
                .unwrap_err(),
            StepXcafProtocolError::UnsupportedVersion(2)
        );

        assert_eq!(
            decode_step_xcaf_bundle(
                &wire(SOURCE_SHA),
                "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
                StepXcafProtocolLimits::default()
            )
            .unwrap_err(),
            StepXcafProtocolError::SourceDigestMismatch
        );

        let mut frame = wire(SOURCE_SHA);
        frame.push(0);
        assert_eq!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default())
                .unwrap_err(),
            StepXcafProtocolError::TrailingBytes
        );
    }

    #[test]
    fn rejects_truncation_and_configured_length_limits() {
        let frame = wire(SOURCE_SHA);
        for end in 0..frame.len() {
            assert_eq!(
                decode_step_xcaf_bundle(
                    &frame[..end],
                    SOURCE_SHA,
                    StepXcafProtocolLimits::default()
                )
                .unwrap_err(),
                StepXcafProtocolError::Truncated
            );
        }

        let mut limits = StepXcafProtocolLimits::default();
        limits.max_manifest_bytes = 8;
        assert_eq!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, limits).unwrap_err(),
            StepXcafProtocolError::ManifestTooLarge
        );
    }

    #[test]
    fn rejects_invalid_parent_and_non_rigid_transform() {
        let mut json = String::from_utf8(manifest_json(SOURCE_SHA, mesh_bytes().len())).unwrap();
        json = json.replace(
            "\"parent_occurrence_id\":\"root-occ\"",
            "\"parent_occurrence_id\":\"missing\"",
        );
        let mut frame = wire(SOURCE_SHA);
        let old_manifest = manifest_json(SOURCE_SHA, mesh_bytes().len());
        let offset = 20;
        frame.splice(
            offset..offset + old_manifest.len(),
            json.as_bytes().iter().copied(),
        );
        let new_length = json.len() as u64;
        frame[12..20].copy_from_slice(&new_length.to_le_bytes());
        assert!(matches!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default()),
            Err(StepXcafProtocolError::MissingParent(_))
        ));

        let mut json = String::from_utf8(manifest_json(SOURCE_SHA, mesh_bytes().len())).unwrap();
        json = json.replace(
            "[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0]",
            "[2.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0]",
        );
        let mut frame = wire(SOURCE_SHA);
        let old_manifest = manifest_json(SOURCE_SHA, mesh_bytes().len());
        frame.splice(
            offset..offset + old_manifest.len(),
            json.as_bytes().iter().copied(),
        );
        frame[12..20].copy_from_slice(&(json.len() as u64).to_le_bytes());
        assert!(matches!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default()),
            Err(StepXcafProtocolError::InvalidTransform(_))
        ));
    }

    #[test]
    fn rejects_one_geometry_record_claimed_by_two_definitions() {
        let mut json = String::from_utf8(manifest_json(SOURCE_SHA, mesh_bytes().len())).unwrap();
        json = json.replace(
            "\"source_id\":\"root-def\",\"name\":\"Gearbox\",\"kind\":\"assembly\",\"geometry_record_id\":null",
            "\"source_id\":\"root-def\",\"name\":\"Gearbox\",\"kind\":\"assembly\",\"geometry_record_id\":\"mesh-gear\"",
        );
        let mesh = mesh_bytes();
        let mut frame = Vec::new();
        frame.extend_from_slice(MAGIC);
        frame.extend_from_slice(&PROTOCOL_VERSION.to_le_bytes());
        frame.extend_from_slice(&(json.len() as u64).to_le_bytes());
        frame.extend_from_slice(json.as_bytes());
        frame.extend_from_slice(&1_u32.to_le_bytes());
        frame.extend_from_slice(&(b"mesh-gear".len() as u32).to_le_bytes());
        frame.extend_from_slice(b"mesh-gear");
        frame.extend_from_slice(&(mesh.len() as u64).to_le_bytes());
        frame.extend_from_slice(&mesh);

        assert!(matches!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default()),
            Err(StepXcafProtocolError::GeometryMappingMismatch(_))
        ));
    }

    #[test]
    fn hierarchy_depth_is_checked_through_already_visited_parents() {
        let mut limits = StepXcafProtocolLimits::default();
        limits.max_hierarchy_depth = 1;
        assert_eq!(
            decode_step_xcaf_bundle(&wire(SOURCE_SHA), SOURCE_SHA, limits).unwrap_err(),
            StepXcafProtocolError::HierarchyTooDeep
        );
    }

    #[test]
    fn rejects_corrupt_mesh_payload_and_unreferenced_geometry() {
        let mut frame = wire(SOURCE_SHA);
        let last = frame.len() - 1;
        frame[last] = 0xff;
        assert!(matches!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default()),
            Err(StepXcafProtocolError::InvalidMesh(_))
        ));

        let mut frame = wire(SOURCE_SHA);
        let start = 20 + manifest_json(SOURCE_SHA, mesh_bytes().len()).len();
        frame[start..start + 4].copy_from_slice(&2_u32.to_le_bytes());
        assert_eq!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default())
                .unwrap_err(),
            StepXcafProtocolError::TooManyGeometryRecords
        );
    }
}
