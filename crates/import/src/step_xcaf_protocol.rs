//! Bounded decoder for the versioned OCCT/XCAF STEP and IGES helper protocol.
//!
//! The protocol supports STEP and IGES XCAF manifests. Native helper execution
//! remains opt-in and does not replace the legacy geometry-only STEP reader.

use serde::Deserialize;
use std::collections::{HashMap, HashSet};
use thiserror::Error;

const MAGIC: &[u8; 8] = b"MLXCAF01";
const PROTOCOL_VERSION: u32 = 4;
const MESH_MAGIC: &[u8; 8] = b"MLMESH01";
const MESH_HEADER_BYTES: usize = 24;

#[derive(Clone, Copy, Debug)]
pub struct StepXcafProtocolLimits {
    pub max_manifest_bytes: usize,
    pub max_definitions: usize,
    pub max_occurrences: usize,
    pub max_hierarchy_depth: usize,
    pub max_geometry_records: usize,
    pub max_cylindrical_features: usize,
    pub max_cylindrical_features_per_definition: usize,
    pub max_face_appearances: usize,
    pub max_face_appearances_per_geometry: usize,
    pub max_record_id_bytes: usize,
    pub max_mesh_record_bytes: usize,
    pub max_total_payload_bytes: usize,
}

impl Default for StepXcafProtocolLimits {
    fn default() -> Self {
        Self {
            max_manifest_bytes: 32 * 1024 * 1024,
            max_definitions: 50_000,
            max_occurrences: 250_000,
            max_hierarchy_depth: 512,
            max_geometry_records: 50_000,
            max_cylindrical_features: 50_000,
            max_cylindrical_features_per_definition: 4_096,
            max_face_appearances: 100_000,
            max_face_appearances_per_geometry: 4_096,
            max_record_id_bytes: 4096,
            max_mesh_record_bytes: 128 * 1024 * 1024,
            max_total_payload_bytes: 512 * 1024 * 1024,
        }
    }
}

impl StepXcafProtocolLimits {
    /// Maximum encoded frame size, including fixed framing headers. The
    /// decoder's aggregate payload limit already includes the manifest, record
    /// IDs and mesh bytes; only the fixed preamble and per-record length fields
    /// are additional.
    #[must_use]
    pub fn max_frame_bytes(&self) -> Option<usize> {
        let record_headers = self.max_geometry_records.checked_mul(12)?;
        self.max_total_payload_bytes
            .checked_add(24)?
            .checked_add(record_headers)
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
    pub source_format: XcafSourceFormat,
    pub source_document_sha256: String,
    pub backend: StepXcafBackend,
    pub step_schema: Option<String>,
    pub file_length_units: Vec<StepXcafFileUnit>,
    pub document_length_unit: String,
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
    pub meters_per_unit: f64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum XcafSourceFormat {
    Step,
    Iges,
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
    /// Uniform source-definition surface/base color in normalized sRGB RGBA.
    /// Null when the source definition has no supported uniform color.
    #[serde(default)]
    pub surface_color_rgba_srgb: Option<[f32; 4]>,
    pub source_label: String,
    pub cylindrical_features: Vec<StepXcafCylindricalFeature>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafCylindricalFeature {
    pub source_id: String,
    pub axis_origin: [f64; 3],
    pub axis_direction: [f64; 3],
    pub radius: f64,
    pub axial_extent: [f64; 2],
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
    #[serde(default)]
    pub face_appearances: Vec<StepXcafFaceAppearance>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepXcafFaceAppearance {
    pub source_id: String,
    pub first_index: u64,
    pub index_count: u64,
    pub base_color_srgba: [f32; 4],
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
    #[error("STEP/XCAF cylindrical-feature count exceeds the configured limit")]
    TooManyCylindricalFeatures,
    #[error("STEP/XCAF face-appearance count exceeds the configured limit")]
    TooManyFaceAppearances,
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
    if manifest_length > limits.max_total_payload_bytes {
        return Err(StepXcafProtocolError::TotalPayloadTooLarge);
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

/// Failure while launching or supervising the isolated Open CASCADE helper.
#[derive(Debug, Error)]
pub enum StepXcafProcessError {
    #[error("cannot inspect STEP source file {path}: {message}")]
    SourceFile { path: String, message: String },
    #[error("STEP/XCAF helper source file is empty")]
    EmptySource,
    #[error("STEP/XCAF helper source file exceeds {limit} bytes")]
    SourceTooLarge { limit: u64 },
    #[error("STEP/XCAF helper executable path must be absolute: {0}")]
    ExecutablePathNotAbsolute(String),
    #[error("failed to spawn STEP/XCAF helper {executable}: {message}")]
    Spawn { executable: String, message: String },
    #[error("STEP/XCAF helper did not expose the required output pipes")]
    PipeUnavailable,
    #[error("STEP/XCAF helper exceeded its {timeout_ms} ms execution timeout")]
    Timeout { timeout_ms: u128 },
    #[error("STEP/XCAF helper stdout exceeded the {limit} byte limit")]
    OutputTooLarge { limit: usize },
    #[error("configured STEP/XCAF protocol output limit exceeds the platform size limit")]
    FrameLimitOverflow,
    #[error("failed to read STEP/XCAF helper stdout: {0}")]
    StdoutRead(String),
    #[error("STEP/XCAF helper exited with status {status}: {stderr}")]
    Failed { status: String, stderr: String },
}

/// Launch the native helper without a shell and collect one bounded protocol
/// frame from stdout. The helper contract is:
///
/// `<executable> --input <source-path>`
///
/// stdout is reserved for the binary MLXCAF protocol frame; diagnostics belong
/// on stderr. The helper must not daemonize or leave descendants holding the
/// output pipes open. The caller must still pass the returned bytes to
/// `decode_step_xcaf_bundle` before trusting any content.
pub fn run_step_xcaf_helper(
    executable: &std::path::Path,
    source_path: &std::path::Path,
    timeout: std::time::Duration,
    max_stdout_bytes: usize,
) -> Result<Vec<u8>, StepXcafProcessError> {
    run_step_xcaf_helper_inner(
        executable,
        source_path,
        None,
        timeout,
        max_stdout_bytes,
        None,
    )
}

fn run_step_xcaf_helper_inner(
    executable: &std::path::Path,
    source_path: &std::path::Path,
    source_sha256: Option<&str>,
    timeout: std::time::Duration,
    max_stdout_bytes: usize,
    command_arguments: Option<&[std::ffi::OsString]>,
) -> Result<Vec<u8>, StepXcafProcessError> {
    use std::{
        io::Read,
        process::{Command, Stdio},
        sync::mpsc,
        thread,
        time::Instant,
    };

    const MAX_STDERR_BYTES: usize = 16 * 1024;
    const POLL_INTERVAL: std::time::Duration = std::time::Duration::from_millis(5);

    if !executable.is_absolute() {
        return Err(StepXcafProcessError::ExecutablePathNotAbsolute(
            executable.display().to_string(),
        ));
    }

    let metadata =
        std::fs::metadata(source_path).map_err(|error| StepXcafProcessError::SourceFile {
            path: source_path.display().to_string(),
            message: error.to_string(),
        })?;
    if !metadata.is_file() {
        return Err(StepXcafProcessError::SourceFile {
            path: source_path.display().to_string(),
            message: "source is not a regular file".to_owned(),
        });
    }
    if metadata.len() == 0 {
        return Err(StepXcafProcessError::EmptySource);
    }
    if metadata.len() > crate::MAX_SOURCE_BYTES {
        return Err(StepXcafProcessError::SourceTooLarge {
            limit: crate::MAX_SOURCE_BYTES,
        });
    }

    let mut command = Command::new(executable);
    if let Some(arguments) = command_arguments {
        command.args(arguments);
    } else {
        command.arg("--input").arg(source_path);
        if let Some(source_sha256) = source_sha256 {
            command.arg("--sha256").arg(source_sha256);
        }
    }
    command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        // Do not leak unrelated application credentials or session settings
        // into the native parser process. Packaged helpers should use their
        // executable-relative runtime paths for OCCT libraries.
        .env_clear()
        .env("LANG", "C")
        .env("LC_ALL", "C");
    #[cfg(windows)]
    {
        // Windows process creation and DLL lookup require these standard
        // system paths; all other inherited variables remain scrubbed.
        for key in ["PATH", "SystemRoot", "WINDIR", "TEMP", "TMP"] {
            if let Some(value) = std::env::var_os(key) {
                command.env(key, value);
            }
        }
    }

    // Put the helper and any subprocesses it starts in their own process
    // group. On timeout or pipe failure we can terminate the entire group,
    // preventing grandchildren from keeping stdout/stderr pipes open forever.
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        command.process_group(0);
    }

    let started = Instant::now();
    let mut spawn_attempt = 0_u32;
    let mut child = loop {
        match command.spawn() {
            Ok(child) => break child,
            Err(error)
                if is_transient_executable_busy(&error)
                    && spawn_attempt < 5
                    && started.elapsed() < timeout =>
            {
                // Some Linux filesystems can briefly report ETXTBSY while a
                // just-published executable's metadata/cache transition settles.
                // Retry only this transient OS error and remain inside the
                // caller's overall helper deadline.
                spawn_attempt += 1;
                thread::sleep(std::time::Duration::from_millis(
                    u64::from(spawn_attempt) * 10,
                ));
            }
            Err(error) => {
                return Err(StepXcafProcessError::Spawn {
                    executable: executable.display().to_string(),
                    message: error.to_string(),
                });
            }
        }
    };

    let stdout = child.stdout.take();
    let stderr = child.stderr.take();
    let (stdout_tx, stdout_rx) = mpsc::sync_channel(1);
    let (stderr_tx, stderr_rx) = mpsc::sync_channel(1);

    let Some(mut stdout) = stdout else {
        terminate_helper_process_group(&mut child);
        let _ = child.wait();
        return Err(StepXcafProcessError::PipeUnavailable);
    };
    let Some(mut stderr) = stderr else {
        terminate_helper_process_group(&mut child);
        let _ = child.wait();
        return Err(StepXcafProcessError::PipeUnavailable);
    };

    let stdout_reader = thread::spawn(move || {
        let mut bytes = Vec::new();
        let mut buffer = [0_u8; 16 * 1024];
        let result = loop {
            match stdout.read(&mut buffer) {
                Ok(0) => break Ok(bytes),
                Ok(read) => {
                    let Some(next_length) = bytes.len().checked_add(read) else {
                        break Err(StepXcafProcessError::OutputTooLarge {
                            limit: max_stdout_bytes,
                        });
                    };
                    if next_length > max_stdout_bytes {
                        break Err(StepXcafProcessError::OutputTooLarge {
                            limit: max_stdout_bytes,
                        });
                    }
                    bytes.extend_from_slice(&buffer[..read]);
                }
                Err(error) => break Err(StepXcafProcessError::StdoutRead(error.to_string())),
            }
        };
        let _ = stdout_tx.send(result);
    });

    let stderr_reader = thread::spawn(move || {
        let mut retained = Vec::new();
        let mut truncated = false;
        let mut buffer = [0_u8; 4096];
        loop {
            match stderr.read(&mut buffer) {
                Ok(0) | Err(_) => break,
                Ok(read) => {
                    let available = MAX_STDERR_BYTES.saturating_sub(retained.len());
                    let keep = available.min(read);
                    retained.extend_from_slice(&buffer[..keep]);
                    truncated |= keep < read;
                }
            }
        }
        let mut message = String::from_utf8_lossy(&retained).into_owned();
        if truncated {
            message.push_str("\n[stderr truncated]");
        }
        let _ = stderr_tx.send(message);
    });

    let mut status = None;
    let mut stdout_result = None;
    let mut stderr_result = None;
    let mut timeout_occurred = false;

    while status.is_none() || stdout_result.is_none() || stderr_result.is_none() {
        if status.is_none() {
            match child.try_wait() {
                Ok(result) => status = result,
                Err(error) => {
                    terminate_helper_process_group(&mut child);
                    let _ = child.wait();
                    let _ = stdout_reader.join();
                    let _ = stderr_reader.join();
                    return Err(StepXcafProcessError::Spawn {
                        executable: executable.display().to_string(),
                        message: format!("failed while supervising helper: {error}"),
                    });
                }
            }
        }

        if stdout_result.is_none() {
            match stdout_rx.try_recv() {
                Ok(result) => stdout_result = Some(result),
                Err(mpsc::TryRecvError::Disconnected) => {
                    stdout_result = Some(Err(StepXcafProcessError::PipeUnavailable));
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }

        if stderr_result.is_none() {
            match stderr_rx.try_recv() {
                Ok(result) => stderr_result = Some(result),
                Err(mpsc::TryRecvError::Disconnected) => {
                    stderr_result = Some("[stderr unavailable]".to_owned());
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }

        if matches!(stdout_result, Some(Err(_))) && status.is_none() {
            terminate_helper_process_group(&mut child);
            status = child.wait().ok();
        }

        if status.is_some() && stdout_result.is_some() && stderr_result.is_some() {
            break;
        }
        if started.elapsed() >= timeout {
            timeout_occurred = true;
            terminate_helper_process_group(&mut child);
            status = child.wait().ok();
            break;
        }
        thread::sleep(POLL_INTERVAL);
    }

    if timeout_occurred {
        // Killing the helper closes its pipes; both reader threads can finish.
        let _ = stdout_reader.join();
        let _ = stderr_reader.join();
        return Err(StepXcafProcessError::Timeout {
            timeout_ms: timeout.as_millis(),
        });
    }

    let _ = stdout_reader.join();
    let _ = stderr_reader.join();

    let output = stdout_result.ok_or(StepXcafProcessError::PipeUnavailable)??;
    let stderr_message = stderr_result.unwrap_or_else(|| "[stderr unavailable]".to_owned());
    let status = status.ok_or(StepXcafProcessError::PipeUnavailable)?;
    if !status.success() {
        return Err(StepXcafProcessError::Failed {
            status: status.to_string(),
            stderr: stderr_message,
        });
    }
    Ok(output)
}

/// Run the native helper's bounded polygon-prism operation. The request path is
/// validated exactly like an import source, while the command arguments select
/// the separate OCCT solid-construction mode.
#[cfg(feature = "step-xcaf-native-helper")]
pub(crate) fn run_cad_prism_helper_command(
    executable: &std::path::Path,
    request_path: &std::path::Path,
    brep_path: &std::path::Path,
    timeout: std::time::Duration,
    max_stdout_bytes: usize,
) -> Result<Vec<u8>, StepXcafProcessError> {
    use std::ffi::OsString;

    let arguments = vec![
        OsString::from("--create-prism"),
        request_path.as_os_str().to_owned(),
        brep_path.as_os_str().to_owned(),
    ];
    run_step_xcaf_helper_inner(
        executable,
        request_path,
        None,
        timeout,
        max_stdout_bytes,
        Some(&arguments),
    )
}

fn is_transient_executable_busy(error: &std::io::Error) -> bool {
    #[cfg(unix)]
    {
        error.raw_os_error() == Some(libc::ETXTBSY)
    }
    #[cfg(not(unix))]
    {
        let _ = error;
        false
    }
}

fn terminate_helper_process_group(child: &mut std::process::Child) {
    #[cfg(unix)]
    {
        let process_group_id = child.id() as libc::pid_t;
        if process_group_id > 0 {
            // SAFETY: the child was launched in a new process group whose ID
            // is its PID. A negative PID targets only that dedicated group.
            unsafe {
                let _ = libc::kill(-process_group_id, libc::SIGKILL);
            }
        }
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        let process_id = child.id().to_string();
        // taskkill is invoked directly with arguments (never through a shell)
        // to terminate descendants as well as the helper process.
        let _ = std::process::Command::new("taskkill.exe")
            .args(["/PID", process_id.as_str(), "/T", "/F"])
            .creation_flags(CREATE_NO_WINDOW)
            .status();
    }
    let _ = child.kill();
}

/// Run the helper with an output cap derived from the exact decoder limits.
/// This keeps the process boundary and protocol parser on the same resource
/// budget instead of trusting a separate, potentially larger caller limit.
pub fn run_step_xcaf_helper_with_limits(
    executable: &std::path::Path,
    source_path: &std::path::Path,
    timeout: std::time::Duration,
    limits: StepXcafProtocolLimits,
) -> Result<Vec<u8>, StepXcafProcessError> {
    let max_stdout_bytes = limits
        .max_frame_bytes()
        .ok_or(StepXcafProcessError::FrameLimitOverflow)?;
    run_step_xcaf_helper(executable, source_path, timeout, max_stdout_bytes)
}

/// Run the helper with decoder-derived stdout limits and the source digest
/// that must appear in its manifest.
pub fn run_step_xcaf_helper_with_limits_and_sha256(
    executable: &std::path::Path,
    source_path: &std::path::Path,
    source_sha256: &str,
    timeout: std::time::Duration,
    limits: StepXcafProtocolLimits,
) -> Result<Vec<u8>, StepXcafProcessError> {
    let max_stdout_bytes = limits
        .max_frame_bytes()
        .ok_or(StepXcafProcessError::FrameLimitOverflow)?;
    run_step_xcaf_helper_inner(
        executable,
        source_path,
        Some(source_sha256),
        timeout,
        max_stdout_bytes,
        None,
    )
}

/// Complete, still-optional STEP/XCAF bridge entry point. The caller passes
/// the exact source bytes it already read for the import request; the adapter
/// verifies that the helper processed those same bytes before staging results.
pub fn import_step_xcaf_with_helper(
    executable: &std::path::Path,
    source_path: &std::path::Path,
    source_bytes: Vec<u8>,
    source_file_name: &str,
    timeout: std::time::Duration,
    limits: StepXcafProtocolLimits,
) -> Result<(crate::ImportResult, crate::ImportedAssembly), StepXcafImportError> {
    let expected_source_sha256 = crate::sha256_hex(&source_bytes);
    if source_path_digest(source_path)? != expected_source_sha256 {
        return Err(StepXcafImportError::SourceFileMismatch);
    }

    // Never hand the mutable user-selected source path to the helper. It gets
    // a private, read-only temporary copy of the exact bytes staged by MechaLab.
    let staged_source = StagedStepSource::create(source_file_name, &source_bytes)?;
    let frame = run_step_xcaf_helper_with_limits_and_sha256(
        executable,
        &staged_source.path,
        &expected_source_sha256,
        timeout,
        limits,
    )?;

    // The helper is expected to be read-only. Detect accidental/malicious
    // mutation of its private snapshot before associating output with it.
    if source_path_digest(&staged_source.path)? != expected_source_sha256 {
        return Err(StepXcafImportError::SourceFileMismatch);
    }
    let bundle = decode_step_xcaf_bundle(&frame, &expected_source_sha256, limits)?;
    drop(frame);
    import_step_xcaf_bundle(bundle, source_bytes, source_file_name, limits)
}

fn create_private_source_directory(path: &std::path::Path) -> std::io::Result<()> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        let mut builder = std::fs::DirBuilder::new();
        builder.mode(0o700).create(path)
    }
    #[cfg(not(unix))]
    {
        std::fs::create_dir(path)
    }
}

struct StagedStepSource {
    directory: std::path::PathBuf,
    path: std::path::PathBuf,
}

impl StagedStepSource {
    fn create(source_file_name: &str, source_bytes: &[u8]) -> Result<Self, StepXcafImportError> {
        use std::{
            fs::{self, OpenOptions},
            io::Write,
            path::{Component, Path},
            sync::atomic::{AtomicU64, Ordering},
            time::{SystemTime, UNIX_EPOCH},
        };

        static NEXT_ID: AtomicU64 = AtomicU64::new(0);

        let source_path = Path::new(source_file_name);
        if source_file_name.trim().is_empty()
            || source_file_name == "."
            || source_file_name == ".."
            || source_file_name.contains('/')
            || source_file_name.contains(char::from(92))
            || !matches!(
                source_path.components().collect::<Vec<_>>().as_slice(),
                [Component::Normal(_)]
            )
        {
            return Err(StepXcafImportError::InvalidSourceFileName(
                source_file_name.to_owned(),
            ));
        }
        if source_bytes.is_empty() {
            return Err(StepXcafImportError::EmptySource);
        }
        if source_bytes.len() as u64 > crate::MAX_SOURCE_BYTES {
            return Err(StepXcafImportError::Import(
                crate::ImportError::SourceTooLarge {
                    limit: crate::MAX_SOURCE_BYTES,
                },
            ));
        }

        let root = std::env::temp_dir();
        let mut directory = None;
        for _ in 0..32 {
            let nonce = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos();
            let sequence = NEXT_ID.fetch_add(1, Ordering::Relaxed);
            let candidate = root.join(format!(
                "mechalab-step-xcaf-{}-{nonce}-{sequence}",
                std::process::id()
            ));
            match create_private_source_directory(&candidate) {
                Ok(()) => {
                    directory = Some(candidate);
                    break;
                }
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(error) => {
                    return Err(StepXcafImportError::Process(
                        StepXcafProcessError::SourceFile {
                            path: candidate.display().to_string(),
                            message: error.to_string(),
                        },
                    ));
                }
            }
        }
        let directory = directory.ok_or_else(|| {
            StepXcafImportError::Process(StepXcafProcessError::SourceFile {
                path: root.display().to_string(),
                message: "could not allocate a unique temporary source directory".to_owned(),
            })
        })?;

        let path = directory.join(source_file_name);
        let write_result = (|| -> std::io::Result<()> {
            let mut file = OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)?;
            file.write_all(source_bytes)?;
            file.sync_all()?;
            let mut permissions = file.metadata()?.permissions();
            permissions.set_readonly(true);
            file.set_permissions(permissions)?;
            file.sync_all()?;
            drop(file);
            Ok(())
        })();
        if let Err(error) = write_result {
            let _ = fs::remove_dir_all(&directory);
            return Err(StepXcafImportError::Process(
                StepXcafProcessError::SourceFile {
                    path: path.display().to_string(),
                    message: error.to_string(),
                },
            ));
        }

        Ok(Self { directory, path })
    }
}

impl Drop for StagedStepSource {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.directory);
    }
}

#[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
struct StagedStepHelper {
    directory: std::path::PathBuf,
    path: std::path::PathBuf,
}

#[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
impl StagedStepHelper {
    fn create(bytes: &[u8]) -> Result<Self, StepXcafImportError> {
        use std::{
            fs::{self, OpenOptions},
            io::Write,
            os::unix::fs::{OpenOptionsExt, PermissionsExt},
            sync::atomic::{AtomicU64, Ordering},
            time::{SystemTime, UNIX_EPOCH},
        };

        static NEXT_ID: AtomicU64 = AtomicU64::new(0);
        if bytes.is_empty() {
            return Err(StepXcafImportError::Process(StepXcafProcessError::Spawn {
                executable: "bundled XCAF helper".to_owned(),
                message: "embedded helper binary is empty".to_owned(),
            }));
        }

        let root = std::env::temp_dir();
        let mut directory = None;
        for _ in 0..32 {
            let nonce = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos();
            let sequence = NEXT_ID.fetch_add(1, Ordering::Relaxed);
            let candidate = root.join(format!(
                "mechalab-xcaf-bin-{}-{nonce}-{sequence}",
                std::process::id()
            ));
            match create_private_source_directory(&candidate) {
                Ok(()) => {
                    directory = Some(candidate);
                    break;
                }
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(error) => {
                    return Err(StepXcafImportError::Process(
                        StepXcafProcessError::SourceFile {
                            path: candidate.display().to_string(),
                            message: error.to_string(),
                        },
                    ));
                }
            }
        }
        let directory = directory.ok_or_else(|| {
            StepXcafImportError::Process(StepXcafProcessError::SourceFile {
                path: root.display().to_string(),
                message: "could not allocate a unique helper directory".to_owned(),
            })
        })?;

        let path = directory.join("mecha-step-xcaf-helper");
        let staging_path = directory.join(".mecha-step-xcaf-helper.tmp");
        let write_result = (|| -> std::io::Result<()> {
            let mut file = OpenOptions::new()
                .write(true)
                .create_new(true)
                .mode(0o600)
                .open(&staging_path)?;
            file.write_all(bytes)?;
            file.sync_all()?;

            // Publish only after the complete helper image is closed. Apply
            // the exact owner-only read/execute mode by path after the write
            // descriptor is gone, avoiding both ETXTBSY and a non-executable
            // 0400 image produced by set_readonly(true).
            drop(file);
            fs::set_permissions(&staging_path, fs::Permissions::from_mode(0o500))?;
            fs::rename(&staging_path, &path)?;
            fs::File::open(&directory)?.sync_all()?;
            Ok(())
        })();
        if let Err(error) = write_result {
            let _ = fs::remove_dir_all(&directory);
            return Err(StepXcafImportError::Process(
                StepXcafProcessError::SourceFile {
                    path: path.display().to_string(),
                    message: error.to_string(),
                },
            ));
        }

        Ok(Self { directory, path })
    }
}

#[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
impl Drop for StagedStepHelper {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.directory);
    }
}

/// Import a STEP file through the bundled Open CASCADE/XCAF executable.
/// This is available only with the opt-in native-helper feature. The source
/// is still staged and verified by the same Rust process boundary as custom helpers.
#[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
pub fn import_xcaf_with_bundled_helper(
    source_path: &std::path::Path,
    source_bytes: Vec<u8>,
    source_file_name: &str,
    timeout: std::time::Duration,
    limits: StepXcafProtocolLimits,
) -> Result<(crate::ImportResult, crate::ImportedAssembly), StepXcafImportError> {
    const HELPER_BYTES: &[u8] = include_bytes!(env!("MECHALAB_STEP_XCAF_HELPER"));
    let helper = StagedStepHelper::create(HELPER_BYTES)?;
    import_step_xcaf_with_helper(
        &helper.path,
        source_path,
        source_bytes,
        source_file_name,
        timeout,
        limits,
    )
}

/// Backward-compatible alias for callers that only import STEP files.
#[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
pub fn import_step_xcaf_with_bundled_helper(
    source_path: &std::path::Path,
    source_bytes: Vec<u8>,
    source_file_name: &str,
    timeout: std::time::Duration,
    limits: StepXcafProtocolLimits,
) -> Result<(crate::ImportResult, crate::ImportedAssembly), StepXcafImportError> {
    import_xcaf_with_bundled_helper(source_path, source_bytes, source_file_name, timeout, limits)
}

fn source_path_digest(path: &std::path::Path) -> Result<String, StepXcafImportError> {
    use sha2::{Digest, Sha256};
    use std::io::Read;

    let metadata = std::fs::metadata(path).map_err(|error| {
        StepXcafImportError::Process(StepXcafProcessError::SourceFile {
            path: path.display().to_string(),
            message: error.to_string(),
        })
    })?;
    if !metadata.is_file() {
        return Err(StepXcafImportError::Process(
            StepXcafProcessError::SourceFile {
                path: path.display().to_string(),
                message: "source is not a regular file".to_owned(),
            },
        ));
    }
    if metadata.len() == 0 {
        return Err(StepXcafImportError::EmptySource);
    }
    if metadata.len() > crate::MAX_SOURCE_BYTES {
        return Err(StepXcafImportError::Import(
            crate::ImportError::SourceTooLarge {
                limit: crate::MAX_SOURCE_BYTES,
            },
        ));
    }

    let mut file = std::fs::File::open(path).map_err(|error| {
        StepXcafImportError::Process(StepXcafProcessError::SourceFile {
            path: path.display().to_string(),
            message: error.to_string(),
        })
    })?;
    let mut hasher = Sha256::new();
    let mut buffer = [0_u8; 64 * 1024];
    let mut bytes_read = 0_u64;
    loop {
        let count = file.read(&mut buffer).map_err(|error| {
            StepXcafImportError::Process(StepXcafProcessError::SourceFile {
                path: path.display().to_string(),
                message: error.to_string(),
            })
        })?;
        if count == 0 {
            break;
        }
        bytes_read = bytes_read.saturating_add(count as u64);
        if bytes_read > crate::MAX_SOURCE_BYTES || bytes_read > metadata.len() {
            return Err(StepXcafImportError::SourceFileMismatch);
        }
        hasher.update(&buffer[..count]);
    }
    if bytes_read != metadata.len() {
        return Err(StepXcafImportError::SourceFileMismatch);
    }

    let digest = hasher.finalize();
    let mut hex = String::with_capacity(64);
    for byte in digest {
        use std::fmt::Write as _;
        let _ = write!(hex, "{byte:02x}");
    }
    Ok(hex)
}

/// Adapter error after the bounded XCAF frame has been decoded.
#[derive(Debug, Error)]
pub enum StepXcafImportError {
    #[error(transparent)]
    Process(#[from] StepXcafProcessError),
    #[error(transparent)]
    Protocol(#[from] StepXcafProtocolError),
    #[error(transparent)]
    Import(#[from] crate::ImportError),
    #[error(transparent)]
    Assembly(#[from] crate::AssemblyValidationError),
    #[error("unsupported STEP/XCAF document length unit: {0}")]
    UnsupportedLengthUnit(String),
    #[error("STEP/XCAF coordinate convention is not supported: {0}")]
    UnsupportedCoordinateConvention(String),
    #[error("STEP/XCAF source bytes do not match the manifest fingerprint")]
    SourceDigestMismatch,
    #[error("STEP source file changed after the application staged its source bytes")]
    SourceFileMismatch,
    #[error("STEP/XCAF source file is empty")]
    EmptySource,
    #[error("STEP/XCAF source filename must be a non-empty basename: {0}")]
    InvalidSourceFileName(String),
    #[error("STEP/XCAF geometry payload is missing or duplicated: {0}")]
    GeometryPayloadMismatch(String),
}

/// Convert a validated helper response into MechaLab-local geometry and
/// format-neutral assembly staging records.
///
/// The helper contract is deliberately strict: mesh vertices and occurrence
/// translations are expressed in `manifest.document_length_unit`, and all
/// vectors/matrices use a right-handed Z-up coordinate system. Unit conversion
/// happens here exactly once. The helper must not bake occurrence transforms
/// into definition-local mesh vertices.
pub fn import_step_xcaf_bundle(
    bundle: StepXcafBundle,
    source_bytes: Vec<u8>,
    source_file_name: &str,
    limits: StepXcafProtocolLimits,
) -> Result<(crate::ImportResult, crate::ImportedAssembly), StepXcafImportError> {
    use crate::{ImportedDefinition, ImportedOccurrence, ImportedPart, sha256_hex};
    use mecha_domain::ComponentAppearance;
    use mecha_domain::{GeometryFormat, SourceFileLengthUnit, Transform, UpAxis};
    use std::path::{Component, Path};

    let StepXcafBundle { manifest, geometry } = bundle;

    if source_bytes.is_empty() {
        return Err(StepXcafImportError::EmptySource);
    }
    if source_bytes.len() as u64 > crate::MAX_SOURCE_BYTES {
        return Err(crate::ImportError::SourceTooLarge {
            limit: crate::MAX_SOURCE_BYTES,
        }
        .into());
    }
    let source_path = Path::new(source_file_name);
    if source_file_name.trim().is_empty()
        || source_file_name == "."
        || source_file_name == ".."
        || source_file_name.contains('/')
        || source_file_name.contains(char::from(92))
        || !matches!(
            source_path.components().collect::<Vec<_>>().as_slice(),
            [Component::Normal(_)]
        )
    {
        return Err(StepXcafImportError::InvalidSourceFileName(
            source_file_name.to_owned(),
        ));
    }
    let source_sha256 = sha256_hex(&source_bytes);
    if !source_sha256.eq_ignore_ascii_case(&manifest.source_document_sha256) {
        return Err(StepXcafImportError::SourceDigestMismatch);
    }
    validate_manifest(&manifest, &source_sha256, limits)?;

    if manifest.coordinate_convention != "right_handed_z_up" {
        return Err(StepXcafImportError::UnsupportedCoordinateConvention(
            manifest.coordinate_convention.clone(),
        ));
    }

    let (_, meters_per_document_unit) = parse_document_length_unit(&manifest.document_length_unit)?;
    // STEP file units are provenance. OCCT may normalize transferred geometry
    // into its own document unit, which is the scale used for mesh/placement
    // coordinates. Keep those two facts separate.
    let source_unit = parse_source_file_length_unit(&manifest.file_length_units)?;
    let scale = meters_per_document_unit;

    let records: HashMap<&str, &StepXcafGeometryRecord> = manifest
        .geometry_records
        .iter()
        .map(|record| (record.record_id.as_str(), record))
        .collect();
    if geometry.len() != records.len() {
        return Err(StepXcafImportError::GeometryPayloadMismatch(
            "payload count does not match manifest".to_owned(),
        ));
    }
    // Take ownership of each raw mesh frame. Definition conversion removes
    // its payload as soon as the canonical MechaLab mesh has been built, so
    // large STEP bundles do not retain a second full copy throughout staging.
    let mut payloads = HashMap::with_capacity(geometry.len());
    for payload in geometry {
        let record = records.get(payload.record_id.as_str()).ok_or_else(|| {
            StepXcafImportError::GeometryPayloadMismatch(payload.record_id.clone())
        })?;
        validate_mesh_payload(&payload.record_id, record, &payload.mesh_bytes)?;
        if payloads
            .insert(payload.record_id.clone(), payload.mesh_bytes)
            .is_some()
        {
            return Err(StepXcafImportError::GeometryPayloadMismatch(
                payload.record_id,
            ));
        }
    }

    let mut parts = Vec::with_capacity(manifest.geometry_records.len());
    let mut part_by_record = HashMap::with_capacity(manifest.geometry_records.len());
    let mut warnings = vec![
        "OCCT/XCAF import currently produces definition-local display meshes; editable B-rep and parametric feature history are not preserved.".to_owned(),
        "Source CAD mates and constraints are not imported as MechaLab joints.".to_owned(),
    ];
    for diagnostic in &manifest.diagnostics {
        warnings.push(format!("{}: {}", diagnostic.code, diagnostic.message));
    }
    if source_unit == mecha_domain::LengthUnit::Unknown {
        warnings.push(
            "The source file declares multiple or unsupported length units; source-unit metadata is unknown. Geometry was scaled using the OCCT document unit.".to_owned(),
        );
    }
    if let Some(schema) = manifest.step_schema.as_deref() {
        warnings.push(format!("Source STEP schema: {schema}."));
    }

    for definition in &manifest.definitions {
        if let Some(record_id) = definition.geometry_record_id.as_deref() {
            let record = records.get(record_id).ok_or_else(|| {
                StepXcafImportError::GeometryPayloadMismatch(record_id.to_owned())
            })?;
            let mut payload = payloads.remove(record_id).ok_or_else(|| {
                StepXcafImportError::GeometryPayloadMismatch(record_id.to_owned())
            })?;
            let mut part_warnings = Vec::new();
            match definition.appearance_status {
                StepXcafAppearanceStatus::Preserved | StepXcafAppearanceStatus::NotPresent => {}
                StepXcafAppearanceStatus::PartiallyPreserved => {
                    part_warnings.push(format!(
                        "Appearance is only partially preserved for source definition {}.",
                        definition.source_id
                    ));
                }
                StepXcafAppearanceStatus::NotSupported => {
                    part_warnings.push(format!(
                        "Appearance is not supported for source definition {}.",
                        definition.source_id
                    ));
                }
            }
            if record.definition_id != definition.source_id {
                return Err(
                    StepXcafProtocolError::GeometryMappingMismatch(record_id.to_owned()).into(),
                );
            }
            convert_mesh_payload_to_meters(&mut payload, scale, record_id)?;
            let part_index = parts.len();
            let face_appearances = record
                .face_appearances
                .iter()
                .map(|face| mecha_domain::GeometryFaceAppearance {
                    source_id: face.source_id.clone(),
                    first_index: face.first_index,
                    index_count: face.index_count,
                    base_color_srgba: face.base_color_srgba,
                })
                .collect();
            parts.push(ImportedPart {
                name: definition.name.clone(),
                transform: Transform::identity(),
                mesh_bytes: payload,
                vertex_count: record.vertex_count,
                index_count: record.index_count,
                face_appearances,
                warnings: part_warnings,
            });
            part_by_record.insert(record_id.to_owned(), part_index);
        }
    }

    if !payloads.is_empty() {
        return Err(StepXcafImportError::GeometryPayloadMismatch(
            "unreferenced geometry payloads remain".to_owned(),
        ));
    }

    let mut imported_definitions = Vec::with_capacity(manifest.definitions.len());
    for definition in &manifest.definitions {
        let geometry_part_index = definition
            .geometry_record_id
            .as_ref()
            .and_then(|record_id| part_by_record.get(record_id).copied());
        imported_definitions.push(ImportedDefinition {
            source_id: definition.source_id.clone(),
            name: definition.name.clone(),
            kind: match definition.kind {
                StepXcafDefinitionKind::Part => crate::ImportedDefinitionKind::Part,
                StepXcafDefinitionKind::Assembly => crate::ImportedDefinitionKind::Assembly,
            },
            geometry_part_index,
            appearance: definition
                .surface_color_rgba_srgb
                .map(|base_color_srgba| ComponentAppearance { base_color_srgba }),
            cylindrical_features: definition
                .cylindrical_features
                .iter()
                .map(|feature| crate::ImportedCylindricalFeature {
                    source_id: feature.source_id.clone(),
                    axis_origin_m: feature
                        .axis_origin
                        .map(|value| value * meters_per_document_unit),
                    axis_direction: feature.axis_direction,
                    radius_m: feature.radius * meters_per_document_unit,
                    axial_extent_m: feature
                        .axial_extent
                        .map(|value| value * meters_per_document_unit),
                })
                .collect(),
        });
    }

    let mut occurrences = Vec::with_capacity(manifest.occurrences.len());
    for occurrence in &manifest.occurrences {
        occurrences.push(ImportedOccurrence {
            source_id: occurrence.source_id.clone(),
            definition_id: occurrence.definition_id.clone(),
            name: occurrence.name.clone(),
            parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
            transform: transform_from_matrix(
                &occurrence.transform_local_to_parent,
                meters_per_document_unit,
            )?,
        });
    }

    let imported_assembly = crate::ImportedAssembly {
        source_document_id: Some(source_sha256.clone()),
        definitions: imported_definitions,
        occurrences,
    };
    imported_assembly.validate(parts.len())?;

    let importer_version = format!(
        "protocol-{}; OCCT {}; helper {}",
        manifest.protocol_version, manifest.backend.occt_version, manifest.backend.helper_version
    );
    let import = crate::ImportResult {
        format: match manifest.source_format {
            XcafSourceFormat::Step => GeometryFormat::Step,
            XcafSourceFormat::Iges => GeometryFormat::Iges,
        },
        source_bytes,
        source_sha256,
        source_unit,
        source_file_length_units: manifest
            .file_length_units
            .iter()
            .map(|unit| SourceFileLengthUnit {
                name: unit.name.clone(),
                meters_per_unit: unit.meters_per_unit,
            })
            .collect(),
        source_up_axis: UpAxis::Z,
        importer: "mecha-occt-xcaf".to_owned(),
        importer_version,
        warnings,
        parts,
    };
    Ok((import, imported_assembly))
}

fn parse_source_file_length_unit(
    units: &[StepXcafFileUnit],
) -> Result<mecha_domain::LengthUnit, StepXcafImportError> {
    use mecha_domain::LengthUnit;

    let first = units.first().ok_or(StepXcafProtocolError::InvalidField(
        "source file length units",
    ))?;
    let first_factor = first.meters_per_unit;
    let equivalent = units.iter().all(|unit| {
        let tolerance = 1.0e-12_f64.max(first_factor.abs() * 1.0e-9);
        (unit.meters_per_unit - first_factor).abs() <= tolerance
    });
    if !equivalent {
        return Ok(LengthUnit::Unknown);
    }

    let candidates = [
        (1.0_f64, LengthUnit::Meter),
        (0.001_f64, LengthUnit::Millimeter),
        (0.01_f64, LengthUnit::Centimeter),
        (0.0254_f64, LengthUnit::Inch),
        (0.3048_f64, LengthUnit::Foot),
    ];
    Ok(candidates
        .into_iter()
        .find(|(factor, _)| {
            let tolerance = 1.0e-12_f64.max(factor.abs() * 1.0e-9);
            (first_factor - factor).abs() <= tolerance
        })
        .map(|(_, unit)| unit)
        .unwrap_or(LengthUnit::Unknown))
}

fn parse_document_length_unit(
    value: &str,
) -> Result<(mecha_domain::LengthUnit, f64), StepXcafImportError> {
    use mecha_domain::LengthUnit;
    let normalized = value.trim().to_ascii_lowercase().replace('-', "_");
    match normalized.as_str() {
        "meter" | "metre" | "meters" | "metres" => Ok((LengthUnit::Meter, 1.0)),
        "millimeter" | "millimetre" | "millimeters" | "millimetres" => {
            Ok((LengthUnit::Millimeter, 0.001))
        }
        "centimeter" | "centimetre" | "centimeters" | "centimetres" => {
            Ok((LengthUnit::Centimeter, 0.01))
        }
        "inch" | "inches" => Ok((LengthUnit::Inch, 0.0254)),
        "foot" | "feet" => Ok((LengthUnit::Foot, 0.3048)),
        _ => Err(StepXcafImportError::UnsupportedLengthUnit(value.to_owned())),
    }
}

fn convert_mesh_payload_to_meters(
    bytes: &mut [u8],
    meters_per_unit: f64,
    record_id: &str,
) -> Result<(), StepXcafImportError> {
    if bytes.len() < MESH_HEADER_BYTES
        || bytes.get(..8) != Some(MESH_MAGIC)
        || !meters_per_unit.is_finite()
        || meters_per_unit <= 0.0
    {
        return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()).into());
    }
    let vertex_count =
        usize::try_from(u64::from_le_bytes(bytes[8..16].try_into().map_err(
            |_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()),
        )?))
        .map_err(|_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?;
    let vertex_bytes = vertex_count
        .checked_mul(12)
        .ok_or_else(|| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?;
    let vertex_end = MESH_HEADER_BYTES
        .checked_add(vertex_bytes)
        .ok_or_else(|| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?;
    if vertex_end > bytes.len() {
        return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()).into());
    }

    // validate_mesh_payload has already checked the full canonical mesh,
    // finite source values and all indices. Convert only packed XYZ values;
    // the header and index buffer stay byte-identical.
    for chunk in bytes[MESH_HEADER_BYTES..vertex_end].chunks_exact_mut(4) {
        let source = f32::from_le_bytes(
            chunk
                .try_into()
                .map_err(|_| StepXcafProtocolError::InvalidMesh(record_id.to_owned()))?,
        );
        let converted = (f64::from(source) * meters_per_unit) as f32;
        if !converted.is_finite() {
            return Err(StepXcafProtocolError::InvalidMesh(record_id.to_owned()).into());
        }
        chunk.copy_from_slice(&converted.to_le_bytes());
    }
    Ok(())
}

fn transform_from_matrix(
    matrix: &[[f64; 4]; 4],
    meters_per_unit: f64,
) -> Result<mecha_domain::Transform, StepXcafImportError> {
    let rotation = [
        [matrix[0][0], matrix[0][1], matrix[0][2]],
        [matrix[1][0], matrix[1][1], matrix[1][2]],
        [matrix[2][0], matrix[2][1], matrix[2][2]],
    ];
    let quaternion = quaternion_from_rotation_matrix(rotation)?;
    Ok(mecha_domain::Transform {
        position_m: [
            matrix[0][3] * meters_per_unit,
            matrix[1][3] * meters_per_unit,
            matrix[2][3] * meters_per_unit,
        ],
        rotation_xyzw: quaternion,
        scale: [1.0, 1.0, 1.0],
    })
}

fn quaternion_from_rotation_matrix(matrix: [[f64; 3]; 3]) -> Result<[f64; 4], StepXcafImportError> {
    let trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
    let (x, y, z, w) = if trace > 0.0 {
        let scale = (trace + 1.0).sqrt() * 2.0;
        (
            (matrix[2][1] - matrix[1][2]) / scale,
            (matrix[0][2] - matrix[2][0]) / scale,
            (matrix[1][0] - matrix[0][1]) / scale,
            0.25 * scale,
        )
    } else if matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2] {
        let scale = (1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]).sqrt() * 2.0;
        (
            0.25 * scale,
            (matrix[0][1] + matrix[1][0]) / scale,
            (matrix[0][2] + matrix[2][0]) / scale,
            (matrix[2][1] - matrix[1][2]) / scale,
        )
    } else if matrix[1][1] > matrix[2][2] {
        let scale = (1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]).sqrt() * 2.0;
        (
            (matrix[0][1] + matrix[1][0]) / scale,
            0.25 * scale,
            (matrix[1][2] + matrix[2][1]) / scale,
            (matrix[0][2] - matrix[2][0]) / scale,
        )
    } else {
        let scale = (1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]).sqrt() * 2.0;
        (
            (matrix[0][2] + matrix[2][0]) / scale,
            (matrix[1][2] + matrix[2][1]) / scale,
            0.25 * scale,
            (matrix[1][0] - matrix[0][1]) / scale,
        )
    };
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    if !norm.is_finite() || norm <= f64::EPSILON {
        return Err(StepXcafProtocolError::InvalidTransform(
            "rotation matrix could not be converted to a quaternion".to_owned(),
        )
        .into());
    }
    Ok([x / norm, y / norm, z / norm, w / norm])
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
            || !unit.meters_per_unit.is_finite()
            || unit.meters_per_unit <= 0.0
        {
            return Err(StepXcafProtocolError::InvalidField("file length unit"));
        }
    }

    let mut definitions = HashMap::with_capacity(manifest.definitions.len());
    let mut total_cylindrical_features = 0usize;
    for definition in &manifest.definitions {
        if definition.surface_color_rgba_srgb.is_some_and(|color| {
            color
                .iter()
                .any(|channel| !channel.is_finite() || !(0.0..=1.0).contains(channel))
        }) {
            return Err(StepXcafProtocolError::InvalidField(
                "definition surface color must be normalized sRGBA",
            ));
        }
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
        if definition.cylindrical_features.len() > limits.max_cylindrical_features_per_definition {
            return Err(StepXcafProtocolError::TooManyCylindricalFeatures);
        }
        total_cylindrical_features = total_cylindrical_features
            .checked_add(definition.cylindrical_features.len())
            .ok_or(StepXcafProtocolError::TooManyCylindricalFeatures)?;
        let mut feature_ids = HashSet::with_capacity(definition.cylindrical_features.len());
        for feature in &definition.cylindrical_features {
            let direction_length = feature
                .axis_direction
                .iter()
                .map(|value| value * value)
                .sum::<f64>()
                .sqrt();
            if feature.source_id.trim().is_empty()
                || feature.source_id.len() > limits.max_record_id_bytes
                || !feature_ids.insert(feature.source_id.as_str())
                || feature.axis_origin.iter().any(|value| !value.is_finite())
                || feature
                    .axis_direction
                    .iter()
                    .any(|value| !value.is_finite())
                || (direction_length - 1.0).abs() > 1.0e-6
                || !feature.radius.is_finite()
                || feature.radius <= 0.0
                || feature.axial_extent.iter().any(|value| !value.is_finite())
                || feature.axial_extent[0] >= feature.axial_extent[1]
                || definition.kind != StepXcafDefinitionKind::Part
                || definition.geometry_record_id.is_none()
            {
                return Err(StepXcafProtocolError::InvalidField(
                    "definition cylindrical feature",
                ));
            }
        }
    }
    if total_cylindrical_features > limits.max_cylindrical_features {
        return Err(StepXcafProtocolError::TooManyCylindricalFeatures);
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
    validate_geometry_mappings(manifest, &definitions, limits)?;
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
    limits: StepXcafProtocolLimits,
) -> Result<(), StepXcafProtocolError> {
    let mut geometry_by_id = HashMap::with_capacity(manifest.geometry_records.len());
    let mut definitions_with_geometry = HashSet::with_capacity(manifest.geometry_records.len());
    let mut total_face_appearances = 0usize;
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

        if record.face_appearances.len() > limits.max_face_appearances_per_geometry {
            return Err(StepXcafProtocolError::InvalidField(
                "geometry record face appearance count",
            ));
        }
        total_face_appearances = total_face_appearances
            .checked_add(record.face_appearances.len())
            .ok_or(StepXcafProtocolError::TooManyFaceAppearances)?;
        if total_face_appearances > limits.max_face_appearances {
            return Err(StepXcafProtocolError::TooManyFaceAppearances);
        }
        let mut face_ids = HashSet::with_capacity(record.face_appearances.len());
        let mut previous_end = 0_u64;
        for face in &record.face_appearances {
            let end = face.first_index.checked_add(face.index_count);
            if face.source_id.trim().is_empty()
                || face.source_id.len() > limits.max_record_id_bytes
                || !face_ids.insert(face.source_id.as_str())
                || face.index_count == 0
                || !face.first_index.is_multiple_of(3)
                || !face.index_count.is_multiple_of(3)
                || face.first_index < previous_end
                || end.is_none_or(|value| value > record.index_count)
                || face
                    .base_color_srgba
                    .iter()
                    .any(|channel| !channel.is_finite() || !(0.0..=1.0).contains(channel))
            {
                return Err(StepXcafProtocolError::InvalidField(
                    "geometry face appearance range/color",
                ));
            }
            let Some(end) = end else {
                return Err(StepXcafProtocolError::InvalidField(
                    "geometry face appearance range overflow",
                ));
            };
            previous_end = end;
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
        manifest_json_for_format(source_sha256, payload_length, "step")
    }

    fn manifest_json_for_format(
        source_sha256: &str,
        payload_length: usize,
        source_format: &str,
    ) -> Vec<u8> {
        let step_schema = if source_format == "step" {
            "\"AP214\""
        } else {
            "null"
        };
        format!(
            r#"{{
                "protocol_version":4,
                "source_format":"{source_format}",
                "source_document_sha256":"{source_sha256}",
                "backend":{{"occt_version":"7.8.1","helper_version":"mechalab-xcaf-2"}},
                "step_schema":{step_schema},
                "file_length_units":[{{"name":"MILLI_METRE","meters_per_unit":0.001}}],
                "document_length_unit":"millimeter",
                "coordinate_convention":"right_handed_z_up",
                "definitions":[
                    {{"source_id":"root-def","name":"Gearbox","kind":"assembly","geometry_record_id":null,"appearance_status":"not_present","source_label":"0:1","cylindrical_features":[]}},
                    {{"source_id":"gear-def","name":"Gear","kind":"part","geometry_record_id":"mesh-gear","appearance_status":"preserved","surface_color_rgba_srgb":[0.2,0.4,0.8,1.0],"source_label":"0:1:1","cylindrical_features":[{{"source_id":"face:1","axis_origin":[10.0,20.0,30.0],"axis_direction":[0.0,0.0,1.0],"radius":5.0,"axial_extent":[0.0,10.0]}}]}}
                ],
                "occurrences":[
                    {{"source_id":"root-occ","definition_id":"root-def","parent_occurrence_id":null,"name":"Gearbox","transform_local_to_parent":[[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"placement_status":"resolved"}},
                    {{"source_id":"gear-left","definition_id":"gear-def","parent_occurrence_id":"root-occ","name":"Gear left","transform_local_to_parent":[[1.0,0.0,0.0,10.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"placement_status":"resolved"}},
                    {{"source_id":"gear-right","definition_id":"gear-def","parent_occurrence_id":"root-occ","name":"Gear right","transform_local_to_parent":[[1.0,0.0,0.0,-10.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0],[0.0,0.0,0.0,1.0]],"placement_status":"resolved"}}
                ],
                "diagnostics":[],
                "geometry_records":[{{"record_id":"mesh-gear","definition_id":"gear-def","mesh_encoding":"MLMESH01","vertex_count":3,"index_count":3,"payload_byte_length":{payload_length},"face_appearances":[{{"source_id":"face:1","first_index":0,"index_count":3,"base_color_srgba":[1.0,0.0,0.0,1.0]}}]}}]
            }}"#
        )
        .into_bytes()
    }

    fn wire(source_sha256: &str) -> Vec<u8> {
        wire_for_format(source_sha256, "step")
    }

    fn wire_for_format(source_sha256: &str, source_format: &str) -> Vec<u8> {
        let mesh = mesh_bytes();
        let manifest = manifest_json_for_format(source_sha256, mesh.len(), source_format);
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

    fn decoded_bundle_for(source_bytes: &[u8]) -> StepXcafBundle {
        let digest = crate::sha256_hex(source_bytes);
        decode_step_xcaf_bundle(&wire(&digest), &digest, StepXcafProtocolLimits::default())
            .expect("fixture should decode")
    }

    #[cfg(unix)]
    fn temporary_helper(script: &str) -> std::path::PathBuf {
        use std::{
            fs::OpenOptions,
            io::Write,
            os::unix::fs::OpenOptionsExt,
            sync::atomic::{AtomicU64, Ordering},
            time::{SystemTime, UNIX_EPOCH},
        };

        static NEXT_ID: AtomicU64 = AtomicU64::new(0);
        let root = std::env::temp_dir();
        for _ in 0..100 {
            let nonce = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .expect("clock should be after epoch")
                .as_nanos();
            let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
            let path = root.join(format!(
                "mechalab-xcaf-helper-{}-{nonce}-{id}.sh",
                std::process::id()
            ));
            match OpenOptions::new()
                .write(true)
                .create_new(true)
                .mode(0o700)
                .open(&path)
            {
                Ok(mut file) => {
                    file.write_all(script.as_bytes())
                        .expect("write fake helper");
                    file.sync_all().expect("sync fake helper");
                    drop(file);
                    return path;
                }
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(error) => panic!("create fake helper {}: {error}", path.display()),
            }
        }
        panic!("could not allocate a unique fake helper path");
    }

    #[cfg(unix)]
    fn temporary_source(bytes: &[u8]) -> std::path::PathBuf {
        use std::{
            fs::OpenOptions,
            io::Write,
            sync::atomic::{AtomicU64, Ordering},
            time::{SystemTime, UNIX_EPOCH},
        };

        static NEXT_ID: AtomicU64 = AtomicU64::new(0);
        let root = std::env::temp_dir();
        for _ in 0..100 {
            let nonce = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .expect("clock should be after epoch")
                .as_nanos();
            let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
            let path = root.join(format!(
                "mechalab-xcaf-source-{}-{nonce}-{id}.step",
                std::process::id()
            ));
            match OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(mut file) => {
                    file.write_all(bytes).expect("write source file");
                    file.sync_all().expect("sync source file");
                    return path;
                }
                Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(error) => panic!("create source {}: {error}", path.display()),
            }
        }
        panic!("could not allocate a unique STEP source path");
    }

    const SOURCE_SHA: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    #[cfg(unix)]
    #[test]
    fn helper_runner_rejects_relative_executable_paths() {
        let source = temporary_source(b"step source bytes");
        let error = run_step_xcaf_helper(
            std::path::Path::new("mecha-step-xcaf"),
            &source,
            std::time::Duration::from_secs(2),
            128,
        )
        .expect_err("helper path must be absolute");
        assert!(matches!(
            error,
            StepXcafProcessError::ExecutablePathNotAbsolute(_)
        ));
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn helper_runner_passes_source_path_and_captures_bounded_binary_stdout() {
        let helper = temporary_helper(
            "#!/bin/sh\n[ \"$1\" = \"--input\" ] || exit 2\n[ -s \"$2\" ] || exit 3\nprintf 'MLXCAF01-fixture'\n",
        );
        let source = temporary_source(b"step source bytes");
        let output = run_step_xcaf_helper(&helper, &source, std::time::Duration::from_secs(2), 128)
            .expect("helper should return its protocol frame");
        assert_eq!(output, b"MLXCAF01-fixture");
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn helper_runner_rejects_output_over_limit_and_nonzero_exit() {
        let helper = temporary_helper("#!/bin/sh\nprintf '0123456789'\n");
        let source = temporary_source(b"step source bytes");
        let oversized =
            run_step_xcaf_helper(&helper, &source, std::time::Duration::from_secs(2), 4)
                .expect_err("oversized stdout must be rejected");
        assert!(
            matches!(oversized, StepXcafProcessError::OutputTooLarge { limit: 4 }),
            "unexpected oversized-output error: {oversized:?}"
        );
        std::fs::remove_file(helper).unwrap();

        let helper = temporary_helper("#!/bin/sh\nprintf 'helper exploded' >&2\nexit 7\n");
        assert!(matches!(
            run_step_xcaf_helper(&helper, &source, std::time::Duration::from_secs(2), 128),
            Err(StepXcafProcessError::Failed { stderr, .. })
                if stderr.contains("helper exploded")
        ));
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn helper_runner_kills_a_timed_out_process() {
        let helper = temporary_helper("#!/bin/sh\nexec /bin/sleep 1\n");
        let source = temporary_source(b"step source bytes");
        let result =
            run_step_xcaf_helper(&helper, &source, std::time::Duration::from_millis(30), 128);
        assert!(matches!(result, Err(StepXcafProcessError::Timeout { .. })));
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn helper_timeout_kills_descendants_that_inherit_output_pipes() {
        let helper = temporary_helper("#!/bin/sh\n/bin/sleep 5 &\nwait\n");
        let source = temporary_source(b"step source bytes");
        let started = std::time::Instant::now();
        let result =
            run_step_xcaf_helper(&helper, &source, std::time::Duration::from_millis(50), 128);
        let elapsed = started.elapsed();

        assert!(matches!(result, Err(StepXcafProcessError::Timeout { .. })));
        assert!(
            elapsed < std::time::Duration::from_millis(750),
            "process-group cleanup took {elapsed:?}"
        );
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn helper_timeout_covers_descendants_holding_only_stderr_open() {
        let helper = temporary_helper("#!/bin/sh\n/bin/sleep 5 >/dev/null &\nexit 0\n");
        let source = temporary_source(b"step source bytes");
        let started = std::time::Instant::now();
        let result =
            run_step_xcaf_helper(&helper, &source, std::time::Duration::from_millis(50), 128);
        let elapsed = started.elapsed();

        assert!(matches!(result, Err(StepXcafProcessError::Timeout { .. })));
        assert!(
            elapsed < std::time::Duration::from_millis(750),
            "stderr descendant cleanup took {elapsed:?}"
        );
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn helper_runner_rejects_empty_source_before_spawning() {
        let helper = temporary_helper("#!/bin/sh\nprintf 'should not run'\n");
        let source = temporary_source(b"");
        assert!(matches!(
            run_step_xcaf_helper(&helper, &source, std::time::Duration::from_secs(2), 128),
            Err(StepXcafProcessError::EmptySource)
        ));
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_preserves_a_real_step_assembly_with_reused_part_geometry() {
        use std::process::Command;

        const HELPER_BYTES: &[u8] = include_bytes!(env!("MECHALAB_STEP_XCAF_HELPER"));
        let helper = StagedStepHelper::create(HELPER_BYTES).expect("stage native helper");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(&helper.path)
                .expect("staged helper metadata")
                .permissions()
                .mode();
            assert_eq!(mode & 0o700, 0o500);
        }
        let source = temporary_source(b"fixture placeholder");
        std::fs::remove_file(&source).expect("remove placeholder before STEP fixture write");

        let status = Command::new(&helper.path)
            .arg("--write-test-fixture")
            .arg(&source)
            .status()
            .expect("launch OCCT fixture writer");
        assert!(
            status.success(),
            "OCCT STEP fixture writer exited with {status}"
        );

        let source_bytes = std::fs::read(&source).expect("read generated STEP fixture");
        assert!(!source_bytes.is_empty());
        let (import, assembly) =
            crate::import_file_with_assembly(&source, crate::ImportOptions::default())
                .expect("assembly-aware import service should dispatch to native XCAF");
        let assembly = assembly.expect("native STEP import should preserve assembly structure");

        assert_eq!(import.source_bytes, source_bytes);
        assert_eq!(import.format, mecha_domain::GeometryFormat::Step);
        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Millimeter);
        assert!(
            import.source_file_length_units.iter().any(|unit| {
                unit.name.to_ascii_uppercase().contains("MILLI")
                    && (unit.meters_per_unit - 0.001).abs() < 1.0e-12
            }),
            "native helper must preserve original file-unit contexts: {:?}",
            import.source_file_length_units
        );
        assert_eq!(import.parts.len(), 1);
        assert!(import.parts[0].vertex_count >= 36);
        assert!(
            import.parts[0].face_appearances.len() >= 2,
            "native XCAF helper must preserve differently colored face ranges"
        );
        assert!(
            import.parts[0]
                .face_appearances
                .iter()
                .all(|appearance| appearance.is_valid(import.parts[0].index_count)),
            "native face-color ranges must address valid complete triangles"
        );
        assert_ne!(
            import.parts[0].face_appearances[0].base_color_srgba,
            import.parts[0].face_appearances[1].base_color_srgba,
            "fixture face colors must remain distinct after STEP round-trip"
        );
        let cylinder_definition = assembly
            .definitions
            .iter()
            .find(|definition| definition.geometry_part_index == Some(0))
            .expect("reusable cylinder definition geometry");
        assert_eq!(
            cylinder_definition.cylindrical_features.len(),
            1,
            "the native OCCT helper must extract the generated cylinder's analytic face"
        );
        let cylinder_feature = &cylinder_definition.cylindrical_features[0];
        assert!(
            (cylinder_feature.radius_m - 0.005).abs() < 1.0e-6,
            "the five-millimeter source cylinder must be normalized to a 5 mm radius: {:?}",
            cylinder_feature
        );
        assert!(
            ((cylinder_feature.axial_extent_m[1] - cylinder_feature.axial_extent_m[0]) - 0.02)
                .abs()
                < 1.0e-6,
            "the 20 mm cylinder axis extent must be normalized once: {:?}",
            cylinder_feature
        );
        assert!(
            (cylinder_feature.axis_direction[2].abs() - 1.0).abs() < 1.0e-6,
            "the generated cylinder's axis must remain Z-parallel: {:?}",
            cylinder_feature.axis_direction
        );
        assert_eq!(assembly.definitions.len(), 3);
        assert_eq!(assembly.occurrences.len(), 7);
        assert_eq!(assembly.occurrences[0].name, "Fixture assembly Ω");
        assert!(
            assembly
                .occurrences
                .iter()
                .any(|occurrence| occurrence.name == "Left instance Ω")
        );
        assert!(
            assembly
                .occurrences
                .iter()
                .any(|occurrence| occurrence.name == "Right instance Ω")
        );

        let left_module = assembly
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "Left module Ω")
            .expect("left reusable subassembly occurrence");
        let right_module = assembly
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "Right module Ω")
            .expect("right reusable subassembly occurrence");
        assert!((left_module.transform.position_m[0] - 0.04).abs() < 1.0e-8);
        assert!((right_module.transform.position_m[0] + 0.04).abs() < 1.0e-8);
        let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
        let right_rotation = right_module.transform.rotation_xyzw;
        assert!(right_rotation[0].abs() < 1.0e-8);
        assert!(right_rotation[1].abs() < 1.0e-8);
        assert!(
            (right_rotation[2] - half_sqrt).abs() < 1.0e-8,
            "right subassembly Z quaternion component was {:?}",
            right_rotation
        );
        assert!(
            (right_rotation[3] - half_sqrt).abs() < 1.0e-8,
            "right subassembly W quaternion component was {:?}",
            right_rotation
        );

        let part_definition = assembly
            .definitions
            .iter()
            .find(|definition| definition.kind == crate::ImportedDefinitionKind::Part)
            .expect("shared cylinder part definition");
        assert_eq!(
            part_definition.appearance,
            Some(mecha_domain::ComponentAppearance {
                base_color_srgba: [0.2, 0.4, 0.8, 1.0],
            }),
            "the native XCAF round-trip should preserve the uniform source surface color"
        );
        assert_eq!(part_definition.cylindrical_features.len(), 1);
        let cylinder_feature = &part_definition.cylindrical_features[0];
        assert!(cylinder_feature.source_id.starts_with("face:"));
        assert_eq!(cylinder_feature.axis_origin_m, [0.0, 0.0, 0.0]);
        assert_eq!(cylinder_feature.axis_direction, [0.0, 0.0, 1.0]);
        assert!((cylinder_feature.radius_m - 0.005).abs() < 1.0e-8);
        assert!((cylinder_feature.axial_extent_m[0]).abs() < 1.0e-8);
        assert!((cylinder_feature.axial_extent_m[1] - 0.02).abs() < 1.0e-8);
        let part_definition_id = part_definition.source_id.as_str();
        let part_occurrences: Vec<_> = assembly
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.definition_id == part_definition_id)
            .collect();
        assert_eq!(part_occurrences.len(), 4);
        let unique_part_occurrence_ids: std::collections::HashSet<_> = part_occurrences
            .iter()
            .map(|occurrence| occurrence.source_id.as_str())
            .collect();
        assert_eq!(unique_part_occurrence_ids.len(), 4);

        // The internal component label is reused by both instances of the
        // subassembly. Its occurrence IDs must include their distinct parent
        // paths, while its local-to-parent transform stays identical.
        let nested_part_occurrences: Vec<_> = part_occurrences
            .iter()
            .copied()
            .filter(|occurrence| {
                occurrence.parent_occurrence_id.as_deref() == Some(left_module.source_id.as_str())
                    || occurrence.parent_occurrence_id.as_deref()
                        == Some(right_module.source_id.as_str())
            })
            .collect();
        assert_eq!(nested_part_occurrences.len(), 2);
        assert_ne!(
            nested_part_occurrences[0].source_id,
            nested_part_occurrences[1].source_id
        );
        assert_ne!(
            nested_part_occurrences[0].parent_occurrence_id,
            nested_part_occurrences[1].parent_occurrence_id
        );
        for occurrence in &nested_part_occurrences {
            assert!((occurrence.transform.position_m[0] - 0.005).abs() < 1.0e-8);
            assert_eq!(occurrence.name, "Shared inner part Ω");
        }

        let child_occurrences: Vec<_> = assembly
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.parent_occurrence_id.is_some())
            .collect();
        assert_eq!(child_occurrences.len(), 6);
        let x_positions: Vec<f64> = child_occurrences
            .iter()
            .map(|occurrence| occurrence.transform.position_m[0])
            .collect();
        assert!(x_positions.iter().any(|x| (x - 0.02).abs() < 1.0e-8));
        assert!(x_positions.iter().any(|x| (x + 0.02).abs() < 1.0e-8));

        let geometry_only_projection = crate::import_file(&source, crate::ImportOptions::default())
            .expect("legacy import API should use the same native XCAF backend");
        assert_eq!(geometry_only_projection.source_sha256, import.source_sha256);
        assert_eq!(geometry_only_projection.parts.len(), import.parts.len());

        std::fs::remove_file(source).expect("remove generated STEP fixture");
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_imports_an_independently_authored_freecad_step_part() {
        const SOURCE: &[u8] = include_bytes!("../tests/fixtures/external/freecad-base-top.step");
        const HELPER_BYTES: &[u8] = include_bytes!(env!("MECHALAB_STEP_XCAF_HELPER"));

        let source = temporary_source(SOURCE);
        let source_bytes = SOURCE.to_vec();
        let (import, assembly) = import_step_xcaf_with_bundled_helper(
            &source,
            source_bytes.clone(),
            "freecad-base-top.step",
            std::time::Duration::from_secs(30),
            StepXcafProtocolLimits::default(),
        )
        .expect("native helper should read the external FreeCAD-authored STEP fixture");

        assert_eq!(import.source_bytes, source_bytes);
        assert_eq!(import.source_sha256, crate::sha256_hex(SOURCE));
        assert_eq!(import.format, mecha_domain::GeometryFormat::Step);
        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Millimeter);
        assert!(
            import
                .source_file_length_units
                .iter()
                .any(|unit| (unit.meters_per_unit - 0.001).abs() < 1.0e-12),
            "FreeCAD STEP must report a millimeter source unit: {:?}",
            import.source_file_length_units
        );
        assert_eq!(import.parts.len(), 1);
        assert!(import.parts[0].vertex_count > 0);
        assert!(import.parts[0].index_count > 0);
        assert_eq!(assembly.definitions.len(), 1);
        assert_eq!(assembly.occurrences.len(), 1);
        assert_eq!(assembly.occurrences[0].parent_occurrence_id, None);
        assert_eq!(
            assembly.occurrences[0].definition_id,
            assembly.definitions[0].source_id
        );
        assert_eq!(
            assembly.definitions[0].kind,
            crate::ImportedDefinitionKind::Part
        );
        assert!(HELPER_BYTES.starts_with(b"\x7fELF"));

        std::fs::remove_file(source).expect("remove external STEP source copy");
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_imports_external_freecad_project_assembly() {
        const SOURCE: &[u8] =
            include_bytes!("../tests/fixtures/external/freecad-sensor-assembly.step");
        let source = temporary_source(SOURCE);
        let (import, assembly) = import_xcaf_with_bundled_helper(
            &source,
            SOURCE.to_vec(),
            "freecad-sensor-assembly.step",
            std::time::Duration::from_secs(45),
            StepXcafProtocolLimits::default(),
        )
        .expect("native helper should import the external FreeCAD project assembly");

        assert_eq!(import.source_bytes, SOURCE);
        assert_eq!(import.source_sha256, crate::sha256_hex(SOURCE));
        assert_eq!(import.format, mecha_domain::GeometryFormat::Step);
        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Millimeter);
        assert!(
            import
                .source_file_length_units
                .iter()
                .any(|unit| { (unit.meters_per_unit - 0.001).abs() < 1.0e-12 }),
            "the external assembly's original millimeter units must be retained: {:?}",
            import.source_file_length_units
        );

        // The source contains ten PRODUCT_DEFINITION records and nine
        // NEXT_ASSEMBLY_USAGE_OCCURRENCE links: one root plus nine placed uses.
        assert_eq!(assembly.definitions.len(), 10);
        assert_eq!(assembly.occurrences.len(), 10);
        let roots: Vec<_> = assembly
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.parent_occurrence_id.is_none())
            .collect();
        assert_eq!(roots.len(), 1);
        let children: Vec<_> = assembly
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.parent_occurrence_id.is_some())
            .collect();
        assert_eq!(children.len(), 9);

        let definition_ids: std::collections::HashSet<_> = assembly
            .definitions
            .iter()
            .map(|definition| definition.source_id.as_str())
            .collect();
        assert_eq!(definition_ids.len(), assembly.definitions.len());
        let occurrence_ids: std::collections::HashSet<_> = assembly
            .occurrences
            .iter()
            .map(|occurrence| occurrence.source_id.as_str())
            .collect();
        assert_eq!(occurrence_ids.len(), assembly.occurrences.len());
        assert!(
            assembly.occurrences.iter().all(|occurrence| {
                definition_ids.contains(occurrence.definition_id.as_str())
                    && !occurrence.name.trim().is_empty()
                    && occurrence
                        .transform
                        .position_m
                        .iter()
                        .all(|value| value.is_finite())
                    && occurrence
                        .transform
                        .rotation_xyzw
                        .iter()
                        .all(|value| value.is_finite())
                    && occurrence.transform.scale == [1.0, 1.0, 1.0]
            }),
            "every occurrence must retain a valid definition reference, name and rigid placement"
        );
        assert!(
            children.iter().any(|occurrence| {
                occurrence
                    .transform
                    .position_m
                    .iter()
                    .any(|coordinate| coordinate.abs() > 1.0e-6)
            }),
            "the external assembly must retain non-identity component placements"
        );

        let part_definitions: Vec<_> = assembly
            .definitions
            .iter()
            .filter(|definition| definition.kind == crate::ImportedDefinitionKind::Part)
            .collect();
        assert!(!part_definitions.is_empty());
        let mapped_geometry: std::collections::HashSet<_> = part_definitions
            .iter()
            .filter_map(|definition| definition.geometry_part_index)
            .collect();
        assert_eq!(mapped_geometry.len(), import.parts.len());
        assert!(
            !import.parts.is_empty(),
            "the external assembly must produce definition-local mesh geometry"
        );
        assert!(
            import.parts.iter().all(|part| {
                part.vertex_count > 0
                    && part.index_count > 0
                    && part.mesh_bytes.starts_with(MESH_MAGIC)
            }),
            "all mapped part definitions must produce canonical meshes"
        );
        assert!(
            assembly
                .definitions
                .iter()
                .any(|definition| definition.appearance.is_some()),
            "the external AP214 assembly includes style data that should be surfaced when OCCT maps it to XCAF colors"
        );

        std::fs::remove_file(source).expect("remove external assembly source copy");
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_rejects_a_mismatched_source_digest() {
        const HELPER_BYTES: &[u8] = include_bytes!(env!("MECHALAB_STEP_XCAF_HELPER"));
        let helper = StagedStepHelper::create(HELPER_BYTES).expect("stage native helper");
        let source = temporary_source(b"native digest verification fixture");
        let wrong_digest = "0".repeat(64);

        let error = run_step_xcaf_helper_with_limits_and_sha256(
            &helper.path,
            &source,
            &wrong_digest,
            std::time::Duration::from_secs(5),
            StepXcafProtocolLimits::default(),
        )
        .expect_err("native helper must reject a wrong digest before STEP parsing");

        assert!(
            matches!(
                error,
                StepXcafProcessError::Failed { ref stderr, .. }
                    if stderr.contains("source SHA-256 does not match")
            ),
            "unexpected digest-verification failure: {error:?}"
        );
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_imports_external_mayo_iges_fixture_with_source_units() {
        const SOURCE_BYTES: &[u8] = include_bytes!("../tests/fixtures/iges/mayo_cube.iges");
        let placeholder = temporary_source(SOURCE_BYTES);
        let source = placeholder.with_extension("iges");
        std::fs::rename(&placeholder, &source).expect("rename external IGES fixture");

        let (import, assembly) =
            crate::import_file_with_assembly(&source, crate::ImportOptions::default())
                .expect("assembly-aware import service should dispatch to native XCAF");
        let assembly = assembly.expect("native IGES import should preserve assembly structure");

        assert_eq!(import.format, mecha_domain::GeometryFormat::Iges);
        assert_eq!(import.source_bytes, SOURCE_BYTES);
        assert_eq!(import.source_sha256, crate::sha256_hex(SOURCE_BYTES));
        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Millimeter);
        assert!(
            import.source_file_length_units.iter().any(|unit| {
                unit.name.eq_ignore_ascii_case("MM")
                    && (unit.meters_per_unit - 0.001).abs() < 1.0e-12
            }),
            "the original IGES global-section millimeter units must be retained: {:?}",
            import.source_file_length_units
        );
        assert!(
            !import.parts.is_empty(),
            "external IGES must produce mesh geometry"
        );
        assert!(
            import.parts.iter().all(|part| {
                part.vertex_count > 0
                    && part.index_count > 0
                    && part.mesh_bytes.starts_with(MESH_MAGIC)
            }),
            "every imported IGES part must contain a canonical triangle mesh"
        );
        assert!(!assembly.definitions.is_empty());
        assert!(!assembly.occurrences.is_empty());
        assert!(
            assembly.definitions.iter().any(|definition| {
                definition.kind == crate::ImportedDefinitionKind::Part
                    && definition.geometry_part_index.is_some()
            }),
            "the XCAF graph must correlate at least one external part definition to geometry"
        );

        // The source uses millimeters. Its definition mesh must be staged in
        // meters; the import boundary must not apply the original file scale a
        // second time after OCCT's document-unit normalization.
        let mut maximum_coordinate_m = 0.0_f32;
        for part in &import.parts {
            let bytes = &part.mesh_bytes;
            assert_eq!(&bytes[..8], b"MLMESH01");
            let vertex_count =
                usize::try_from(part.vertex_count).expect("fixture vertex count fits the platform");
            let index_count =
                usize::try_from(part.index_count).expect("fixture index count fits the platform");
            let vertex_bytes = vertex_count.checked_mul(12).expect("vertex byte count");
            let index_bytes = index_count.checked_mul(4).expect("index byte count");
            assert_eq!(bytes.len(), 24 + vertex_bytes + index_bytes);
            for vertex in bytes[24..24 + vertex_bytes].chunks_exact(12) {
                for coordinate in vertex.chunks_exact(4) {
                    let value = f32::from_le_bytes(
                        coordinate.try_into().expect("four-byte mesh coordinate"),
                    );
                    maximum_coordinate_m = maximum_coordinate_m.max(value.abs());
                }
            }
        }
        assert!(
            maximum_coordinate_m > 0.005,
            "millimeter-scale source geometry must remain non-zero after conversion"
        );
        assert!(
            maximum_coordinate_m < 1.0,
            "a small millimeter-scale fixture must not be magnified into meter-scale coordinates; max={maximum_coordinate_m}"
        );

        std::fs::remove_file(source).expect("remove external IGES fixture copy");
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_imports_occt_iges_xcaf_document() {
        use std::process::Command;

        const HELPER_BYTES: &[u8] = include_bytes!(env!("MECHALAB_STEP_XCAF_HELPER"));
        let helper = StagedStepHelper::create(HELPER_BYTES).expect("stage native helper");
        let placeholder = temporary_source(b"fixture placeholder");
        let source = placeholder.with_extension("igs");
        std::fs::rename(&placeholder, &source).expect("rename IGES fixture path");

        let status = Command::new(&helper.path)
            .arg("--write-test-iges-fixture")
            .arg(&source)
            .status()
            .expect("launch OCCT IGES fixture writer");
        assert!(
            status.success(),
            "OCCT IGES fixture writer exited with {status}"
        );

        let source_bytes = std::fs::read(&source).expect("read generated IGES fixture");
        assert!(!source_bytes.is_empty());
        let (import, assembly) = import_xcaf_with_bundled_helper(
            &source,
            source_bytes.clone(),
            "fixture-block.igs",
            std::time::Duration::from_secs(30),
            StepXcafProtocolLimits::default(),
        )
        .expect("native helper should import its generated IGES XCAF document");

        assert_eq!(import.source_bytes, source_bytes);
        assert_eq!(import.format, mecha_domain::GeometryFormat::Iges);
        // The generated IGES file declares millimeters in its Global
        // Section. Preserve that original source unit independently from the
        // XCAF document unit used to normalize the transferred mesh.
        assert!(
            import.source_file_length_units.iter().any(|unit| {
                unit.name.eq_ignore_ascii_case("MM")
                    && (unit.meters_per_unit - 0.001).abs() < 1.0e-12
            }),
            "IGES writer's declared millimeter unit must be retained: {:?}",
            import.source_file_length_units
        );
        assert_eq!(import.parts.len(), 1);
        assert!(import.parts[0].vertex_count >= 36);
        assert_eq!(assembly.definitions.len(), 1);
        assert_eq!(assembly.occurrences.len(), 1);
        assert_eq!(
            assembly.definitions[0].kind,
            crate::ImportedDefinitionKind::Part
        );
        assert_eq!(assembly.definitions[0].geometry_part_index, Some(0));
        assert!(assembly.definitions[0].name.contains("IGES fixture block"));

        std::fs::remove_file(source).expect("remove generated IGES fixture");
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    #[test]
    fn bundled_native_helper_builds_launches_and_reports_invalid_step_input() {
        let source_bytes = b"this is not a STEP exchange file".to_vec();
        let source = temporary_source(&source_bytes);
        let error = import_step_xcaf_with_bundled_helper(
            &source,
            source_bytes,
            "invalid.step",
            std::time::Duration::from_secs(20),
            StepXcafProtocolLimits::default(),
        )
        .expect_err("invalid STEP input must be rejected by the native helper");

        assert!(
            matches!(
                error,
                StepXcafImportError::Process(StepXcafProcessError::Failed { .. })
            ),
            "unexpected native-helper failure: {error:?}"
        );
        std::fs::remove_file(source).unwrap();
    }

    #[test]
    fn decoder_counts_manifest_bytes_against_aggregate_payload_budget() {
        let wire = wire(SOURCE_SHA);
        let limits = StepXcafProtocolLimits {
            max_total_payload_bytes: 1,
            ..StepXcafProtocolLimits::default()
        };
        assert!(matches!(
            decode_step_xcaf_bundle(&wire, SOURCE_SHA, limits),
            Err(StepXcafProtocolError::TotalPayloadTooLarge)
        ));
    }

    #[test]
    fn import_converts_definition_local_cylindrical_features_to_meters() {
        let source_bytes = b"fixture STEP source";
        let bundle = decoded_bundle_for(source_bytes);
        let (import, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes.to_vec(),
            "fixture.step",
            StepXcafProtocolLimits::default(),
        )
        .expect("fixture should import");
        let gear = assembly
            .definitions
            .iter()
            .find(|definition| definition.source_id == "gear-def")
            .expect("gear definition");
        assert_eq!(gear.cylindrical_features.len(), 1);
        let feature = &gear.cylindrical_features[0];
        assert_eq!(feature.source_id, "face:1");
        assert_eq!(feature.axis_origin_m, [0.01, 0.02, 0.03]);
        assert_eq!(feature.axis_direction, [0.0, 0.0, 1.0]);
        assert!((feature.radius_m - 0.005).abs() < 1.0e-12);
        assert_eq!(feature.axial_extent_m, [0.0, 0.01]);
        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Millimeter);
    }

    #[test]
    fn rejects_invalid_and_over_budget_cylindrical_features() {
        let source_bytes = b"fixture STEP source";
        let digest = crate::sha256_hex(source_bytes);
        let mut manifest = decoded_bundle_for(source_bytes).manifest;
        manifest.definitions[1].cylindrical_features[0].axis_direction = [0.0, 0.0, 2.0];
        assert!(matches!(
            validate_manifest(&manifest, &digest, StepXcafProtocolLimits::default()),
            Err(StepXcafProtocolError::InvalidField(
                "definition cylindrical feature"
            ))
        ));

        let limits = StepXcafProtocolLimits {
            max_cylindrical_features: 0,
            ..StepXcafProtocolLimits::default()
        };
        assert!(matches!(
            decode_step_xcaf_bundle(&wire(&digest), &digest, limits),
            Err(StepXcafProtocolError::TooManyCylindricalFeatures)
        ));
    }

    #[test]
    fn protocol_output_limit_includes_fixed_and_per_record_frame_headers() {
        let limits = StepXcafProtocolLimits {
            max_total_payload_bytes: 1000,
            max_geometry_records: 3,
            ..StepXcafProtocolLimits::default()
        };
        assert_eq!(limits.max_frame_bytes(), Some(1060));
        assert_eq!(
            StepXcafProtocolLimits::default().max_frame_bytes(),
            Some(512 * 1024 * 1024 + 24 + 12 * 50_000)
        );
    }

    #[cfg(unix)]
    #[test]
    fn high_level_helper_import_verifies_the_source_file_and_adapts_one_bundle() {
        let source_bytes = b"exact source file staged by application".to_vec();
        let source = temporary_source(&source_bytes);
        let source_digest = crate::sha256_hex(&source_bytes);
        let frame_bytes = wire(&source_digest);
        let frame_path = temporary_source(&frame_bytes);
        let helper_script = format!(
            "#!/bin/sh\n[ \"$1\" = \"--input\" ] || exit 2\n/bin/cat \"{}\"\n",
            frame_path.display()
        );
        let helper = temporary_helper(&helper_script);

        let (import, assembly) = import_step_xcaf_with_helper(
            &helper,
            &source,
            source_bytes.clone(),
            "gearbox.step",
            std::time::Duration::from_secs(2),
            StepXcafProtocolLimits::default(),
        )
        .expect("helper frame should decode and adapt");

        assert_eq!(import.source_bytes, source_bytes);
        assert_eq!(import.source_sha256, source_digest);
        assert_eq!(assembly.definitions.len(), 2);
        assert_eq!(assembly.occurrences.len(), 3);

        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(frame_path).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn high_level_helper_import_rejects_source_changed_during_helper_execution() {
        let source_bytes = b"source before helper starts".to_vec();
        let source = temporary_source(&source_bytes);
        let source_digest = crate::sha256_hex(&source_bytes);
        let frame_bytes = wire(&source_digest);
        let frame_path = temporary_source(&frame_bytes);
        let helper_script = format!(
            "#!/bin/sh\n/bin/chmod u+w \"$2\"\nprintf 'mutated source' > \"$2\"\n/bin/cat \"{}\"\n",
            frame_path.display()
        );
        let helper = temporary_helper(&helper_script);

        let error = import_step_xcaf_with_helper(
            &helper,
            &source,
            source_bytes,
            "gearbox.step",
            std::time::Duration::from_secs(2),
            StepXcafProtocolLimits::default(),
        )
        .expect_err("source mutation during helper execution must abort staging");

        assert!(matches!(error, StepXcafImportError::SourceFileMismatch));
        std::fs::remove_file(helper).unwrap();
        std::fs::remove_file(frame_path).unwrap();
        std::fs::remove_file(source).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn high_level_helper_import_rejects_source_bytes_that_differ_from_source_path() {
        let source = temporary_source(b"file content");
        let error = import_step_xcaf_with_helper(
            std::path::Path::new("/does/not/exist"),
            &source,
            b"different staged content".to_vec(),
            "gearbox.step",
            std::time::Duration::from_secs(2),
            StepXcafProtocolLimits::default(),
        )
        .expect_err("source digest mismatch must fail before launching helper");
        assert!(matches!(error, StepXcafImportError::SourceFileMismatch));
        std::fs::remove_file(source).unwrap();
    }

    #[test]
    fn adapter_preserves_uniform_definition_surface_color_and_rejects_invalid_channels() {
        let source_bytes = b"synthetic STEP with color".to_vec();
        let digest = crate::sha256_hex(&source_bytes);
        let bundle =
            decode_step_xcaf_bundle(&wire(&digest), &digest, StepXcafProtocolLimits::default())
                .expect("colored manifest should decode");

        let (_, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes.clone(),
            "colored.step",
            StepXcafProtocolLimits::default(),
        )
        .expect("colored definition should adapt");
        assert_eq!(assembly.definitions[0].appearance, None);
        assert_eq!(
            assembly.definitions[1].appearance,
            Some(mecha_domain::ComponentAppearance {
                base_color_srgba: [0.2, 0.4, 0.8, 1.0],
            })
        );

        let mut invalid_bundle =
            decode_step_xcaf_bundle(&wire(&digest), &digest, StepXcafProtocolLimits::default())
                .expect("fixture should decode");
        invalid_bundle.manifest.definitions[1].surface_color_rgba_srgb =
            Some([0.2, f32::NAN, 0.8, 1.0]);
        assert!(matches!(
            import_step_xcaf_bundle(
                invalid_bundle,
                source_bytes,
                "invalid-color.step",
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafImportError::Protocol(
                StepXcafProtocolError::InvalidField(
                    "definition surface color must be normalized sRGBA"
                )
            ))
        ));
    }

    #[test]
    fn adapter_maps_iges_manifest_to_iges_geometry_format() {
        let source_bytes = b"sample IGES source bytes".to_vec();
        let digest = crate::sha256_hex(&source_bytes);
        let bundle = decode_step_xcaf_bundle(
            &wire_for_format(&digest, "iges"),
            &digest,
            StepXcafProtocolLimits::default(),
        )
        .expect("IGES XCAF manifest should decode");
        assert_eq!(bundle.manifest.source_format, XcafSourceFormat::Iges);
        assert!(bundle.manifest.step_schema.is_none());

        let (import, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes,
            "gearbox.iges",
            StepXcafProtocolLimits::default(),
        )
        .expect("IGES XCAF bundle should adapt");
        assert_eq!(import.format, mecha_domain::GeometryFormat::Iges);
        assert_eq!(assembly.definitions.len(), 2);
        assert_eq!(assembly.occurrences.len(), 3);
        assert_eq!(import.parts.len(), 1);
    }

    #[test]
    fn adapts_definition_local_mesh_and_occurrence_transforms_to_meters_once() {
        let source_bytes = b"synthetic STEP source for adapter".to_vec();
        let source_sha256 = crate::sha256_hex(&source_bytes);
        let bundle = decode_step_xcaf_bundle(
            &wire(&source_sha256),
            &source_sha256,
            StepXcafProtocolLimits::default(),
        )
        .expect("fixture should decode");

        let (import, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes.clone(),
            "gearbox.step",
            StepXcafProtocolLimits::default(),
        )
        .expect("valid bundle should adapt");

        assert_eq!(import.format, mecha_domain::GeometryFormat::Step);
        assert_eq!(import.source_bytes, source_bytes);
        assert_eq!(import.source_sha256, source_sha256);
        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Millimeter);
        assert_eq!(import.source_up_axis, mecha_domain::UpAxis::Z);
        assert_eq!(import.parts.len(), 1);
        assert_eq!(import.parts[0].vertex_count, 3);
        assert_eq!(
            import.parts[0].face_appearances,
            vec![mecha_domain::GeometryFaceAppearance {
                source_id: "face:1".to_owned(),
                first_index: 0,
                index_count: 3,
                base_color_srgba: [1.0, 0.0, 0.0, 1.0],
            }]
        );
        assert_eq!(assembly.definitions.len(), 2);
        assert_eq!(assembly.occurrences.len(), 3);
        assert_eq!(assembly.definitions[0].geometry_part_index, None);
        assert_eq!(assembly.definitions[1].geometry_part_index, Some(0));

        // The second mesh vertex is 1 mm in the source definition and must
        // become 0.001 m in the local mesh exactly once.
        let mesh = &import.parts[0].mesh_bytes;
        assert_eq!(&mesh[..8], MESH_MAGIC);
        let x = f32::from_le_bytes(mesh[36..40].try_into().unwrap());
        assert!((x - 0.001).abs() < 1.0e-8);
        assert_eq!(&mesh[60..], &[0, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0]);

        // The occurrence translations are 10 mm and -10 mm in the STEP
        // document frame and must become +/-0.01 m exactly once.
        assert!((assembly.occurrences[1].transform.position_m[0] - 0.01).abs() < 1.0e-12);
        assert!((assembly.occurrences[2].transform.position_m[0] + 0.01).abs() < 1.0e-12);
        assert_eq!(
            assembly.occurrences[1].transform.rotation_xyzw,
            [0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(assembly.occurrences[1].transform.scale, [1.0, 1.0, 1.0]);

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
    fn adapter_allows_file_unit_and_transferred_document_unit_to_differ() {
        let source_bytes = b"synthetic STEP source with OCCT-normalized units".to_vec();
        let mut bundle = decoded_bundle_for(&source_bytes);
        bundle.manifest.file_length_units = vec![
            StepXcafFileUnit {
                name: "INCH".to_owned(),
                meters_per_unit: 0.0254,
            },
            StepXcafFileUnit {
                name: "MILLIMETER".to_owned(),
                meters_per_unit: 0.001,
            },
        ];
        bundle.manifest.document_length_unit = "millimeter".to_owned();

        let (import, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes,
            "mixed-file-units-mm-document.step",
            StepXcafProtocolLimits::default(),
        )
        .expect("file units need not equal OCCT's transferred document unit");

        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Unknown);
        assert_eq!(
            import.source_file_length_units,
            vec![
                mecha_domain::SourceFileLengthUnit {
                    name: "INCH".to_owned(),
                    meters_per_unit: 0.0254,
                },
                mecha_domain::SourceFileLengthUnit {
                    name: "MILLIMETER".to_owned(),
                    meters_per_unit: 0.001,
                },
            ]
        );
        assert_eq!(import.parts.len(), 1);
        let mesh_x = f32::from_le_bytes(import.parts[0].mesh_bytes[36..40].try_into().unwrap());
        assert!((mesh_x - 0.001).abs() < 1.0e-8);
        assert!((assembly.occurrences[1].transform.position_m[0] - 0.01).abs() < 1.0e-12);
    }

    #[test]
    fn adapter_marks_mixed_source_file_units_unknown_without_changing_geometry_scale() {
        let source_bytes = b"synthetic STEP file with mixed representation units".to_vec();
        let mut bundle = decoded_bundle_for(&source_bytes);
        bundle.manifest.file_length_units = vec![
            StepXcafFileUnit {
                name: "INCH".to_owned(),
                meters_per_unit: 0.0254,
            },
            StepXcafFileUnit {
                name: "MILLI_METRE".to_owned(),
                meters_per_unit: 0.001,
            },
        ];

        let (import, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes,
            "mixed-units.step",
            StepXcafProtocolLimits::default(),
        )
        .expect("mixed file units are provenance, not a geometry-scale failure");

        assert_eq!(import.source_unit, mecha_domain::LengthUnit::Unknown);
        assert!(
            import
                .warnings
                .iter()
                .any(|warning| warning.contains("multiple or unsupported length units"))
        );
        let mesh_x = f32::from_le_bytes(import.parts[0].mesh_bytes[36..40].try_into().unwrap());
        assert!((mesh_x - 0.001).abs() < 1.0e-8);
        assert!((assembly.occurrences[1].transform.position_m[0] - 0.01).abs() < 1.0e-12);
    }

    #[test]
    fn decoder_rejects_overlapping_duplicate_and_out_of_bounds_face_ranges() {
        let source_bytes = b"face range validation fixture";
        let digest = crate::sha256_hex(source_bytes);

        let mut overlapping = decoded_bundle_for(source_bytes);
        overlapping.manifest.geometry_records[0].face_appearances = vec![
            StepXcafFaceAppearance {
                source_id: "face:1".to_owned(),
                first_index: 0,
                index_count: 3,
                base_color_srgba: [1.0, 0.0, 0.0, 1.0],
            },
            StepXcafFaceAppearance {
                source_id: "face:2".to_owned(),
                first_index: 0,
                index_count: 3,
                base_color_srgba: [0.0, 1.0, 0.0, 1.0],
            },
        ];
        assert!(matches!(
            validate_manifest(
                &overlapping.manifest,
                &digest,
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafProtocolError::InvalidField(
                "geometry face appearance range/color"
            ))
        ));

        let mut duplicate = decoded_bundle_for(source_bytes);
        duplicate.manifest.geometry_records[0].face_appearances = vec![
            StepXcafFaceAppearance {
                source_id: "face:1".to_owned(),
                first_index: 0,
                index_count: 3,
                base_color_srgba: [1.0, 0.0, 0.0, 1.0],
            },
            StepXcafFaceAppearance {
                source_id: "face:1".to_owned(),
                first_index: 0,
                index_count: 3,
                base_color_srgba: [0.0, 1.0, 0.0, 1.0],
            },
        ];
        assert!(matches!(
            validate_manifest(
                &duplicate.manifest,
                &digest,
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafProtocolError::InvalidField(
                "geometry face appearance range/color"
            ))
        ));

        let mut out_of_bounds = decoded_bundle_for(source_bytes);
        out_of_bounds.manifest.geometry_records[0].face_appearances[0].first_index = 3;
        assert!(matches!(
            validate_manifest(
                &out_of_bounds.manifest,
                &digest,
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafProtocolError::InvalidField(
                "geometry face appearance range/color"
            ))
        ));

        let over_limit = decoded_bundle_for(source_bytes);
        let mut limits = StepXcafProtocolLimits::default();
        limits.max_face_appearances = 0;
        assert!(matches!(
            validate_manifest(&over_limit.manifest, &digest, limits),
            Err(StepXcafProtocolError::TooManyFaceAppearances)
        ));
    }

    #[test]
    fn adapter_preserves_local_to_parent_rotation_as_xyzw_quaternion() {
        let source_bytes = b"rotated STEP source".to_vec();
        let mut bundle = decoded_bundle_for(&source_bytes);
        bundle.manifest.occurrences[1].transform_local_to_parent = [
            [0.0, -1.0, 0.0, 10.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];

        let (_, assembly) = import_step_xcaf_bundle(
            bundle,
            source_bytes,
            "rotated.step",
            StepXcafProtocolLimits::default(),
        )
        .expect("proper rigid rotation should be converted");

        let rotation = assembly.occurrences[1].transform.rotation_xyzw;
        let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
        assert!((rotation[0]).abs() < 1.0e-12);
        assert!((rotation[1]).abs() < 1.0e-12);
        assert!((rotation[2] - half_sqrt).abs() < 1.0e-12);
        assert!((rotation[3] - half_sqrt).abs() < 1.0e-12);
        assert!((assembly.occurrences[1].transform.position_m[0] - 0.01).abs() < 1.0e-12);
    }

    #[test]
    fn adapter_rejects_empty_or_path_like_source_file_names() {
        let source_bytes = b"synthetic STEP source".to_vec();
        let invalid_names = [
            "",
            ".",
            "..",
            "../gearbox.step",
            "/tmp/gearbox.step",
            "dir\\gearbox.step",
        ];
        for name in invalid_names {
            let error = import_step_xcaf_bundle(
                decoded_bundle_for(&source_bytes),
                source_bytes.clone(),
                name,
                StepXcafProtocolLimits::default(),
            )
            .expect_err("source filename must be a basename");
            assert!(matches!(
                error,
                StepXcafImportError::InvalidSourceFileName(_)
            ));
        }
    }

    #[test]
    fn adapter_rejects_empty_source_bytes_and_wrong_source_digest() {
        let empty_bundle = decoded_bundle_for(b"nonempty");
        assert!(matches!(
            import_step_xcaf_bundle(
                empty_bundle,
                Vec::new(),
                "empty.step",
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafImportError::EmptySource)
        ));

        let source_bytes = b"original source".to_vec();
        let bundle = decoded_bundle_for(&source_bytes);
        assert!(matches!(
            import_step_xcaf_bundle(
                bundle,
                b"different source".to_vec(),
                "gearbox.step",
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafImportError::SourceDigestMismatch)
        ));
    }

    #[test]
    fn adapter_rejects_unsupported_coordinate_and_inconsistent_unit_metadata() {
        let source_bytes = b"synthetic STEP source".to_vec();
        let mut bundle = decoded_bundle_for(&source_bytes);
        bundle.manifest.coordinate_convention = "left_handed_y_up".to_owned();
        assert!(matches!(
            import_step_xcaf_bundle(
                bundle,
                source_bytes.clone(),
                "gearbox.step",
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafImportError::UnsupportedCoordinateConvention(_))
        ));

        let mut bundle = decoded_bundle_for(&source_bytes);
        bundle.manifest.document_length_unit = "parsec".to_owned();
        assert!(matches!(
            import_step_xcaf_bundle(
                bundle,
                source_bytes.clone(),
                "gearbox.step",
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafImportError::UnsupportedLengthUnit(_))
        ));

        let mut bundle = decoded_bundle_for(&source_bytes);
        bundle.manifest.file_length_units[0].meters_per_unit = 0.0;
        assert!(matches!(
            import_step_xcaf_bundle(
                bundle,
                source_bytes,
                "gearbox.step",
                StepXcafProtocolLimits::default()
            ),
            Err(StepXcafImportError::Protocol(
                StepXcafProtocolError::InvalidField("file length unit")
            ))
        ));
    }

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
        frame[8..12].copy_from_slice(&(PROTOCOL_VERSION + 1).to_le_bytes());
        assert_eq!(
            decode_step_xcaf_bundle(&frame, SOURCE_SHA, StepXcafProtocolLimits::default())
                .unwrap_err(),
            StepXcafProtocolError::UnsupportedVersion(PROTOCOL_VERSION + 1)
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
