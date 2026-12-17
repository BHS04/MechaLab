//! Interchange importers for geometry that can be normalized into MechaLab's
//! meter, right-handed, +Z-up coordinate convention.
//!
//! Readers never write into the project. They return an import result that the
//! application validates, previews, and commits as one command transaction.

pub mod assembly;
mod threemf;

pub use threemf::import_3mf_file;

#[cfg(feature = "step-xcaf-protocol-poc")]
pub mod step_xcaf_protocol;

#[cfg(feature = "occt-solid-poc")]
mod occt_solid;

#[cfg(feature = "occt-solid-poc")]
pub use occt_solid::{OcctPrismError, OcctPrismRequest, OcctPrismResult, create_prism_with_occt};

pub use assembly::{
    AssemblyValidationError, ImportedAssembly, ImportedCylindricalFeature, ImportedDefinition,
    ImportedDefinitionKind, ImportedOccurrence,
};

use mecha_domain::{
    ComponentAppearance, GeometryFaceAppearance, GeometryFormat, LengthUnit, SourceFileLengthUnit,
    Transform, UpAxis,
};
use sha2::{Digest, Sha256};
use std::{
    collections::{HashMap, HashSet},
    fs,
    io::Cursor,
    path::{Path, PathBuf},
};
use thiserror::Error;

pub const IMPORTER_VERSION: &str = env!("CARGO_PKG_VERSION");
pub const MAX_SOURCE_BYTES: u64 = 512 * 1024 * 1024;
pub const MAX_EXTERNAL_RESOURCE_BYTES: u64 = 512 * 1024 * 1024;
pub const MAX_TOTAL_EXTERNAL_RESOURCE_BYTES: u64 = 512 * 1024 * 1024;
pub const MAX_TOTAL_GLTF_BUFFER_BYTES: u64 = 512 * 1024 * 1024;
const MAX_MESH_VERTICES: usize = 20_000_000;
const MAX_MESH_INDICES: usize = 60_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImportOptions {
    /// Required for STEP/OBJ/STL because those formats do not reliably
    /// communicate a project-ready length unit. glTF is always meters.
    pub source_unit: LengthUnit,
    /// STEP/OBJ/STL coordinate-up selection. glTF is defined as Y-up.
    pub source_up_axis: UpAxis,
}

impl Default for ImportOptions {
    fn default() -> Self {
        Self {
            source_unit: LengthUnit::Unknown,
            source_up_axis: UpAxis::Z,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImportedPart {
    pub name: String,
    pub transform: Transform,
    /// Canonical MechaLab triangle-mesh object bytes. Format: MLMESH01 header,
    /// u64 vertex/index counts, packed f32 XYZ vertices, then u32 indices.
    pub mesh_bytes: Vec<u8>,
    pub vertex_count: u64,
    pub index_count: u64,
    /// Definition-local, triangle-index-aligned source face appearance ranges.
    pub face_appearances: Vec<GeometryFaceAppearance>,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImportResult {
    pub format: GeometryFormat,
    pub source_bytes: Vec<u8>,
    pub source_sha256: String,
    pub source_unit: LengthUnit,
    /// Original CAD-file unit contexts, before any OCCT document-unit normalization.
    pub source_file_length_units: Vec<SourceFileLengthUnit>,
    pub source_up_axis: UpAxis,
    pub importer: String,
    pub importer_version: String,
    pub warnings: Vec<String>,
    pub parts: Vec<ImportedPart>,
}

#[derive(Debug, Error)]
pub enum ImportError {
    #[error("I/O error at {path}: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("Unsupported import format for file extension {0}")]
    UnsupportedFormat(String),
    #[error(
        "This build does not include the optional STEP/Open CASCADE reader. Build with the step-import feature and install the Open CASCADE development libraries."
    )]
    StepBackendUnavailable,
    #[error(
        "IGES import requires the optional native OCCT/XCAF helper on Linux. Build with the step-xcaf-native-helper feature."
    )]
    IgesBackendUnavailable,
    #[error("Native CAD/XCAF import failed: {0}")]
    NativeCadImport(String),
    #[error(
        "A source length unit must be selected explicitly for {0} files; unit guessing is disabled."
    )]
    UnitRequired(&'static str),
    #[error("Import source exceeds the configured size limit ({limit} bytes)")]
    SourceTooLarge { limit: u64 },
    #[error("External glTF resource is outside the selected model directory: {0}")]
    ExternalResourceOutsideModel(PathBuf),
    #[error("External glTF buffer exceeds the configured size limit: {0}")]
    ExternalResourceTooLarge(PathBuf),
    #[error("Total external glTF buffers exceed the configured size limit ({limit} bytes)")]
    ExternalResourcesTotalTooLarge { limit: u64 },
    #[error("Decoded glTF buffer data exceeds the configured memory budget ({limit} bytes)")]
    GltfBuffersTotalTooLarge { limit: u64 },
    #[error("Invalid model: {0}")]
    InvalidModel(String),
    #[error("Model contains no supported triangle geometry")]
    NoGeometry,
    #[error("Model exceeds the configured mesh resource limits")]
    MeshTooLarge,
}

fn io_error(path: &Path, source: std::io::Error) -> ImportError {
    ImportError::Io {
        path: path.to_path_buf(),
        source,
    }
}

#[must_use]
pub fn sha256_hex(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    let mut result = String::with_capacity(64);
    for byte in digest {
        use std::fmt::Write as _;
        let _ = write!(result, "{byte:02x}");
    }
    result
}

fn unit_scale(unit: LengthUnit) -> Result<f32, ImportError> {
    match unit {
        LengthUnit::Meter => Ok(1.0),
        LengthUnit::Millimeter => Ok(0.001),
        LengthUnit::Centimeter => Ok(0.01),
        LengthUnit::Inch => Ok(0.0254),
        LengthUnit::Foot => Ok(0.3048),
        LengthUnit::Unknown => Err(ImportError::UnitRequired("this")),
    }
}

fn convert_point(point: [f32; 3], scale: f32, up: UpAxis) -> [f32; 3] {
    let [x, y, z] = point.map(|value| value * scale);
    match up {
        UpAxis::Z => [x, y, z],
        UpAxis::Y => [x, -z, y],
        UpAxis::X => [-z, y, x],
    }
}

fn encode_mesh(positions: &[[f32; 3]], indices: &[u32]) -> Result<Vec<u8>, ImportError> {
    if positions.is_empty()
        || indices.is_empty()
        || positions.len() > MAX_MESH_VERTICES
        || indices.len() > MAX_MESH_INDICES
        || !indices.len().is_multiple_of(3)
        || indices
            .iter()
            .any(|index| *index as usize >= positions.len())
        || positions.iter().flatten().any(|value| !value.is_finite())
    {
        return Err(ImportError::MeshTooLarge);
    }

    let mut bytes = Vec::with_capacity(24 + positions.len() * 12 + indices.len() * 4);
    bytes.extend_from_slice(b"MLMESH01");
    bytes.extend_from_slice(&(positions.len() as u64).to_le_bytes());
    bytes.extend_from_slice(&(indices.len() as u64).to_le_bytes());
    for point in positions {
        for value in point {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
    }
    for index in indices {
        bytes.extend_from_slice(&index.to_le_bytes());
    }
    Ok(bytes)
}

fn make_part(
    name: impl Into<String>,
    positions: Vec<[f32; 3]>,
    indices: Vec<u32>,
    scale: f32,
    up: UpAxis,
    warnings: Vec<String>,
) -> Result<ImportedPart, ImportError> {
    let converted: Vec<_> = positions
        .into_iter()
        .map(|point| convert_point(point, scale, up))
        .collect();
    let bytes = encode_mesh(&converted, &indices)?;
    Ok(ImportedPart {
        name: name.into(),
        transform: Transform::identity(),
        vertex_count: converted.len() as u64,
        index_count: indices.len() as u64,
        mesh_bytes: bytes,
        face_appearances: Vec::new(),
        warnings,
    })
}

fn load_obj(
    path: &Path,
    bytes: &[u8],
    options: ImportOptions,
) -> Result<Vec<ImportedPart>, ImportError> {
    let scale = unit_scale(options.source_unit).map_err(|_| ImportError::UnitRequired("OBJ"))?;
    let options_obj = tobj::LoadOptions {
        triangulate: true,
        single_index: true,
        ignore_points: true,
        ignore_lines: true,
    };
    let mut reader = Cursor::new(bytes);
    let (models, _materials) = tobj::load_obj_buf(&mut reader, &options_obj, |_| {
        Ok((Vec::new(), std::collections::HashMap::new()))
    })
    .map_err(|error| ImportError::NativeCadImport(error.to_string()))?;

    let mut parts = Vec::new();
    for (index, model) in models.into_iter().enumerate() {
        let (position_chunks, position_remainder) =
            model.mesh.positions.as_slice().as_chunks::<3>();
        if !position_remainder.is_empty() {
            return Err(ImportError::InvalidModel(
                "OBJ vertex coordinate array is not a multiple of three".to_owned(),
            ));
        }
        let positions: Vec<[f32; 3]> = position_chunks.to_vec();
        if positions.is_empty() || model.mesh.indices.is_empty() {
            continue;
        }
        parts.push(make_part(
            if model.name.trim().is_empty() {
                format!("OBJ part {}", index + 1)
            } else {
                model.name
            },
            positions,
            model.mesh.indices,
            scale,
            options.source_up_axis,
            vec![
                "OBJ material libraries and textures are not imported in this initial slice."
                    .to_owned(),
            ],
        )?);
    }
    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }
    let _ = path;
    Ok(parts)
}

fn load_stl(bytes: &[u8], options: ImportOptions) -> Result<Vec<ImportedPart>, ImportError> {
    let scale = unit_scale(options.source_unit).map_err(|_| ImportError::UnitRequired("STL"))?;
    let mesh = stl_io::read_stl(&mut Cursor::new(bytes))
        .map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    let positions: Vec<[f32; 3]> = mesh.vertices.iter().map(|vertex| vertex.0).collect();
    let mut indices = Vec::with_capacity(mesh.faces.len() * 3);
    for face in mesh.faces {
        indices.extend(face.vertices.map(|index| index as u32));
    }
    Ok(vec![make_part(
        "STL mesh",
        positions,
        indices,
        scale,
        options.source_up_axis,
        vec!["STL has no standard units, assembly hierarchy, materials, or parametric feature history.".to_owned()],
    )?])
}

fn decode_gltf_uri_path(uri: &str) -> Result<String, ()> {
    let input = uri.as_bytes();
    let mut decoded = Vec::with_capacity(input.len());
    let mut index = 0;
    while index < input.len() {
        if input[index] != b'%' {
            decoded.push(input[index]);
            index += 1;
            continue;
        }
        if index + 2 >= input.len() {
            return Err(());
        }
        let high = hex_value(input[index + 1]).ok_or(())?;
        let low = hex_value(input[index + 2]).ok_or(())?;
        decoded.push((high << 4) | low);
        index += 3;
    }
    String::from_utf8(decoded).map_err(|_| ())
}

fn hex_value(value: u8) -> Option<u8> {
    match value {
        b'0'..=b'9' => Some(value - b'0'),
        b'a'..=b'f' => Some(value - b'a' + 10),
        b'A'..=b'F' => Some(value - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
fn validate_gltf_external_resources(path: &Path) -> Result<(), ImportError> {
    let parsed =
        gltf::Gltf::open(path).map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    validate_gltf_external_document(path, &parsed.document)
}

fn validate_gltf_external_document(
    path: &Path,
    document: &gltf::Document,
) -> Result<(), ImportError> {
    let root = path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .canonicalize()
        .map_err(|source| io_error(path, source))?;
    // Image URIs are intentionally not resolved: this import slice does not
    // preserve or decode texture images. Geometry buffer URIs are the only
    // external files the importer opens.
    let buffer_uris = document
        .buffers()
        .filter_map(|buffer| match buffer.source() {
            gltf::buffer::Source::Uri(uri) => Some(uri),
            gltf::buffer::Source::Bin => None,
        });
    let mut checked_resources = HashSet::new();
    let mut total_resource_bytes = 0_u64;
    for uri in buffer_uris {
        if uri.starts_with("data:") {
            continue;
        }

        // gltf 1.4 percent-decodes relative URIs before joining them to the
        // model directory. Validate that exact decoded path, including
        // encoded separators and dot segments, or a %2e%2e escape can bypass
        // the lexical path checks below.
        let decoded_uri = decode_gltf_uri_path(uri)
            .map_err(|_| ImportError::ExternalResourceOutsideModel(PathBuf::from(uri)))?;
        let uri = decoded_uri.as_str();
        if uri.contains(':') || uri.starts_with('/') || uri.contains('\\') {
            // The gltf crate also accepts file: URIs and resolves them against
            // the process working directory instead of the model directory.
            // Only relative paths and data: URIs are allowed.
            return Err(ImportError::ExternalResourceOutsideModel(PathBuf::from(
                uri,
            )));
        }
        let relative = Path::new(uri);
        if relative.components().any(|component| {
            matches!(
                component,
                std::path::Component::ParentDir
                    | std::path::Component::RootDir
                    | std::path::Component::Prefix(_)
            )
        }) {
            return Err(ImportError::ExternalResourceOutsideModel(
                relative.to_path_buf(),
            ));
        }
        let candidate = root
            .join(relative)
            .canonicalize()
            .map_err(|source| io_error(&root.join(relative), source))?;
        if !candidate.starts_with(&root) {
            return Err(ImportError::ExternalResourceOutsideModel(candidate));
        }
        let metadata = fs::metadata(&candidate).map_err(|source| io_error(&candidate, source))?;
        if !metadata.is_file() {
            return Err(ImportError::ExternalResourceOutsideModel(candidate));
        }
        if metadata.len() > MAX_EXTERNAL_RESOURCE_BYTES {
            return Err(ImportError::ExternalResourceTooLarge(candidate));
        }
        if checked_resources.insert(candidate) {
            total_resource_bytes = total_resource_bytes.checked_add(metadata.len()).ok_or(
                ImportError::ExternalResourcesTotalTooLarge {
                    limit: MAX_TOTAL_EXTERNAL_RESOURCE_BYTES,
                },
            )?;
            if total_resource_bytes > MAX_TOTAL_EXTERNAL_RESOURCE_BYTES {
                return Err(ImportError::ExternalResourcesTotalTooLarge {
                    limit: MAX_TOTAL_EXTERNAL_RESOURCE_BYTES,
                });
            }
        }
    }
    Ok(())
}

fn open_gltf_external_buffer(path: &Path) -> Result<fs::File, ImportError> {
    let mut options = fs::OpenOptions::new();
    options.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.custom_flags(libc::O_NOFOLLOW);
    }
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        const FILE_FLAG_OPEN_REPARSE_POINT: u32 = 0x0020_0000;
        options.custom_flags(FILE_FLAG_OPEN_REPARSE_POINT);
    }
    options.open(path).map_err(|source| io_error(path, source))
}

fn load_gltf_document_and_buffers(
    path: &Path,
    source_bytes: &[u8],
) -> Result<(gltf::Document, Vec<gltf::buffer::Data>), ImportError> {
    use std::io::Read;

    // Parse the exact source snapshot already read and fingerprinted by the
    // import dispatcher. Do not re-open the model document from disk.
    let parsed = gltf::Gltf::from_slice(source_bytes)
        .map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    validate_gltf_external_document(path, &parsed.document)?;

    let root = path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .canonicalize()
        .map_err(|source| io_error(path, source))?;
    let gltf::Gltf { document, blob } = parsed;
    let mut blob = blob;
    let mut buffers = Vec::with_capacity(document.buffers().count());
    let mut total_buffer_bytes = 0_u64;

    for buffer in document.buffers() {
        let data = match buffer.source() {
            gltf::buffer::Source::Bin => {
                gltf::buffer::Data::from_source_and_blob(buffer.source(), None, &mut blob)
                    .map_err(|error| ImportError::InvalidModel(error.to_string()))?
            }
            gltf::buffer::Source::Uri(uri) if uri.starts_with("data:") => {
                gltf::buffer::Data::from_source_and_blob(buffer.source(), None, &mut blob)
                    .map_err(|error| ImportError::InvalidModel(error.to_string()))?
            }
            gltf::buffer::Source::Uri(uri) => {
                let decoded_uri = decode_gltf_uri_path(uri)
                    .map_err(|_| ImportError::ExternalResourceOutsideModel(PathBuf::from(uri)))?;
                if decoded_uri.contains(':')
                    || decoded_uri.starts_with('/')
                    || decoded_uri.contains('\\')
                {
                    return Err(ImportError::ExternalResourceOutsideModel(PathBuf::from(
                        decoded_uri,
                    )));
                }
                let relative = Path::new(&decoded_uri);
                let candidate = root
                    .join(relative)
                    .canonicalize()
                    .map_err(|source| io_error(&root.join(relative), source))?;
                if !candidate.starts_with(&root) {
                    return Err(ImportError::ExternalResourceOutsideModel(candidate));
                }

                let mut file = open_gltf_external_buffer(&candidate)?;
                let metadata = file
                    .metadata()
                    .map_err(|source| io_error(&candidate, source))?;
                if !metadata.is_file() {
                    return Err(ImportError::ExternalResourceOutsideModel(candidate));
                }
                if metadata.len() > MAX_EXTERNAL_RESOURCE_BYTES {
                    return Err(ImportError::ExternalResourceTooLarge(candidate));
                }

                let mut bytes = Vec::new();
                file.by_ref()
                    .take(MAX_EXTERNAL_RESOURCE_BYTES + 1)
                    .read_to_end(&mut bytes)
                    .map_err(|source| io_error(&candidate, source))?;
                if bytes.len() as u64 > MAX_EXTERNAL_RESOURCE_BYTES {
                    return Err(ImportError::ExternalResourceTooLarge(candidate));
                }
                if bytes.len() as u64 != metadata.len() {
                    return Err(ImportError::InvalidModel(format!(
                        "glTF external buffer changed while being read: {}",
                        candidate.display()
                    )));
                }
                while !bytes.len().is_multiple_of(4) {
                    bytes.push(0);
                }
                gltf::buffer::Data(bytes)
            }
        };

        if data.len() < buffer.length() {
            return Err(ImportError::InvalidModel(format!(
                "glTF buffer {} is shorter than its declared byteLength",
                buffer.index()
            )));
        }
        total_buffer_bytes = total_buffer_bytes.checked_add(data.len() as u64).ok_or(
            ImportError::GltfBuffersTotalTooLarge {
                limit: MAX_TOTAL_GLTF_BUFFER_BYTES,
            },
        )?;
        if total_buffer_bytes > MAX_TOTAL_GLTF_BUFFER_BYTES {
            return Err(ImportError::GltfBuffersTotalTooLarge {
                limit: MAX_TOTAL_GLTF_BUFFER_BYTES,
            });
        }
        buffers.push(data);
    }

    Ok((document, buffers))
}

fn multiply_matrix(a: [[f32; 4]; 4], b: [[f32; 4]; 4]) -> [[f32; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for column in 0..4 {
        for row in 0..4 {
            out[column][row] = (0..4).map(|k| a[k][row] * b[column][k]).sum();
        }
    }
    out
}

fn transform_point(matrix: [[f32; 4]; 4], point: [f32; 3]) -> [f32; 3] {
    let input = [point[0], point[1], point[2], 1.0];
    let mut output = [0.0; 3];
    for row in 0..3 {
        output[row] = (0..4)
            .map(|column| matrix[column][row] * input[column])
            .sum();
    }
    output
}

fn triangle_indices(mode: gltf::mesh::Mode, input: &[u32]) -> Option<Vec<u32>> {
    let mut output = Vec::new();
    match mode {
        gltf::mesh::Mode::Triangles => {
            if !input.len().is_multiple_of(3) {
                return None;
            }
            output.extend_from_slice(input);
        }
        gltf::mesh::Mode::TriangleStrip => {
            for i in 0..input.len().saturating_sub(2) {
                if i % 2 == 0 {
                    output.extend_from_slice(&[input[i], input[i + 1], input[i + 2]]);
                } else {
                    output.extend_from_slice(&[input[i + 1], input[i], input[i + 2]]);
                }
            }
        }
        gltf::mesh::Mode::TriangleFan => {
            for i in 1..input.len().saturating_sub(1) {
                output.extend_from_slice(&[input[0], input[i], input[i + 1]]);
            }
        }
        _ => return None,
    }
    Some(output)
}

fn walk_gltf_node(
    node: gltf::Node<'_>,
    parent: [[f32; 4]; 4],
    buffers: &[gltf::buffer::Data],
    parts: &mut Vec<ImportedPart>,
    warnings: &mut Vec<String>,
) -> Result<(), ImportError> {
    let matrix = multiply_matrix(parent, node.transform().matrix());
    if let Some(mesh) = node.mesh() {
        for (primitive_index, primitive) in mesh.primitives().enumerate() {
            let reader = primitive.reader(|buffer| Some(&buffers[buffer.index()].0));
            let Some(position_iter) = reader.read_positions() else {
                warnings.push(format!(
                    "Node {} primitive {} has no positions and was skipped.",
                    node.index(),
                    primitive_index
                ));
                continue;
            };
            let positions: Vec<[f32; 3]> = position_iter
                .map(|point| transform_point(matrix, point))
                .collect();
            let raw_indices: Vec<u32> = reader
                .read_indices()
                .map(|indices| indices.into_u32().collect())
                .unwrap_or_else(|| (0..positions.len() as u32).collect());
            let Some(indices) = triangle_indices(primitive.mode(), &raw_indices) else {
                warnings.push(format!(
                    "Node {} primitive {} is not triangle geometry and was skipped.",
                    node.index(),
                    primitive_index
                ));
                continue;
            };
            let part = make_part(
                format!("{} mesh {} primitive {}", node.name().unwrap_or("glTF node"), mesh.index(), primitive_index + 1),
                positions,
                indices,
                1.0,
                UpAxis::Y,
                vec!["glTF node transforms are baked into mesh vertices; scene hierarchy, skins, animations, and materials are not preserved in this initial slice.".to_owned()],
            )?;
            parts.push(part);
        }
    }
    for child in node.children() {
        walk_gltf_node(child, matrix, buffers, parts, warnings)?;
    }
    Ok(())
}

fn load_gltf(
    path: &Path,
    source_bytes: &[u8],
) -> Result<(Vec<ImportedPart>, Vec<String>), ImportError> {
    let (document, buffers) = load_gltf_document_and_buffers(path, source_bytes)?;
    let mut parts = Vec::new();
    let mut warnings = Vec::new();
    let scenes: Vec<_> = document.scenes().collect();
    if scenes.is_empty() {
        return Err(ImportError::InvalidModel(
            "glTF document has no scene".to_owned(),
        ));
    }
    let identity = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    for scene in scenes {
        for node in scene.nodes() {
            walk_gltf_node(node, identity, &buffers, &mut parts, &mut warnings)?;
        }
    }
    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }
    Ok((parts, warnings))
}

#[cfg(feature = "step-import")]
fn load_step(
    path: &Path,
    options: ImportOptions,
) -> Result<(Vec<ImportedPart>, Vec<String>), ImportError> {
    let scale = unit_scale(options.source_unit).map_err(|_| ImportError::UnitRequired("STEP"))?;
    let mut parts = Vec::new();
    let skipped = tridi_step::load(
        path,
        [0.6; 3],
        tridi_step::Purpose::View,
        &|| false,
        |mesh| {
            let positions = mesh.positions;
            let indices: Vec<u32> = (0..positions.len() as u32).collect();
            if let Ok(part) = make_part(
                format!("STEP part {}", parts.len() + 1),
                positions,
                indices,
                scale,
                options.source_up_axis,
                Vec::new(),
            ) {
                parts.push(part);
            }
        },
    )
    .map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }
    let mut warnings = vec![
        "STEP fidelity limitation: the current tridi-step API returns one mesh per unique XCAF part-shape record, but bakes every occurrence placement of that definition into the returned vertices. A part shape may contain multiple solids. The API does not expose the definition ID, occurrence IDs, parent links, or local instance transforms to MechaLab, so the importer cannot reconstruct source assembly hierarchy or reuse local geometry safely. Source mates and colors are also not retained. Do not interpret the resulting bodies as a reconstructed editable assembly.".to_owned(),
    ];
    if skipped > 0 {
        warnings.push(format!("{skipped} STEP solid(s) could not be tessellated."));
    }
    Ok((parts, warnings))
}

#[cfg(not(feature = "step-import"))]
fn load_step(
    _path: &Path,
    _options: ImportOptions,
) -> Result<(Vec<ImportedPart>, Vec<String>), ImportError> {
    Err(ImportError::StepBackendUnavailable)
}

/// Import one STEP, OBJ, STL, glTF, or GLB source into immutable original bytes
/// plus one or more normalized triangle-mesh representations.
fn import_file_geometry_only(
    path: &Path,
    options: ImportOptions,
) -> Result<ImportResult, ImportError> {
    let source_bytes = read_import_source_snapshot(path)?;
    let source_sha256 = sha256_hex(&source_bytes);
    let extension = path
        .extension()
        .and_then(|extension| extension.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    let (format, source_unit, source_up_axis, parts, warnings) = match extension.as_str() {
        "obj" => (
            GeometryFormat::Obj,
            options.source_unit,
            options.source_up_axis,
            load_obj(path, &source_bytes, options)?,
            vec![],
        ),
        "stl" => (
            GeometryFormat::Stl,
            options.source_unit,
            options.source_up_axis,
            load_stl(&source_bytes, options)?,
            vec![],
        ),
        "gltf" | "glb" => {
            let (parts, warnings) = load_gltf(path, &source_bytes)?;
            (
                if extension == "glb" {
                    GeometryFormat::Glb
                } else {
                    GeometryFormat::Gltf
                },
                LengthUnit::Meter,
                UpAxis::Y,
                parts,
                warnings,
            )
        }
        "igs" | "iges" => return Err(ImportError::IgesBackendUnavailable),
        "step" | "stp" => {
            let (parts, warnings) = load_step(path, options)?;
            (
                GeometryFormat::Step,
                options.source_unit,
                options.source_up_axis,
                parts,
                warnings,
            )
        }
        _ => return Err(ImportError::UnsupportedFormat(extension)),
    };

    Ok(ImportResult {
        format,
        source_bytes,
        source_sha256,
        source_unit,
        source_file_length_units: Vec::new(),
        source_up_axis,
        importer: "mecha-import".to_owned(),
        importer_version: IMPORTER_VERSION.to_owned(),
        warnings,
        parts,
    })
}

fn gltf_transform_to_mecha(node: &gltf::Node<'_>) -> Result<Transform, ImportError> {
    let (translation, rotation, scale) = node.transform().decomposed();
    if translation
        .iter()
        .chain(rotation.iter())
        .chain(scale.iter())
        .any(|value| !value.is_finite())
        || scale.iter().any(|value| *value <= 0.0)
    {
        return Err(ImportError::InvalidModel(format!(
            "glTF node {} has a non-finite transform or non-positive scale",
            node.index()
        )));
    }

    let half_sqrt = std::f32::consts::FRAC_1_SQRT_2;
    let basis = [half_sqrt, 0.0, 0.0, half_sqrt];
    let basis_inverse = [-half_sqrt, 0.0, 0.0, half_sqrt];
    let multiply_quaternions = |a: [f32; 4], b: [f32; 4]| {
        let [ax, ay, az, aw] = a;
        let [bx, by, bz, bw] = b;
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    };
    let converted_rotation =
        multiply_quaternions(multiply_quaternions(basis, rotation), basis_inverse);
    let norm_squared = converted_rotation
        .iter()
        .map(|value| value * value)
        .sum::<f32>();
    if !norm_squared.is_finite() || norm_squared <= f32::EPSILON {
        return Err(ImportError::InvalidModel(format!(
            "glTF node {} has an invalid rotation quaternion",
            node.index()
        )));
    }
    let inverse_norm = norm_squared.sqrt().recip();

    Ok(Transform {
        position_m: [
            f64::from(translation[0]),
            f64::from(-translation[2]),
            f64::from(translation[1]),
        ],
        rotation_xyzw: converted_rotation.map(|value| f64::from(value * inverse_norm)),
        // The Y-up to Z-up basis change exchanges the Y and Z scale axes.
        scale: [
            f64::from(scale[0]),
            f64::from(scale[2]),
            f64::from(scale[1]),
        ],
    })
}

fn load_gltf_mesh_definition(
    mesh: &gltf::Mesh<'_>,
    buffers: &[gltf::buffer::Data],
    parts: &mut Vec<ImportedPart>,
    warnings: &mut Vec<String>,
) -> Result<(Option<usize>, Option<ComponentAppearance>), ImportError> {
    let mut merged_positions = Vec::new();
    let mut merged_indices = Vec::new();
    let mut primitive_count = 0_usize;
    let mut common_base_color: Option<[f32; 4]> = None;
    let mut uniform_base_color = true;
    let mut has_explicit_material = false;
    let mut has_texture_material = false;

    for (primitive_index, primitive) in mesh.primitives().enumerate() {
        let reader = primitive.reader(|buffer| Some(&buffers[buffer.index()].0));
        let Some(position_iter) = reader.read_positions() else {
            warnings.push(format!(
                "glTF mesh {} primitive {} has no positions and was skipped.",
                mesh.index(),
                primitive_index
            ));
            continue;
        };
        let positions: Vec<[f32; 3]> = position_iter.collect();
        let raw_indices: Vec<u32> = reader
            .read_indices()
            .map(|indices| indices.into_u32().collect())
            .unwrap_or_else(|| (0..positions.len() as u32).collect());
        let Some(indices) = triangle_indices(primitive.mode(), &raw_indices) else {
            warnings.push(format!(
                "glTF mesh {} primitive {} is not triangle geometry and was skipped.",
                mesh.index(),
                primitive_index
            ));
            continue;
        };
        if indices
            .iter()
            .any(|index| *index as usize >= positions.len())
        {
            return Err(ImportError::InvalidModel(format!(
                "glTF mesh {} primitive {} contains an out-of-range index",
                mesh.index(),
                primitive_index
            )));
        }
        let offset =
            u32::try_from(merged_positions.len()).map_err(|_| ImportError::MeshTooLarge)?;
        let next_vertices = merged_positions
            .len()
            .checked_add(positions.len())
            .ok_or(ImportError::MeshTooLarge)?;
        let next_indices = merged_indices
            .len()
            .checked_add(indices.len())
            .ok_or(ImportError::MeshTooLarge)?;
        if next_vertices > MAX_MESH_VERTICES || next_indices > MAX_MESH_INDICES {
            return Err(ImportError::MeshTooLarge);
        }
        let material = primitive.material();
        let material_color = material.pbr_metallic_roughness().base_color_factor();
        has_explicit_material |= material.index().is_some();
        has_texture_material |= material
            .pbr_metallic_roughness()
            .base_color_texture()
            .is_some();
        if let Some(existing) = common_base_color {
            uniform_base_color &= existing
                .iter()
                .zip(material_color)
                .all(|(left, right)| (*left - right).abs() <= 1.0e-6);
        } else {
            common_base_color = Some(material_color);
        }

        merged_positions.extend(positions);
        merged_indices.extend(indices.into_iter().map(|index| index + offset));
        primitive_count += 1;
    }

    if merged_positions.is_empty() || merged_indices.is_empty() {
        warnings.push(format!(
            "glTF mesh {} has no supported triangle primitives.",
            mesh.index()
        ));
        return Ok((None, None));
    }

    let name = mesh
        .name()
        .map(str::to_owned)
        .filter(|name| !name.trim().is_empty())
        .unwrap_or_else(|| format!("glTF mesh {}", mesh.index()));
    let mut part_warnings = vec![
        "glTF per-primitive material assignments, metallic/roughness parameters, textures, UVs, skins, morph targets, and animations are not preserved; a uniform base-color factor may be carried as component appearance.".to_owned(),
    ];
    if primitive_count > 1 {
        part_warnings.push(format!(
            "The {} triangle primitives of this glTF mesh were merged into one reusable geometry asset; per-primitive material assignments are not preserved.",
            primitive_count
        ));
    }
    if has_texture_material {
        part_warnings.push(
            "This glTF mesh uses a base-color texture; texture images and UV-driven appearance are not preserved.".to_owned(),
        );
    }
    let appearance = if has_explicit_material && uniform_base_color && !has_texture_material {
        common_base_color.map(|base_color_srgba| ComponentAppearance { base_color_srgba })
    } else {
        if has_explicit_material && !uniform_base_color {
            part_warnings.push(
                "This glTF mesh has different primitive base colors; a single component appearance cannot represent them, so the colors were omitted.".to_owned(),
            );
        }
        None
    };
    let part = make_part(
        name,
        merged_positions,
        merged_indices,
        1.0,
        UpAxis::Y,
        part_warnings,
    )?;
    let part_index = parts.len();
    parts.push(part);
    Ok((Some(part_index), appearance))
}

fn append_gltf_node_occurrences(
    node: gltf::Node<'_>,
    parent_occurrence_id: Option<&str>,
    parent_path: &str,
    mesh_definition_ids: &HashMap<usize, String>,
    node_definition_ids: &mut HashSet<usize>,
    assembly: &mut ImportedAssembly,
) -> Result<(), ImportError> {
    let local_path_segment = format!("node:{}", node.index());
    let occurrence_id = if parent_path.is_empty() {
        local_path_segment
    } else {
        format!("{parent_path}/{local_path_segment}")
    };
    let name = node
        .name()
        .map(str::to_owned)
        .filter(|name| !name.trim().is_empty())
        .unwrap_or_else(|| format!("glTF node {}", node.index()));
    let transform = gltf_transform_to_mecha(&node)?;
    let children: Vec<_> = node.children().collect();

    // A leaf node that directly references a mesh can be represented by the
    // mesh definition occurrence itself. Nodes that also contain descendants
    // get an assembly wrapper so their own mesh and children keep the same
    // local coordinate frame and parent relationship.
    if let Some(mesh) = node.mesh()
        && children.is_empty()
    {
        let mesh_definition_id = mesh_definition_ids.get(&mesh.index()).ok_or_else(|| {
            ImportError::InvalidModel(format!(
                "glTF node {} references missing mesh definition {}",
                node.index(),
                mesh.index()
            ))
        })?;
        assembly.occurrences.push(ImportedOccurrence {
            source_id: occurrence_id,
            definition_id: mesh_definition_id.clone(),
            name,
            parent_occurrence_id: parent_occurrence_id.map(str::to_owned),
            transform,
        });
        return Ok(());
    }

    let definition_id = format!("gltf-node-definition:{}", node.index());
    if node_definition_ids.insert(node.index()) {
        assembly.definitions.push(ImportedDefinition {
            source_id: definition_id.clone(),
            name: name.clone(),
            kind: ImportedDefinitionKind::Assembly,
            geometry_part_index: None,
            appearance: None,
            cylindrical_features: Vec::new(),
        });
    }
    assembly.occurrences.push(ImportedOccurrence {
        source_id: occurrence_id.clone(),
        definition_id,
        name: name.clone(),
        parent_occurrence_id: parent_occurrence_id.map(str::to_owned),
        transform,
    });

    if let Some(mesh) = node.mesh() {
        let mesh_definition_id = mesh_definition_ids.get(&mesh.index()).ok_or_else(|| {
            ImportError::InvalidModel(format!(
                "glTF node {} references missing mesh definition {}",
                node.index(),
                mesh.index()
            ))
        })?;
        let mesh_name = mesh
            .name()
            .map(str::to_owned)
            .filter(|mesh_name| !mesh_name.trim().is_empty())
            .unwrap_or_else(|| format!("glTF mesh {}", mesh.index()));
        assembly.occurrences.push(ImportedOccurrence {
            source_id: format!("{occurrence_id}/mesh:{}", mesh.index()),
            definition_id: mesh_definition_id.clone(),
            name: format!("{name} — {mesh_name}"),
            parent_occurrence_id: Some(occurrence_id.clone()),
            transform: Transform::identity(),
        });
    }

    for child in children {
        append_gltf_node_occurrences(
            child,
            Some(&occurrence_id),
            &occurrence_id,
            mesh_definition_ids,
            node_definition_ids,
            assembly,
        )?;
    }
    Ok(())
}

fn load_gltf_with_assembly(
    path: &Path,
    source_bytes: &[u8],
    source_sha256: &str,
) -> Result<(Vec<ImportedPart>, Vec<String>, ImportedAssembly), ImportError> {
    let (document, buffers) = load_gltf_document_and_buffers(path, source_bytes)?;
    let scenes: Vec<_> = document.scenes().collect();
    if scenes.is_empty() {
        return Err(ImportError::InvalidModel(
            "glTF document has no scene".to_owned(),
        ));
    }

    let mut parts = Vec::new();
    let mut warnings = vec![
        "All glTF scenes, node hierarchy, reusable mesh definitions, and local node transforms are preserved. Materials/textures, skins, morph targets, and animations are not imported in this slice.".to_owned(),
    ];
    let mut assembly = ImportedAssembly {
        source_document_id: Some(format!("gltf:{source_sha256}")),
        definitions: Vec::new(),
        occurrences: Vec::new(),
    };
    let mut mesh_definition_ids = HashMap::new();

    for mesh in document.meshes() {
        let definition_id = format!("gltf-mesh-definition:{}", mesh.index());
        let (geometry_part_index, appearance) =
            load_gltf_mesh_definition(&mesh, &buffers, &mut parts, &mut warnings)?;
        let name = mesh
            .name()
            .map(str::to_owned)
            .filter(|name| !name.trim().is_empty())
            .unwrap_or_else(|| format!("glTF mesh {}", mesh.index()));
        assembly.definitions.push(ImportedDefinition {
            source_id: definition_id.clone(),
            name,
            kind: ImportedDefinitionKind::Part,
            geometry_part_index,
            appearance,
            cylindrical_features: Vec::new(),
        });
        mesh_definition_ids.insert(mesh.index(), definition_id);
    }

    let mut node_definition_ids = HashSet::new();
    for scene in scenes {
        let scene_path = format!("scene:{}", scene.index());
        for root in scene.nodes() {
            append_gltf_node_occurrences(
                root,
                None,
                &scene_path,
                &mesh_definition_ids,
                &mut node_definition_ids,
                &mut assembly,
            )?;
        }
    }

    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }
    assembly
        .validate(parts.len())
        .map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    Ok((parts, warnings, assembly))
}

/// Read one regular CAD source file into a bounded immutable byte snapshot.
/// The returned bytes have been checked against the file metadata observed
/// through the same open handle, so callers can safely fingerprint and stage
/// the exact snapshot before dispatching a parser.
pub fn read_import_source_snapshot(path: &Path) -> Result<Vec<u8>, ImportError> {
    use std::io::Read;

    let mut file = fs::File::open(path).map_err(|source| io_error(path, source))?;
    let metadata = file.metadata().map_err(|source| io_error(path, source))?;
    if !metadata.is_file() {
        return Err(ImportError::InvalidModel(
            "import source is not a regular file".to_owned(),
        ));
    }
    if metadata.len() > MAX_SOURCE_BYTES {
        return Err(ImportError::SourceTooLarge {
            limit: MAX_SOURCE_BYTES,
        });
    }

    let mut bytes = Vec::new();
    file.by_ref()
        .take(MAX_SOURCE_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|source| io_error(path, source))?;
    if bytes.len() as u64 > MAX_SOURCE_BYTES {
        return Err(ImportError::SourceTooLarge {
            limit: MAX_SOURCE_BYTES,
        });
    }
    if bytes.len() as u64 != metadata.len() {
        return Err(ImportError::InvalidModel(
            "import source changed while it was being read".to_owned(),
        ));
    }
    Ok(bytes)
}

fn import_gltf_file_with_assembly(
    path: &Path,
    extension: &str,
) -> Result<(ImportResult, Option<ImportedAssembly>), ImportError> {
    let source_bytes = read_import_source_snapshot(path)?;
    if source_bytes.is_empty() {
        return Err(ImportError::InvalidModel(
            "glTF import source is empty".to_owned(),
        ));
    }
    let source_sha256 = sha256_hex(&source_bytes);
    if source_bytes.len() as u64 > MAX_SOURCE_BYTES {
        return Err(ImportError::SourceTooLarge {
            limit: MAX_SOURCE_BYTES,
        });
    }
    let (parts, warnings, assembly) = load_gltf_with_assembly(path, &source_bytes, &source_sha256)?;
    let format = if extension == "glb" {
        GeometryFormat::Glb
    } else {
        GeometryFormat::Gltf
    };
    Ok((
        ImportResult {
            format,
            source_bytes,
            source_sha256,
            source_unit: LengthUnit::Meter,
            source_file_length_units: Vec::new(),
            source_up_axis: UpAxis::Y,
            importer: "mecha-gltf-scene".to_owned(),
            importer_version: IMPORTER_VERSION.to_owned(),
            warnings,
            parts,
        },
        Some(assembly),
    ))
}

/// Import a supported file and return its normalized geometry.
///
/// This compatibility API projects the result of the assembly-aware
/// dispatcher onto geometry only. New application/front-end code should call
/// import_file_with_assembly so reusable definitions and placed occurrences
/// are not discarded when the selected backend can provide them.
pub fn import_file(path: &Path, options: ImportOptions) -> Result<ImportResult, ImportError> {
    import_file_with_assembly(path, options).map(|(import, _assembly)| import)
}
/// Import a supported file and preserve assembly structure when the
/// selected format/backend provides it. This is the front-end-neutral entry
/// point for desktop, command-line, and future MCP adapters.
///
/// With the optional Linux native XCAF helper enabled, STEP/STP/IGS/IGES files
/// use the same OCCT/XCAF process boundary and return an ImportedAssembly.
/// Without that feature, STEP uses the configured geometry-only backend and
/// IGES reports its existing backend-unavailable error. 3MF always returns its
/// parsed assembly model.
pub fn import_file_with_assembly(
    path: &Path,
    options: ImportOptions,
) -> Result<(ImportResult, Option<ImportedAssembly>), ImportError> {
    let extension = path
        .extension()
        .and_then(|extension| extension.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    if matches!(extension.as_str(), "gltf" | "glb") {
        return import_gltf_file_with_assembly(path, &extension);
    }

    if extension == "3mf" {
        return import_3mf_file(path).map(|(import, assembly)| (import, Some(assembly)));
    }

    #[cfg(all(feature = "step-xcaf-native-helper", target_os = "linux"))]
    if matches!(extension.as_str(), "step" | "stp" | "igs" | "iges") {
        let source_bytes = read_import_source_snapshot(path)?;
        if source_bytes.is_empty() {
            return Err(ImportError::InvalidModel(
                "CAD import source is empty".to_owned(),
            ));
        }
        let fallback_file_name = match extension.as_str() {
            "step" | "stp" => "source.step",
            "igs" | "iges" => "source.iges",
            _ => "source.cad",
        };
        let source_file_name = path
            .file_name()
            .and_then(|name| name.to_str())
            .unwrap_or(fallback_file_name);
        let (import, assembly) = step_xcaf_protocol::import_xcaf_with_bundled_helper(
            path,
            source_bytes,
            source_file_name,
            std::time::Duration::from_secs(120),
            step_xcaf_protocol::StepXcafProtocolLimits::default(),
        )
        .map_err(|error| ImportError::InvalidModel(error.to_string()))?;
        return Ok((import, Some(assembly)));
    }

    import_file_geometry_only(path, options).map(|import| (import, None))
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::Write,
        time::{SystemTime, UNIX_EPOCH},
    };

    fn temp_file(extension: &str, content: &[u8]) -> PathBuf {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!("mecha-import-{nonce}.{extension}"));
        let mut file = fs::File::create(&path).unwrap();
        file.write_all(content).unwrap();
        path
    }

    #[test]
    fn unit_and_up_axis_conversion_is_explicit() {
        let converted = convert_point([10.0, 20.0, 30.0], 0.001, UpAxis::Z);
        for (actual, expected) in converted.into_iter().zip([0.01, 0.02, 0.03]) {
            assert!((actual - expected).abs() < 1.0e-7);
        }
        assert_eq!(
            convert_point([1.0, 2.0, 3.0], 1.0, UpAxis::Y),
            [1.0, -3.0, 2.0]
        );
        assert!(matches!(
            unit_scale(LengthUnit::Unknown),
            Err(ImportError::UnitRequired(_))
        ));
    }

    #[test]
    fn mesh_encoding_has_stable_header_counts_and_triangle_payload() {
        let bytes = encode_mesh(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[0, 1, 2],
        )
        .unwrap();
        assert_eq!(&bytes[..8], b"MLMESH01");
        assert_eq!(u64::from_le_bytes(bytes[8..16].try_into().unwrap()), 3);
        assert_eq!(u64::from_le_bytes(bytes[16..24].try_into().unwrap()), 3);
    }

    #[test]
    fn obj_import_requires_explicit_units_and_builds_a_triangle_mesh() {
        let obj = b"o Triangle\nv 0 0 0\nv 10 0 0\nv 0 10 0\nf 1 2 3\n";
        let path = temp_file("obj", obj);
        assert!(matches!(
            import_file(&path, ImportOptions::default()),
            Err(ImportError::UnitRequired("OBJ"))
        ));
        let (result, assembly) = import_file_with_assembly(
            &path,
            ImportOptions {
                source_unit: LengthUnit::Millimeter,
                source_up_axis: UpAxis::Z,
            },
        )
        .unwrap();
        assert!(assembly.is_none());
        assert_eq!(result.format, GeometryFormat::Obj);
        assert_eq!(result.parts.len(), 1);
        assert_eq!(result.parts[0].vertex_count, 3);
        assert_eq!(result.parts[0].index_count, 3);
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn stl_import_requires_explicit_units() {
        let stl = b"solid triangle\n facet normal 0 0 1\n  outer loop\n   vertex 0 0 0\n   vertex 1 0 0\n   vertex 0 1 0\n  endloop\n endfacet\nendsolid triangle\n";
        let path = temp_file("stl", stl);
        assert!(matches!(
            import_file(&path, ImportOptions::default()),
            Err(ImportError::UnitRequired("STL"))
        ));
        let result = import_file(
            &path,
            ImportOptions {
                source_unit: LengthUnit::Meter,
                source_up_axis: UpAxis::Z,
            },
        )
        .unwrap();
        assert_eq!(result.format, GeometryFormat::Stl);
        assert_eq!(result.parts[0].index_count, 3);
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn glb_import_preserves_embedded_mesh_geometry_and_scene_hierarchy() {
        let path = temp_file("glb", b"placeholder");
        let mut binary = Vec::new();
        for coordinate in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }

        let json = r#"{
  "asset": {"version": "2.0", "generator": "MechaLab GLB fixture"},
  "scene": 0,
  "scenes": [{"name": "Embedded scene", "nodes": [0]}],
  "nodes": [{"name": "Embedded triangle", "mesh": 0}],
  "meshes": [{"name": "Embedded mesh", "primitives": [{"attributes": {"POSITION": 0}}]}],
  "buffers": [{"byteLength": 36}],
  "bufferViews": [{"buffer": 0, "byteLength": 36}],
  "accessors": [{
    "bufferView": 0,
    "componentType": 5126,
    "count": 3,
    "type": "VEC3",
    "min": [0, 0, 0],
    "max": [1, 1, 0]
  }]
}"#;
        let mut json_bytes = json.as_bytes().to_vec();
        while !json_bytes.len().is_multiple_of(4) {
            json_bytes.push(b' ');
        }
        while !binary.len().is_multiple_of(4) {
            binary.push(0);
        }

        let total_length = 12 + 8 + json_bytes.len() + 8 + binary.len();
        let mut glb = Vec::with_capacity(total_length);
        glb.extend_from_slice(b"glTF");
        glb.extend_from_slice(&2_u32.to_le_bytes());
        glb.extend_from_slice(&(total_length as u32).to_le_bytes());
        glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x4E4F534A_u32.to_le_bytes());
        glb.extend_from_slice(&json_bytes);
        glb.extend_from_slice(&(binary.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x004E4942_u32.to_le_bytes());
        glb.extend_from_slice(&binary);
        fs::write(&path, glb).expect("write embedded GLB fixture");

        let (import, assembly) = import_file_with_assembly(&path, ImportOptions::default())
            .expect("GLB should use the hierarchy-preserving importer");
        let assembly = assembly.expect("GLB scene hierarchy should be available");
        assembly
            .validate(import.parts.len())
            .expect("valid GLB staging graph");

        assert_eq!(import.format, GeometryFormat::Glb);
        assert_eq!(import.source_unit, LengthUnit::Meter);
        assert_eq!(import.source_up_axis, UpAxis::Y);
        assert_eq!(import.parts.len(), 1);
        assert_eq!(import.parts[0].vertex_count, 3);
        assert_eq!(assembly.definitions.len(), 1);
        assert_eq!(assembly.occurrences.len(), 1);
        assert!(assembly.occurrences[0].source_id.starts_with("scene:0/"));
        assert_eq!(assembly.definitions[0].geometry_part_index, Some(0));

        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_import_preserves_uniform_pbr_base_color_on_reusable_mesh_definition() {
        let path = temp_file("gltf", b"placeholder");
        let binary_path = path.with_extension("bin");
        let binary_name = binary_path
            .file_name()
            .and_then(|name| name.to_str())
            .expect("UTF-8 fixture buffer filename");
        let mut binary = Vec::new();
        for coordinate in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }
        fs::write(&binary_path, binary).expect("write glTF fixture buffer");

        let model = format!(
            r#"{{
  "asset": {{"version": "2.0"}},
  "scene": 0,
  "scenes": [{{"nodes": [0]}}],
  "nodes": [{{"name": "Painted part", "mesh": 0}}],
  "meshes": [{{"name": "Blue part", "primitives": [
    {{"attributes": {{"POSITION": 0}}, "material": 0}},
    {{"attributes": {{"POSITION": 0}}, "material": 1}}
  ]}}],
  "materials": [
    {{"pbrMetallicRoughness": {{"baseColorFactor": [0.2, 0.4, 0.8, 1.0]}}}},
    {{"pbrMetallicRoughness": {{"baseColorFactor": [0.2, 0.4, 0.8, 1.0]}}}}
  ],
  "buffers": [{{"uri": "{binary_name}", "byteLength": 36}}],
  "bufferViews": [{{"buffer": 0, "byteLength": 36}}],
  "accessors": [{{
    "bufferView": 0,
    "componentType": 5126,
    "count": 3,
    "type": "VEC3",
    "min": [0, 0, 0],
    "max": [1, 1, 0]
  }}]
}}"#
        );
        fs::write(&path, model).expect("write glTF material fixture");

        let (import, assembly) = import_file_with_assembly(&path, ImportOptions::default())
            .expect("glTF material fixture should import");
        let assembly = assembly.expect("glTF assembly should be returned");
        let definition = assembly
            .definitions
            .iter()
            .find(|definition| definition.source_id == "gltf-mesh-definition:0")
            .expect("mesh definition should exist");
        assert_eq!(
            definition.appearance,
            Some(ComponentAppearance {
                base_color_srgba: [0.2, 0.4, 0.8, 1.0],
            })
        );
        assert_eq!(import.parts.len(), 1);
        assert!(import.parts[0].warnings.iter().any(|warning| {
            warning.contains("per-primitive material assignments are not preserved")
        }));

        fs::remove_file(&binary_path).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_geometry_import_does_not_decode_unpreserved_texture_images() {
        let path = temp_file("gltf", b"placeholder");
        let binary_path = path.with_extension("bin");
        let binary_name = binary_path
            .file_name()
            .and_then(|name| name.to_str())
            .expect("UTF-8 fixture buffer filename");
        let mut binary = Vec::new();
        for coordinate in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }
        fs::write(&binary_path, binary).expect("write geometry buffer");
        // The texture URI intentionally points to a missing file. Geometry
        // import does not resolve or decode texture images in this fidelity slice.

        let model = format!(
            r#"{{
  "asset": {{"version": "2.0"}},
  "scene": 0,
  "scenes": [{{"nodes": [0]}}],
  "nodes": [{{"name": "Textured part", "mesh": 0}}],
  "meshes": [{{"primitives": [
    {{"attributes": {{"POSITION": 0}}, "material": 0}}
  ]}}],
  "materials": [{{"pbrMetallicRoughness": {{
    "baseColorTexture": {{"index": 0}}
  }}}}],
  "textures": [{{"source": 0}}],
  "images": [{{"uri": "unused-texture.png"}}],
  "buffers": [{{"uri": "{binary_name}", "byteLength": 36}}],
  "bufferViews": [{{"buffer": 0, "byteLength": 36}}],
  "accessors": [{{
    "bufferView": 0,
    "componentType": 5126,
    "count": 3,
    "type": "VEC3",
    "min": [0, 0, 0],
    "max": [1, 1, 0]
  }}]
}}"#
        );
        fs::write(&path, model).expect("write textured glTF fixture");

        let (import, assembly) = import_file_with_assembly(&path, ImportOptions::default())
            .expect("geometry import should not decode texture images it does not preserve");
        assert_eq!(import.parts.len(), 1);
        assert!(
            import.parts[0]
                .warnings
                .iter()
                .any(|warning| warning.contains("base-color texture"))
        );
        let definition = assembly
            .expect("glTF assembly should be present")
            .definitions
            .into_iter()
            .find(|definition| definition.kind == ImportedDefinitionKind::Part)
            .expect("mesh definition should be present");
        assert_eq!(definition.appearance, None);

        fs::remove_file(&binary_path).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_import_does_not_flatten_mixed_primitive_colors_to_one_component_color() {
        let path = temp_file("gltf", b"placeholder");
        let binary_path = path.with_extension("bin");
        let binary_name = binary_path
            .file_name()
            .and_then(|name| name.to_str())
            .expect("UTF-8 fixture buffer filename");
        let mut binary = Vec::new();
        for coordinate in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }
        fs::write(&binary_path, binary).expect("write glTF fixture buffer");

        let model = format!(
            r#"{{
  "asset": {{"version": "2.0"}},
  "scene": 0,
  "scenes": [{{"nodes": [0]}}],
  "nodes": [{{"name": "Mixed part", "mesh": 0}}],
  "meshes": [{{"primitives": [
    {{"attributes": {{"POSITION": 0}}, "material": 0}},
    {{"attributes": {{"POSITION": 0}}, "material": 1}}
  ]}}],
  "materials": [
    {{"pbrMetallicRoughness": {{"baseColorFactor": [1.0, 0.0, 0.0, 1.0]}}}},
    {{"pbrMetallicRoughness": {{"baseColorFactor": [0.0, 0.0, 1.0, 1.0]}}}}
  ],
  "buffers": [{{"uri": "{binary_name}", "byteLength": 36}}],
  "bufferViews": [{{"buffer": 0, "byteLength": 36}}],
  "accessors": [{{
    "bufferView": 0,
    "componentType": 5126,
    "count": 3,
    "type": "VEC3",
    "min": [0, 0, 0],
    "max": [1, 1, 0]
  }}]
}}"#
        );
        fs::write(&path, model).expect("write mixed-material glTF fixture");

        let (import, assembly) = import_file_with_assembly(&path, ImportOptions::default())
            .expect("mixed-material glTF fixture should import");
        let assembly = assembly.expect("glTF assembly should be returned");
        let definition = assembly
            .definitions
            .iter()
            .find(|definition| definition.source_id == "gltf-mesh-definition:0")
            .expect("mesh definition should exist");
        assert_eq!(definition.appearance, None);
        assert!(
            import.parts[0]
                .warnings
                .iter()
                .any(|warning| warning.contains("different primitive base colors"))
        );

        fs::remove_file(&binary_path).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_import_preserves_multiple_scenes_as_distinct_occurrences() {
        let path = temp_file("gltf", b"placeholder");
        let binary_path = path.with_extension("bin");
        let binary_name = binary_path
            .file_name()
            .and_then(|name| name.to_str())
            .expect("UTF-8 fixture buffer filename");
        let mut binary = Vec::new();
        for coordinate in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }
        fs::write(&binary_path, binary).expect("write glTF fixture buffer");

        let model = format!(
            r#"{{
  "asset": {{"version": "2.0"}},
  "scene": 0,
  "scenes": [
    {{"name": "Assembly view", "nodes": [0]}},
    {{"name": "Exploded view", "nodes": [0]}}
  ],
  "nodes": [{{"name": "Shared occurrence", "mesh": 0}}],
  "meshes": [{{"name": "Shared part", "primitives": [{{"attributes": {{"POSITION": 0}}}}]}}],
  "buffers": [{{"uri": "{binary_name}", "byteLength": 36}}],
  "bufferViews": [{{"buffer": 0, "byteLength": 36}}],
  "accessors": [{{
    "bufferView": 0,
    "componentType": 5126,
    "count": 3,
    "type": "VEC3",
    "min": [0, 0, 0],
    "max": [1, 1, 0]
  }}]
}}"#
        );
        fs::write(&path, model).expect("write multi-scene glTF fixture");

        let (import, assembly) = import_file_with_assembly(&path, ImportOptions::default())
            .expect("all glTF scenes should import");
        let assembly = assembly.expect("glTF assembly should be present");
        assembly
            .validate(import.parts.len())
            .expect("multi-scene graph should be valid");

        assert_eq!(assembly.definitions.len(), 1);
        assert_eq!(assembly.occurrences.len(), 2);
        assert_eq!(
            assembly.occurrences[0].definition_id,
            assembly.occurrences[1].definition_id
        );
        assert_ne!(
            assembly.occurrences[0].source_id,
            assembly.occurrences[1].source_id
        );
        assert!(assembly.occurrences[0].source_id.starts_with("scene:0/"));
        assert!(assembly.occurrences[1].source_id.starts_with("scene:1/"));
        assert!(
            import
                .warnings
                .iter()
                .any(|warning| warning.contains("All glTF scenes"))
        );

        fs::remove_file(&binary_path).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_file_scheme_is_rejected_even_when_it_looks_like_a_relative_path() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("mecha-gltf-scheme-root-{nonce}"));
        fs::create_dir(&root).unwrap();
        let model = root.join("scene.gltf");
        fs::write(
            &model,
            br#"{"asset":{"version":"2.0"},"buffers":[{"uri":"file:relative.bin","byteLength":1}]}"#,
        )
        .unwrap();

        assert!(matches!(
            validate_gltf_external_resources(&model),
            Err(ImportError::ExternalResourceOutsideModel(_))
        ));

        fs::remove_file(model).unwrap();
        fs::remove_dir(root).unwrap();
    }

    #[test]
    fn gltf_percent_encoded_parent_traversal_is_rejected_after_uri_decoding() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("mecha-gltf-encoded-root-{nonce}"));
        fs::create_dir(&root).unwrap();
        let outside_name = format!("mecha-gltf-encoded-outside-{nonce}.bin");
        let outside = root.parent().unwrap().join(&outside_name);
        fs::write(&outside, b"outside resource").unwrap();
        let model = root.join("scene.gltf");
        fs::write(
            &model,
            format!(
                r#"{{"asset":{{"version":"2.0"}},"buffers":[{{"uri":"%2e%2e%2f{outside_name}","byteLength":1}}]}}"#
            ),
        )
        .unwrap();

        assert!(matches!(
            validate_gltf_external_resources(&model),
            Err(ImportError::ExternalResourceOutsideModel(_))
        ));

        fs::remove_file(model).unwrap();
        fs::remove_file(outside).unwrap();
        fs::remove_dir(root).unwrap();
    }

    #[test]
    fn gltf_percent_encoded_windows_separator_is_rejected_cross_platform() {
        let uri = "..%5coutside.bin";
        let decoded = decode_gltf_uri_path(uri).expect("valid percent-encoded URI");
        assert_eq!(decoded, "..\\outside.bin");
        assert!(matches!(decode_gltf_uri_path("%"), Err(())));
        assert!(matches!(decode_gltf_uri_path("%FF"), Err(())));
    }

    #[test]
    fn gltf_external_resource_parent_directory_traversal_is_rejected() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("mecha-gltf-root-{nonce}"));
        fs::create_dir(&root).unwrap();
        let outside_name = format!("mecha-gltf-outside-{nonce}.bin");
        let outside = root.parent().unwrap().join(&outside_name);
        fs::write(&outside, b"outside resource").unwrap();
        let model = root.join("scene.gltf");
        fs::write(
            &model,
            format!(
                r#"{{"asset":{{"version":"2.0"}},"buffers":[{{"uri":"../{outside_name}","byteLength":1}}]}}"#
            ),
        )
        .unwrap();

        assert!(matches!(
            validate_gltf_external_resources(&model),
            Err(ImportError::ExternalResourceOutsideModel(_))
        ));

        fs::remove_file(model).unwrap();
        fs::remove_file(outside).unwrap();
        fs::remove_dir(root).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn gltf_external_resource_symlink_cannot_escape_model_directory() {
        use std::os::unix::fs::symlink;

        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let root = std::env::temp_dir().join(format!("mecha-gltf-symlink-root-{nonce}"));
        fs::create_dir(&root).unwrap();
        let outside = root
            .parent()
            .unwrap()
            .join(format!("mecha-gltf-symlink-outside-{nonce}.bin"));
        fs::write(&outside, b"outside resource").unwrap();
        let link = root.join("linked.bin");
        symlink(&outside, &link).unwrap();
        let model = root.join("scene.gltf");
        fs::write(
            &model,
            br#"{"asset":{"version":"2.0"},"buffers":[{"uri":"linked.bin","byteLength":1}]}"#,
        )
        .unwrap();

        assert!(matches!(
            validate_gltf_external_resources(&model),
            Err(ImportError::ExternalResourceOutsideModel(_))
        ));

        fs::remove_file(model).unwrap();
        fs::remove_file(link).unwrap();
        fs::remove_file(outside).unwrap();
        fs::remove_dir(root).unwrap();
    }

    #[test]
    fn gltf_external_resources_have_an_aggregate_size_limit() {
        let path = temp_file("gltf", b"placeholder");
        let stem = path.file_stem().and_then(|value| value.to_str()).unwrap();
        let first_name = format!("{stem}-buffer-a.bin");
        let second_name = format!("{stem}-buffer-b.bin");
        let first = path.with_file_name(&first_name);
        let second = path.with_file_name(&second_name);
        let model = format!(
            r#"{{
  "asset": {{"version": "2.0"}},
  "buffers": [
    {{"uri": "{first_name}", "byteLength": 1}},
    {{"uri": "{second_name}", "byteLength": 1}}
  ]
}}"#
        );
        fs::write(&path, model).expect("write external-resource glTF fixture");
        fs::File::create(&first)
            .unwrap()
            .set_len(300 * 1024 * 1024)
            .expect("create sparse first resource");
        fs::File::create(&second)
            .unwrap()
            .set_len(300 * 1024 * 1024)
            .expect("create sparse second resource");

        let error = validate_gltf_external_resources(&path)
            .expect_err("external resource aggregate must stay below 512 MiB");
        assert!(matches!(
            error,
            ImportError::ExternalResourcesTotalTooLarge {
                limit: MAX_TOTAL_EXTERNAL_RESOURCE_BYTES
            }
        ));

        fs::remove_file(first).unwrap();
        fs::remove_file(second).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_import_preserves_nested_scene_transforms_and_reuses_mesh_definitions() {
        let path = temp_file("gltf", b"placeholder");
        let binary_path = path.with_extension("bin");
        let binary_name = binary_path
            .file_name()
            .and_then(|name| name.to_str())
            .expect("UTF-8 fixture buffer filename");
        let mut binary = Vec::new();
        for coordinate in [
            0.0_f32, 0.0, 0.0, // vertex 0
            1.0, 0.0, 0.0, // vertex 1
            0.0, 1.0, 0.0, // vertex 2
        ] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }
        fs::write(&binary_path, binary).expect("write glTF fixture buffer");

        let model = format!(
            r#"{{
  "asset": {{"version": "2.0", "generator": "MechaLab test"}},
  "scene": 0,
  "scenes": [{{"name": "Nested test scene", "nodes": [0]}}],
  "nodes": [
    {{"name": "Root", "translation": [0, 2, 0], "children": [1]}},
    {{"name": "Module", "translation": [0, 0, 1], "mesh": 0, "children": [2, 3]}},
    {{"name": "Left", "translation": [1, 0, 0], "mesh": 0}},
    {{"name": "Right", "translation": [-1, 0, 0], "mesh": 0}}
  ],
  "meshes": [{{
    "name": "Shared triangle",
    "primitives": [{{"attributes": {{"POSITION": 0}}}}]
  }}],
  "buffers": [{{"uri": "{binary_name}", "byteLength": 36}}],
  "bufferViews": [{{"buffer": 0, "byteOffset": 0, "byteLength": 36, "target": 34962}}],
  "accessors": [{{
    "bufferView": 0,
    "componentType": 5126,
    "count": 3,
    "type": "VEC3",
    "min": [0, 0, 0],
    "max": [1, 1, 0]
  }}]
}}"#
        );
        fs::write(&path, model).expect("write glTF scene fixture");

        let (import, assembly) = import_file_with_assembly(&path, ImportOptions::default())
            .expect("glTF scene should import");
        let assembly = assembly.expect("glTF import should preserve its node hierarchy");
        assembly
            .validate(import.parts.len())
            .expect("valid glTF staging graph");

        assert_eq!(import.format, GeometryFormat::Gltf);
        assert_eq!(import.source_unit, LengthUnit::Meter);
        assert_eq!(import.source_up_axis, UpAxis::Y);
        assert_eq!(import.parts.len(), 1);
        assert_eq!(assembly.definitions.len(), 3);
        assert_eq!(assembly.occurrences.len(), 5);

        let mesh_definition = assembly
            .definitions
            .iter()
            .find(|definition| definition.source_id == "gltf-mesh-definition:0")
            .expect("one reusable mesh definition");
        assert_eq!(mesh_definition.kind, ImportedDefinitionKind::Part);
        assert_eq!(mesh_definition.geometry_part_index, Some(0));

        let root = assembly
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "Root")
            .expect("root scene node");
        assert!(root.parent_occurrence_id.is_none());
        assert_eq!(root.transform.position_m, [0.0, 0.0, 2.0]);

        let module = assembly
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "Module")
            .expect("nested assembly node");
        assert_eq!(
            module.parent_occurrence_id.as_deref(),
            Some(root.source_id.as_str())
        );
        assert_eq!(module.transform.position_m, [0.0, -1.0, 0.0]);

        let mesh_occurrences: Vec<_> = assembly
            .occurrences
            .iter()
            .filter(|occurrence| occurrence.definition_id == mesh_definition.source_id)
            .collect();
        assert_eq!(mesh_occurrences.len(), 3);
        let mesh_occurrence_ids: std::collections::HashSet<_> = mesh_occurrences
            .iter()
            .map(|occurrence| occurrence.source_id.as_str())
            .collect();
        assert_eq!(mesh_occurrence_ids.len(), 3);

        let module_mesh = mesh_occurrences
            .iter()
            .find(|occurrence| occurrence.name.starts_with("Module —"))
            .expect("mesh attached directly to a node that also has children");
        assert_eq!(
            module_mesh.parent_occurrence_id.as_deref(),
            Some(module.source_id.as_str())
        );
        assert_eq!(module_mesh.transform, Transform::identity());

        let left = mesh_occurrences
            .iter()
            .find(|occurrence| occurrence.name == "Left")
            .expect("left mesh instance");
        let right = mesh_occurrences
            .iter()
            .find(|occurrence| occurrence.name == "Right")
            .expect("right mesh instance");
        assert_eq!(
            left.parent_occurrence_id.as_deref(),
            Some(module.source_id.as_str())
        );
        assert_eq!(
            right.parent_occurrence_id.as_deref(),
            Some(module.source_id.as_str())
        );
        assert_eq!(left.transform.position_m, [1.0, 0.0, 0.0]);
        assert_eq!(right.transform.position_m, [-1.0, 0.0, 0.0]);

        // The second source vertex is one meter along X; the third is one
        // meter along source Y and therefore one meter along MechaLab +Z.
        let mesh = &import.parts[0].mesh_bytes;
        assert_eq!(&mesh[..8], b"MLMESH01");
        let second_vertex_x = f32::from_le_bytes(mesh[36..40].try_into().unwrap());
        let third_vertex_z = f32::from_le_bytes(mesh[56..60].try_into().unwrap());
        assert_eq!(second_vertex_x, 1.0);
        assert_eq!(third_vertex_z, 1.0);

        // The compatibility projection must use the same scene-aware backend
        // rather than re-enter the old transform-baking geometry-only loader.
        let projected = import_file(&path, ImportOptions::default())
            .expect("legacy glTF import API should remain compatible");
        assert_eq!(projected.source_sha256, import.source_sha256);
        assert_eq!(projected.parts.len(), import.parts.len());

        fs::remove_file(&binary_path).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn gltf_import_rejects_non_positive_node_scales_instead_of_losing_transform_fidelity() {
        let path = temp_file("gltf", b"not a valid glTF");
        let binary_path = path.with_extension("bin");
        let mut binary = Vec::new();
        for coordinate in [0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            binary.extend_from_slice(&coordinate.to_le_bytes());
        }
        fs::write(&binary_path, binary).unwrap();
        let binary_name = binary_path.file_name().unwrap().to_string_lossy();
        let model = format!(
            r#"{{"asset":{{"version":"2.0"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0,"scale":[-1,1,1]}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}}}}]}}],"buffers":[{{"uri":"{binary_name}","byteLength":36}}],"bufferViews":[{{"buffer":0,"byteLength":36}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}}]}}"#
        );
        fs::write(&path, model).unwrap();
        let error = import_file_with_assembly(&path, ImportOptions::default())
            .expect_err("negative glTF node scales must be rejected");
        assert!(
            matches!(error, ImportError::InvalidModel(_)),
            "unexpected negative-scale error: {error:?}"
        );
        fs::remove_file(&binary_path).unwrap();
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn unsupported_file_extension_is_rejected() {
        let path = temp_file("fcstd", b"not a project");
        assert!(matches!(
            import_file(&path, ImportOptions::default()),
            Err(ImportError::UnsupportedFormat(_))
        ));
        fs::remove_file(path).unwrap();
    }
}
