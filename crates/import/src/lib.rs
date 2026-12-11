//! Interchange importers for geometry that can be normalized into MechaLab's
//! meter, right-handed, +Z-up coordinate convention.
//!
//! Readers never write into the project. They return an import result that the
//! application validates, previews, and commits as one command transaction.

pub mod assembly;

#[cfg(any(feature = "step-import", feature = "step-xcaf-protocol-poc"))]
pub mod step_xcaf_protocol;

pub use assembly::{
    AssemblyValidationError, ImportedAssembly, ImportedDefinition, ImportedOccurrence,
};
pub use mecha_domain::CadDefinitionKind;

use mecha_domain::{GeometryFormat, LengthUnit, Transform, UpAxis};
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::Cursor,
    path::{Path, PathBuf},
};
use thiserror::Error;

pub const IMPORTER_VERSION: &str = env!("CARGO_PKG_VERSION");
pub const MAX_SOURCE_BYTES: u64 = 512 * 1024 * 1024;
pub const MAX_EXTERNAL_RESOURCE_BYTES: u64 = 512 * 1024 * 1024;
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
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImportResult {
    pub format: GeometryFormat,
    pub source_bytes: Vec<u8>,
    pub source_sha256: String,
    pub source_unit: LengthUnit,
    pub source_up_axis: UpAxis,
    pub importer: String,
    pub importer_version: String,
    pub warnings: Vec<String>,
    pub parts: Vec<ImportedPart>,
    /// Source definition/occurrence structure when the adapter can prove it.
    pub assembly: Option<ImportedAssembly>,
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
        "A source length unit must be selected explicitly for {0} files; unit guessing is disabled."
    )]
    UnitRequired(&'static str),
    #[error("Import source exceeds the configured size limit ({limit} bytes)")]
    SourceTooLarge { limit: u64 },
    #[error("External glTF resource is outside the selected model directory: {0}")]
    ExternalResourceOutsideModel(PathBuf),
    #[error("External glTF resource exceeds the configured size limit: {0}")]
    ExternalResourceTooLarge(PathBuf),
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
    .map_err(|error| ImportError::InvalidModel(error.to_string()))?;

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

fn validate_gltf_external_resources(path: &Path) -> Result<(), ImportError> {
    let parsed =
        gltf::Gltf::open(path).map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    let root = path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .canonicalize()
        .map_err(|source| io_error(path, source))?;
    let buffer_uris = parsed
        .document
        .buffers()
        .filter_map(|buffer| match buffer.source() {
            gltf::buffer::Source::Uri(uri) => Some(uri),
            gltf::buffer::Source::Bin => None,
        });
    let image_uris = parsed
        .document
        .images()
        .filter_map(|image| match image.source() {
            gltf::image::Source::Uri { uri, .. } => Some(uri),
            gltf::image::Source::View { .. } => None,
        });
    for uri in buffer_uris.chain(image_uris) {
        if uri.starts_with("data:") {
            continue;
        }
        if uri.contains("://") || uri.starts_with('/') || uri.contains('\\') {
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
        if metadata.len() > MAX_EXTERNAL_RESOURCE_BYTES {
            return Err(ImportError::ExternalResourceTooLarge(candidate));
        }
    }
    Ok(())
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

fn load_gltf(path: &Path) -> Result<(Vec<ImportedPart>, Vec<String>), ImportError> {
    validate_gltf_external_resources(path)?;
    let (document, buffers, _images) =
        gltf::import(path).map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    let mut parts = Vec::new();
    let mut warnings = Vec::new();
    let scene = document
        .default_scene()
        .or_else(|| document.scenes().next())
        .ok_or_else(|| ImportError::InvalidModel("glTF document has no scene".to_owned()))?;
    let identity = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    for node in scene.nodes() {
        walk_gltf_node(node, identity, &buffers, &mut parts, &mut warnings)?;
    }
    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }
    Ok((parts, warnings))
}

#[cfg(feature = "step-import")]
fn map_length_unit(meters_per_unit: f64) -> LengthUnit {
    [
        (LengthUnit::Meter, 1.0_f64),
        (LengthUnit::Millimeter, 0.001_f64),
        (LengthUnit::Centimeter, 0.01_f64),
        (LengthUnit::Inch, 0.0254_f64),
        (LengthUnit::Foot, 0.3048_f64),
    ]
    .into_iter()
    .find(|(_, scale)| (meters_per_unit - scale).abs() <= 1.0e-9)
    .map_or(LengthUnit::Unknown, |(unit, _)| unit)
}

#[cfg(feature = "step-import")]
fn step_file_unit_scale(name: &str) -> Option<f64> {
    let normalized: String = name
        .chars()
        .filter(|character| character.is_ascii_alphanumeric())
        .flat_map(char::to_lowercase)
        .collect();
    match normalized.as_str() {
        "mm" | "millimetre" | "millimeter" => Some(0.001),
        "cm" | "centimetre" | "centimeter" => Some(0.01),
        "dm" | "decimetre" | "decimeter" => Some(0.1),
        "m" | "metre" | "meter" => Some(1.0),
        "dam" | "decametre" | "decameter" => Some(10.0),
        "hm" | "hectometre" | "hectometer" => Some(100.0),
        "km" | "kilometre" | "kilometer" => Some(1000.0),
        "megametre" | "megameter" => Some(1.0e6),
        "gigametre" | "gigameter" => Some(1.0e9),
        "nanometre" | "nanometer" => Some(1.0e-9),
        "picometre" | "picometer" => Some(1.0e-12),
        "femtometre" | "femtometer" => Some(1.0e-15),
        "attometre" | "attometer" => Some(1.0e-18),
        "micron" | "micrometre" | "micrometer" => Some(1.0e-6),
        "inch" | "in" => Some(0.0254),
        "foot" | "feet" | "ft" => Some(0.3048),
        "mile" | "statmile" => Some(1609.344),
        "mil" => Some(2.54e-5),
        _ => None,
    }
}

#[cfg(feature = "step-import")]
fn resolve_source_length_unit(
    file_units: &[step_xcaf_protocol::StepXcafFileUnit],
    selected_unit: LengthUnit,
) -> (LengthUnit, Option<f64>, Vec<String>) {
    if file_units.is_empty() {
        let warning = if selected_unit == LengthUnit::Unknown {
            "The STEP source did not declare a detectable length unit; an explicit unit selection is required."
                .to_owned()
        } else {
            format!(
                "The STEP source did not declare a detectable length unit; the explicit {:?} selection is used to interpret source coordinates.",
                selected_unit
            )
        };
        return (selected_unit, None, vec![warning]);
    }

    let names = file_units
        .iter()
        .map(|unit| unit.name.as_str())
        .collect::<Vec<_>>();
    let reported_names = format!("Declared STEP length units: {}.", names.join(", "));
    let scales: Option<Vec<f64>> = file_units
        .iter()
        .map(|unit| {
            unit.meters_per_unit
                .or_else(|| step_file_unit_scale(&unit.name))
        })
        .collect();

    let Some(scales) = scales else {
        return (
            LengthUnit::Unknown,
            None,
            vec![format!(
                "{reported_names} At least one declaration has an unrecognized conversion factor; the source unit is recorded as unknown."
            )],
        );
    };
    let Some(first) = scales.first().copied() else {
        return (LengthUnit::Unknown, None, vec![reported_names]);
    };
    if scales.iter().any(|scale| {
        let tolerance = first.abs().max(scale.abs()).max(1.0e-15) * 1.0e-9;
        (scale - first).abs() > tolerance
    }) {
        return (
            LengthUnit::Unknown,
            None,
            vec![format!(
                "{reported_names} The file uses multiple different length units; a single project source-unit enum would be misleading."
            )],
        );
    }

    let source_unit = map_length_unit(first);
    if source_unit == LengthUnit::Unknown {
        (
            LengthUnit::Unknown,
            Some(first),
            vec![format!(
                "{reported_names} The declared unit scale ({first} m/unit) is not represented by a MechaLab LengthUnit enum; the exact scale is retained in import diagnostics (selected override: {selected_unit:?})."
            )],
        )
    } else {
        (source_unit, Some(first), vec![reported_names])
    }
}

#[cfg(feature = "step-import")]
fn source_to_mecha_basis(up: UpAxis) -> [[f64; 3]; 3] {
    match up {
        UpAxis::Z => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        UpAxis::Y => [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        UpAxis::X => [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]],
    }
}

#[cfg(feature = "step-import")]
fn multiply_rotation(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut result = [[0.0; 3]; 3];
    for row in 0..3 {
        for column in 0..3 {
            result[row][column] = (0..3).map(|k| a[row][k] * b[k][column]).sum();
        }
    }
    result
}

#[cfg(feature = "step-import")]
fn quaternion_from_rotation(rotation: [[f64; 3]; 3]) -> [f64; 4] {
    let trace = rotation[0][0] + rotation[1][1] + rotation[2][2];
    let quaternion = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [
            (rotation[2][1] - rotation[1][2]) / s,
            (rotation[0][2] - rotation[2][0]) / s,
            (rotation[1][0] - rotation[0][1]) / s,
            0.25 * s,
        ]
    } else if rotation[0][0] > rotation[1][1] && rotation[0][0] > rotation[2][2] {
        let s = (1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]).sqrt() * 2.0;
        [
            0.25 * s,
            (rotation[0][1] + rotation[1][0]) / s,
            (rotation[0][2] + rotation[2][0]) / s,
            (rotation[2][1] - rotation[1][2]) / s,
        ]
    } else if rotation[1][1] > rotation[2][2] {
        let s = (1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]).sqrt() * 2.0;
        [
            (rotation[0][1] + rotation[1][0]) / s,
            0.25 * s,
            (rotation[1][2] + rotation[2][1]) / s,
            (rotation[0][2] - rotation[2][0]) / s,
        ]
    } else {
        let s = (1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]).sqrt() * 2.0;
        [
            (rotation[0][2] + rotation[2][0]) / s,
            (rotation[1][2] + rotation[2][1]) / s,
            0.25 * s,
            (rotation[1][0] - rotation[0][1]) / s,
        ]
    };
    let norm = quaternion
        .iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt();
    quaternion.map(|value| value / norm)
}

#[cfg(feature = "step-import")]
fn occurrence_transform(
    matrix: [[f64; 4]; 4],
    meters_per_unit: f64,
    up: UpAxis,
) -> Result<Transform, ImportError> {
    if matrix.iter().flatten().any(|value| !value.is_finite()) {
        return Err(ImportError::InvalidModel(
            "STEP occurrence matrix contains non-finite values".to_owned(),
        ));
    }
    const RIGID_TOLERANCE: f64 = 1.0e-8;
    if matrix[3][0].abs() > RIGID_TOLERANCE
        || matrix[3][1].abs() > RIGID_TOLERANCE
        || matrix[3][2].abs() > RIGID_TOLERANCE
        || (matrix[3][3] - 1.0).abs() > RIGID_TOLERANCE
    {
        return Err(ImportError::InvalidModel(
            "STEP occurrence matrix is not affine".to_owned(),
        ));
    }
    let source_rotation = [
        [matrix[0][0], matrix[0][1], matrix[0][2]],
        [matrix[1][0], matrix[1][1], matrix[1][2]],
        [matrix[2][0], matrix[2][1], matrix[2][2]],
    ];
    for row in 0..3 {
        for column in 0..3 {
            let dot = (0..3)
                .map(|axis| source_rotation[axis][row] * source_rotation[axis][column])
                .sum::<f64>();
            let expected = if row == column { 1.0 } else { 0.0 };
            if (dot - expected).abs() > RIGID_TOLERANCE {
                return Err(ImportError::InvalidModel(
                    "STEP occurrence matrix contains scale or shear".to_owned(),
                ));
            }
        }
    }
    let determinant = source_rotation[0][0]
        * (source_rotation[1][1] * source_rotation[2][2]
            - source_rotation[1][2] * source_rotation[2][1])
        - source_rotation[0][1]
            * (source_rotation[1][0] * source_rotation[2][2]
                - source_rotation[1][2] * source_rotation[2][0])
        + source_rotation[0][2]
            * (source_rotation[1][0] * source_rotation[2][1]
                - source_rotation[1][1] * source_rotation[2][0]);
    if (determinant - 1.0).abs() > RIGID_TOLERANCE {
        return Err(ImportError::InvalidModel(
            "STEP occurrence matrix is not a proper right-handed rotation".to_owned(),
        ));
    }

    let basis = source_to_mecha_basis(up);
    let basis_inverse = [
        [basis[0][0], basis[1][0], basis[2][0]],
        [basis[0][1], basis[1][1], basis[2][1]],
        [basis[0][2], basis[1][2], basis[2][2]],
    ];
    let rotation = multiply_rotation(multiply_rotation(basis, source_rotation), basis_inverse);
    let source_position = [
        matrix[0][3] * meters_per_unit,
        matrix[1][3] * meters_per_unit,
        matrix[2][3] * meters_per_unit,
    ];
    let position = match up {
        UpAxis::Z => source_position,
        UpAxis::Y => [source_position[0], -source_position[2], source_position[1]],
        UpAxis::X => [-source_position[2], source_position[1], source_position[0]],
    };
    let rotation_xyzw = quaternion_from_rotation(rotation);
    if position.iter().any(|value| !value.is_finite())
        || rotation_xyzw.iter().any(|value| !value.is_finite())
    {
        return Err(ImportError::InvalidModel(
            "STEP occurrence transform contains non-finite values".to_owned(),
        ));
    }
    Ok(Transform {
        position_m: position,
        rotation_xyzw,
        scale: [1.0, 1.0, 1.0],
    })
}

#[cfg(feature = "step-import")]
fn normalize_step_mesh(
    source: &[u8],
    meters_per_unit: f32,
    up: UpAxis,
) -> Result<(Vec<u8>, u64, u64), ImportError> {
    if source.len() < 24 || source.get(..8) != Some(b"MLMESH01") {
        return Err(ImportError::InvalidModel(
            "STEP helper returned an invalid canonical mesh header".to_owned(),
        ));
    }
    let vertex_count = u64::from_le_bytes(
        source[8..16]
            .try_into()
            .map_err(|_| ImportError::InvalidModel("invalid STEP vertex count".to_owned()))?,
    );
    let index_count = u64::from_le_bytes(
        source[16..24]
            .try_into()
            .map_err(|_| ImportError::InvalidModel("invalid STEP index count".to_owned()))?,
    );
    let vertex_bytes = vertex_count
        .checked_mul(12)
        .and_then(|value| usize::try_from(value).ok())
        .ok_or(ImportError::MeshTooLarge)?;
    let index_bytes = index_count
        .checked_mul(4)
        .and_then(|value| usize::try_from(value).ok())
        .ok_or(ImportError::MeshTooLarge)?;
    let vertex_end = 24_usize
        .checked_add(vertex_bytes)
        .ok_or(ImportError::MeshTooLarge)?;
    let expected_length = vertex_end
        .checked_add(index_bytes)
        .ok_or(ImportError::MeshTooLarge)?;
    if vertex_count == 0
        || index_count == 0
        || !index_count.is_multiple_of(3)
        || vertex_count > MAX_MESH_VERTICES as u64
        || index_count > MAX_MESH_INDICES as u64
        || source.len() != expected_length
    {
        return Err(ImportError::MeshTooLarge);
    }
    let mut output = Vec::with_capacity(source.len());
    output.extend_from_slice(&source[..24]);
    for chunk in source[24..vertex_end].chunks_exact(12) {
        let point = [
            f32::from_le_bytes(
                chunk[0..4]
                    .try_into()
                    .map_err(|_| ImportError::MeshTooLarge)?,
            ),
            f32::from_le_bytes(
                chunk[4..8]
                    .try_into()
                    .map_err(|_| ImportError::MeshTooLarge)?,
            ),
            f32::from_le_bytes(
                chunk[8..12]
                    .try_into()
                    .map_err(|_| ImportError::MeshTooLarge)?,
            ),
        ];
        if point.iter().any(|value| !value.is_finite()) {
            return Err(ImportError::InvalidModel(
                "STEP helper returned a non-finite mesh vertex".to_owned(),
            ));
        }
        let converted = convert_point(point, meters_per_unit, up);
        if converted.iter().any(|value| !value.is_finite()) {
            return Err(ImportError::InvalidModel(
                "STEP unit conversion produced a non-finite vertex".to_owned(),
            ));
        }
        for value in converted {
            output.extend_from_slice(&value.to_le_bytes());
        }
    }
    output.extend_from_slice(&source[vertex_end..]);
    Ok((output, vertex_count, index_count))
}

#[cfg(feature = "step-import")]
fn load_step(
    path: &Path,
    options: ImportOptions,
    source_sha256: &str,
) -> Result<(Vec<ImportedPart>, Vec<String>, ImportedAssembly, LengthUnit), ImportError> {
    let frame = tridi_step::load_xcaf_bundle(path, source_sha256, &|| false)
        .map_err(|error| ImportError::InvalidModel(error.to_string()))?;
    let bundle = step_xcaf_protocol::decode_step_xcaf_bundle(
        &frame,
        source_sha256,
        step_xcaf_protocol::StepXcafProtocolLimits::default(),
    )
    .map_err(|error| ImportError::InvalidModel(error.to_string()))?;

    // Source file declarations and the transferred OCCT document unit are
    // deliberately separate. STEP transfer may normalize source centimeters,
    // inches, etc. into an internal millimeter document before XCAF exposes
    // the shapes. Geometry and placements use only the latter scale.
    let (source_unit, source_meters_per_unit, mut warnings) =
        resolve_source_length_unit(&bundle.manifest.file_length_units, options.source_unit);
    let document_meters_per_unit = if bundle.manifest.file_length_units.is_empty() {
        // OCCT may still assign its default millimeter unit to an unlabelled
        // STEP document. That default is not source metadata: an explicit user
        // selection is required to interpret the unitless source coordinates.
        f64::from(
            unit_scale(options.source_unit).map_err(|_| ImportError::UnitRequired("STEP"))?,
        )
    } else {
        bundle
            .manifest
            .document_meters_per_unit
            .or(source_meters_per_unit)
            .or_else(|| {
                if bundle.manifest.file_length_units.len() == 1 {
                    unit_scale(options.source_unit).ok().map(f64::from)
                } else {
                    None
                }
            })
            .ok_or(ImportError::UnitRequired("STEP"))?
    };
    let meters_per_unit = document_meters_per_unit as f32;
    if !meters_per_unit.is_finite() || meters_per_unit <= 0.0 {
        return Err(ImportError::InvalidModel(
            "STEP internal document length scale is invalid".to_owned(),
        ));
    }

    let mut parts = Vec::with_capacity(bundle.geometry.len());
    let mut geometry_index = std::collections::HashMap::new();
    for geometry in &bundle.geometry {
        let record = bundle
            .manifest
            .geometry_records
            .iter()
            .find(|record| record.record_id == geometry.record_id)
            .ok_or_else(|| {
                ImportError::InvalidModel(
                    "STEP helper geometry payload has no manifest record".to_owned(),
                )
            })?;
        let definition = bundle
            .manifest
            .definitions
            .iter()
            .find(|definition| definition.source_id == record.definition_id)
            .ok_or_else(|| {
                ImportError::InvalidModel(
                    "STEP geometry record references an unknown definition".to_owned(),
                )
            })?;
        let (mesh_bytes, vertex_count, index_count) = normalize_step_mesh(
            &geometry.mesh_bytes,
            meters_per_unit,
            options.source_up_axis,
        )?;
        let index = parts.len();
        if geometry_index
            .insert(geometry.record_id.clone(), index)
            .is_some()
        {
            return Err(ImportError::InvalidModel(
                "STEP helper returned duplicate geometry record IDs".to_owned(),
            ));
        }
        parts.push(ImportedPart {
            name: definition.name.clone(),
            transform: Transform::identity(),
            mesh_bytes,
            vertex_count,
            index_count,
            warnings: vec![
                "STEP source face/instance appearance is not represented by the current MechaLab mesh asset."
                    .to_owned(),
            ],
        });
    }
    if parts.is_empty() {
        return Err(ImportError::NoGeometry);
    }

    let definitions = bundle
        .manifest
        .definitions
        .iter()
        .map(|definition| ImportedDefinition {
            source_id: definition.source_id.clone(),
            name: definition.name.clone(),
            kind: match definition.kind {
                step_xcaf_protocol::StepXcafDefinitionKind::Assembly => CadDefinitionKind::Assembly,
                step_xcaf_protocol::StepXcafDefinitionKind::Part => CadDefinitionKind::Part,
            },
            geometry_part_index: definition
                .geometry_record_id
                .as_ref()
                .and_then(|record_id| geometry_index.get(record_id).copied()),
        })
        .collect();
    let mut occurrences = Vec::with_capacity(bundle.manifest.occurrences.len());
    for occurrence in &bundle.manifest.occurrences {
        occurrences.push(ImportedOccurrence {
            source_id: occurrence.source_id.clone(),
            definition_id: occurrence.definition_id.clone(),
            name: occurrence.name.clone(),
            parent_occurrence_id: occurrence.parent_occurrence_id.clone(),
            transform: occurrence_transform(
                occurrence.transform_local_to_parent,
                document_meters_per_unit,
                options.source_up_axis,
            )?,
        });
    }
    let assembly = ImportedAssembly {
        source_document_id: Some(format!("sha256:{source_sha256}")),
        definitions,
        occurrences,
    };
    assembly
        .validate(parts.len())
        .map_err(|error| ImportError::InvalidModel(error.to_string()))?;

    warnings.push(format!(
        "STEP transfer document unit: {} ({} m/unit). This is distinct from the source STEP unit declaration.",
        bundle.manifest.document_length_unit,
        document_meters_per_unit
    ));
    warnings.push(format!(
        "STEP XCAF backend: OCCT {}, helper {}.",
        bundle.manifest.backend.occt_version, bundle.manifest.backend.helper_version
    ));
    warnings.push(
        "Source CAD mates/constraints are not imported and no kinematic joints are inferred."
            .to_owned(),
    );
    for diagnostic in &bundle.manifest.diagnostics {
        warnings.push(format!("STEP {}: {}", diagnostic.code, diagnostic.message));
    }

    Ok((parts, warnings, assembly, source_unit))
}

#[cfg(not(feature = "step-import"))]
fn load_step(
    _path: &Path,
    _options: ImportOptions,
    _source_sha256: &str,
) -> Result<(Vec<ImportedPart>, Vec<String>, ImportedAssembly, LengthUnit), ImportError> {
    Err(ImportError::StepBackendUnavailable)
}

/// Import one STEP, OBJ, STL, glTF, or GLB source into immutable original bytes
/// plus one or more normalized triangle-mesh representations.
pub fn import_file(path: &Path, options: ImportOptions) -> Result<ImportResult, ImportError> {
    let metadata = fs::metadata(path).map_err(|source| io_error(path, source))?;
    if metadata.len() > MAX_SOURCE_BYTES {
        return Err(ImportError::SourceTooLarge {
            limit: MAX_SOURCE_BYTES,
        });
    }
    let source_bytes = fs::read(path).map_err(|source| io_error(path, source))?;
    let source_sha256 = sha256_hex(&source_bytes);
    let extension = path
        .extension()
        .and_then(|extension| extension.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    let (format, source_unit, source_up_axis, parts, warnings, assembly) = match extension.as_str()
    {
        "obj" => (
            GeometryFormat::Obj,
            options.source_unit,
            options.source_up_axis,
            load_obj(path, &source_bytes, options)?,
            vec![],
            None,
        ),
        "stl" => (
            GeometryFormat::Stl,
            options.source_unit,
            options.source_up_axis,
            load_stl(&source_bytes, options)?,
            vec![],
            None,
        ),
        "gltf" | "glb" => {
            let (parts, warnings) = load_gltf(path)?;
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
                None,
            )
        }
        "step" | "stp" => {
            let (parts, warnings, assembly, source_unit) =
                load_step(path, options, &source_sha256)?;
            (
                GeometryFormat::Step,
                source_unit,
                options.source_up_axis,
                parts,
                warnings,
                Some(assembly),
            )
        }
        _ => return Err(ImportError::UnsupportedFormat(extension)),
    };

    Ok(ImportResult {
        format,
        source_bytes,
        source_sha256,
        source_unit,
        source_up_axis,
        importer: "mecha-import".to_owned(),
        importer_version: IMPORTER_VERSION.to_owned(),
        warnings,
        parts,
        assembly,
    })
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
        let result = import_file(
            &path,
            ImportOptions {
                source_unit: LengthUnit::Millimeter,
                source_up_axis: UpAxis::Z,
            },
        )
        .unwrap();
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

    #[cfg(feature = "step-import")]
    #[test]
    fn step_source_unit_names_are_distinct_from_transfer_document_scale() {
        let centimeter = step_xcaf_protocol::StepXcafFileUnit {
            name: "CENTI_METRE".to_owned(),
            meters_per_unit: Some(0.01),
        };
        let (source_unit, source_scale, warnings) =
            resolve_source_length_unit(&[centimeter], LengthUnit::Unknown);
        assert_eq!(source_unit, LengthUnit::Centimeter);
        assert_eq!(source_scale, Some(0.01));
        assert!(warnings[0].contains("CENTI_METRE"));

        let inch = step_xcaf_protocol::StepXcafFileUnit {
            name: "INCH".to_owned(),
            meters_per_unit: None,
        };
        let (source_unit, source_scale, _) =
            resolve_source_length_unit(&[inch], LengthUnit::Unknown);
        assert_eq!(source_unit, LengthUnit::Inch);
        assert_eq!(source_scale, Some(0.0254));
    }

    #[cfg(feature = "step-import")]
    #[test]
    fn multiple_or_unknown_step_source_units_are_not_collapsed_to_one_enum() {
        let mixed_units = [
            step_xcaf_protocol::StepXcafFileUnit {
                name: "MILLI_METRE".to_owned(),
                meters_per_unit: Some(0.001),
            },
            step_xcaf_protocol::StepXcafFileUnit {
                name: "INCH".to_owned(),
                meters_per_unit: None,
            },
        ];
        let (source_unit, source_scale, warnings) =
            resolve_source_length_unit(&mixed_units, LengthUnit::Millimeter);
        assert_eq!(source_unit, LengthUnit::Unknown);
        assert_eq!(source_scale, None);
        assert!(warnings[0].contains("multiple different length units"));

        let unknown_unit = [step_xcaf_protocol::StepXcafFileUnit {
            name: "PROPRIETARY_LENGTH_UNIT".to_owned(),
            meters_per_unit: None,
        }];
        let (source_unit, source_scale, warnings) =
            resolve_source_length_unit(&unknown_unit, LengthUnit::Millimeter);
        assert_eq!(source_unit, LengthUnit::Unknown);
        assert_eq!(source_scale, None);
        assert!(warnings[0].contains("unrecognized conversion factor"));
    }

    #[cfg(feature = "step-import")]
    #[test]
    fn unitless_step_requires_an_explicit_source_unit_selection() {
        let (source_unit, source_scale, warnings) =
            resolve_source_length_unit(&[], LengthUnit::Unknown);
        assert_eq!(source_unit, LengthUnit::Unknown);
        assert_eq!(source_scale, None);
        assert!(warnings[0].contains("explicit unit selection is required"));

        let (source_unit, source_scale, warnings) =
            resolve_source_length_unit(&[], LengthUnit::Centimeter);
        assert_eq!(source_unit, LengthUnit::Centimeter);
        assert_eq!(source_scale, None);
        assert!(warnings[0].contains("explicit Centimeter selection"));
        assert_eq!(unit_scale(source_unit).unwrap(), 0.01);
    }

    #[cfg(feature = "step-import")]
    #[test]
    fn step_occurrence_transform_preserves_rigid_rotation_and_translation() {
        let root_two = std::f64::consts::FRAC_1_SQRT_2;
        let matrix = [
            [0.0, -1.0, 0.0, 10.0],
            [1.0, 0.0, 0.0, 20.0],
            [0.0, 0.0, 1.0, 30.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let transform = occurrence_transform(matrix, 0.001, UpAxis::Z).unwrap();
        assert_eq!(transform.position_m, [0.01, 0.02, 0.03]);
        assert!((transform.rotation_xyzw[2] - root_two).abs() < 1.0e-12);
        assert!((transform.rotation_xyzw[3] - root_two).abs() < 1.0e-12);
        assert_eq!(transform.scale, [1.0, 1.0, 1.0]);
    }

    #[cfg(feature = "step-import")]
    #[test]
    fn step_occurrence_transform_rejects_scale_shear_and_reflection() {
        let invalid_matrices = [
            [
                [2.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            [
                [1.0, 0.25, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            [
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        ];
        for matrix in invalid_matrices {
            assert!(matches!(
                occurrence_transform(matrix, 1.0, UpAxis::Z),
                Err(ImportError::InvalidModel(_))
            ));
        }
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
