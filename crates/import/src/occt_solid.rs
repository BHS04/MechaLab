//! Opt-in, kernel-backed polygonal prism construction through Open CASCADE.
//!
//! This is an early solid-kernel proof of concept. It accepts one outer polygon
//! and zero or more inner polygonal wires, builds a planar B-rep face, extrudes
//! it, validates the resulting solid, and returns the native BREP bytes.
//! It does not yet persist a parametric feature or provide a viewport mesh.

use serde::Deserialize;
use std::{
    fs::{self, OpenOptions},
    io::Write,
    path::{Path, PathBuf},
    time::Duration,
};
use thiserror::Error;
use uuid::Uuid;

use crate::{
    sha256_hex,
    step_xcaf_protocol::{StepXcafProcessError, run_cad_prism_helper_command},
};

const REQUEST_MAGIC: &[u8; 8] = b"MLPRSM01";
const REQUEST_VERSION: u32 = 1;
const MAX_REQUEST_BYTES: usize = 2 * 1024 * 1024;
const MAX_POINTS_PER_LOOP: usize = 4_096;
const MAX_TOTAL_POINTS: usize = 16_384;
const MAX_HOLES: usize = 1_024;
const MAX_BREP_BYTES: u64 = 128 * 1024 * 1024;
const MAX_REPORT_BYTES: usize = 64 * 1024;
const MAX_COORDINATE_M: f64 = 1.0e6;
const MIN_EDGE_LENGTH_M: f64 = 1.0e-9;
const MIN_EXTRUSION_HEIGHT_M: f64 = 1.0e-7;
const MIN_PROFILE_AREA_M2: f64 = 1.0e-16;
const KERNEL_TOLERANCE_M: f64 = 1.0e-6;

/// A single polygonal region to extrude. The outer boundary is automatically
/// normalized counter-clockwise and holes clockwise before being sent to OCCT.
///
/// Input loops must already have passed MechaLab sketch-topology validation.
/// The kernel independently validates the constructed face and solid.
#[derive(Clone, Debug, PartialEq)]
pub struct OcctPrismRequest {
    pub outer_boundary_m: Vec<[f64; 2]>,
    pub hole_boundaries_m: Vec<Vec<[f64; 2]>>,
    pub height_m: f64,
}

/// Kernel-backed result. `brep_bytes` are native OCCT BREP serialization,
/// not the viewport mesh or a tessellated approximation.
#[derive(Clone, Debug, PartialEq)]
pub struct OcctPrismResult {
    pub brep_bytes: Vec<u8>,
    pub brep_sha256: String,
    pub occt_version: String,
    pub solid_count: usize,
    pub face_count: usize,
    pub volume_m3: f64,
    pub bounds_min_m: [f64; 3],
    pub bounds_max_m: [f64; 3],
}

/// Errors from input validation, native helper execution, or BREP verification.
#[derive(Debug, Error)]
pub enum OcctPrismError {
    #[error("invalid OCCT prism request: {0}")]
    InvalidRequest(String),
    #[error("native OCCT helper failed: {0}")]
    Helper(#[from] StepXcafProcessError),
    #[error("temporary CAD-kernel workspace failed at {path}: {message}")]
    Workspace { path: String, message: String },
    #[error("native OCCT helper returned an invalid report: {0}")]
    InvalidReport(String),
    #[error("native OCCT BREP output is missing, empty, or exceeds the size limit")]
    InvalidBrepOutput,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct OcctPrismReport {
    protocol_version: u32,
    occt_version: String,
    shape_valid: bool,
    solid_count: usize,
    face_count: usize,
    volume_m3: f64,
    bounds_min_m: [f64; 3],
    bounds_max_m: [f64; 3],
}

struct TemporaryWorkspace {
    path: PathBuf,
}

impl TemporaryWorkspace {
    fn create() -> Result<Self, OcctPrismError> {
        let path = std::env::temp_dir().join(format!("mechalab-occt-prism-{}", Uuid::new_v4()));
        fs::create_dir(&path).map_err(|error| OcctPrismError::Workspace {
            path: path.display().to_string(),
            message: error.to_string(),
        })?;

        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            fs::set_permissions(&path, fs::Permissions::from_mode(0o700)).map_err(|error| {
                let _ = fs::remove_dir_all(&path);
                OcctPrismError::Workspace {
                    path: path.display().to_string(),
                    message: error.to_string(),
                }
            })?;
        }

        Ok(Self { path })
    }

    fn file(&self, name: &str) -> PathBuf {
        self.path.join(name)
    }
}

impl Drop for TemporaryWorkspace {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn signed_area_m2(points: &[[f64; 2]]) -> f64 {
    let mut twice_area = 0.0;
    for index in 0..points.len() {
        let first = points[index];
        let second = points[(index + 1) % points.len()];
        twice_area += first[0] * second[1] - second[0] * first[1];
    }
    twice_area * 0.5
}

fn normalize_loop(
    points: &[[f64; 2]],
    should_be_counter_clockwise: bool,
    total_points: &mut usize,
) -> Result<(Vec<[f64; 2]>, f64), OcctPrismError> {
    if points.len() < 3 || points.len() > MAX_POINTS_PER_LOOP {
        return Err(OcctPrismError::InvalidRequest(format!(
            "each polygon loop must contain between 3 and {MAX_POINTS_PER_LOOP} vertices"
        )));
    }
    *total_points = total_points.saturating_add(points.len());
    if *total_points > MAX_TOTAL_POINTS {
        return Err(OcctPrismError::InvalidRequest(format!(
            "profile exceeds the {MAX_TOTAL_POINTS}-vertex limit"
        )));
    }

    if points
        .iter()
        .flatten()
        .any(|coordinate| !coordinate.is_finite() || coordinate.abs() > MAX_COORDINATE_M)
    {
        return Err(OcctPrismError::InvalidRequest(
            "profile coordinates must be finite and within the supported modelling envelope"
                .to_owned(),
        ));
    }

    let area = signed_area_m2(points);
    if !area.is_finite() || area.abs() <= MIN_PROFILE_AREA_M2 {
        return Err(OcctPrismError::InvalidRequest(
            "profile loop has zero or numerically negligible area".to_owned(),
        ));
    }

    for index in 0..points.len() {
        let first = points[index];
        let second = points[(index + 1) % points.len()];
        if (first[0] - second[0]).hypot(first[1] - second[1]) <= MIN_EDGE_LENGTH_M {
            return Err(OcctPrismError::InvalidRequest(
                "profile loop contains a zero-length or repeated consecutive edge".to_owned(),
            ));
        }
    }

    let mut normalized = points.to_vec();
    if (area > 0.0) != should_be_counter_clockwise {
        normalized.reverse();
    }
    Ok((normalized, area.abs()))
}

fn encode_request(request: &OcctPrismRequest) -> Result<(Vec<u8>, f64), OcctPrismError> {
    if !request.height_m.is_finite()
        || request.height_m <= MIN_EXTRUSION_HEIGHT_M
        || request.height_m > MAX_COORDINATE_M
    {
        return Err(OcctPrismError::InvalidRequest(
            "extrusion height must be finite, positive, and inside the modelling envelope"
                .to_owned(),
        ));
    }
    if request.hole_boundaries_m.len() > MAX_HOLES {
        return Err(OcctPrismError::InvalidRequest(format!(
            "profile exceeds the {MAX_HOLES}-hole limit"
        )));
    }

    let mut total_points = 0;
    let (outer, outer_area) = normalize_loop(&request.outer_boundary_m, true, &mut total_points)?;
    let mut holes = Vec::with_capacity(request.hole_boundaries_m.len());
    let mut hole_area = 0.0;
    for hole in &request.hole_boundaries_m {
        let (normalized, area) = normalize_loop(hole, false, &mut total_points)?;
        hole_area += area;
        holes.push(normalized);
    }
    let net_area = outer_area - hole_area;
    if !net_area.is_finite() || net_area <= MIN_PROFILE_AREA_M2 {
        return Err(OcctPrismError::InvalidRequest(
            "hole areas must leave a positive material region".to_owned(),
        ));
    }

    let mut bytes = Vec::with_capacity(24 + total_points * 16);
    bytes.extend_from_slice(REQUEST_MAGIC);
    bytes.extend_from_slice(&REQUEST_VERSION.to_le_bytes());
    bytes.extend_from_slice(&request.height_m.to_le_bytes());
    bytes.extend_from_slice(&(holes.len() as u32).to_le_bytes());

    let mut write_loop = |points: &[[f64; 2]]| {
        bytes.extend_from_slice(&(points.len() as u32).to_le_bytes());
        for point in points {
            bytes.extend_from_slice(&point[0].to_le_bytes());
            bytes.extend_from_slice(&point[1].to_le_bytes());
        }
    };
    write_loop(&outer);
    for hole in &holes {
        write_loop(hole);
    }

    if bytes.len() > MAX_REQUEST_BYTES {
        return Err(OcctPrismError::InvalidRequest(
            "encoded profile request exceeds the native request-size limit".to_owned(),
        ));
    }
    Ok((bytes, net_area * request.height_m))
}

fn write_request(path: &Path, bytes: &[u8]) -> Result<(), OcctPrismError> {
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|error| OcctPrismError::Workspace {
            path: path.display().to_string(),
            message: error.to_string(),
        })?;
    file.write_all(bytes)
        .and_then(|()| file.sync_all())
        .map_err(|error| OcctPrismError::Workspace {
            path: path.display().to_string(),
            message: error.to_string(),
        })
}

/// Build and validate a native OCCT prism. The source request is staged in a
/// private temporary directory, and the helper is supervised with a timeout,
/// process-group termination, bounded stdout/stderr, and an isolated environment.
pub fn create_prism_with_occt(
    request: &OcctPrismRequest,
    timeout: Duration,
) -> Result<OcctPrismResult, OcctPrismError> {
    if timeout.is_zero() {
        return Err(OcctPrismError::InvalidRequest(
            "native helper timeout must be greater than zero".to_owned(),
        ));
    }

    let (request_bytes, expected_volume_m3) = encode_request(request)?;
    let workspace = TemporaryWorkspace::create()?;
    let request_path = workspace.file("profile.request");
    let brep_path = workspace.file("result.brep");
    write_request(&request_path, &request_bytes)?;

    let executable = Path::new(env!("MECHALAB_STEP_XCAF_HELPER"));
    let report_bytes = run_cad_prism_helper_command(
        executable,
        &request_path,
        &brep_path,
        timeout,
        MAX_REPORT_BYTES,
    )?;
    let report: OcctPrismReport = serde_json::from_slice(&report_bytes)
        .map_err(|error| OcctPrismError::InvalidReport(error.to_string()))?;

    let metadata = fs::metadata(&brep_path).map_err(|_| OcctPrismError::InvalidBrepOutput)?;
    if metadata.len() == 0 || metadata.len() > MAX_BREP_BYTES {
        return Err(OcctPrismError::InvalidBrepOutput);
    }
    let brep_bytes = fs::read(&brep_path).map_err(|_| OcctPrismError::InvalidBrepOutput)?;
    if brep_bytes.is_empty() || brep_bytes.len() as u64 != metadata.len() {
        return Err(OcctPrismError::InvalidBrepOutput);
    }

    if report.protocol_version != REQUEST_VERSION
        || report.occt_version.trim().is_empty()
        || !report.shape_valid
        || report.solid_count != 1
        || report.face_count < 6
        || !report.volume_m3.is_finite()
        || report.volume_m3 <= 0.0
        || report.bounds_min_m.iter().any(|value| !value.is_finite())
        || report.bounds_max_m.iter().any(|value| !value.is_finite())
        || (0..3).any(|axis| report.bounds_min_m[axis] >= report.bounds_max_m[axis])
    {
        return Err(OcctPrismError::InvalidReport(
            "OCCT did not return one valid, bounded solid with positive volume".to_owned(),
        ));
    }

    let volume_tolerance = (expected_volume_m3.abs() * 1.0e-7).max(1.0e-12);
    if (report.volume_m3 - expected_volume_m3).abs() > volume_tolerance {
        return Err(OcctPrismError::InvalidReport(format!(
            "kernel volume {:.12} m³ does not match polygonal profile volume {:.12} m³",
            report.volume_m3, expected_volume_m3
        )));
    }
    if report.bounds_min_m[2].abs() > KERNEL_TOLERANCE_M
        || (report.bounds_max_m[2] - request.height_m).abs() > KERNEL_TOLERANCE_M
    {
        return Err(OcctPrismError::InvalidReport(
            "kernel extrusion bounds do not match the requested height".to_owned(),
        ));
    }

    Ok(OcctPrismResult {
        brep_sha256: sha256_hex(&brep_bytes),
        brep_bytes,
        occt_version: report.occt_version,
        solid_count: report.solid_count,
        face_count: report.face_count,
        volume_m3: report.volume_m3,
        bounds_min_m: report.bounds_min_m,
        bounds_max_m: report.bounds_max_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rectangle(minimum: [f64; 2], maximum: [f64; 2]) -> Vec<[f64; 2]> {
        [
            minimum,
            [maximum[0], minimum[1]],
            maximum,
            [minimum[0], maximum[1]],
        ]
        .to_vec()
    }

    #[test]
    fn rejects_invalid_dimensions_before_spawning_occt() {
        let request = OcctPrismRequest {
            outer_boundary_m: rectangle([0.0, 0.0], [2.0, 3.0]),
            hole_boundaries_m: Vec::new(),
            height_m: f64::NAN,
        };
        assert!(matches!(
            encode_request(&request),
            Err(OcctPrismError::InvalidRequest(_))
        ));
    }

    #[test]
    fn rejects_heights_below_the_occt_confusion_scale() {
        let request = OcctPrismRequest {
            outer_boundary_m: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
            hole_boundaries_m: Vec::new(),
            height_m: 5.0e-8,
        };
        assert!(matches!(
            encode_request(&request),
            Err(OcctPrismError::InvalidRequest(_))
        ));
    }

    #[test]
    fn rejects_holes_that_consume_all_profile_material() {
        let request = OcctPrismRequest {
            outer_boundary_m: rectangle([0.0, 0.0], [2.0, 2.0]),
            hole_boundaries_m: vec![rectangle([-1.0, -1.0], [3.0, 3.0])],
            height_m: 1.0,
        };
        assert!(matches!(
            encode_request(&request),
            Err(OcctPrismError::InvalidRequest(_))
        ));
    }

    #[test]
    fn bundled_native_helper_builds_a_valid_box_prism() {
        let result = create_prism_with_occt(
            &OcctPrismRequest {
                outer_boundary_m: rectangle([0.0, 0.0], [2.0, 3.0]),
                hole_boundaries_m: Vec::new(),
                height_m: 4.0,
            },
            Duration::from_secs(15),
        )
        .unwrap();

        assert_eq!(result.solid_count, 1);
        assert_eq!(result.face_count, 6);
        assert!((result.volume_m3 - 24.0).abs() < 1.0e-8);
        assert!(result.brep_bytes.len() > 128);
        assert_eq!(result.brep_sha256.len(), 64);
        assert!((result.bounds_max_m[2] - 4.0).abs() < KERNEL_TOLERANCE_M);
    }

    #[test]
    fn bundled_native_helper_preserves_a_rectangular_through_hole() {
        let result = create_prism_with_occt(
            &OcctPrismRequest {
                outer_boundary_m: rectangle([0.0, 0.0], [4.0, 4.0]),
                hole_boundaries_m: vec![rectangle([1.0, 1.0], [3.0, 3.0])],
                height_m: 3.0,
            },
            Duration::from_secs(15),
        )
        .unwrap();

        assert_eq!(result.solid_count, 1);
        assert!(result.face_count >= 10);
        assert!((result.volume_m3 - 36.0).abs() < 1.0e-8);
        assert!((result.bounds_max_m[2] - 3.0).abs() < KERNEL_TOLERANCE_M);
    }
}
