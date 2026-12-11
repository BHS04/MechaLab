//! MechaLab extension for receiving the XCAF definition/occurrence bridge.
//!
//! The Open CASCADE reader runs in the same killable helper process as the
//! existing tridi-step tessellator. The response is a bounded binary frame;
//! semantic validation belongs to the MechaLab import adapter.

use std::{
    fs,
    io::{self, Read},
    path::Path,
    process::{Child, Stdio},
    thread,
    time::{Duration, Instant},
};

use crate::{StepError, StepResult, helper};
use sha2::{Digest, Sha256};

const POLL: Duration = Duration::from_millis(200);
const TOTAL_TIMEOUT: Duration = Duration::from_secs(600);
const MAX_FRAME_BYTES: u64 = 1024 * 1024 * 1024;

#[cfg(feature = "test-fixtures")]
/// Generate a deterministic millimeter STEP/XCAF hierarchy fixture using the
/// same OCCT runtime and writer family as the production importer.
pub fn create_nested_assembly_test_fixture(path: &Path) -> StepResult<()> {
    create_nested_assembly_test_fixture_with_unit(path, 0.001)
}

#[cfg(feature = "test-fixtures")]
/// Generate a nested STEP/XCAF fixture whose source length unit is configured
/// by its meters-per-unit scale. Used to test non-millimeter conversions.
pub fn create_nested_assembly_test_fixture_with_unit(
    path: &Path,
    meters_per_unit: f64,
) -> StepResult<()> {
    if !meters_per_unit.is_finite() || meters_per_unit <= 0.0 {
        return Err(StepError::Failed {
            message: "invalid XCAF fixture unit scale".to_owned(),
        });
    }
    let mut command = helper::command().map_err(StepError::Helper)?;
    command
        .arg("--write-xcaf-test-fixture")
        .arg(path)
        .arg(format!("{meters_per_unit:.17}"))
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::piped());
    let output = helper::retry_busy(|| command.output()).map_err(StepError::Spawn)?;
    if output.status.success() {
        return Ok(());
    }
    Err(StepError::Failed {
        message: if output.stderr.is_empty() {
            format!("STEP/XCAF test fixture writer failed ({})", output.status)
        } else {
            String::from_utf8_lossy(&output.stderr).trim().to_owned()
        },
    })
}

fn source_digest(path: &Path) -> StepResult<String> {
    let mut file = fs::File::open(path).map_err(StepError::Read)?;
    let mut hasher = Sha256::new();
    let mut buffer = [0_u8; 64 * 1024];
    loop {
        let count = file.read(&mut buffer).map_err(StepError::Read)?;
        if count == 0 {
            break;
        }
        hasher.update(&buffer[..count]);
    }
    let digest = hasher.finalize();
    let mut output = String::with_capacity(64);
    for byte in digest {
        use std::fmt::Write as _;
        let _ = write!(output, "{byte:02x}");
    }
    Ok(output)
}

struct Reaped(Child);

impl Drop for Reaped {
    fn drop(&mut self) {
        if self.0.try_wait().ok().flatten().is_none() {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
}

/// Runs the XCAF extraction mode and returns its complete versioned frame.
///
/// The source digest is passed to the helper and is checked again by the
/// MechaLab decoder against the original bytes. The helper process is killed
/// on cancellation, timeout or an oversized frame.
pub fn load_xcaf_bundle(
    path: &Path,
    source_sha256: &str,
    stop: &dyn Fn() -> bool,
) -> StepResult<Vec<u8>> {
    fs::File::open(path).map_err(StepError::Read)?;
    if source_sha256.len() != 64 || !source_sha256.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(StepError::Failed {
            message: "invalid source SHA-256 supplied to STEP/XCAF helper".to_owned(),
        });
    }
    if !source_digest(path)?.eq_ignore_ascii_case(source_sha256) {
        return Err(StepError::Failed {
            message: "STEP source changed before XCAF helper execution".to_owned(),
        });
    }

    let mut command = helper::command().map_err(StepError::Helper)?;
    command
        .arg(path)
        .arg("--xcaf")
        .arg(source_sha256)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());

    let child = helper::retry_busy(|| command.spawn()).map_err(StepError::Spawn)?;
    let mut child = Reaped(child);
    let mut stdout =
        child.0.stdout.take().ok_or_else(|| {
            StepError::Spawn(io::Error::other("STEP/XCAF helper has no stdout pipe"))
        })?;
    let mut stderr =
        child.0.stderr.take().ok_or_else(|| {
            StepError::Spawn(io::Error::other("STEP/XCAF helper has no stderr pipe"))
        })?;

    let output_reader = thread::spawn(move || {
        let mut bytes = Vec::new();
        let mut buffer = [0_u8; 64 * 1024];
        let mut exceeded_limit = false;
        loop {
            let count = stdout.read(&mut buffer)?;
            if count == 0 {
                break;
            }
            if exceeded_limit {
                continue;
            }
            let next_length = bytes
                .len()
                .checked_add(count)
                .ok_or_else(|| io::Error::other("STEP/XCAF helper output length overflow"))?;
            if u64::try_from(next_length).unwrap_or(u64::MAX) > MAX_FRAME_BYTES {
                bytes.clear();
                exceeded_limit = true;
            } else {
                bytes.extend_from_slice(&buffer[..count]);
            }
        }
        if exceeded_limit {
            return Err(io::Error::other("STEP/XCAF helper output exceeds 1 GiB"));
        }
        Ok(bytes)
    });
    let error_reader = thread::spawn(move || {
        let mut message = String::new();
        let _ = stderr.read_to_string(&mut message);
        message
    });

    let started = Instant::now();
    let status = loop {
        if stop() {
            let _ = child.0.kill();
            let _ = child.0.wait();
            let _ = output_reader.join();
            let _ = error_reader.join();
            return Err(StepError::Cancelled);
        }
        if started.elapsed() >= TOTAL_TIMEOUT {
            let _ = child.0.kill();
            let _ = child.0.wait();
            let _ = output_reader.join();
            let _ = error_reader.join();
            return Err(StepError::Timeout {
                secs: TOTAL_TIMEOUT.as_secs(),
            });
        }
        match child.0.try_wait().map_err(StepError::Spawn)? {
            Some(status) => break status,
            None => thread::sleep(POLL),
        }
    };

    let stderr_message = error_reader
        .join()
        .unwrap_or_else(|_| "STEP/XCAF helper stderr reader panicked".to_owned());
    let frame = output_reader
        .join()
        .map_err(|_| StepError::Failed {
            message: "STEP/XCAF helper stdout reader panicked".to_owned(),
        })?
        .map_err(StepError::Read)?;

    if !source_digest(path)?.eq_ignore_ascii_case(source_sha256) {
        return Err(StepError::Failed {
            message: "STEP source changed while XCAF helper was running".to_owned(),
        });
    }

    match status.code() {
        Some(0) => Ok(frame),
        Some(1) => Err(StepError::NotStep),
        Some(2) => Err(StepError::NoSolid),
        _ => Err(StepError::Failed {
            message: if stderr_message.trim().is_empty() {
                format!("STEP/XCAF helper failed ({status})")
            } else {
                stderr_message.trim().to_owned()
            },
        }),
    }
}
