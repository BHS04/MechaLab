//! Bounded, worker-confined CAD feature evaluation for the desktop shell.
//!
//! The worker constructs and owns its kernel on its own thread. Only immutable
//! feature snapshots enter the queue; only neutral meshes and serialized BREP
//! bytes leave it. Queue and result capacities are deliberately small so a
//! slow CPU cannot accumulate an unbounded backlog during interactive edits.

use mecha_application::geometry::TessellationOptions;
use mecha_application::{
    FeatureEvaluationOutput, FeatureEvaluationSnapshot, FeatureRecomputeTicket,
    SketchProfileTolerance, evaluate_feature_snapshot,
};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError};
use std::thread;

const FEATURE_JOB_QUEUE_CAPACITY: usize = 1;
const FEATURE_RESULT_QUEUE_CAPACITY: usize = 1;
const FEATURE_MAX_TRIANGLES: u64 = 100_000;

#[derive(Clone, Debug)]
pub struct FeatureWorkerJob {
    pub ticket: FeatureRecomputeTicket,
    pub snapshot: FeatureEvaluationSnapshot,
}

#[derive(Debug)]
pub struct FeatureWorkerResult {
    pub ticket: FeatureRecomputeTicket,
    pub result: Result<FeatureEvaluationOutput, String>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FeatureWorkerSubmitError {
    QueueFull,
    Stopped,
    TicketMismatch,
}

impl std::fmt::Display for FeatureWorkerSubmitError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::QueueFull => formatter.write_str("geometry worker queue is full"),
            Self::Stopped => formatter.write_str("geometry worker has stopped"),
            Self::TicketMismatch => {
                formatter.write_str("worker ticket does not match its feature snapshot")
            }
        }
    }
}

impl std::error::Error for FeatureWorkerSubmitError {}

/// One persistent geometry worker. It never receives references to UI or
/// document state, and it never publishes document mutations.
pub struct FeatureGeometryWorker {
    requests: SyncSender<FeatureWorkerJob>,
    results: Receiver<FeatureWorkerResult>,
}

impl FeatureGeometryWorker {
    /// Start one worker thread and create the CAD kernel inside that thread.
    pub fn start() -> Result<Self, String> {
        let (request_tx, request_rx) = mpsc::sync_channel(FEATURE_JOB_QUEUE_CAPACITY);
        let (result_tx, result_rx) = mpsc::sync_channel(FEATURE_RESULT_QUEUE_CAPACITY);
        thread::Builder::new()
            .name("mechalab-geometry-worker".to_owned())
            .spawn(move || {
                // Native topology is born, used, and dropped on this thread.
                let kernel = mecha_application::TruckKernel::new();
                let profile_tolerance = SketchProfileTolerance::default();
                let tessellation = TessellationOptions {
                    chordal_deviation_m: 5.0e-4,
                    angular_deflection_rad: 0.35,
                    max_triangles: FEATURE_MAX_TRIANGLES,
                };

                while let Ok(job) = request_rx.recv() {
                    let ticket = job.ticket;
                    let result = evaluate_feature_snapshot(
                        &kernel,
                        job.snapshot,
                        profile_tolerance,
                        tessellation,
                    )
                    .map_err(|error| error.to_string());
                    if result_tx
                        .send(FeatureWorkerResult { ticket, result })
                        .is_err()
                    {
                        break;
                    }
                }
            })
            .map_err(|error| format!("could not start geometry worker: {error}"))?;

        Ok(Self {
            requests: request_tx,
            results: result_rx,
        })
    }

    /// Queue one immutable evaluation request without blocking the UI thread.
    pub fn submit(&self, job: FeatureWorkerJob) -> Result<(), FeatureWorkerSubmitError> {
        if job.ticket.document_revision != job.snapshot.document_revision
            || job.ticket.feature_id != job.snapshot.feature.id
            || job.ticket.input_fingerprint_sha256 != job.snapshot.input_fingerprint_sha256
        {
            return Err(FeatureWorkerSubmitError::TicketMismatch);
        }
        self.requests.try_send(job).map_err(|error| match error {
            TrySendError::Full(_) => FeatureWorkerSubmitError::QueueFull,
            TrySendError::Disconnected(_) => FeatureWorkerSubmitError::Stopped,
        })
    }

    /// Drain completed work without blocking the UI thread.
    pub fn try_receive(&self) -> Result<FeatureWorkerResult, TryRecvError> {
        self.results.try_recv()
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::geometry::PlaneFrame3;
    use mecha_domain::{ExtrudeFeature, Sketch};
    use uuid::Uuid;

    fn mismatched_job() -> FeatureWorkerJob {
        let sketch = Sketch::new("worker test sketch", None);
        let feature = ExtrudeFeature::new(
            "worker test extrusion",
            sketch.id,
            None,
            Vec::new(),
            "0".repeat(64),
            0.01,
        );
        let snapshot = FeatureEvaluationSnapshot {
            document_revision: 7,
            input_fingerprint_sha256: "a".repeat(64),
            feature: feature.clone(),
            sketch,
            plane: PlaneFrame3::IDENTITY,
            target_feature: None,
            target_brep: None,
        };
        FeatureWorkerJob {
            ticket: FeatureRecomputeTicket {
                generation: 1,
                document_revision: 7,
                feature_id: Uuid::new_v4(),
                input_fingerprint_sha256: "a".repeat(64),
            },
            snapshot,
        }
    }

    #[test]
    fn rejects_ticket_that_does_not_match_snapshot_before_queueing() {
        let worker = FeatureGeometryWorker::start().expect("worker thread starts");
        assert_eq!(
            worker.submit(mismatched_job()),
            Err(FeatureWorkerSubmitError::TicketMismatch)
        );
    }
}
