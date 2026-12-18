//! Bounded, worker-confined CAD feature evaluation for the desktop shell.
//!
//! The worker constructs and owns its kernel on its own thread. Only immutable
//! feature snapshots enter the queue; only neutral meshes and serialized BREP
//! bytes leave it. Queue and result capacities are deliberately small so a
//! slow CPU cannot accumulate an unbounded backlog during interactive edits.

use mecha_application::{
    FeatureEvaluationOutput, FeatureEvaluationSnapshot, FeatureRecomputeTicket,
    SketchProfileTolerance, evaluate_feature_snapshot,
};
use mecha_application::geometry::TessellationOptions;
use std::sync::mpsc::{
    self, Receiver, SyncSender, TryRecvError, TrySendError,
};
use std::thread::{self, JoinHandle};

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

#[derive(Debug, thiserror::Error)]
pub enum FeatureWorkerSubmitError {
    #[error("geometry worker is busy; its bounded job queue is full")]
    QueueFull,
    #[error("geometry worker has stopped")]
    Stopped,
}

/// One persistent geometry worker. It never receives references to UI or
/// document state, and it never publishes document mutations.
pub struct FeatureGeometryWorker {
    requests: SyncSender<FeatureWorkerJob>,
    results: Receiver<FeatureWorkerResult>,
    thread: Option<JoinHandle<()>>,
}

impl FeatureGeometryWorker {
    /// Start one worker thread and create the CAD kernel inside that thread.
    pub fn start() -> Result<Self, String> {
        let (request_tx, request_rx) = mpsc::sync_channel(FEATURE_JOB_QUEUE_CAPACITY);
        let (result_tx, result_rx) = mpsc::sync_channel(FEATURE_RESULT_QUEUE_CAPACITY);
        let worker_thread = thread::Builder::new()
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
                    if result_tx.send(FeatureWorkerResult { ticket, result }).is_err() {
                        break;
                    }
                }
            })
            .map_err(|error| format!("could not start geometry worker: {error}"))?;

        Ok(Self {
            requests: request_tx,
            results: result_rx,
            thread: Some(worker_thread),
        })
    }

    /// Queue one immutable evaluation request without blocking the UI thread.
    pub fn submit(&self, job: FeatureWorkerJob) -> Result<(), FeatureWorkerSubmitError> {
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

impl Drop for FeatureGeometryWorker {
    fn drop(&mut self) {
        // Dropping the final request sender wakes the worker's blocking recv.
        // Do not join here: application shutdown must not block the UI thread
        // on a potentially expensive native-kernel operation.
        self.requests = {
            let (replacement, _receiver) = mpsc::sync_channel(0);
            replacement
        };
        self.thread.take();
    }
}
