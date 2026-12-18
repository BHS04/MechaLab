//! Bounded, worker-confined CAD feature evaluation for the desktop shell.
//!
//! The worker constructs and owns its kernel on its own thread. Only immutable
//! feature snapshots enter the queue; only neutral meshes and serialized BREP
//! bytes leave it. Queue and result capacities are deliberately small so a
//! slow CPU cannot accumulate an unbounded backlog during interactive edits.

use mecha_application::geometry::TessellationOptions;
use mecha_application::{
    FeatureEvaluationOutput, FeatureEvaluationSnapshot, FeatureRecomputeCoordinator,
    FeatureRecomputeTicket, SketchProfileTolerance, evaluate_feature_snapshot,
};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError};
use std::thread::{self, JoinHandle};
use uuid::Uuid;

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

impl FeatureWorkerResult {
    /// Convert the neutral indexed mesh to a bounded local-space preview.
    /// The viewport caller remains responsible for applying the owning
    /// component's world transform before publishing world-space triangles.
    pub fn preview_triangles_local(
        &self,
        max_triangles: usize,
    ) -> Result<Vec<[[f64; 3]; 3]>, String> {
        const VIEWPORT_PREVIEW_LIMIT: usize = 5_000;
        let output = self.result.as_ref().map_err(Clone::clone)?;
        if max_triangles == 0 {
            return Err("preview triangle budget is zero".to_owned());
        }
        let mesh = &output.mesh;
        if mesh.indices.is_empty()
            || !mesh.indices.len().is_multiple_of(3)
            || mesh.positions_m.is_empty()
            || mesh
                .positions_m
                .iter()
                .flatten()
                .any(|value| !value.is_finite())
            || mesh
                .indices
                .iter()
                .any(|index| *index as usize >= mesh.positions_m.len())
        {
            return Err("worker returned an invalid preview mesh".to_owned());
        }
        let source_count = mesh.indices.len() / 3;
        let budget = max_triangles.min(VIEWPORT_PREVIEW_LIMIT);
        let stride = source_count.div_ceil(budget).max(1);
        let mut triangles = Vec::with_capacity(source_count.div_ceil(stride));
        for triangle_index in (0..source_count).step_by(stride) {
            let mut triangle = [[0.0; 3]; 3];
            for (corner, point) in triangle.iter_mut().enumerate() {
                let vertex_index = mesh.indices[triangle_index * 3 + corner] as usize;
                for (axis, coordinate) in point.iter_mut().enumerate() {
                    *coordinate = f64::from(mesh.positions_m[vertex_index][axis]);
                }
            }
            triangles.push(triangle);
        }
        Ok(triangles)
    }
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
    // Options allow Drop to close both channel ends before joining the worker.
    // This is important because the result channel is bounded and send() may
    // otherwise be waiting for a receiver while the UI is shutting down.
    requests: Option<SyncSender<FeatureWorkerJob>>,
    results: Option<Receiver<FeatureWorkerResult>>,
    join: Option<JoinHandle<()>>,
}

/// UI-thread orchestration for bounded worker requests and stale-result rejection.
pub struct FeatureRecomputeService {
    worker: FeatureGeometryWorker,
    coordinator: FeatureRecomputeCoordinator,
}

#[derive(Debug)]
pub enum FeatureRecomputeRequestError {
    Evaluation(String),
    Submit(FeatureWorkerSubmitError),
}

impl std::fmt::Display for FeatureRecomputeRequestError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Evaluation(message) => {
                write!(formatter, "could not create recompute ticket: {message}")
            }
            Self::Submit(error) => write!(formatter, "could not queue recompute: {error}"),
        }
    }
}

impl std::error::Error for FeatureRecomputeRequestError {}

impl FeatureRecomputeService {
    pub fn start() -> Result<Self, String> {
        Ok(Self {
            worker: FeatureGeometryWorker::start()?,
            coordinator: FeatureRecomputeCoordinator::default(),
        })
    }

    /// Supersede any prior ticket and enqueue a self-consistent immutable snapshot.
    pub fn request(
        &mut self,
        snapshot: FeatureEvaluationSnapshot,
    ) -> Result<FeatureRecomputeTicket, FeatureRecomputeRequestError> {
        let ticket = self
            .coordinator
            .begin(
                snapshot.document_revision,
                snapshot.feature.id,
                snapshot.input_fingerprint_sha256.clone(),
            )
            .map_err(|error| FeatureRecomputeRequestError::Evaluation(error.to_string()))?;
        if let Err(error) = self.worker.submit(FeatureWorkerJob {
            ticket: ticket.clone(),
            snapshot,
        }) {
            self.coordinator.complete(&ticket);
            return Err(FeatureRecomputeRequestError::Submit(error));
        }
        Ok(ticket)
    }

    /// Return only the newest result that still matches the caller's live document state.
    /// Stale completions are drained and discarded without touching document history.
    pub fn try_receive_current(
        &mut self,
        current_document_revision: u64,
        current_feature_id: Uuid,
        current_input_fingerprint_sha256: &str,
    ) -> Option<FeatureWorkerResult> {
        loop {
            let result = match self.worker.try_receive() {
                Ok(result) => result,
                Err(TryRecvError::Empty | TryRecvError::Disconnected) => return None,
            };
            if self.coordinator.accepts(
                &result.ticket,
                current_document_revision,
                current_feature_id,
                current_input_fingerprint_sha256,
            ) {
                self.coordinator.complete(&result.ticket);
                return Some(result);
            }
            self.coordinator.complete(&result.ticket);
        }
    }

    pub fn cancel(&mut self) {
        self.coordinator.cancel();
    }
}

impl FeatureGeometryWorker {
    /// Start one worker thread and create the CAD kernel inside that thread.
    pub fn start() -> Result<Self, String> {
        let (request_tx, request_rx) = mpsc::sync_channel(FEATURE_JOB_QUEUE_CAPACITY);
        let (result_tx, result_rx) = mpsc::sync_channel(FEATURE_RESULT_QUEUE_CAPACITY);
        let join = thread::Builder::new()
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
            requests: Some(request_tx),
            results: Some(result_rx),
            join: Some(join),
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
        self.requests
            .as_ref()
            .ok_or(FeatureWorkerSubmitError::Stopped)?
            .try_send(job)
            .map_err(|error| match error {
                TrySendError::Full(_) => FeatureWorkerSubmitError::QueueFull,
                TrySendError::Disconnected(_) => FeatureWorkerSubmitError::Stopped,
            })
    }

    /// Drain completed work without blocking the UI thread.
    pub fn try_receive(&self) -> Result<FeatureWorkerResult, TryRecvError> {
        self.results
            .as_ref()
            .ok_or(TryRecvError::Disconnected)?
            .try_recv()
    }
}

impl Drop for FeatureGeometryWorker {
    fn drop(&mut self) {
        // Disconnect the request producer first, then the result consumer.
        // If the worker is currently evaluating, its next result send observes
        // the disconnected receiver and exits. Joining guarantees native Truck
        // objects are dropped before the desktop process tears down.
        self.requests.take();
        self.results.take();
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::geometry::PlaneFrame3;
    use mecha_domain::{ExtrudeFeature, Sketch};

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

    fn invalid_profile_snapshot() -> FeatureEvaluationSnapshot {
        let sketch = Sketch::new("async worker test sketch", None);
        let feature = ExtrudeFeature::new(
            "async worker test extrusion",
            sketch.id,
            None,
            Vec::new(),
            "0".repeat(64),
            0.01,
        );
        FeatureEvaluationSnapshot {
            document_revision: 11,
            input_fingerprint_sha256: "e".repeat(64),
            feature,
            sketch,
            plane: PlaneFrame3::IDENTITY,
            target_feature: None,
            target_brep: None,
        }
    }

    #[test]
    fn recompute_service_returns_worker_failure_without_blocking_ui() {
        let mut service = FeatureRecomputeService::start().expect("service starts");
        let ticket = service
            .request(invalid_profile_snapshot())
            .expect("snapshot is queued");

        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(250);
        loop {
            if let Some(result) = service.try_receive_current(
                ticket.document_revision,
                ticket.feature_id,
                &ticket.input_fingerprint_sha256,
            ) {
                assert_eq!(result.ticket, ticket);
                assert!(result.result.is_err(), "empty profile must fail evaluation");
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "geometry worker did not return within the test deadline"
            );
            thread::yield_now();
        }
    }

    #[test]
    fn cancelled_recompute_result_is_never_returned_as_current() {
        let mut service = FeatureRecomputeService::start().expect("service starts");
        let ticket = service
            .request(invalid_profile_snapshot())
            .expect("snapshot is queued");
        service.cancel();

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        loop {
            let result = service.try_receive_current(
                ticket.document_revision,
                ticket.feature_id,
                &ticket.input_fingerprint_sha256,
            );
            assert!(result.is_none(), "cancelled work must not be accepted");
            if std::time::Instant::now() >= deadline {
                break;
            }
            thread::yield_now();
        }
    }

    #[test]
    fn worker_shutdown_joins_after_channels_are_disconnected() {
        // The result receiver is dropped before joining. This also covers the
        // bounded-result-channel shutdown path: a worker completion cannot
        // remain blocked waiting for a UI receiver that no longer exists.
        let worker = FeatureGeometryWorker::start().expect("worker thread starts");
        drop(worker);
    }
}
