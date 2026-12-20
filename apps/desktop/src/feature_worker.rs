//! Bounded, worker-confined CAD feature evaluation for the desktop shell.
//!
//! The worker constructs and owns its kernel on its own thread. Only immutable
//! feature snapshots enter the queue; only neutral meshes and serialized BREP
//! bytes leave it. Queue and result capacities are deliberately small so a
//! slow CPU cannot accumulate an unbounded backlog during interactive edits.

use mecha_application::geometry::{GeometryKernel, SerializedShape, TessellationOptions};
use mecha_application::sketch_placement::resolve_sketch_plane;
use mecha_application::{
    DocumentSession, FeatureEvaluationOutput, FeatureEvaluationPlan, FeatureEvaluationSnapshot,
    FeatureFingerprintContext, FeatureRecomputeCoordinator, FeatureRecomputeTicket,
    SketchProfileTolerance, StagedFeatureResult, compute_feature_fingerprint,
    evaluate_feature_snapshot, publish_feature_results,
};
use mecha_domain::{ExtrudeOperation, ProjectDocument};
use std::collections::{HashMap, HashSet};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError};
use std::thread;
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
    /// Convert a successful worker result into staged content-addressed
    /// mesh/BREP objects and generated-asset publication metadata.
    pub fn stage_persistent(
        self,
        name: impl Into<String>,
    ) -> Result<mecha_application::StagedFeatureResult, String> {
        let output = self.result?;
        mecha_application::stage_feature_evaluation_output(output, name)
    }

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
    requests: SyncSender<FeatureWorkerJob>,
    results: Receiver<FeatureWorkerResult>,
}

/// Worker completion after validation and content-addressed sidecar staging.
pub struct StagedFeatureWorkerResult {
    pub ticket: FeatureRecomputeTicket,
    pub staged: mecha_application::StagedFeatureResult,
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
                Err(TryRecvError::Empty) => return None,
                Err(TryRecvError::Disconnected) => {
                    let ticket = self.coordinator.active_ticket()?.clone();
                    self.coordinator.cancel();
                    return Some(FeatureWorkerResult {
                        ticket,
                        result: Err("Geometry worker stopped".to_owned()),
                    });
                }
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

    /// Drain only a completion matching the live revision, feature, and
    /// fingerprint, then stage its neutral mesh and native BREP bytes.
    pub fn try_receive_staged_current(
        &mut self,
        current_document_revision: u64,
        current_feature_id: Uuid,
        current_input_fingerprint_sha256: &str,
        name: impl Into<String>,
    ) -> Option<Result<StagedFeatureWorkerResult, String>> {
        self.try_receive_current(
            current_document_revision,
            current_feature_id,
            current_input_fingerprint_sha256,
        )
        .map(|result| {
            let ticket = result.ticket.clone();
            result
                .stage_persistent(name)
                .map(|staged| StagedFeatureWorkerResult { ticket, staged })
        })
    }

    pub fn cancel(&mut self) {
        self.coordinator.cancel();
    }
}

/// A single revision owns the entire result set. Only staged, regenerated
/// native solids can become cutter targets. No imported mesh is substituted.
pub struct FeatureBatch {
    session_id: Uuid,
    revision: u64,
    order: Vec<Uuid>,
    inputs: ProjectDocument,
    staged: Vec<StagedFeatureResult>,
    bytes: usize,
    ticket: FeatureRecomputeTicket,
}

impl FeatureBatch {
    pub fn start(
        session: &DocumentSession,
        selected: Uuid,
        service: &mut FeatureRecomputeService,
    ) -> Result<Self, String> {
        let document = session.document();
        let plan = FeatureEvaluationPlan::build(&document.extrude_features)
            .map_err(|error| error.to_string())?;
        let features: HashMap<_, _> = document
            .extrude_features
            .iter()
            .map(|feature| (feature.id, feature))
            .collect();
        let mut roots = HashMap::new();
        for &id in &plan.ordered_feature_ids {
            let root = match features[&id].operation {
                ExtrudeOperation::NewSolid => id,
                ExtrudeOperation::Pocket { target_feature_id } => roots[&target_feature_id],
            };
            roots.insert(id, root);
        }
        let root = *roots.get(&selected).ok_or("Feature was removed")?;
        let order: Vec<_> = plan
            .ordered_feature_ids
            .into_iter()
            .filter(|id| roots[id] == root)
            .collect();
        if order.len() > 64 {
            return Err("Recompute is limited to 64 connected features".to_owned());
        }
        if order.len() > 1 {
            if !cfg!(feature = "truck-boolean") {
                return Err("Enable truck-boolean to evaluate Pocket features".to_owned());
            }
            // A placed component is an occurrence, not a unique cutter space.
            // Do not guess which transformed instance the user intended.
            let assets: HashSet<_> = order
                .iter()
                .filter_map(|id| features[id].result_geometry_asset_id)
                .collect();
            for part in &document.components {
                if part
                    .geometry_asset_id
                    .is_some_and(|id| assets.contains(&id))
                    && (part.parent_component_id.is_some()
                        || part.transform != mecha_domain::Transform::identity())
                {
                    return Err("Pocket requires untransformed result components".to_owned());
                }
            }
        }

        // Copy only feature definitions and their source profiles. The live
        // session supplies placement and remains untouched until publication.
        let mut inputs = ProjectDocument::new("Evaluation inputs");
        let mut sketches = HashSet::new();
        for id in &order {
            let feature = features[id];
            inputs.extrude_features.push(feature.clone());
            sketches.insert(feature.source_sketch_id);
        }
        inputs.sketches.extend(
            document
                .sketches
                .iter()
                .filter(|item| sketches.contains(&item.id))
                .cloned(),
        );
        let revision = session.revision();
        let snapshot = make_snapshot(document, &inputs, &[], revision, root)?;
        let ticket = service.request(snapshot).map_err(|e| e.to_string())?;
        Ok(Self {
            session_id: session.session_id(),
            revision,
            order,
            inputs,
            staged: Vec::new(),
            bytes: 0,
            ticket,
        })
    }

    /// Advance at most one bounded worker job per UI poll.
    pub fn poll(
        &mut self,
        session: &DocumentSession,
        service: &mut FeatureRecomputeService,
    ) -> Result<bool, String> {
        if session.session_id() != self.session_id || session.revision() != self.revision {
            service.cancel();
            return Err("Document changed during recomputation".to_owned());
        }
        let id = self.ticket.feature_id;
        let Some(result) =
            service.try_receive_current(self.revision, id, &self.ticket.input_fingerprint_sha256)
        else {
            return Ok(false);
        };
        let feature = &mut self.inputs.extrude_features[self.staged.len()];
        let staged = result.stage_persistent(feature.name.clone())?;
        let item = &staged.publication;
        if staged.document_revision != self.revision
            || item.feature.id != id
            || item.feature.input_fingerprint_sha256.as_ref()
                != Some(&self.ticket.input_fingerprint_sha256)
        {
            return Err("Worker returned a stale feature result".to_owned());
        }
        for object in &staged.objects {
            self.bytes = self.bytes.saturating_add(object.bytes.len());
        }
        if self.bytes > 128 * 1024 * 1024 {
            return Err("Staged geometry exceeds the 128 MiB batch limit".to_owned());
        }
        feature.clone_from(&item.feature);
        self.inputs
            .generated_geometry_assets
            .push(item.asset.clone());
        self.staged.push(staged);
        let Some(&next) = self.order.get(self.staged.len()) else {
            return Ok(true);
        };
        let snapshot = make_snapshot(
            session.document(),
            &self.inputs,
            &self.staged,
            self.revision,
            next,
        )?;
        self.ticket = service.request(snapshot).map_err(|e| e.to_string())?;
        Ok(false)
    }

    pub fn publish(
        self,
        session: &mut DocumentSession,
    ) -> Result<(Uuid, Vec<mecha_project::AssetObject>), String> {
        if session.session_id() != self.session_id || self.staged.len() != self.order.len() {
            return Err("Incomplete or obsolete feature batch".to_owned());
        }
        let mut publications = Vec::new();
        let mut objects = Vec::new();
        for staged in self.staged {
            publications.push(staged.publication);
            objects.extend(staged.objects);
        }
        let asset = publications.last().ok_or("Empty feature batch")?.asset.id;
        publish_feature_results(session, self.revision, publications)
            .map_err(|error| error.to_string())?;
        Ok((asset, objects))
    }
}

fn make_snapshot(
    document: &ProjectDocument,
    inputs: &ProjectDocument,
    staged: &[StagedFeatureResult],
    revision: u64,
    id: Uuid,
) -> Result<FeatureEvaluationSnapshot, String> {
    let feature = &inputs.extrude_features[staged.len()];
    let sketch = inputs
        .sketches
        .iter()
        .find(|item| item.id == feature.source_sketch_id)
        .ok_or("Missing source sketch")?;
    let plane = resolve_sketch_plane(document, sketch.reference_frame_id)
        .map_err(|error| error.to_string())?;
    let kernel = mecha_application::TruckKernel::new();
    let context = FeatureFingerprintContext {
        plane,
        kernel: kernel.descriptor(),
        brep_format: "truck-solid-json-v1",
        linear_tolerance_m: SketchProfileTolerance::default().linear_m,
    };
    let fingerprint =
        compute_feature_fingerprint(inputs, id, context).map_err(|error| error.to_string())?;
    let mut snapshot = FeatureEvaluationSnapshot {
        document_revision: revision,
        input_fingerprint_sha256: fingerprint,
        feature: feature.clone(),
        sketch: sketch.clone(),
        plane,
        target_feature: None,
        target_brep: None,
    };
    if let ExtrudeOperation::Pocket { target_feature_id } = feature.operation {
        let target = staged
            .iter()
            .find(|item| item.publication.feature.id == target_feature_id)
            .ok_or("Pocket requires a regenerated target")?;
        let asset = &target.publication.asset;
        let object = target
            .objects
            .iter()
            .find(|item| Some(&item.sha256) == asset.brep_sha256.as_ref())
            .ok_or("Missing native Pocket target")?;
        if Some(object.bytes.len() as u64) != asset.brep_byte_length
            || mecha_project::sha256_hex(&object.bytes) != object.sha256
        {
            return Err("Native Pocket target failed verification".to_owned());
        }
        snapshot.target_feature = Some(target.publication.feature.clone());
        snapshot.target_brep = Some(SerializedShape {
            backend_id: kernel.descriptor().backend_id.clone(),
            backend_version: asset
                .brep_kernel_version
                .clone()
                .ok_or("No kernel version")?,
            format: asset.brep_format.clone().ok_or("No BREP format")?,
            bytes: object.bytes.clone(),
        });
    }
    Ok(snapshot)
}

impl FeatureGeometryWorker {
    /// Start one worker thread and create the CAD kernel inside that thread.
    pub fn start() -> Result<Self, String> {
        let (request_tx, request_rx) =
            mpsc::sync_channel::<FeatureWorkerJob>(FEATURE_JOB_QUEUE_CAPACITY);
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
                    let result = std::panic::catch_unwind(|| {
                        evaluate_feature_snapshot(
                            &kernel,
                            job.snapshot,
                            profile_tolerance,
                            tessellation,
                        )
                        .map_err(|error| error.to_string())
                    })
                    .unwrap_or_else(|_| Err("Geometry evaluation panicked".to_owned()));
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

    #[cfg(feature = "truck-boolean")]
    #[test]
    fn placed_cut_is_atomic_persistent_and_revision_bound() {
        use mecha_application::{DocumentCommand, create_extrude_feature, create_pocket_feature};
        use mecha_domain::{
            AssemblyBody, Component, ExtrudeFeatureState, ReferenceFrame, SketchEntity,
            SketchGeometry, Transform,
        };
        use std::time::{Duration, Instant};

        fn square(frame: Option<Uuid>) -> Sketch {
            let mut sketch = Sketch::new("Square", frame);
            let corners = [[0.0, 0.0], [0.1, 0.0], [0.1, 0.1], [0.0, 0.1]];
            for i in 0..4 {
                let line = SketchGeometry::LineSegment {
                    start_m: corners[i],
                    end_m: corners[(i + 1) % 4],
                };
                sketch.entities.push(SketchEntity::new(line));
            }
            sketch
        }

        fn finish(
            batch: &mut FeatureBatch,
            session: &DocumentSession,
            service: &mut FeatureRecomputeService,
        ) -> Result<(), String> {
            let deadline = Instant::now() + Duration::from_secs(30);
            while !batch.poll(session, service)? {
                assert!(Instant::now() < deadline, "worker timeout");
                thread::sleep(Duration::from_millis(5));
            }
            Ok(())
        }

        let mut doc = ProjectDocument::new("Placed Pocket");
        let support = Component::placeholder("Fixture");
        let support_id = support.id;
        let body = AssemblyBody::new("Body", support_id, true);
        let mut frame = ReferenceFrame::new("Cutter", body.id, Transform::identity());
        frame.transform.position_m = [0.02; 3];
        let profile = square(None);
        let cutter = square(Some(frame.id));
        let tolerance = SketchProfileTolerance::default();
        let base = create_extrude_feature(&profile, "Block", 0.1, tolerance).unwrap();
        let cut = create_pocket_feature(&cutter, "Cut", 0.1, base.id, tolerance).unwrap();
        let id = cut.id;
        doc.components.push(support);
        doc.bodies.push(body);
        doc.reference_frames.push(frame);
        doc.sketches.extend([profile, cutter]);
        doc.extrude_features.extend([cut, base]);

        let mut service = FeatureRecomputeService::start().unwrap();
        let mut session = DocumentSession::new_unsaved(doc.clone()).unwrap();
        let mut batch = FeatureBatch::start(&session, id, &mut service).unwrap();
        finish(&mut batch, &session, &mut service).unwrap();
        assert_eq!(session.document(), &doc);
        let (tip, objects) = batch.publish(&mut session).unwrap();
        let published = session.document().clone();
        assert_eq!(published.generated_geometry_assets.len(), 2);
        assert_eq!(
            published.extrude_features[0].result_geometry_asset_id,
            Some(tip)
        );
        let base_asset = published.extrude_features[1].result_geometry_asset_id;
        assert!(published.generated_geometry_provenance.iter().any(|item| {
            item.feature_id == id && item.upstream_geometry_asset_id == base_asset
        }));

        let dir = std::env::temp_dir().join(Uuid::new_v4().to_string());
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("cut.json");
        mecha_project::save_project_with_assets(&path, &published, &objects).unwrap();
        let reopened = mecha_project::load_project(&path).unwrap();
        assert_eq!(reopened, published);
        let (asset, native) =
            mecha_project::load_project_generated_geometry_brep(&path, tip).unwrap();
        let kernel = mecha_application::TruckKernel::new();
        let payload = SerializedShape {
            backend_id: kernel.descriptor().backend_id.clone(),
            backend_version: asset.brep_kernel_version.unwrap(),
            format: asset.brep_format.unwrap(),
            bytes: native.bytes,
        };
        let solid = kernel.deserialize_shape(&payload).unwrap();
        let options = TessellationOptions {
            chordal_deviation_m: 0.001,
            angular_deflection_rad: 0.35,
            max_triangles: 10_000,
        };
        let mesh = kernel.tessellate(&solid, options).unwrap();
        // For this planar fixture the removed volume is an 80 mm cube.
        let point = |i: u32| mesh.positions_m[i as usize].map(f64::from);
        let mut six_volume = 0.0;
        for triangle in mesh.indices.chunks_exact(3) {
            let [x, y, z] = point(triangle[0]);
            let [u, v, w] = point(triangle[1]);
            let [p, q, r] = point(triangle[2]);
            let cross = [v * r - w * q, w * p - u * r, u * q - v * p];
            six_volume += x * cross[0] + y * cross[1] + z * cross[2];
        }
        let expected = 0.1_f64.powi(3) - 0.08_f64.powi(3);
        assert!((six_volume.abs() / 6.0 - expected).abs() < 1.0e-8);
        std::fs::remove_dir_all(dir).unwrap();

        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &doc);
        session.redo(session.revision()).unwrap();
        assert_eq!(session.document(), &published);
        let mut late = FeatureBatch::start(&session, id, &mut service).unwrap();
        let mut transform = Transform::identity();
        transform.scale = [2.0; 3];
        let command = DocumentCommand::SetComponentTransform {
            component_id: support_id,
            transform,
        };
        session.execute(command, session.revision()).unwrap();
        assert!(late.poll(&session, &mut service).is_err());
        let stale = session.document().clone();
        assert_eq!(stale.extrude_features[0].state, ExtrudeFeatureState::Stale);
        // The cancelled call can still occupy its bounded queue.
        drop(service);
        let mut service = FeatureRecomputeService::start().unwrap();
        let mut failed = FeatureBatch::start(&session, id, &mut service).unwrap();
        assert!(finish(&mut failed, &session, &mut service).is_err());
        assert_eq!(session.document(), &stale);
        assert_eq!(
            stale.generated_geometry_assets,
            published.generated_geometry_assets
        );
        session.undo(session.revision()).unwrap();
        assert_eq!(session.document(), &published);
    }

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
