# CAD Feature Recompute Runtime

**Workstream:** `work/cad-feature-runtime`
**Depends on:** `work/cad-pocket-feature`
**Status:** Integration contract; implementation must be evidenced by desktop tests and a saved-project round trip.

## Objective

Connect the existing persistent feature model, deterministic recompute planner, Truck geometry adapter, bounded worker, and atomic publication service to the desktop CAD workflow.

A feature is design intent. Its B-rep and display mesh are immutable derived assets. The desktop must never mutate a feature result in place or perform kernel work on the UI thread.

## Runtime lifecycle

1. The UI captures a revision-tagged immutable project snapshot.
2. The planner computes the first dirty feature in deterministic upstream-before-downstream order.
3. A canonical fingerprint includes feature parameters, selected sketch entities, resolved sketch plane, upstream result digest, evaluator contract version, kernel identity/version, serialization format, and tolerance.
4. A bounded worker queue receives the snapshot and ticket. Native kernel objects are created, used, and dropped on that worker.
5. The worker validates exactly one solid, serializes the native B-rep, tessellates a bounded display mesh, and returns only owned neutral data.
6. The UI verifies that the ticket, document revision, feature identity, and fingerprint still match. Stale results are discarded.
7. The project asset store stages both B-rep and mesh sidecars. It verifies byte lengths and SHA-256 digests before publication.
8. One revision-checked document transaction registers the immutable geometry asset and updates the feature's result reference, fingerprint, evaluator version, and state.
9. The viewport decodes the display mesh through its existing bounded cache. It never loads or tessellates B-rep data during paint.
10. The planner runs again. Downstream features are evaluated only after upstream results have been published and verified.

## Failure and cancellation rules

- A failed evaluation must not remove or overwrite the last valid B-rep or display mesh.
- A failed feature receives bounded, actionable diagnostics and a Failed or Stale state consistent with document validation rules.
- An edit, undo, redo, document close, or newer recompute request invalidates outstanding tickets.
- A worker completion for an old revision must never publish, clear a newer request, or replace the current preview.
- Queue saturation is a visible busy/back-pressure state; the UI must not block waiting for queue capacity.
- Worker shutdown must be explicit and must not detach a thread that still owns native kernel objects.
- Sidecar staging that is not referenced by a committed manifest is recoverable garbage, not a partially published feature.

## Backend selection

- The first runtime backend is Truck when the `truck-kernel` build feature is enabled.
- Kernel descriptors and capability checks are authoritative. UI code must not infer support from backend names.
- Pocket requires Boolean Difference. A backend without it must report an explicit unsupported-capability diagnostic.
- OCCT remains an optional backend behind its existing isolated helper boundary. Do not load OCCT native objects into the Truck worker or share backend-owned shapes across threads.
- Switching backend or serialization format changes the input fingerprint and requires recomputation. Existing B-rep assets remain readable through their recorded backend metadata when that backend is available.

## CPU and memory budgets

- One active geometry evaluation per desktop process initially; one queued request maximum.
- No kernel evaluation, B-rep deserialization, or tessellation on the UI thread.
- Bound profile entity count, B-rep input/output bytes, mesh triangle count, and worker queue depth.
- Use a display mesh budget independent of source B-rep fidelity.
- Do not retain native kernel objects in the project document or viewport cache.
- Measure process RSS and evaluation latency on the declared low-end reference machine before making performance claims.

## Required acceptance tests

### Application and worker
- A valid extrusion evaluates on the worker and returns a valid serialized solid and display mesh.
- A valid pocket waits for its upstream result and uses that exact upstream B-rep digest.
- Queue-full and worker-stopped errors are non-blocking and actionable.
- A malformed ticket/snapshot pair is rejected before queueing.
- A late completion after edit, undo, redo, cancellation, or document replacement is discarded.

### Persistence and atomicity
- B-rep and mesh sidecars are digest- and length-verified before publication.
- Feature state and asset references commit in one undoable transaction.
- Undo removes the new reference and restores the previous valid result; redo restores the published result.
- Save, close, reopen, and Save As preserve the exact B-rep bytes and feature provenance.
- Corrupt or missing sidecars fail closed with a repairable diagnostic.

### Geometry and dependency behavior
- Repeated recompute with identical inputs is a cache hit only when the asset bytes have been verified.
- Editing a source sketch invalidates dependent features.
- Editing an upstream solid invalidates downstream pockets while retaining their last valid results.
- Dependency cycles and missing targets block evaluation before kernel work.
- Boolean failure never falls back to mesh subtraction or silently publishes an approximate solid.

### Viewport
- A committed result appears using the bounded display-mesh cache.
- Feature results are exposed to the renderer as ephemeral component occurrences; they are not inserted into the persistent component tree or project manifest.
- A body-local result occurrence is parented to its owning body's component with an identity local transform. This reuses the normal component-world-transform path and keeps assembly placement out of the immutable geometry asset.
- Global-plane feature results are rendered as root occurrences.
- UpToDate feature results are rendered normally. Stale or failed features retain their last valid result occurrence with an amber per-instance appearance; they remain display-only and cannot be used as current Pocket targets. Features without a result, or with an orphaned/incompatible body/reference-frame chain, are omitted.
- Mesh cache references and asynchronous decode acceptance include these ephemeral feature occurrences, so generated meshes are not discarded as unreferenced.
- A failed or stale recompute leaves the last valid preview visible and clearly marked.
- No per-frame B-rep load, kernel call, or tessellation occurs.

## Explicit non-goals

This milestone does not add Revolve, Fillet, Chamfer, shelling, arbitrary face-attachment selection, or a new in-house geometry kernel. Stabilize the end-to-end extrusion and pocket lifecycle first.


## Desktop integration status

The desktop Extrude workbench now submits new-solid features to the bounded
Truck worker. The UI computes the canonical fingerprint from the immutable
kernel descriptor, sends a revision-tagged snapshot, and polls without blocking
the frame loop. A returned result is accepted only while its document revision,
feature identity, and freshly computed input fingerprint still match.

Successful results pass through the asset-staging validator and the guarded
feature-publication transaction. The BREP and viewport mesh objects are retained
in the desktop save staging list; the user must save the project to persist
those immutable sidecar objects. The feature history exposes an explicit
Recompute action as well as recomputing immediately after feature creation.

The desktop runtime supports NewSolid Extrude and Pocket feature requests on
global XY sketches and rigid body-local reference-frame sketches. Pocket snapshots include the upstream feature record and the exact
serialized BREP bytes. The desktop resolves those bytes from unsaved staged
objects first, then from the active project's verified content-addressed
sidecar; backend identity, BREP format/version, digest, and byte length are
checked before the snapshot is queued. Missing or incompatible BREP data fails
closed. No display-mesh-to-solid fallback exists. No GPU is required for
feature evaluation.

The Extrude workbench exposes Pocket creation against an up-to-date NewSolid
target. Pocket evaluation still requires the optional `truck-boolean` build
feature; a Truck build without Boolean Difference reports the kernel capability
error rather than publishing a fake result. The desktop resolves rigid body-local reference frames into body-local
kernel planes. NewSolid features store BREP geometry in their owning body's
local coordinates. Pocket sketches may use a different reference frame from
the target feature when both frames belong to the same body; the sketch plane
is resolved into that body's coordinates before fingerprinting and evaluation.
Global sketches may only cut global-coordinate solids. Cross-body and
global-to-body Pocket operations fail closed until assembly-space transforms
and explicit face/attachment references are part of the feature contract.


## Automatic stale-feature scheduling

The desktop frame loop now watches the document revision when no feature job is
active. Once per revision it selects the first stale or not-yet-evaluated feature
whose source sketch has a resolvable global or body-local plane and submits it
to the geometry worker. Pocket candidates are eligible only after their upstream
solid is current and their source/target coordinate spaces are compatible. After publication advances the document revision, the
scheduler checks again, allowing multiple stale independent solids to be
rebuilt in sequence without blocking the UI.

A failed evaluation is not retried continuously: the scheduler records that it
has attempted the current revision. A later document edit or an explicit
Recompute action is required to retry. Existing application-level sketch
invalidation continues to preserve the last valid result and mark dependent
features stale; the desktop scheduler consumes that state rather than
reimplementing dependency rules.

Unresolvable, non-rigid, cross-body, and global-to-body placements are rejected
before queue submission. Face-attached sketch creation and cross-body assembly
placement remain outside this runtime slice.
