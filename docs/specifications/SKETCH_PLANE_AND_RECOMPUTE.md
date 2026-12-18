# Sketch Plane Placement and Transactional Feature Recompute

**Workstream:** `work/cad-pocket-feature`  
**Status:** implementation contract for the next CAD vertical slice  
**Design rule:** keep sketch coordinates local, resolve placement at evaluation time, and publish feature results atomically.

## 1. Sketch plane placement

A sketch's 2D entities remain expressed in sketch-local metres. Its plane is resolved through a placement chain:

1. Sketch-local placement (origin offset and orientation relative to its attachment).
2. Optional persistent reference frame, expressed in its owning body's local coordinates.
3. Owning component placement and any parent-component transforms.
4. The target feature's corresponding placement chain.

The evaluator must construct a single rigid transform from sketch-local coordinates into the target solid's local coordinate system. It must not compare reference-frame UUIDs as a substitute for transform compatibility: two distinct frames can be coincident, and a single frame can move with its body.

### Transform contract

Use right-handed coordinates and normalized quaternions. A transform maps points as:

`p' = t + R (S p)`

For sketch planes, non-uniform scale is not allowed in the resolved attachment chain. CAD geometry remains metric and rigid; component display scale must not silently distort sketch dimensions or pocket depth. Reject singular, non-finite, reflected, or non-rigid attachment transforms rather than producing an invalid cutter.

The resolved plane contains:
- origin in target-solid coordinates;
- orthonormal local X and Y axes;
- normal `X × Y`;
- an explicit cut direction sign (+normal or -normal).

A face attachment is stored as a stable topological reference plus a geometric support signature and a local placement. A raw face index is not a persistent identity. If an imported kernel cannot provide a stable face identity, the attachment must be marked unresolved after topology-changing edits and ask for reattachment; it must never silently jump to a different face.

### Kernel request

Extend the backend-neutral extrusion request with a plane frame (origin and orthonormal basis) or introduce an equivalent placement-aware operation. The Truck adapter must transform analytic profile geometry into the requested plane before creating the solid. Every backend must implement the same coordinate contract. The adapter must not bake component/world transforms into reusable definition assets.

The current XY/+Z evaluator remains supported as the identity-plane case. Add tests for translated planes, 90-degree rotations about X/Y/Z, reversed normal, tilted planes, invalid quaternion, non-uniform scale, and coincident-but-distinct reference frames.

### Implemented plane-aware kernel slice

The neutral geometry API is now version 2 and defines `PlaneFrame3` (origin plus a right-handed orthonormal basis) and `GeometryKernel::create_extrusion_on_plane`. Existing adapters remain source-compatible for the identity plane; adapters explicitly advertise `PlacedExtrusion` when they support arbitrary frames. The API version is bumped because the serialized capability vocabulary has been extended. The Truck adapter maps analytic line and circular-arc profile points into the requested plane and maps the extrusion direction through the same basis. Its tests cover translated/rotated planes, signed reverse direction, and invalid frames. The pocket evaluator now has an `evaluate_pocket_on_plane` entry point; the legacy evaluator remains restricted to a shared frame and the identity plane. Face-reference persistence and automatic resolution of a sketch's attachment chain are still separate work.

## 2. Pocket evaluation

The evaluator receives a resolved sketch-to-target transform. It transforms the profile plane and cut vector into target-local coordinates, creates the cutter, and runs the backend's Difference operation against the target feature result.

Depth is measured in metres along the resolved signed normal. The cutter must extend exactly the requested depth; any optional overrun to avoid coplanar boolean faces must be an explicit backend tolerance policy and must not alter the design parameter or reported depth.

Before boolean evaluation:
- source sketch and feature IDs must agree;
- the target feature must be an upstream dependency and have a current valid result;
- the source profile signature must match;
- the resolved plane must be rigid and finite;
- target and cutter must be valid single solids in the same backend;
- the operation must be supported by the selected backend.

## 3. Deterministic recompute graph

Build a dependency graph from persistent feature IDs. Use deterministic topological ordering with a stable UUID tie-breaker. A cycle or missing dependency is a document validation error, not a runtime ordering choice.

For each feature, compute a canonical SHA-256 input fingerprint over:
- feature kind and stable feature ID;
- source sketch ID, selected entity IDs, and canonical profile geometry;
- sketch/reference-frame/component transforms that affect the resolved plane;
- depth and signed direction;
- upstream result fingerprint;
- evaluator contract version;
- selected kernel ID, serialization format, and compatible backend version contract.

Do not hash display names, timestamps, map iteration order, worker completion order, or nondeterministic serialized JSON.

A matching fingerprint is necessary but not sufficient for cache reuse: the referenced result asset must exist, pass hash/length verification, and declare a compatible kernel/format contract.

### Implemented recompute publication foundation

The application now computes a deterministic SHA-256 feature fingerprint over persistent feature identity and operation, selected profile entity IDs and analytic geometry, profile signature, depth, signed direction, resolved plane, linear tolerance, evaluator contract version, kernel API/backend/version/format, and (for pockets) the upstream feature fingerprint plus target BREP content hash. Display names and timestamps are excluded.

Generated BREP/mesh metadata can be published with feature result references through one `DocumentSession::execute_batch` transaction. Geometry asset registration/removal are now undoable commands. Publication rejects duplicate feature/asset IDs, incomplete result metadata, stale document revisions, and invalid feature states. Undo restores the previous feature records before removing newly registered assets; redo registers assets before restoring result references. When an upstream feature's result fingerprint or asset changes, dependent pockets are invalidated while retaining their last successful result.

An incremental recompute planner now walks the deterministic topological order and returns the first feature requiring evaluation. It skips a cache entry only when the input fingerprint matches, the result asset metadata matches the active kernel/format/version, and the sidecar layer explicitly reports that the BREP and mesh bytes were verified. It intentionally plans one feature at a time: a pocket fingerprint is computed only after its upstream feature has been evaluated and published, so it incorporates the actual upstream BREP content hash.

This is the manifest/session half of the transaction. The geometry worker and project sidecar writer must still stage and hash the actual BREP and mesh bytes before calling publication, then retain or collect staged objects according to document and undo-history reachability. A full recompute coordinator that drives the graph, worker queue, sidecar journal, and UI revision checks is still to be implemented.

## 4. Atomic recompute transaction

Evaluation is staged and does not mutate the active document:

1. Snapshot the document revision and dependency closure.
2. Resolve and fingerprint all required inputs.
3. Evaluate features in deterministic topological order on the geometry worker.
4. Validate every native solid and serialized result; tessellate a separate display mesh under a bounded triangle budget.
5. Stage immutable BREP and mesh objects by content hash.
6. Build a candidate document with updated feature states, fingerprints, evaluator versions, and result asset references.
7. Validate the candidate document and verify the original document revision is still current.
8. Publish staged objects and commit the candidate document as one logical operation. If any step fails, discard unreferenced staged objects and leave the active document untouched.

The UI thread never waits for kernel operations. Worker results carry the originating document revision and feature input fingerprint; stale results are discarded rather than overwriting newer edits.

### Failure behavior

- Keep the last successful result asset referenced.
- Mark the feature Failed (or Stale when inputs changed before evaluation) and retain a bounded diagnostic.
- Do not publish a partial solid or partially updated dependency chain.
- A downstream feature cannot consume a failed or stale upstream result.
- Retry is explicit or scheduled by the recompute coordinator; repeated frame redraws must never trigger kernel recomputation.

## 5. Undo/redo and asset lifecycle

Feature parameter edits and recompute publication are document commands. Undo/redo restores the prior feature state, result asset reference, fingerprint, and evaluator provenance exactly. BREP and mesh objects are immutable and content-addressed; undo does not mutate or eagerly delete bytes. Sidecar collection may remove an object only after proving it is not referenced by the current document, retained undo/redo history, save journal, or an in-flight recompute transaction.

A recompute result based on a stale revision must not enter history. The recompute commit must be a single undo step for the whole dependency closure, not one step per generated feature.

## 6. Viewport integration

The viewport consumes only the derived display mesh and stable feature/component IDs. It does not deserialize native BREP or call the kernel during paint, picking, or camera movement.

Pocket preview has two states:
- **Committed preview:** last valid mesh result, clearly marked stale when inputs changed.
- **Transient preview:** optional cutter/result mesh generated by a cancellable background job; never persisted until the user commits the feature.

On commit, the recompute coordinator publishes the result and the viewport swaps mesh references on the next UI update. If the job's document revision or input fingerprint no longer matches, discard it.

CPU-first requirements: bounded tessellation, no per-frame retessellation, no mandatory GPU picking, and a CPU BVH fallback for component/feature selection.

### Geometry-worker evaluation contract

The application exposes a synchronous worker-side evaluator for one immutable feature snapshot. A snapshot contains the source sketch, persistent feature definition, resolved sketch plane, document revision, input fingerprint, and (for pockets) the upstream feature plus serialized target BREP. The worker constructs or owns its kernel instance, deserializes target shapes locally, evaluates the extrusion or Boolean Difference, validates the resulting single solid, tessellates under an explicit triangle budget, and serializes the native BREP. Only neutral mesh data and serialized bytes are returned; backend-owned shape handles never cross the worker boundary.

The UI-side recompute request coordinator issues monotonically increasing generation tickets tied to document revision, feature ID, and input fingerprint. A newer request supersedes an older one. Cancellation invalidates the active ticket. The desktop may accept a result only when its ticket, current document revision, and freshly computed fingerprint still match. The coordinator and evaluator are implemented as separate application APIs. The desktop now has an opt-in Truck-kernel worker service with a single-slot bounded request queue and result queue. It constructs the kernel on its dedicated thread, rejects tickets that do not match the immutable snapshot before queueing, and returns only neutral evaluation output. A UI-thread recompute service owns the coordinator and worker together: it creates a ticket from the snapshot, supersedes prior requests, and drains/discards results unless the ticket still matches the live document revision, feature ID, and fingerprint. Cancellation invalidates outstanding tickets. A bounded local-space triangle conversion helper is provided for transient previews; the viewport caller must apply the owning component's world transform before using the existing world-space preview API. The service is not yet driven by the feature workbench, and sidecar staging plus atomic commit handoff remain to be connected.

### Transient viewport preview API

The viewport now exposes a generation-token API for transient feature geometry. A caller starts a request, passes the returned token to the geometry worker, and publishes world-space triangles only if that token is still current. Starting a newer request or cancelling invalidates late worker results. Invalid/non-finite geometry and previews above 5,000 triangles are rejected. Both CPU and GPU render paths display the same translucent viewport-only overlay; the overlay is not part of component picking, mesh caches, project persistence, or undo history. The recompute coordinator still needs to connect its worker lifecycle to this API.

## 7. Acceptance gates

- Transform composition and inverse tests, including numerical tolerances.
- Same geometric plane represented by different reference-frame chains produces equivalent target-local cutter geometry.
- Face references fail closed when their support identity becomes ambiguous.
- Recompute order and fingerprints are deterministic across repeated runs.
- Cache reuse rejects missing, corrupted, or incompatible BREP objects.
- Failure during any staged feature leaves the active document and asset references unchanged.
- A stale worker result cannot commit after a newer edit.
- Undo/redo restores exact prior feature/result references and remains safe for sidecar collection.
- Viewport preview and picking do not invoke the native kernel or require GPU support.
