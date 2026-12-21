# Workstream: CAD recomputation and project integrity

**Foundation branch:** `work/desktop-foundation`  
**Priority:** P0 — foundational  
**Active branch:** `work/cad-stabilize-v15`  
**Status:** Schema v15 separates generated meshes and native solids from imported assets. The desktop Truck worker checks the document revision and feature fingerprint before publication. The desktop resolves rigid workplanes and stages connected Pocket operations. Desktop edits schedule background evaluation of affected feature trees. Rigid Pocket targets and in-session reuse of verified native solids are supported. Reference-machine measurements remain open.

**Integration:** Compare the recomputation branch against main before integration. At 671e8cf it was 2,081 commits ahead and four behind. Review the four main-only commits, reconcile API changes and exercise migration, reopen and desktop checks on a temporary integration branch before merging.

## Mission and boundaries

Own the native desktop shell, project/document lifecycle, geometry asset boundary, import staging, application commands, and engineering workbench integration. Keep the engineering core deterministic and usable without AI or MCP. MCP remains an optional downstream adapter over stable application services; it must not gate CAD, assembly, kinematics, or simulation work.

## Implemented on this branch

### Desktop and document core
- Rust workspace with domain, project, application, import, kinematics, and desktop crates.
- Native egui/eframe desktop shell, native Open/Save/Save As dialogs, dirty-document protection, background file I/O, component browser/properties, and Undo/Redo.
- Revision-checked application commands, candidate validation before commit, atomic command batches, inverse-command undo/redo, immutable snapshots, and logical savepoints.
- Strict project schemas with sequential in-memory migrations. The current schema is v15. It preserves stable project/component/asset/body/frame/joint/lineage identities and backend-neutral B-rep metadata.
- Content-addressed source, display-mesh, and optional native B-rep sidecars, digest/length verification, manifest-last save, Save As copying, writer locks, recovery journal, optimistic manifest checks, and conservative sidecar garbage collection.
- Schema v10 adds all-or-none B-rep digest, byte length, serialization format, and kernel-version metadata; lazy B-rep reload verifies exact bytes.
- Schema v11 persists extrusion intent: source sketch/frame, selected profile entity IDs/signature, SI distance, direction/operation, state, last valid result asset, input fingerprint, evaluator version, and diagnostics.

### Truck geometry kernel adapter
- Added `mecha-geometry-truck`, an optional adapter around the existing upstream Truck crates; no B-rep kernel is being reimplemented inside MechaLab.
- The base `truck-kernel` feature exposes line/circular-arc profile extrusion, inner loops, closed-solid/geometric-consistency checks, tessellation, and Truck's compressed-solid JSON serialization.
- `truck-boolean` is a separate opt-in feature for Truck's `truck-shapeops` Boolean union/intersection/difference operations. Boolean capability reporting is absent when that feature is not compiled.
- Desktop build choices: `--features truck-kernel` or `--features truck-boolean`. These are build-time availability flags; the desktop routes supported extrusions through Truck without a runtime backend picker.
- Known limitations: Truck Boolean operations can fail for tangent/coincident face intersections; STEP import remains on the existing OCCT/XCAF path; tessellation ignores angular deflection and checks its triangle count after generation; shape validation does not yet report volume/exact bounds. No low-end CPU/RAM benchmark is claimed.

### CAD import and interoperability
- Default OBJ, STL, glTF, GLB, and 3MF import paths with explicit unit/axis handling and validated resource limits.
- Optional native Open CASCADE/XCAF STEP and IGES helper path, isolated in a supervised child process with a bounded binary protocol.
- XCAF assembly definitions and placed occurrences, nested local transforms, repeated/shared definitions, names, source units, definition-local mesh geometry, supported appearance, and cylindrical analytic descriptors are staged for review.
- Import lineage, source snapshots, identity mappings, reconciliation preview, explicit new/update lineage selection, and atomic approved import transactions.
- STEP/XCAF label identities are snapshot-scoped; no unsupported claim of stable identity across changed source files.
- Import does not claim lossless editable B-rep, parametric feature history, or automatic source mate/constraint conversion.

### Assembly and engineering
- Persisted rigid bodies, body-local reference frames, and six ideal joint types.
- Assembly Workbench for editing bodies/frames/joints and grounding through application commands.
- Deterministic planar/spatial nominal mobility analysis, graph/connectivity diagnostics, planar four-bar position solver, and a desktop Kinematics Workbench.
- Mating-frame compatibility checks and revision-bound, explicitly approved correction previews/apply commands.
- Read-only transformed cylindrical-surface pairing candidates; geometry alone never creates joints.

### Viewport
- Bounded CPU mesh inspection and WGPU depth-buffered rendering with shared definition-local GPU buffers, nested transforms, face appearance, per-instance overrides, selection highlighting, deterministic LOD, projected-AABB culling, and bounded LRU caching.
- WGPU component picking uses an optional `R32Uint` ID pass against the scene depth buffer. The ID pass is dispatched only on click and scissored to the clicked pixel; a single pixel is copied into a 256-byte-aligned readback buffer and mapped asynchronously after the copy frame is submitted. There is no per-frame readback or synchronous device wait.
- Per-draw integer IDs map back to stable component UUIDs for the exact submitted instance list. Rapid clicks retain the latest queued request, stale generations cannot overwrite newer intent, empty-space clicks clear selection, and delayed results for deleted components are ignored.
- CPU component picking and WGPU adapters without integer-target support use a binary BVH built once when each bounded display mesh is decoded. It uses median splits, eight-triangle leaves, and a fixed 64-entry traversal stack; clicks cast an orthographic camera ray through per-instance inverse transforms into shared definition-local mesh space. Each node stores its contiguous BVH-order interval, allowing coarse CPU LOD picks to skip whole subtrees that contain no selected sample positions before ray/AABB testing; no second LOD tree is allocated.
- CPU picking observes the exact same per-component LOD sequence as the current visible frame: both rendering and picking sample the deterministic spatially grouped BVH triangle order rather than every Nth source-order triangle. The BVH order uses triangle-index tie-breaks for reproducibility. The BVH target list is built only on click. Before transforming a click ray or traversing a BVH, a conservative projected component-AABB test rejects targets that cannot contain the clicked pixel. Reused mesh definitions share one BVH while each placed occurrence supplies its own transform.
- Component world transforms are composed once per component per frame by carrying the origin and basis through a single ancestor-chain traversal. The composed affine transform is reused for camera bounds, CPU triangle projection, GPU matrices, and CPU pick targets instead of repeating hierarchy walks per triangle.
- Local affine matrices are built directly from the XYZW quaternion and per-axis scale rather than transforming the origin and three unit basis points. The retained CPU world-transform cache stores only forward transforms; matrix inverses are calculated on demand for CPU click-picking or GPU normal-matrix generation, not on ordinary CPU-preview frames. A deterministic 512-sample regression test compares the direct matrix against the former point-mapping reference. The ignored release benchmark reports median/P95 for both construction paths; no hardware speedup is claimed until run on the reference machine.
- The CPU preview uses a two-pass component-bound pipeline: cached mesh AABBs are transformed into camera space first, then components outside the viewport are rejected before any display triangle is transformed or projected. The Fast/Balanced/Detailed triangle budget is allocated only across visible targets, so off-screen components cannot consume the work budget for geometry currently on screen. Visible target metadata is held in reusable per-viewport scratch storage.
- The CPU preview batches visible projected triangles into one egui mesh and uses an in-place depth sort with an explicit submission-order key, preserving deterministic equal-depth painter order without a temporary stable-sort buffer.
- The desktop retains a per-viewport CPU scratch object across frames: CPU render targets, projected triangles, shared component-transform cache/state/path/root collections, and the CPU egui face/outline meshes. Frame clearing retains vector/hash-map capacity; face/outline meshes use shared `Arc` ownership so paint data can remain alive through egui submission without cloning the full mesh each frame.
- Retained CPU paint meshes reserve vertex and index capacities separately (triangle faces: 3/3 per triangle; outline quads: 4/6 per line). Ordinary frame clears retain large capacities; quality reductions, disabled outlines, and empty-scene paths trim excessive high-water allocations. Regression tests cover both reuse and explicit trimming. This reduces recurring working-buffer allocation; it is not a hardware frame-time or total-RAM benchmark.
- An optional `Outline` overlay is available in both render paths. WGPU lazily builds indexed triangle-edge buffers under the existing 256 MiB mesh-cache budget and draws them before the depth-tested face pass; CPU preview batches expanded 2D edge quads before face fills so opaque faces hide rear/internal edges. This is a silhouette/open-boundary display effect derived from sampled triangles, not persistent B-rep edge topology; translucent faces can reveal rear outlines.
- An optional `Frames` overlay draws persisted body reference frames as red/green/blue X/Y/Z triads. Each frame is composed from its body-local transform through the owning component's cached project-space transform; GPU triads share the depth-tested line pass and CPU triads share the batched pre-face line mesh. The overlay is off by default and capped at 256 frame markers; it does not change project schema or create joints.
- The viewport reports live cursor coordinates in the active workplane by intersecting the orthographic camera ray with the plane and projecting the hit into its local U/V basis. This works for tilted reference frames; near-parallel rays report that no intersection is available. The display converts project SI metres to millimetres and does not alter geometry or document state.
- The viewport can center the active workplane origin with a dedicated Focus plane action. Its camera pan is calculated from the projected plane origin, so the selected workplane can be brought into view even when it is far from the geometry-derived camera center.
- Physical snap settings are independent of zoom: users can enable snapping and set a millimetre interval. The cursor readout reports both raw and nearest-grid U/V coordinates, including negative coordinates; a highlighted crosshair marks the snapped world-space point on the active plane. The interval is stored in physical units and does not change with adaptive display-grid spacing. This is currently a cursor preview only; geometry placement, editing tools, and persistent snap entities do not yet consume it.
- Geometry snap preview now queries the visible component display meshes through their cached triangle BVHs. The cursor tolerance is specified in screen pixels and converted conservatively into each component's local space using the inverse-transform Frobenius norm, so rotated and non-uniformly scaled instances remain searchable. Candidates include display-mesh vertices, closest points on display-mesh edges, edge midpoints, display-triangle centroids, and near-intersections between 3D display-mesh edges. Edge intersection testing is bounded to 512 cursor-near edges and accepts only pairs whose closest 3D separation is within half a screen pixel at the current zoom. The nearest candidate is highlighted and reported with its pixel distance. The query runs only while hovering with Snap enabled and uses the CPU BVH path regardless of whether the scene is rendered by WGPU or CPU. These are tessellation-derived display features, not persistent CAD B-rep vertices, edges, or faces; exact CAD topology and topology-aware intersections remain future work.
- A view-only workplane selector can switch between the global XY ground plane and persisted body-local reference frames. Workplane bases are resolved through cached component transforms and orthonormalized with Gram–Schmidt so non-uniform parent scale cannot shear the displayed plane. The 1-2-5 spacing ladder targets a 16 px minor interval; grid generation is origin-centered and bounded to 510 line segments per active plane. Major lines are emphasized every fifth interval, and a Grid toggle hides the overlay without changing document state. WGPU lines share the existing depth-tested, no-depth-write pass; CPU preview draws bounded projected lines before face fills. Snapping, construction geometry, and joint creation are explicitly not part of this increment.
- The opt-in `Perf` overlay reports the active adapter/preview path, last/P95 viewport CPU frame time, source/display triangle counts, approximate allocated mesh/BVH cache payload, retained CPU scratch payload, cumulative BVH build time for meshes currently in the cache, last/P95 CPU BVH pick latency and traversal counts, or asynchronous GPU-pick latency. Payload estimates count known vector capacities and hash-map entry payload, but exclude allocator metadata, hash-table control bytes, other process memory, and GPU/backend allocations. CPU timing windows retain only the latest 120 samples in fixed-size arrays. It is disabled by default.
- The BVH is bounded to at most 100,000 display triangles per decoded asset. The non-WGPU/software-adapter preview is capped at 50,000 display triangles per frame, while the WGPU scene budget remains 250,000. These are display limits only; imported/source geometry is retained.
- CPU preview users can choose Fast (10k), Balanced (25k, default), or Detailed (50k) display-triangle budgets from the viewport toolbar. The WGPU scene budget is unchanged; imported/source geometry is retained.
- Synthetic regression tests cover frontmost depth, overlapping surfaces, spatial LOD distribution and render/pick sample correspondence, coarse-stride subtree pruning, visible-budget arithmetic, screen-space click broadphase boundaries, nested transformed AABB containment, large-tree pruning, nested rotations/non-uniform scales, micro-scale geometry, and camera-ray round trips. The 4,096-triangle grid test checks that a click evaluates no more than one eight-triangle leaf; this is an algorithmic unit test, not a hardware benchmark.
- A manual reference-machine benchmark is available as an ignored desktop test. Run `cargo test --release -p mechalab-desktop --bin mechalab cpu_preview_reference_benchmark -- --ignored --nocapture`. It reports OS/architecture/logical threads, Linux CPU model/RAM/distribution/kernel/session where available, retained mesh+BVH payload estimate, and median/P95 BVH build, CPU geometry-build/sort/egui-mesh, and BVH-pick timings for Fast/Balanced/Detailed on a deterministic 50k-triangle mesh. It also compares the per-frame shared-transform cache against independent hierarchy walks for an assembly fixture with eight shared ancestors and 256 leaf occurrences. Each path uses explicit warm-up samples before a 21-sample measured window. It excludes window compositing/present, full application RSS, and hardware GPU timings; record those separately on the target machine.
- Software WGPU adapters reported as `DeviceType::Cpu` skip the custom depth/ID renderer and use the bounded CPU preview; integrated GPUs retain the WGPU path.
- Selection is component/display-mesh level only; sampled display triangles are not persistent B-rep face/edge/vertex topology.

## Delivery order and acceptance checks

The integration target is a motor-driven rover. Use the same project and component IDs from first sketch through export. The stages below describe future acceptance checks, not a list of shipped capabilities.

| Stage | Evidence needed to advance |
| --- | --- |
| A • Stabilization | Run workspace lint and tests, both desktop Truck builds, native OCCT and schema fixtures. Verify mixed sidecars after Save As and reopen. Reconcile main separately. |
| B • Live CAD | Exercise the manual checks below, verify placed geometry on a reference machine and extend coverage for invalid cuts and shared instances. |
| C • CAD foundation | Exercise constrained profiles, holes and Boolean failure cases. Persist topology references only where the kernel supplies stable correspondence. |
| D • Assembly | Ground the chassis and drive wheel joints. Verify motion and diagnostics against known travel, velocity and acceleration. |
| E • Dynamics | Couple bounded rigid-body steps with DC motor models. Record solver settings and compare wheel speed, current and torque against reference cases. |
| F • MechaSim | Inventory real APIs and versioned files first. Bind board, driver and motor IDs and replay a signal path with explicit units and timing. |
| G • Validation and export | Report failed and unevaluated checks with input identities. Reopen the rover and verify geometry, frames, joints and actuator bindings in AgriRobot. |
| H • Extensions | Measure CPU use, peak memory and latency on the target Linux machine. Keep MCP optional and use the same validated commands as the desktop. |

### Placed Pocket example

Run `cargo run -p mechalab-desktop --features truck-boolean`. The `truck-kernel` build supports placed New Solid features without Boolean operations.

1. Create a closed 100 × 100 mm square starting at the origin on global XY. In the extrusion workbench, set Distance to 100 mm, choose **New Solid** and create the feature.
2. On an identity-positioned fixture body, add a reference frame offset by 20 mm along each axis. Attach a second sketch to that frame and draw the same local square.
3. Choose the second source sketch and select **Pocket in** the first feature. Use 100 mm depth. The cutter extends along the positive sketch normal. Create the feature and wait for automatic recompute (or click **Recompute** with auto mode off). The two blocks overlap in an 80 mm cube. Only the cut result should be visible.
4. Change the cut’s **Depth** in its history row and click **Apply depth**. After recompute, undo once to restore the earlier solids; undo again to revert the depth edit. Save and reopen the project.

Manual Recompute evaluates all features with the same New Solid root in dependency order. Automatic recompute coalesces edits for 150 ms, schedules just the dirty trees, and reuses matching native and mesh bytes staged in the current session. A cold cache falls back to evaluating the necessary tree. Each Pocket uses a verified native target BREP. The worker checks the serialized shape against the active kernel. No display mesh serves as cutter input. The desktop requests one worker job at a time and limits a batch to 64 features and 128 MiB of staged sidecar payloads. Cancellation discards the pending results and lets any running kernel call finish.

Use rigid sketch attachments and, for Pocket, a single occurrence of each result. The cutter plane is mapped into the target-local coordinates and the result follows the target’s rigid placement, including rigid assembly parents. Scaled and shared occurrences are rejected rather than guessed. Prefer intersecting planar faces; coincident, tangent or curved intersections can fail. Errors leave the last committed batch intact. Undo, redo and reopening do not automatically reapply a rebuild; manual Recompute is always available.

### Manual recomputation check

1. Launch with `cargo run -p mechalab-desktop --features truck-kernel`. Import a mesh, sketch a closed rectangle on global XY and create a New Solid extrusion.
2. Let the new extrusion rebuild, rename the generated part, then set the feature’s **Depth** in its own row and click **Apply depth**. Check that the part count and component ID stay fixed, the new mesh is selectable and the import is unchanged. **Edit source sketch** jumps straight to the source sketch for viewport editing.
3. Undo once and redo once. Check the previous and new solids respectively, including the component name and placement. Save, reopen and verify the same links and native solid.
4. Trigger a failed evaluation or change the document during evaluation. Check that no partial result appears and that the last valid solid remains available.

## Other engineering priorities

1. **Viewport overlays:** extend the implemented depth-tested WGPU silhouette outline and CPU painter-layered outline/reference-frame overlays with configurable workplanes, construction-plane semantics, and clearer distinction between sampled display edges and authoritative CAD topology.
2. **Reference-machine performance:** measure hardware-GPU, integrated-GPU, software/CPU-adapter, and no-WGPU CPU-preview behavior, including click-pick latency, BVH build cost, frame time, first-mesh latency, upload bytes, host/GPU memory, cache hit/eviction behavior, and frame-budget saturation on the documented low-memory Linux machine. The synthetic BVH pruning test is not a substitute for these measurements.
3. **Numerical transform gates:** continue property-based testing of quaternion point-mapping, nested transform composition, inverses, and normal matrices before further geometry features depend on them.
4. **Topology selection contract:** add persistent face/edge/vertex identity only when source topology or a stable derived-topology map exists; never expose sampled triangle indices as CAD topology.
5. **Lifecycle and crash tests:** add create/save/close/reopen integration coverage, persistent import-parser staging/progress journal, process-kill/power-loss crash injection, and progress/cancellation for large imports.
6. **CAD fidelity:** validate more externally authored STEP/IGES samples and supported OCCT versions; extend appearance/constraint adapters only with explicit source-format evidence.
7. **Broader document services:** add query/change-summary contracts and command coverage as geometry, assembly, and simulation operations expand.

## Explicitly not complete

- Native primitive creation and editable B-rep/parametric feature history.
- General 3D nonlinear position-constraint solver, driven-motion timeline, and velocity/acceleration analysis.
- Physics runtime, contact/collision authoring, actuator models, and co-simulation.
- Persistent B-rep face/edge/vertex selection and full workplane/construction-plane overlays. WGPU display-mesh component picking is depth-correct; CPU fallback picking remains approximate and is not authoritative CAD topology.
- Published reference-machine performance baselines. An ignored CPU release benchmark exists, but no named-machine results have been recorded; full frame presentation, first-mesh latency, process RSS, GPU memory, and hardware GPU results remain unmeasured.
- DXF, Parasolid, URDF/SDF, and verified native proprietary CAD adapters.
- Destructive source-CAD removal planning. Provenance detachment is non-destructive and must not be presented as deletion.
- AI is not part of the core engineering runtime. Optional external agents may integrate through a separately reviewed MCP/API boundary.

## Acceptance and evidence

Use [ROADMAP.md](ROADMAP.md) as the phase-level source of truth and keep this workstream status synchronized with it. A feature is complete only when its tests, runnable demonstration, or measured evidence exist. Do not describe this branch as full CAD functionality.

Required release gates include:
- Fresh Linux checkout builds and launches on the reference machine.
- Create/save/close/reopen lifecycle passes integration tests without losing IDs, transforms, or sidecar integrity.
- Import preview and approval remain atomic and stale-revision safe.
- Viewport selection agrees with depth-tested visibility.
- Performance claims are backed by recorded reference-machine measurements.
- Known import fidelity limits and unsupported source data are visible to users.

### Application-level geometry snapping service

- Promoted the renderer-independent snapping query from the desktop executable into `crates/application/src/geometry_snap.rs` and exported it through `mecha_application`.
- The application crate now owns `SnapTriangle`, `SnapCandidate`, `SnapFeatureKind`, `SnapFeatureMask`, `SnapQuerySettings`, `SnapQueryAccumulator`, and `query_geometry_snap`; desktop re-exports are compatibility-only.
- `SnapQueryAccumulator` accepts world-space triangles incrementally, exposes a reusable reset/finalize lifecycle, and retains its capped edge buffer. `query_geometry_snap` remains the convenience API for callers that already have a triangle slice.
- The accumulator does not reserve intersection-edge storage when intersections are disabled; when enabled, the buffer remains capped at 512 edges and is reused across viewport frames.
- This makes the same deterministic query available to future sketch, placement, measurement, viewport, and external adapter code without depending on egui or a GPU renderer.
- Candidate classes include vertices, closest points on edges, edge-edge intersections, edge midpoints, and triangle centers. Feature masks, screen-space tolerance, world-to-screen scale, and a bounded 512-edge intersection budget are configurable.
- The desktop viewport exposes independent toggles for each candidate class, plus Enable all/Disable all presets. Turning off intersections also avoids collecting and pairing edge candidates, reducing CPU work. The viewport also exposes a configurable cursor tolerance in pixels (1–50 px), independent of physical workplane-grid spacing.
- An all-disabled feature mask is treated as an empty query: the application service exits before ray validation/allocation, and the desktop viewport skips snap target indexing and BVH traversal entirely.
- The query rejects invalid numeric input and candidates behind the forward ray origin, and uses deterministic distance/feature/component tie-breaking.
- The desktop viewport performs BVH-based per-component broadphase and streams only nearby world-space triangles into the shared application accumulator. Feature filtering, candidate scoring, deterministic tie-breaking, and cross-component edge pairing now have one implementation. The viewport retains the accumulator between frames to reuse its bounded edge allocation; CPU and GPU renderers share this same snap path.
- Viewport snap ray distance now rejects points behind the camera ray and limits edge candidates to the forward part of segments crossing the ray-origin plane, matching the application query semantics.
- The native sketch viewport now consumes the selected geometry candidate on click for points, line endpoints, circle centers/radii, and arc center/start/end placement. A candidate is converted to local workplane coordinates only when it lies within one screen pixel of the active sketch plane; otherwise placement falls back to physical grid snapping or the raw workplane intersection.


### Application-level workplane geometry

- Added `crates/application/src/workplane.rs` with the renderer-independent `WorkplaneFrame` and `WorkplaneIntersection` types.
- The API constructs right-handed orthonormal frames from skewed input axes using Gram-Schmidt, maps local U/V coordinates to world space and back, and intersects a line or forward ray with the plane.
- Degenerate axes, non-finite inputs, nearly parallel intersections, and intersections behind a forward ray are handled explicitly.
- Physical U/V coordinate snapping is part of the same application service. It rounds to a caller-supplied interval in metres, is independent of zoom, and rejects invalid or overflowing inputs; the viewport consumes this shared function rather than maintaining a duplicate.
- The desktop viewport now uses the shared application workplane frame for ground/reference-plane construction and cursor ray-to-workplane coordinate projection.
- Unit tests cover frame normalization, degenerate input, local/world round trips, forward-ray intersection, parallel/behind-ray rejection, and physical-coordinate snapping including negative values and overflow guards.
- The shared workplane utilities now support the persistent sketch model and solver described below.


### Persistent sketch model and analytic query foundation

- Advanced the project document to schema v9. The strict v8-to-v9 migration adds an empty `sketches` collection without changing existing project, component, asset, body, frame, joint, or import-lineage identities.
- Added persistent planar sketch records with project-wide stable IDs, optional attachment to a body-local reference frame (or global XY), construction geometry, and SI-metre coordinates.
- Initial native geometry types are point, line segment, circle, and signed-sweep arc. Constraint records include coincidence, horizontal/vertical, parallel, perpendicular, equal, angle, point-to-point distance, horizontal/vertical distance, radius, and fixed geometry snapshots.
- Project validation checks workplane references, globally unique sketch/entity/constraint IDs, finite/bounded geometry, non-degenerate lines, valid radii/arcs, type-correct constraint references, finite dimensions, and per-project/per-sketch record limits.
- Added revision-checked `AddSketch`, `UpdateSketch`, and `RemoveSketch` document commands. Their complete records participate in atomic candidate validation, affected-ID reporting, and undo/redo.
- Added renderer-independent analytic queries for entity anchors, exact bounds of lines/circles/arcs, and scalar constraint residuals with explicit metres/radians/dimensionless units and caller-defined tolerances. A fixed constraint captures its reference geometry rather than acting as an ungrounded boolean.
- Added a bounded CPU nonlinear solver using damped Gauss–Newton/Levenberg–Marquardt, central finite-difference Jacobians, and a pivoted dense linear solve. It returns a proposed sketch only; it never mutates the document. Reports per-equation residuals, units, satisfied state, Jacobian-rank/DOF estimates, dependent-equation count, iteration count, and explicit solved-underconstrained / solved-fully-constrained / stagnated / iteration-limit / no-constraints status.
- Dense solve resources are explicitly bounded (default 128 geometry parameters, 512 scalar equations, 40 iterations; hard upper limits are enforced). This is intended for small-to-medium planar sketches. Large sketches need sparse Jacobian assembly/solving; numerical-rank estimates depend on tolerances and are not a proof of global constraint uniqueness.
- **Not yet complete:** sparse industrial-scale solver, branch/solution management, robust redundant-constraint classification, DXF profile import/export, and automatic incremental recomputation.


### First native Sketch Workbench and viewport authoring

- Added a native egui Sketch Workbench to the desktop application. It creates/selects sketches, attaches them to global XY or a persisted body-local reference frame, displays their entities and constraints, and supports construction geometry.
- Numeric authoring currently supports points, line segments, circles, and signed-sweep arcs. UI values are shown in millimetres/degrees and converted to metres/radians for persistent storage.
- Canvas tools now include one-click points, two-click lines, center/radius circles, and three-click counter-clockwise arcs (center, start, end). Click coordinates are projected onto the active sketch plane and use the viewport's physical snap interval.
- Added viewport point, line, and circle placement. Points are placed with one click; lines use start/end clicks; circles use center/radius clicks. Cursor positions are projected onto the active sketch workplane and use the same optional physical snap interval as the viewport cursor display.
- Both CPU preview and WGPU renderers feed the same pointer-to-workplane event path. The placement model is renderer-independent.
- Geometry snap clicks use the same CPU-side BVH candidate path in both renderer modes. Coplanar candidate coordinates take precedence over the physical grid so exact model features are not rounded away; off-plane candidates are rejected rather than silently flattened into a sketch.
- Constraint authoring includes horizontal, vertical, fixed geometry, coincident point anchors, point-to-point distance, parallel, perpendicular, equal-length, angular, and radius constraints. Entity A/B and anchor selectors drive pair relations. Existing constraints can be inspected and removed; entities can be removed when no remaining constraint references them.
- Solver proposal is surfaced in the workbench with residual norm, equation count, iteration count, Jacobian rank/estimated DOF, and explicit accept action. Acceptance remains revision-checked and undoable.
- **Still in progress:** entity/constraint multi-selection, richer dimension labels and glyphs, constraint diagnostics visualization, sketch visibility/solver isolation in the 3D scene, a full property/constraint inspector, and live rubber-band previews for multi-click arc/line tools. Pointer drag-to-edit already previews the move and commits the constraint-aware result through a revision-checked, undoable sketch update.


## CAD profile topology phase

The active branch adds the first kernel-independent sketch profile service and workbench diagnostic action. See [docs/workstreams/CAD_PROFILE_TOPOLOGY.md](docs/workstreams/CAD_PROFILE_TOPOLOGY.md) for its scope and gates and [docs/specifications/SKETCH_PROFILES.md](docs/specifications/SKETCH_PROFILES.md) for the API contract.

This phase detects structurally closed analytic wires and reports open, branched, invalid, or degenerate boundaries. It does not create B-rep faces or solids, classify holes, detect self-intersections, or enable extrusion/revolve. A closed-wire result must never be presented as a solid-validity guarantee.


### Parametric CAD foundation (current workstream)
- OCCT polygonal sketch-prism proof builds a kernel-validated solid with holes; returned BREP bytes are still transient at the application preview boundary.
- Project schema v10 persists native BREP bytes as independent content-addressed sidecar objects and verifies them on load.
- Lazy BREP reload, explicit missing-BREP diagnostics, schema-v9 migration, Save As copying, and corruption tests are included.
- Schema v11 persists ExtrudeFeature design intent with ordered profile entity IDs and a deterministic profile signature.
- Revision-checked add/update/remove commands use inverse-command history for feature undo/redo; source sketches cannot be removed while referenced.
- Sketch and granular entity edits invalidate dependent features; deleted/invalid selected profile entities move the feature to Failed with a repair diagnostic. Undo restores the prior states of changed dependent features.
- A kernel-independent feature factory validates the selected profile and creates a stable signature without mutating the sketch or fabricating BREP.
- Schema v14 adds generated provenance. Migration from v14 creates an empty generated asset list without recategorizing imported geometry. Validate historical projects with populated provenance separately before claiming full compatibility.
- Run `cargo run -p mechalab-desktop --features truck-kernel` for live extrusion. The desktop explicitly recomputes a connected feature tree on demand.
- Publication updates every occurrence of the prior generated result identified by provenance, preserving component IDs and placements. If no occurrence exists, it creates one part. The component, asset, provenance and feature change share one undo step. Older orphaned copies without provenance cannot be safely matched by name.
