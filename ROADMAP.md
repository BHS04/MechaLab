# MechaLab Roadmap

**Status:** Planning baseline. Dates are intentionally omitted until the reference hardware, MechaSim interfaces, and first proof-of-concepts are measured.

## Delivery policy

Work is organized as independently reviewable workstreams. A milestone is complete only when its exit criteria are demonstrated and its tests/docs are merged to `main`. Branch descriptions and this roadmap describe intended achievements, not completed functionality.

**Interoperability and assistance contract:** [CAD Interoperability and Kinematic Assistance](docs/specifications/CAD_INTEROPERABILITY_AND_KINEMATIC_ASSISTANCE.md) defines import fidelity levels, native-adapter strategy, assembly interchange manifests, kinematic intelligence layers, optional MCP/agent boundaries, and acceptance gates. Planned capabilities in that document are not implemented merely because they are specified.

## Phase 0 — Architecture and risk reduction

**Objective:** Prove the riskiest technical assumptions before committing to large implementation work.

Achievements:
- [ ] Record the minimum reference machine: CPU, RAM, GPU, OS, graphics driver, and storage.
- [x] Build the egui/eframe + wgpu viewport foundation with bounded CPU preview; reference-machine memory/frame-time baselines remain open.
- [ ] Import and tessellate representative STEP geometry with Truck; document missing/unsupported cases.
- [x] Define and test the optional Rust-side XCAF helper protocol, import adapter, immutable source staging, and bounded process-group supervisor using synthetic/fake-process fixtures.
- [x] Implement and build the opt-in Open CASCADE/XCAF helper; CI compiles it and round-trips an OCCT-generated STEP assembly with UTF-8 names, a shared part definition, a reusable subassembly instantiated twice, seven distinct occurrence records, nested local placements, a 90-degree rotation, and unit conversion.
- [x] Validate an externally authored FreeCAD-project AP214 assembly export (10 product definitions, 9 assembly-use links) on Arch Linux OCCT, in addition to the external FreeCAD STEP part and Mayo IGES fixtures.
- [ ] Validate externally authored STEP and IGES files from multiple CAD systems and supported OCCT installations before switching the default STEP importer; the legacy geometry-only `step-import` path remains available.
- [ ] Run Rapier body, contact, and joint examples on the reference machine.
- [ ] Prototype a separate four-bar position-constraint solver; do not assume the physics engine is a CAD assembly solver.
- [ ] Inventory MechaSim's real APIs, file formats, licensing, and execution model.
- [x] Define strict native project schema v1 and deterministic in-memory migration to schema v2 while preserving project/component UUIDs.
- [x] Implement the v2 geometry asset registry, rigid bodies, reference frames, joint records, and JSON-manifest + content-addressed sidecar persistence.
- [x] Implement digest verification, manifest-last writes, Save As sidecar copy, and v1 migration tests.
- [x] Add schema v3 import-lineage records, source identity mappings, strict validation, and sequential migration from v1/v2.
- [x] Add schema v4 parent-component hierarchy with deterministic migration from schema v3.
- [x] Add schema v5 source-file length-unit provenance, strict validation, and sequential v1-v4 migration.
- [x] Add schema v6 per-component uniform sRGBA appearance, strict channel validation, and sequential v1-v5 migration.
- [x] Add schema v7 definition-local cylindrical analytic features to reusable geometry assets, strict validation, and sequential v1-v6 migration.
- [x] Add schema v8 validated per-face sRGBA index ranges to reusable geometry assets, with strict range validation and sequential v1-v7 migration.
- [x] Add undoable lineage commands and an atomic approved-import transaction that writes source/component mappings with geometry changes.
- [x] Persist and verify approved source snapshots in the content-addressed sidecar; include them in Save As copying.
- [x] Add durable manifest-last save journals, cross-process project writer locks, interrupted-save recovery, optimistic manifest fingerprint checks, and conservative sidecar garbage collection with rollback/conflict/stale-writer tests.
- [ ] Add a separate persistent import-parser staging/progress journal and process-kill/power-loss crash-injection tests; the save journal does not claim to recover in-flight parsing.

**Exit gate:** A short decision record contains results, limitations, build instructions, and measured resource use for each experiment.

## Phase 1 — Desktop and project foundation

**Objective:** Deliver a usable application shell and durable engineering document model. Keep clean application-service boundaries for the desktop and future integrations.

Achievements:
- [ ] Rust workspace builds on the Linux reference machine.
- [ ] Desktop opens with a responsive viewport and project/document panels.
- [ ] Create, save, close, and reopen a project.
- [x] Strict historical schemas v1-v8 and current schema v9 define stable UUID identity, component parentage, geometry references, assembly bodies/frames/joints, source import identity, original CAD unit contexts, component and per-face appearance, SI units, coordinate/quaternion conventions, and persistent planar sketches.
- [x] Schema v1-v8 documents migrate sequentially to v9 in memory without regenerating existing UUIDs; the source file is rewritten only on save. The v9 migration adds an empty sketches collection.
- [x] Initial document commands use revision checks, validate candidate state before commit, support atomic multi-command batches, and provide bounded undo/redo.
- [x] Desktop component insertion and Undo/Redo use the application command path rather than mutating document records directly.
- [x] Add the lineage-aware reconciliation apply service and atomic import approval path.
- [x] Connect the desktop preview to explicit create-new/update-existing lineage selection, source identity policy disclosure, and approval controls.
- [x] Add a deterministic application-layer detachment preview query with component/dependency counts, explicit desktop checkbox approval, and backend protection for components, geometry, bodies, frames, and joints.
- [ ] Implement source-complete destructive CAD removal planning separately, with dependency migration/retargeting and explicit delete confirmation; current detachment must never be interpreted as CAD deletion.
- [x] Expand application services with renderer-independent geometry snapping, workplane frame/intersection queries, sketch anchor/bounds/constraint residual queries, validated native sketch-entity translation, analytic point/line/circle/arc hit testing, and revision-checked sketch CRUD/solve operations. Change notifications and external transaction participants remain open.
- [x] CI runs formatting, Clippy, workspace tests, native OCCT/XCAF STEP and IGES fixture tests, and default/native-feature desktop builds.

**Exit gate:** A saved sample project can be reopened without losing component identity or transforms, with document integrity and lifecycle tests passing.

## Phase 2 — Geometry and assembly

**Objective:** Display and assemble real mechanical components.

Achievements:
- [x] Import OBJ, STL, glTF, and GLB in the default build. glTF/GLB preserve all scenes, nested node hierarchy, reusable mesh/node definitions, occurrence-local transforms, and uniform PBR base color where supported primitives agree; GLB embedded-buffer and multi-scene fixtures verify this path. External glTF resources are constrained by per-file and aggregate limits.
- [x] Add optional Open CASCADE STEP import for Linux builds with the `step-import` feature and native OCCT dependencies.
- [x] Add opt-in IGES import through the native OCCT/XCAF helper, retaining IGES global-section units separately from transferred XCAF document units.
- [x] Add 3MF Core package import with model-unit conversion, reusable object geometry, build/component hierarchy, local transforms, and validated uniform base-material appearance.
- [x] Add a bounded mesh-inspection viewport with nested SI transforms, per-face appearance ranges, standard camera controls, lazy verified sidecar loading, display LOD/cache/frame budgets, and BVH CPU component picking. Sampled display triangles are not authoritative CAD topology.
- [x] Add a depth-buffered WGPU mesh pass with offscreen color/depth targets, view-projection uniforms, egui compositing, and a bounded CPU fallback. GPU picking uses a depth-tested integer component-ID target with asynchronous one-pixel readback; the CPU fallback uses a BVH over bounded display triangles.
- [x] Add shared definition-local GPU mesh buffers with a deterministic 256 MiB LRU cache keyed by source mesh SHA-256, canonical face-appearance digest, and display-LOD stride. Apply nested model/normal transforms, component appearance overrides, and selection highlighting per instance. Normal WGPU frames fit the scene from source-wide local AABBs rather than transforming every triangle on the CPU.
- [x] Cull off-screen GPU instances using conservative projected local-AABB bounds in the orthographic viewport; defer mesh uploads until an instance is visible and apply the 250,000-triangle frame budget to visible instances.
- [x] Add depth-correct WGPU component picking with an `R32Uint` ID pass, shared scene depth, asynchronous one-pixel readback, generation-based stale-result rejection, latest-click queuing, and CPU fallback when unsupported.
- [x] Restore the XY ground grid in WGPU rendering with a bounded `LineList` pass that loads scene color/depth, tests `LessEqual` against the scene depth, and never writes depth; keep the CPU grid fallback.
- [ ] Define persistent B-rep topology selection, complete construction-plane semantics and clip-volume handling where required, and measure frame/memory baselines on reference CPU/integrated-GPU machines; depth-aware display-mesh outlines, body reference-frame overlays, configurable workplanes, and grid controls are implemented but are not persistent B-rep topology. See [viewport rendering specification](docs/specifications/VIEWPORT_RENDERING.md).
- [ ] Add DXF, Parasolid, URDF/SDF, and verified native source-application adapters.
- [x] Preserve STEP and IGES XCAF source hierarchy where present, reusable definitions, distinct occurrence identities, names, local placements, and definition-local mesh geometry through the opt-in native helper; materialize them as parented project components with lineage mappings.
- [x] Preserve uniform XCAF definition-level surface/generic color as per-component sRGBA display appearance through the opt-in import path and schema v6; Keep/placement-only updates preserve user appearance and geometry replacement is undoable.
- [x] Persist validated definition-local cylindrical surface descriptors (axis, radius, axial extent) on reusable geometry assets in schema v7; repeated component occurrences share the same analytic geometry metadata.
- [x] Add read-only assembly-space cylindrical feature queries with full nested affine transforms, non-circular-transform diagnostics, and explicit-tolerance coaxial surface-pair candidates; never infer joints automatically from cylinder geometry.
- [x] Preserve native XCAF per-face surface/generic sRGBA colors as definition-local triangle-index ranges in schema v8; repeated occurrences share geometry styling without duplicating mesh data.
- [ ] Expand STEP appearance preservation beyond the current face-range sRGBA preview: retain edge colors, layer-derived appearance, SHUO instance overrides, visual-material properties/textures, and map supported source mates/constraints through separately validated adapters. Do not infer joints from geometry or labels; see [ADR-0013](docs/architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md) and the [STEP XCAF helper bridge specification](docs/specifications/STEP_XCAF_HELPER_BRIDGE.md).
- [ ] Create native primitive solids and a real B-rep editing path.
- [x] Store original source files and normalized triangle meshes as immutable content-addressed sidecar objects.
- [x] Persist component instances, rigid bodies, body-local reference frames, and six ideal joint types in schema v2.
- [x] Implement first standalone planar/spatial nominal mobility analysis with ground-connectivity and invalid-reference diagnostics (initial branch implementation).
- [x] Implement a planar four-bar position solver returning both assembly branches and closure residual (initial branch implementation).
- [x] Implement project-aware mating-frame coincidence/axis compatibility checks with residuals, configurable tolerances, nested component-transform composition, and read-only desktop reporting.
- [x] Implement read-only single-joint mating-frame correction previews with revision/tolerance binding, grounded-body protection, and before/after reports for every connected joint.
- [x] Implement a separate revision-checked, explicitly confirmed mating-frame correction apply command with tamper/stale-preview rejection, nested rigid-subassembly handling, connected-joint impact reporting, and undo.
- [x] Build a bounded nonlinear planar sketch solver with damped least-squares iteration, numerical Jacobian/rank and estimated-DOF reporting, residual diagnostics, and revision-bound non-mutating solve previews. Sparse large-sketch solving and robust redundant-constraint classification remain open.
- [x] Connect persisted body/joint records to nominal planar/spatial mobility analysis and show connectivity/DOF diagnostics in the Assembly Workbench.
- [x] Add a standalone driven four-bar timeline with analytical velocity/acceleration and a schematic preview.
- [ ] Bind driven motion to a saved, geometry-backed assembly and verify it after reopening.
- [x] Add a standalone desktop Kinematics Workbench for four-bar dimensions, input pose, branch selection, nominal mobility, closure diagnostics, and schematic preview.

**Exit gate:** A user can import a small assembly, validate mating frames, constrain it, drive a joint, and save/reopen it.

## Phase 3 — Interactive physics and actuators

**Objective:** Move from geometric animation to force-driven behavior.

Achievements:
- [ ] Integrate Rapier behind a physics adapter.
- [ ] Generate or author simplified collision shapes.
- [ ] Add gravity, contact, friction, and simulation pause/reset.
- [ ] Add a documented DC motor model with units and parameter ranges.
- [ ] Couple motor torque to a shaft/wheel and observe speed/current.
- [ ] Store simulation settings and results metadata.

**Exit gate:** A small motor-driven wheeled assembly moves under a bounded, repeatable simulation with telemetry.

## Phase 4 — PCB and MechaSim integration

**Objective:** Connect physical and electrical representations without duplicating MechaSim functionality.

Achievements:
- [ ] Import PCB outline and 3D board/component geometry.
- [ ] Import or consume connectivity/netlist data through a verified KiCad workflow.
- [ ] Map PCB component references and pins to stable MechaLab component/port IDs.
- [ ] Implement a versioned MechaSim adapter using verified interfaces.
- [ ] Define master-clock and data-exchange behavior.
- [ ] Demonstrate a driver/motor electrical-to-mechanical signal path.

**Exit gate:** A saved project contains a traceable PCB-to-driver-to-motor-to-wheel connection and a reproducible co-simulation example.

## Phase 5 — Validation and AgriRobot export

**Objective:** Produce useful engineering diagnostics and portable robot artifacts.

Achievements:
- [ ] Validate joint connectivity, degrees of freedom, and solver status.
- [ ] Check geometry clearances and PCB/enclosure interference.
- [ ] Check configured voltage/current/torque limits against supplied component data.
- [ ] Produce a report that includes assumptions, model versions, and warnings.
- [ ] Export GLB visual assets and an appropriate URDF/SDF representation.
- [ ] Load a sample robot into AgriRobot without reconstructing its assembly by hand.

**Exit gate:** The rover demonstration completes from project creation through validation and AgriRobot hand-off.

## Phase 6 — Extensibility and higher fidelity

Candidate work, not first-release commitments:
- [x] Establish the persistent sketch foundation: schema v9 geometry/constraint records, strict v8 migration, validation, revision-aware CRUD commands, and analytic residual/bounds queries.
- [x] Add a bounded nonlinear planar solver with residuals, numerical Jacobian rank/DOF estimates, explicit statuses, and a non-mutating solve proposal for small-to-medium sketches.
- [x] Add a first native Sketch Workbench with numeric point/line/circle/arc authoring, viewport point/line/circle/arc placement, pairwise geometric/dimensional constraints, and explicit solve preview/accept.
- [ ] Complete constrained drag behavior, live dimensional/geometric constraint tools and diagnostics; direct viewport entity picking now uses analytic geometry distances and an eight-pixel workplane tolerance; native points, lines, circles, and arcs render in the active sketch workplane with selected-entity highlighting; selected-entity dragging translates the complete constraint-connected component in one revision-checked, undoable sketch transaction; pointer-move frames show a green/red translated geometry ghost with direct per-constraint residual feedback (no nonlinear solve per frame), while mouse release still runs the solver-backed validation before commit; components containing Fixed constraints are rejected; solve previews expose per-equation residual, satisfaction, unit, maximum residual, and DOF/rank diagnostics. Pressing Q over the viewport opens a cursor-centered radial menu for Select, Point, Line, Circle, Arc, Construction toggle, physical Grid snap toggle, and Constraint annotations visibility; the sketch panel exposes an editable grid interval and annotation checkbox; drag snapping quantizes the translation delta in the same application service for both the live ghost and the release-time solver/commit path. Constraint labels are anchored from analytic entity/point references and show live residual values with satisfied, violated, and invalid visual states. Live placement previews and the validated renderer-independent translation services are implemented. Build sparse large-sketch solving, robust redundancy/branch management, and feature history.
- More robust closed-loop multibody dynamics.
- FMI 3.x import/export.
- Hydraulic/pneumatic co-simulation via MechaSim.
- Thermal and structural solver adapters.
- Scripting and third-party plugin SDK.
- Optional MCP adapter for third-party automation clients over reviewed, versioned application services. The core CAD and engineering features remain usable without MCP or AI.
- Any remote MCP access only after a dedicated threat model, security review, and explicit opt-in design.
- Additional operating systems and GPU backends.
- Component library and manufacturer-data management.

## Workstream dependencies

1. Desktop foundation establishes project/document APIs.
2. Plugin platform establishes capability discovery and adapter contracts.
3. CAD geometry depends on the project asset model and geometry abstraction.
4. Assembly/kinematics depends on stable body IDs, transforms, and geometry references.
5. Simulation depends on assembly/body identity and explicit units.
6. Engineering integrations depend on project IDs, typed ports, IPC contracts, and simulation lifecycle.
7. AgriRobot export depends on a stable assembly and component model.

Workstreams may prototype in parallel, but merge order must respect the API dependencies above.
