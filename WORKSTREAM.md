# Workstream: Desktop Foundation

**Branch:** `work/desktop-foundation`  
**Priority:** P0 — foundational  
**Current branch head at last review:** `892cc347ef6a5a2973e3ee23ddbba753081f9008`  
**Status:** A substantial desktop/CAD foundation is implemented on this branch. This is not yet a release-ready parametric CAD system. The remaining gates are depth-correct selection, overlays, reference-machine measurements, end-to-end desktop lifecycle validation, and additional transaction/recovery hardening.

## Mission and boundaries

Own the native desktop shell, project/document lifecycle, geometry asset boundary, import staging, application commands, and engineering workbench integration. Keep the engineering core deterministic and usable without AI or MCP. MCP remains an optional downstream adapter over stable application services; it must not gate CAD, assembly, kinematics, or simulation work.

## Implemented on this branch

### Desktop and document core
- Rust workspace with domain, project, application, import, kinematics, and desktop crates.
- Native egui/eframe desktop shell, native Open/Save/Save As dialogs, dirty-document protection, background file I/O, component browser/properties, and Undo/Redo.
- Revision-checked application commands, candidate validation before commit, atomic command batches, inverse-command undo/redo, immutable snapshots, and logical savepoints.
- Strict project schemas with sequential in-memory migrations. Current branch schema is v8; it preserves stable project/component/asset/body/frame/joint/lineage identities.
- Content-addressed source and geometry sidecars, digest/length verification, manifest-last save, Save As copying, writer locks, recovery journal, optimistic manifest checks, and conservative sidecar garbage collection.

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
- Current picking is approximate CPU screen-space picking, not depth-correct. Sampled display triangles are not persistent B-rep topology.

## Next implementation priorities

1. **Depth-correct component selection:** add a GPU ID/depth picking path that returns the owning component identity. Keep persistent face/edge/vertex topology selection as a separate contract; never expose sampled triangle indices as CAD topology.
2. **Viewport overlays:** restore the grid in WGPU mode and add depth-aware edge/wire overlays without corrupting scene depth.
3. **Numerical transform gates:** add explicit quaternion point-mapping, nested transform composition, inverse, and normal-matrix property tests before further geometry features depend on them.
4. **Reference-machine performance:** record frame time, first-mesh latency, upload bytes, peak host/GPU memory, cache hit/eviction behavior, and frame-budget saturation on the documented low-memory Linux machine.
5. **Lifecycle and crash tests:** add create/save/close/reopen integration coverage, persistent import-parser staging/progress journal, process-kill/power-loss crash injection, and progress/cancellation for large imports.
6. **CAD fidelity:** validate more externally authored STEP/IGES samples and supported OCCT versions; extend appearance/constraint adapters only with explicit source-format evidence.
7. **Broader document services:** add query/change-summary contracts and command coverage as geometry, assembly, and simulation operations expand.

## Explicitly not complete

- Native primitive creation and editable B-rep/parametric feature history.
- General 3D nonlinear position-constraint solver, driven-motion timeline, and velocity/acceleration analysis.
- Physics runtime, contact/collision authoring, actuator models, and co-simulation.
- Depth-correct picking, persistent topology selection, full viewport overlays, and measured performance baselines.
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
