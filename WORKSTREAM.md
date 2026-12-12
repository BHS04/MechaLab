# Workstream: Desktop Foundation

**Branch:** `work/desktop-foundation`  
**Primary owner:** Desktop / application-core maintainer (assign explicitly in GitHub)  
**Priority:** P0 — foundational  
**Status:** Desktop shell, schema v2 migration, content-addressed geometry sidecar, OBJ/STL/glTF/GLB import, optional OCCT STEP path, persistent assembly bodies/frames/joints, Assembly Workbench, and deterministic kinematics services are implemented on this branch. The current importer/assembly changes are undergoing full CI. Native GUI/dialog interaction has not been manually exercised.

## Mission

Create the smallest reliable native desktop shell and project lifecycle that all other workstreams can build against. This branch owns application bootstrap, project/document boundary, command dispatch, application-service boundaries, and low-end baseline instrumentation. Keep these APIs protocol-neutral and useful to the desktop itself; external protocols such as MCP are downstream optional adapters.

## Current implementation

The first implementation slice contains:
- A Rust workspace with `mecha-domain`, `mecha-project`, `mecha-application`, `mecha-import`, `mecha-kinematics`, and `mechalab-desktop`.
- A native egui/eframe 0.38 desktop shell using the current `App::ui` API.
- Strict JSON project schema v1 with deterministic v2 migration; v2 stores geometry metadata, asset references, rigid bodies, body-local reference frames, and joint records.
- Project validation for format/schema, global duplicate IDs, blank names, unknown fields, non-finite transforms, quaternion normalization, and positive scales.
- A protocol-neutral `mecha-application` crate with revision-checked project/component commands, candidate validation before commit, atomic multi-command batches, inverse-command undo/redo, and immutable document snapshots for background I/O.
- A backend-independent `mecha-kinematics` crate with nominal planar/spatial mobility analysis, assembly graph validation, grounded-body connectivity diagnostics, and a planar four-bar position solver with both branches and closure residual.
- A separate `mecha-import` crate for OBJ/STL/glTF/GLB and optional Open CASCADE STEP import; it preserves source bytes and emits normalized mesh objects with explicit unit/axis rules.
- A content-addressed JSON sidecar store that writes/verifies assets before committing the project manifest; Save As copies referenced sidecar objects.
- An Assembly Workbench to create rigid bodies, body-local frames, joints, and grounded-body changes through undoable application commands; saved joint topology feeds mobility diagnostics.
- A desktop Kinematics Workbench with mm/degree input, assembly-branch selection, mobility output, solved linkage angles/joint coordinates, closure-error reporting, toggle warning, and schematic preview. It does not edit saved project data.
- Savepoints tied to logical document states, so saving a snapshot cannot incorrectly clear dirty state after later edits.
- Desktop component insertion and Undo/Redo controls routed through the application command session.
- JSON project save/load with a temporary sibling file, file synchronization, and rename.
- Project file reads/writes run on a background worker; results return to the UI through a message channel, and conflicting edits are disabled while the operation is active.
- New/open/save/save-as UI actions using native RFD file dialogs, unsaved-change protection, placeholder component insertion, component list, properties panel, and viewport placeholder.
- Ubuntu GitHub Actions workflow for formatting, Clippy, project-library tests, and desktop cargo check.

This is a foundation only. It does not yet contain a geometry-backed CAD viewport, editable B-rep/parametric feature history, general 3D nonlinear assembly solver, motion timeline, plugin loader, or physics engine. STEP requires the optional native OCCT build feature; IGES/DXF and native proprietary CAD files are not directly supported. The current viewport remains a placeholder. Native file dialogs, imports, and project file I/O run on background workers. Larger-project streaming, progress reporting, and cancellation remain future work.

## Remaining scope

- [ ] wgpu viewport prototype beyond the current egui placeholder.
- [x] Initial document commands, revision checks, atomic multi-command transactions, and bounded inverse-command undo/redo.
- [x] Immutable document snapshots and exact logical-state savepoints for asynchronous save.
- [x] Initial backend-independent kinematics services: nominal mobility estimates and planar four-bar position solving.
- [x] Desktop Kinematics Workbench for exploratory four-bar analysis and schematic preview; no persisted assembly mutation.
- [x] Persist assembly bodies, reference frames, and six ideal joint types in schema v2 with deterministic v1 migration.
- [x] Assembly Workbench creates/removes rigid bodies, reference frames, and joints; switches grounding and analyses the saved graph.
- [x] Content-addressed source/mesh sidecar storage, manifest-last save, Save As asset copy, and default OBJ/STL/glTF/GLB import.
- [ ] Broader document/application query services, change notifications, and command coverage for geometry, assembly, connections, and simulation domains.
- [ ] Add persistent multi-file staging/recovery journal, cross-process writer arbitration, orphan-asset garbage collection, crash-injection tests, and import progress/cancellation.
- [ ] Explicit transaction participants for future operations that span external assets, solver state, or integration processes.
- [ ] Larger-project streaming, cancellation, and progress reporting.
- [ ] Reference-machine capture and baseline performance measurement.
- [ ] Manual Ubuntu app launch and native-dialog exercise.
- [ ] Numerical transform mapping/composition tests before geometry backends depend on the convention.

## Expected achievements

1. A fresh checkout builds and launches on the documented Linux toolchain.
2. The application opens with a responsive viewport and engineering panels.
3. A user can create a project, add a simple component record, save, close, and reopen it.
4. IDs and transforms survive save/reopen without being regenerated.
5. Invalid or unsupported project versions produce actionable diagnostics.
6. UI rendering remains independent from file I/O and long-running operations.
7. A baseline report records hardware, OS, build settings, idle memory, and simple-scene frame times.

## Acceptance criteria

- [x] Format, Clippy, workspace library-test (41 tests), and desktop-check gates passed with the interactive Kinematics Workbench on the code-bearing head ([PR run #48736860537](https://github.com/BHS04/MechaLab/actions/runs/48736860537); [push run #48736852682](https://github.com/BHS04/MechaLab/actions/runs/48736852682)).
- [ ] App launches on the Ubuntu reference machine.
- [ ] Create/save/close/reopen desktop flow passes an integration test.
- [x] Native project Open/Save/Save As dialogs are integrated through the XDG Desktop Portal backend.
- [x] New/Open requests protect dirty projects with Save/Discard/Cancel choices.
- [x] Schema v1 fixes project/component UUID identity, flat component records, component kinds, SI translation units, quaternion order, and coordinate convention.
- [x] Schema v1 round-trip and structural validation tests preserve IDs/transform values and reject invalid transforms.
- [x] Unknown fields are rejected; future schema versions are rejected without rewriting the source file.
- [ ] Numerical tests verify quaternion point mapping and transform composition before geometry use.
- [x] Desktop component insertion and Undo/Redo use the revision-checked, validated application command path.
- [x] Active-document snapshots, revision checks, and savepoint semantics have application-service tests.
- [ ] All future mutating UI controls use this same command path; no direct document mutations are permitted.
- [ ] Broader query/change-summary contracts are established before other workstreams consume them.
- [ ] Mobility estimates are connected to a persisted assembly model only after the assembly schema and reference-frame contract are reviewed.
- [x] A desktop analysis workbench exercises the planar four-bar solver without changing project files.
- [ ] Baseline measurements are committed under `docs/performance/` or attached to the PR.

## Dependencies and contracts

- Read [Engineering Model](docs/specifications/ENGINEERING_MODEL.md).
- Read [Native Project Document Schema v1](docs/specifications/PROJECT_SCHEMA_V1.md) for the exact implemented persistence contract.
- Read [File Formats](docs/specifications/FILE_FORMATS.md) for current versus future format boundaries.
- Keep application-service and domain contracts independent from transport protocols; see the [Document Commands contract](docs/specifications/DOCUMENT_COMMANDS.md) and optional [MCP integration specification](docs/specifications/MCP_SERVER.md).
- Establish the public document and application-service contracts before other workstreams depend on them.
- Keep geometry backend and solver types out of the persistent core schema.

## Test strategy

Unit tests for IDs, transforms, schema validation, revision guards, atomic single-command and batch failure, batch undo/redo as one step, component rename/transform undo-redo, insertion-order restoration, savepoints, and history limits. Integration tests for project lifecycle; add migration tests only when a later schema version and explicit migration policy are introduced. Manual UI review with a screenshot. Run the empty-editor and simple-scene benchmark on the named reference machine.

## Definition of done

All acceptance criteria pass, sample project and docs are updated, diagnostics are usable, and the PR describes known limitations. This branch must not claim full CAD functionality.
