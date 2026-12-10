# Workstream: Desktop Foundation

**Branch:** `work/desktop-foundation`  
**Primary owner:** Desktop / application-core maintainer (assign explicitly in GitHub)  
**Priority:** P0 — foundational  
**Status:** Desktop shell, strict native project schema v1, and the initial revisioned document command/session layer are implemented. The command-layer code passed formatting, Clippy, library tests, and desktop compilation in GitHub Actions; the latest documentation-only head is being rechecked. Native GUI/dialog behavior has not been manually exercised.

## Mission

Create the smallest reliable native desktop shell and project lifecycle that all other workstreams can build against. This branch owns application bootstrap, project/document boundary, command dispatch, application-service boundaries, and low-end baseline instrumentation. Keep these APIs protocol-neutral and useful to the desktop itself; external protocols such as MCP are downstream optional adapters.

## Current implementation

The first implementation slice contains:
- A Rust workspace with `mecha-domain`, `mecha-project`, and `mechalab-desktop`.
- A native egui/eframe 0.38 desktop shell using the current `App::ui` API.
- A strict single-file JSON project schema v1 with project UUID identity, schema version, creation timestamp, and flat component records.
- Project validation for format/schema, global duplicate IDs, blank names, unknown fields, non-finite transforms, quaternion normalization, and positive scales.
- A protocol-neutral `mecha-application` crate with revision-checked project/component commands, candidate validation before commit, atomic multi-command batches, inverse-command undo/redo, and immutable document snapshots for background I/O.
- Savepoints tied to logical document states, so saving a snapshot cannot incorrectly clear dirty state after later edits.
- Desktop component insertion and Undo/Redo controls routed through the application command session.
- JSON project save/load with a temporary sibling file, file synchronization, and rename.
- Project file reads/writes run on a background worker; results return to the UI through a message channel, and conflicting edits are disabled while the operation is active.
- New/open/save/save-as UI actions using native RFD file dialogs, unsaved-change protection, placeholder component insertion, component list, properties panel, and viewport placeholder.
- Ubuntu GitHub Actions workflow for formatting, Clippy, project-library tests, and desktop cargo check.

This is a foundation only. It does not yet contain a CAD renderer, assembly solver, plugin loader, or physics engine. Native file dialogs and project file I/O run on background workers. Larger-project streaming and cancellation remain future work.

## Remaining scope

- [ ] wgpu viewport prototype beyond the current egui placeholder.
- [x] Initial document commands, revision checks, atomic multi-command transactions, and bounded inverse-command undo/redo.
- [x] Immutable document snapshots and exact logical-state savepoints for asynchronous save.
- [ ] Broader document/application query services, change notifications, and command coverage for geometry, assembly, connections, and simulation domains.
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

- [x] `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace --exclude mechalab-desktop`, and `cargo check -p mechalab-desktop` passed with the command-session implementation in GitHub Actions ([PR run #48666031305](https://github.com/BHS04/MechaLab/actions/runs/48666031305)). The later documentation-only commits trigger a fresh run.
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
