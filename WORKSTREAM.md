# Workstream: Desktop Foundation

**Branch:** `work/desktop-foundation`  
**Primary owner:** Desktop / application-core maintainer (assign explicitly in GitHub)  
**Priority:** P0 — foundational  
**Status:** Desktop shell, strict native project schema v1, project persistence, native file dialogs, and unsaved-change flow implemented. Latest code changes require a fresh CI run before this status can be considered verified.

## Mission

Create the smallest reliable native desktop shell and project lifecycle that all other workstreams can build against. This branch owns application bootstrap, project/document boundary, command dispatch, application-service boundaries, and low-end baseline instrumentation. Keep these APIs protocol-neutral and useful to the desktop itself; external protocols such as MCP are downstream optional adapters.

## Current implementation

The first implementation slice contains:
- A Rust workspace with `mecha-domain`, `mecha-project`, and `mechalab-desktop`.
- A native egui/eframe 0.38 desktop shell using the current `App::ui` API.
- A strict single-file JSON project schema v1 with project UUID identity, schema version, creation timestamp, and flat component records.
- Project validation for format/schema, global duplicate IDs, blank names, unknown fields, non-finite transforms, quaternion normalization, and positive scales.
- JSON project save/load with a temporary sibling file, file synchronization, and rename.
- Project file reads/writes run on a background worker; results return to the UI through a message channel, and conflicting edits are disabled while the operation is active.
- New/open/save/save-as UI actions using native RFD file dialogs, unsaved-change protection, placeholder component insertion, component list, properties panel, and viewport placeholder.
- Ubuntu GitHub Actions workflow for formatting, Clippy, project-library tests, and desktop cargo check.

This is a foundation only. It does not yet contain a CAD renderer, assembly solver, plugin loader, or physics engine. Native file dialogs and project file I/O run on background workers. Larger-project streaming and cancellation remain future work.

## Remaining scope

- [ ] wgpu viewport prototype beyond the current egui placeholder.
- [ ] Basic document commands, serialized mutation, transactions, document revisions, and undo/redo strategy.
- [ ] Document and application-service APIs for snapshots, queries, validated operations, diagnostics, and change summaries.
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

- [x] `cargo fmt --all -- --check` passes in the previous GitHub Actions run; rerun after current changes.
- [x] `cargo clippy --workspace --all-targets -- -D warnings` passed in the previous GitHub Actions run; rerun after current changes.
- [x] `cargo test --workspace --exclude mechalab-desktop` passed before the current strict-schema tests; rerun after current changes.
- [x] `cargo check -p mechalab-desktop` passed before the current domain change; rerun after current changes.
- [ ] App launches on the Ubuntu reference machine.
- [ ] Create/save/close/reopen desktop flow passes an integration test.
- [x] Native project Open/Save/Save As dialogs are integrated through the XDG Desktop Portal backend.
- [x] New/Open requests protect dirty projects with Save/Discard/Cancel choices.
- [x] Schema v1 fixes project/component UUID identity, flat component records, component kinds, SI translation units, quaternion order, and coordinate convention.
- [x] Schema v1 round-trip and structural validation tests preserve IDs/transform values and reject invalid transforms.
- [x] Unknown fields are rejected; future schema versions are rejected without rewriting the source file.
- [ ] Numerical tests verify quaternion point mapping and transform composition before geometry use.
- [ ] Desktop UI edits use one serialized, validated command path.
- [ ] Active-document snapshots and document revisions have tested application-service contracts for future integrations.
- [ ] Baseline measurements are committed under `docs/performance/` or attached to the PR.

## Dependencies and contracts

- Read [Engineering Model](docs/specifications/ENGINEERING_MODEL.md).
- Read [Native Project Document Schema v1](docs/specifications/PROJECT_SCHEMA_V1.md) for the exact implemented persistence contract.
- Read [File Formats](docs/specifications/FILE_FORMATS.md) for current versus future format boundaries.
- Keep application-service and domain contracts independent from transport protocols; see the optional [MCP integration specification](docs/specifications/MCP_SERVER.md) for future external access.
- Establish the public document and application-service contracts before other workstreams depend on them.
- Keep geometry backend and solver types out of the persistent core schema.

## Test strategy

Unit tests for IDs, transforms, schema validation, and command application. Integration tests for project lifecycle; add migration tests only when a later schema version and explicit migration policy are introduced. Manual UI review with a screenshot. Run the empty-editor and simple-scene benchmark on the named reference machine.

## Definition of done

All acceptance criteria pass, sample project and docs are updated, diagnostics are usable, and the PR describes known limitations. This branch must not claim full CAD functionality.
