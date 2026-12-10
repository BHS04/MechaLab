# Workstream: Desktop Foundation

**Branch:** `work/desktop-foundation`  
**Primary owner:** Desktop / application-core maintainer (assign explicitly in GitHub)  
**Priority:** P0 — foundational  
**Status:** Desktop shell, project persistence, native file dialogs, and unsaved-change flow implemented. Latest Ubuntu GitHub Actions run passes formatting, Clippy, library tests, and desktop compilation.

## Mission

Create the smallest reliable native desktop shell and project lifecycle that all other workstreams can build against. This branch owns application bootstrap, project/document boundary, command dispatch, the live-document application-service boundary, and low-end baseline instrumentation. It must leave a stable seam for MCP clients without coupling the core to an AI provider.

## Current implementation

The first implementation slice contains:
- A Rust workspace with `mecha-domain`, `mecha-project`, and `mechalab-desktop`.
- A native egui/eframe 0.38 desktop shell using the current `App::ui` API.
- A project document with stable UUID identity, schema version, creation timestamp, and component records.
- Project validation for format/schema, duplicate IDs, empty names, non-finite transforms, quaternion normalization, and positive scales.
- JSON project save/load with a temporary sibling file and rename.
- Project file reads/writes run on a background worker; results return to the UI through a message channel, and conflicting edits are disabled while the operation is active.
- New/open/save/save-as UI actions using native RFD file dialogs, unsaved-change protection, placeholder component insertion, component list, properties panel, and viewport placeholder.
- Ubuntu GitHub Actions workflow for formatting, Clippy, project-library tests, and desktop cargo check.

This is a foundation only. It does not yet contain a CAD renderer, assembly solver, plugin loader, or physics engine. Native file dialogs and project file I/O run on background workers. Larger-project streaming and cancellation remain future work.

## Remaining scope

- [ ] wgpu viewport prototype beyond the current egui placeholder.
- [ ] Basic document commands, serialized mutation, transactions, document revisions, and undo/redo strategy.
- [ ] Protocol-neutral application-service API for document snapshots, queries, commands, diagnostics, and change summaries.
- [ ] Local IPC contract and security prototype for connecting MCP processes to the active desktop document.
- [ ] Read-only MCP stdio proof of concept against the live, unsaved document; mutation tools remain gated on the command/transaction system.
- [ ] Larger-project streaming, cancellation, and progress reporting.
- [ ] Reference-machine capture and baseline performance measurement.
- [ ] CI result review and fixes from actual GitHub Actions runs.

## Expected achievements

1. A fresh checkout builds and launches on the documented Linux toolchain.
2. The application opens with a responsive viewport and engineering panels.
3. A user can create a project, add a simple component record, save, close, and reopen it.
4. IDs and transforms survive save/reopen without being regenerated.
5. Invalid or unsupported project versions produce actionable diagnostics.
6. UI rendering remains independent from file I/O and long-running operations.
7. A baseline report records hardware, OS, build settings, idle memory, and simple-scene frame times.

## Acceptance criteria

- [x] `cargo fmt --all -- --check` passes in GitHub Actions.
- [x] `cargo clippy --workspace --all-targets -- -D warnings` passes in GitHub Actions.
- [x] `cargo test --workspace --exclude mechalab-desktop` passes in GitHub Actions.
- [x] `cargo check -p mechalab-desktop` passes in GitHub Actions.
- [ ] App launches on the Ubuntu reference machine.
- [ ] Create/save/close/reopen flow passes an integration test.
- [x] Native project Open/Save/Save As dialogs are integrated through the XDG Desktop Portal backend.
- [x] New/Open requests protect dirty projects with Save/Discard/Cancel choices.
- [ ] Stable IDs, units, and transform conventions are covered by tests.
- [ ] Desktop UI edits and future MCP edits share one serialized, validated command path.
- [ ] Active-document snapshots and document revisions have tested application-service contracts.
- [ ] A corrupt or future-schema project fails without overwriting the original.
- [x] Project open/save file I/O runs off the UI thread.
- [ ] Baseline measurements are committed under `docs/performance/` or attached to the PR.

## Dependencies and contracts

- Read [Engineering Model](docs/specifications/ENGINEERING_MODEL.md).
- Read [File Formats](docs/specifications/FILE_FORMATS.md).
- Read [MCP Server and Agent Integration](docs/specifications/MCP_SERVER.md) before adding AI/client-facing APIs.
- Establish the public document and application-service contracts before other workstreams depend on them.
- Keep geometry backend and solver types out of the persistent core schema.

## Test strategy

Unit tests for IDs, transforms, schema validation, and command application. Integration tests for project lifecycle and migration. Manual UI review with a screenshot. Run the empty-editor and simple-scene benchmark on the named reference machine.

## Definition of done

All acceptance criteria pass, sample project and docs are updated, diagnostics are usable, and the PR describes known limitations. This branch must not claim full CAD functionality.
