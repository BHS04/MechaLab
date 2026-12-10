# Workstream: Desktop Foundation

**Branch:** `work/desktop-foundation`  
**Primary owner:** Desktop / application-core maintainer (assign explicitly in GitHub)  
**Priority:** P0 — foundational  
**Status:** Planned

## Mission

Create the smallest reliable native desktop shell and project lifecycle that all other workstreams can build against. This branch owns the application bootstrap, project/document boundary, command dispatch, and low-end baseline instrumentation.

## Scope

- Rust workspace conventions and Linux development instructions.
- egui/eframe desktop application shell.
- wgpu-backed viewport prototype (a clear fallback/error path is required).
- Basic workspace layout: project tree, viewport, properties/inspector, diagnostics panel.
- Project create/open/save/close lifecycle.
- Stable IDs, versioned project manifest, and minimal document model.
- Validated document commands and a minimal transaction/undo strategy.
- Structured logging and application diagnostics.
- Reference-machine capture and baseline measurement harness.

## Explicitly out of scope

- Parametric sketcher or full CAD feature tree.
- Full assembly solver or physics engine.
- KiCad parsing, MechaSim IPC, and AgriRobot export.
- Plugin hot-unloading.
- Full UI customization and advanced docking behavior.

## Expected achievements

1. A fresh checkout builds and launches on the documented Linux toolchain.
2. The application opens a responsive window with a working viewport placeholder and engineering panels.
3. A user can create a project, add a simple document/component record, save, close, and reopen it.
4. IDs and transforms survive save/reopen without being regenerated.
5. Invalid or unsupported project versions produce actionable diagnostics.
6. UI rendering remains independent from file I/O and long-running operations.
7. A baseline report records hardware, OS, build settings, idle memory, and simple-scene frame times.

## Deliverables

- Minimal desktop app and Cargo workspace integration.
- `mecha-domain`, `mecha-schema`, `mecha-document`, and `mecha-project` initial implementation, or a documented smaller crate split if evidence favors it.
- Project manifest and one versioned sample project.
- Basic command/transaction API.
- Structured logging.
- Linux build/run guide and benchmark baseline.

## Acceptance criteria

- [ ] `cargo check` and `cargo test` pass for the actual workspace.
- [ ] App launches on the reference Linux machine.
- [ ] Create/save/close/reopen flow passes an integration test.
- [ ] Stable IDs, units, and transform conventions are covered by tests.
- [ ] A corrupt or future-schema project fails without overwriting the original.
- [ ] No blocking file operation runs on the UI thread.
- [ ] Baseline measurements are committed under `docs/performance/` or attached to the PR.

## Dependencies and contracts

- Read [Engineering Model](docs/specifications/ENGINEERING_MODEL.md).
- Read [File Formats](docs/specifications/FILE_FORMATS.md).
- Establish the public document and application-service contracts before other workstreams depend on them.
- Keep geometry backend and solver types out of the persistent core schema.

## Test strategy

Unit tests for IDs, transforms, schema validation, and command application. Integration tests for project lifecycle and migration. Manual UI review with a screenshot. Run the empty-editor and simple-scene benchmark on the named reference machine.

## Definition of done

All acceptance criteria pass, sample project and docs are updated, diagnostics are usable, and the PR describes known limitations. This branch must not claim full CAD functionality.
