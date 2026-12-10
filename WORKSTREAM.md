# Workstream: Plugin Platform and CI

**Branch:** `work/plugin-platform`  
**Primary owner:** Platform / integration maintainer (assign explicitly in GitHub)  
**Priority:** P0 — cross-cutting  
**Status:** Planned

## Mission

Establish a small capability-registration system and safe extension boundaries. Make the built-in modules discoverable through the same capability contracts that future plugins will use. Add reliable repository automation.

## Scope

- Plugin manifest schema and validation.
- Capability IDs and version negotiation.
- Built-in plugin registration and lifecycle.
- Host services: logging, project snapshots, validated command submission, asset access, event publishing, and diagnostics.
- External-process plugin contract and local IPC prototype.
- Plugin dependency and permission declarations.
- Failure containment and graceful shutdown.
- CI for formatting, linting, tests, and supported Linux build.
- Plugin example and developer documentation.

## Important implementation constraint

Do not begin with arbitrary Rust dynamic-library loading. Rust's native ABI is not stable. First implement built-in capability registration and an external-process boundary. A C-compatible dynamic ABI may be introduced only after its ownership, allocator, versioning, panic, and lifecycle rules are documented and tested.

Native in-process plugins are trusted code and are not sandboxed. Prefer process isolation for external or untrusted engines. Hot-unloading is out of scope.

## Expected achievements

1. A plugin manifest can be parsed, validated, and rejected with a useful error.
2. The host can register, discover, query, initialize, and shut down built-in capabilities.
3. Capability names and versions are stable and documented.
4. A sample external worker can complete handshake, report capabilities, accept a model-load request, and return a typed response.
5. Malformed messages, timeouts, and worker termination do not corrupt the project.
6. A plugin cannot directly mutate core document state; it must submit validated commands.
7. CI runs the repository's real build/test commands and reports failures.

## Deliverables

- `mecha-plugin-api` and `mecha-plugin-host` initial crates.
- Manifest schema and sample plugin manifest.
- Capability registry and lifecycle state machine.
- Versioned IPC schema and sample external worker.
- Permission/capability model.
- CI workflows and contributor guidance.
- Plugin developer example.

## Acceptance criteria

- [ ] Valid and invalid manifests have automated tests.
- [ ] API major-version mismatch is rejected.
- [ ] Unknown optional capability is handled without crashing the host.
- [ ] Required missing capability prevents initialization with a clear diagnostic.
- [ ] External worker handshake and one request/response integration test pass.
- [ ] Worker crash/timeout is detected and reported.
- [ ] Core project state changes only through host-validated commands.
- [ ] CI executes formatting, linting, and tests on pull requests.
- [ ] No plugin is described as sandboxed unless actual OS isolation is implemented and tested.

## Dependencies and contracts

- Coordinate with desktop foundation for host lifecycle and command submission.
- Coordinate with engineering integrations for the MechaSim external-process protocol.
- Keep plugin manifest version separate from runtime message protocol version.
- See [Plugin System](docs/specifications/PLUGIN_SYSTEM.md).

## Test strategy

Manifest fixtures, protocol compatibility tests, malformed-message tests, process crash/timeout tests, lifecycle tests, and CI validation against a clean checkout.

## Definition of done

The host can run built-in capabilities and one isolated sample worker with clear diagnostics. Dynamic library loading is not required for this milestone.
