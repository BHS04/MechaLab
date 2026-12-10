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

## MCP and plugin boundary

**Timing note:** This is a forward-compatibility contract only. It does not make MCP implementation part of this workstream's current milestone or block its engineering deliverables. Prioritize the validated engineering subsystem and stable standalone APIs; optional MCP exposure is owned by `work/mcp-integration` after those APIs mature.



MCP is a client-facing application protocol, not a plugin execution or discovery mechanism. This branch owns plugin capability registration and external-engine IPC; it does not own the MCP protocol server.

- MCP handlers call approved application services and registered capability interfaces. They do not load plugins, spawn arbitrary processes, or access plugin-host internals directly.
- Plugins provide versioned capabilities; the host decides which capabilities are safe and supported to expose through curated MCP tools.
- Plugin manifest permissions and MCP client permissions are separate authorization layers. An MCP client cannot grant a plugin new permissions or register new tools merely by requesting them.
- Plugin operations exposed through MCP must use typed requests, scoped assets, validation, cancellation, timeouts, and structured diagnostics.
- All independently selected external MCP clients use the same documented contract. Do not create a privileged client-specific plugin API.
- Keep plugin-worker IPC distinct from MCP transport and version its schemas independently.

**MCP-related deliverables:** capability-to-application-service mapping; explicit exposure/permission policy; tests demonstrating that MCP requests cannot bypass plugin permissions or load untrusted code.

**MCP-related acceptance criteria:**
- [ ] MCP clients cannot register/load plugins or spawn processes through the plugin host.
- [ ] Capability exposure is explicitly allowlisted and permission checked.
- [ ] Plugin and MCP permissions are independently validated.
- [ ] Plugin crashes or malformed messages cannot corrupt the active document or MCP session.

## Dependencies and contracts
- Read [MCP Server and Agent Integration](docs/specifications/MCP_SERVER.md); this workstream supplies domain/capability operations while the MCP workstream owns protocol adapters and public tool schemas.

- Coordinate with desktop foundation for host lifecycle and command submission.
- Coordinate with engineering integrations for the MechaSim external-process protocol.
- Keep plugin manifest version separate from runtime message protocol version.
- See [Plugin System](docs/specifications/PLUGIN_SYSTEM.md).

## Test strategy

Manifest fixtures, protocol compatibility tests, malformed-message tests, process crash/timeout tests, lifecycle tests, and CI validation against a clean checkout.

## Definition of done

The host can run built-in capabilities and one isolated sample worker with clear diagnostics. Dynamic library loading is not required for this milestone.
