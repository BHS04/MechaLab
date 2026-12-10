# Workstream: MCP and Agent Integration

**Branch:** `work/mcp-integration`  
**Primary owner:** MCP / application integration maintainer (assign explicitly in GitHub)  
**Priority:** P0 — depends on desktop application-service contracts  
**Status:** Planned; architecture is documented, implementation has not started.

## Mission

Make MechaLab operable by the owner's custom AI agent and independent third-party MCP clients, with access to the project currently open in the desktop application. Keep the active desktop document as the single source of truth and make the custom agent a client of the same public interface as everyone else.

## Core ownership rules

- The desktop process owns active document state and is the sole writer.
- The desktop UI and MCP adapter use the same protocol-neutral application services and typed command path.
- MCP handlers must never reach into egui state, mutate project/domain structs directly, or hold mutable in-process references.
- The MCP process is an adapter and bridge, not an alternate document implementation.
- MechaLab remains fully useful without an AI model, provider key, or agent runtime.

## Scope

### Application-service contract dependency

Coordinate with desktop foundation to consume:
- Immutable active-project/document snapshots, including unsaved changes.
- Stable-ID queries and current application/selection status where supported.
- Typed command submission through validation and transaction handling.
- Document revisions, conflict reporting, and change summaries.
- Structured diagnostics and cancellable long-running job status.

If these contracts are not implemented yet, this branch may define/test protocol-neutral interfaces and mocks, but must not invent a parallel document store.

### Desktop IPC bridge

- Prototype an authenticated local IPC contract between the desktop-owned application service and MCP process.
- Evaluate Unix domain sockets and per-user runtime directories on Linux.
- Include desktop-instance identity and active-project identity; require explicit instance selection when multiple editor instances exist.
- Provide clear errors for disconnected desktops, revoked credentials, malformed messages, stale protocol versions, and unavailable projects.
- Keep the IPC DTO version independent from project-file schema and MCP protocol version.
- Define a platform abstraction so Windows named pipes can be added later without leaking platform details into domain crates.

### MCP server and transports

- Evaluate the maintained Rust `rmcp` SDK and pin a version only after transport/client compatibility testing.
- Implement standard MCP stdio for clients that launch a server subprocess.
- Add Streamable HTTP only as an explicit opt-in local service bound to loopback, with scoped authentication, host/origin validation, and request limits.
- Do not implement legacy HTTP+SSE for new work.
- Remote network access is not part of this workstream's initial release; it requires a separate threat model and security review.

### Initial read-only surface

Candidate tools:
- `get_application_status`
- `get_active_project`
- `list_components`
- `get_component`
- `get_current_selection`
- `get_diagnostics`

Candidate read-only resources:
- `mechalab://project/active`
- `mechalab://project/components`
- `mechalab://project/diagnostics`

Expose bounded summaries and stable IDs. Do not leak absolute local paths, credentials, renderer handles, kernel pointers, or arbitrary file contents.

### Controlled mutations

Only after the desktop command bus, transactions, revisions, and undo/redo are available:
- Add narrowly scoped typed tools for supported document commands.
- Require caller authorization and schema validation.
- Include expected document revision / optimistic concurrency preconditions.
- Execute one atomic, validated, undoable transaction per mutation.
- Return operation ID, resulting revision, changed IDs, and diagnostics.
- Return explicit conflict results when the document changed after the client's snapshot.
- Route destructive or externally consequential operations through visible desktop approval policy.

Do not expose arbitrary property mutation, shell execution, code evaluation, raw database writes, or arbitrary filesystem paths.

### Long-running engineering operations

Geometry imports, assembly solves, simulations, exports, and external-engine operations must use job IDs, bounded progress, cancellation, timeouts, and structured diagnostics. They must not block the desktop UI or MCP transport loop. The relevant engineering workstream owns its domain operation; this workstream owns how that operation is represented to MCP clients.

### Compatibility and developer experience

- Publish tool/resource schemas, permission scopes, supported transports, error codes, and compatibility policy.
- Test at least two independent MCP clients before declaring the interface stable.
- Provide sample client configuration and a minimal integration example.
- Keep the custom MechaLab agent on the same public interface; do not create an agent-only privileged API.

## Expected achievements

1. A connected client can read the live, unsaved project from the selected desktop instance.
2. Multiple clients observe the same canonical project and revision.
3. Read-only MCP access works over stdio and survives a client reconnect.
4. Approved mutations appear in the desktop UI and participate in undo/redo.
5. Stale writes are rejected instead of silently overwriting newer edits.
6. Local Streamable HTTP can be enabled explicitly for multi-client local use.
7. Permissions can be inspected and revoked by the user.
8. At least two independent MCP clients pass documented interoperability tests.

## Deliverables

- `mechalab-mcp` executable/crate using a maintained MCP SDK.
- Versioned IPC message schema and Linux local transport prototype.
- Protocol-neutral application-service integration adapter.
- Read-only tool/resource implementation and tests.
- Mutation tool implementation after document transaction prerequisites are met.
- Permission, approval, audit, revocation, and rate-limit design.
- Async job/progress/cancellation mapping for engineering services.
- Multi-client integration tests and developer documentation.

## Acceptance criteria

- [ ] No MCP or AI provider is required to launch or use the desktop app.
- [ ] An MCP client reads the currently open unsaved project rather than a stale saved file.
- [ ] MCP and UI use the same application-service/query/command contracts.
- [ ] Multiple clients see a consistent project ID and document revision.
- [ ] A stale write is rejected with a structured conflict response.
- [ ] Every mutation is validated, serialized, transactional, undoable, and auditable.
- [ ] Read-only is the default permission for a newly connected client.
- [ ] User can inspect connected clients, granted permissions, and revoke access.
- [ ] Destructive and externally consequential operations use explicit approval policy.
- [ ] No public network listener is enabled by default; local HTTP binds to loopback.
- [ ] Malformed, oversized, unauthorized, timed-out, or disconnected requests fail safely.
- [ ] Long-running tasks are cancellable and never block the UI or MCP transport loop.
- [ ] At least two independent MCP clients pass compatibility tests.
- [ ] Tool/resource schemas and supported versions are documented.

## Dependencies and contracts

- **Desktop foundation:** active-document application services, typed commands, revision tracking, transaction/undo APIs, and desktop-instance lifecycle.
- **Plugin platform:** capability discovery and authorization; MCP must remain separate from plugin loading and plugin IPC.
- **CAD geometry:** stable asset references, safe metadata summaries, cancellable import/export/tessellation jobs.
- **Assembly/kinematics:** serializable assembly snapshots, typed joint/driver commands, solver diagnostics and job lifecycle.
- **Simulation runtime:** bounded telemetry, simulation lifecycle commands, job status and cancellation.
- **Engineering integrations:** verified adapter capabilities, explicit approvals for external side effects, typed job results.
- Read [MCP Server Specification](docs/specifications/MCP_SERVER.md), [ADR-0010](docs/architecture/ADR-0010-mcp-server-and-live-document-control.md), and [Architecture Overview](docs/architecture/OVERVIEW.md).

## Explicit non-goals

- Building the custom AI agent, model router, prompt system, or model-provider integrations.
- Requiring a particular vendor, API key, or hosted model.
- Exposing the desktop session to the public internet by default.
- Providing unrestricted shell, code-execution, filesystem, or network tools.
- Replacing the plugin system or allowing MCP clients to load plugins.
- Duplicating the project document or implementing domain/solver logic inside the MCP crate.

## Implementation order

1. Confirm application-service and local IPC DTO contracts with desktop foundation.
2. Build an in-memory/mock application-service MCP prototype and test tool schemas/errors.
3. Implement authenticated live-desktop IPC and read-only stdio tools.
4. Add multi-instance selection, reconnect behavior, and two-client read consistency tests.
5. Add revision-aware, permission-checked mutation tools after transaction/undo prerequisites pass.
6. Add opt-in loopback Streamable HTTP and user-visible client/permission management.
7. Publish developer docs and complete cross-client compatibility/security review.

## Definition of done

A compatible client can inspect the selected live project and perform explicitly permitted, validated, undoable edits through the same application services as the desktop UI. Security, concurrency, failure, cancellation, and compatibility behavior are covered by tests. The MCP server remains optional and provider-neutral.
