# Workstream: Optional MCP External Integration

**Branch:** `work/mcp-integration`  
**Primary owner:** External integration / MCP maintainer (assign explicitly in GitHub)  
**Priority:** P2 — downstream optional integration  
**Status:** Deferred. Architecture is documented; implementation waits until core application services and relevant engineering operations are stable.

## Mission

Provide an optional, open MCP interface so independent third-party automation tools and MCP-compatible clients can inspect and operate supported MechaLab capabilities. This workstream does not build or integrate an AI assistant, agent runtime, model provider, or first-party AI feature.

MechaLab remains a professional engineering desktop application and must be fully useful with MCP disabled and no AI software installed.

## Core ownership rules

- The desktop process owns active document state and is the single writer.
- The UI and any future MCP adapter use stable, protocol-neutral application services.
- MCP handlers must never reach into egui state, mutate project/domain structs directly, or hold mutable in-process references.
- MCP is an optional protocol adapter, not a second document implementation or an engineering subsystem.
- No third-party client receives hidden privileged operations; all clients use the documented permissions and supported tool surface.
- Do not make MCP a prerequisite or blocker for CAD, assembly, simulation, validation, or engineering integrations.

## Entry conditions

Do not begin production MCP implementation until:
- The core project/document model and persistence contracts are stable.
- Application-service APIs exist independently of MCP and have automated tests.
- The relevant domain operations have real typed commands/queries and diagnostics.
- Mutation operations have validated transactions, revision/concurrency rules, and undo/redo.
- A documented security and permission model is reviewed.

Protocol experiments and mock interoperability tests may happen earlier, but must not divert core engineering work or force unstable domain APIs to be designed around MCP.

## Scope

### Application-service dependency

Consume established contracts for:
- Immutable active-project/document snapshots, including unsaved changes.
- Stable-ID queries and application status.
- Typed command submission through validation and transactions, where the domain operation is mature.
- Document revisions, conflict reporting, and change summaries.
- Structured diagnostics and cancellable long-running job status.

Do not invent a parallel application service or document store solely for MCP.

### Live desktop bridge

When the application APIs are ready, define an authenticated local IPC contract to the desktop-owned active document:
- Evaluate Unix domain sockets and per-user runtime directories on Linux.
- Include desktop-instance identity and active-project identity; require explicit selection if multiple editor instances are open.
- Define reconnect, timeout, revocation, malformed-message, and incompatible-version behavior.
- Keep IPC DTO versioning independent from project-file schema and MCP protocol version.
- Keep platform-specific transport behind an adapter.

### MCP protocol and transports

- Evaluate a maintained MCP SDK such as Rust `rmcp` only when implementation is scheduled.
- Support stdio for clients that launch a server subprocess.
- Consider Streamable HTTP as an explicit opt-in local service bound to loopback, with scoped authorization and request limits.
- Do not implement legacy HTTP+SSE for new work.
- Remote network exposure is out of initial scope and requires a separate threat model and security review.

### Initial read-only surface

After stable application queries exist, consider:
- `get_application_status`
- `get_active_project`
- `list_components`
- `get_component`
- `get_diagnostics`
- `get_current_selection`, only if selection is a stable application contract

Resources should expose bounded summaries and stable references, never secrets, absolute local paths, native handles, or unbounded asset/simulation payloads.

### Controlled mutations

Only expose a mutation where MechaLab already has a production-quality typed command:
- Require authorization and request-schema validation.
- Include expected document revision / optimistic concurrency preconditions.
- Execute an atomic, validated, undoable transaction.
- Return operation ID, resulting revision, changed stable IDs, and diagnostics.
- Reject stale writes with a structured conflict.
- Require explicit approval for destructive operations or external side effects.

Do not expose arbitrary property mutation, shell execution, code evaluation, raw database writes, or unrestricted filesystem access.

### Long-running engineering operations

Represent mature geometry imports, solves, simulations, exports, and external integrations as jobs with IDs, bounded progress, cancellation, timeouts, and structured diagnostics. The relevant engineering workstream owns the domain operation; this workstream owns its external MCP representation. Never block the desktop UI or protocol transport loop.

### Compatibility and developer experience

- Publish tool/resource schemas, permission scopes, supported transports, error codes, and compatibility policy.
- Test at least two independent MCP clients before calling the interface stable.
- Provide client configuration examples and developer documentation.
- Do not provide a special first-party agent pathway.

## Expected achievements

1. A client can read the active unsaved project through supported application services.
2. Multiple clients observe the same canonical project identity and revision.
3. Read-only MCP works over stdio and reconnects safely.
4. Supported mutations appear in the desktop UI and participate in undo/redo.
5. Stale writes are rejected.
6. Optional loopback Streamable HTTP supports local multi-client use.
7. Users can inspect and revoke client permissions.
8. At least two independent clients pass documented interoperability tests.

## Deliverables

- Optional `mechalab-mcp` executable/crate.
- Versioned local IPC contract and Linux transport.
- Adapter over stable application-service APIs.
- Read-only tools/resources and interoperability tests.
- Mutation tools only for stable domain commands.
- Permission, approval, audit, revocation, and rate-limit controls.
- Async job/progress/cancellation mapping.
- Public developer documentation and supported-client test matrix.

## Acceptance criteria

- [ ] The desktop works fully with MCP disabled and no AI software installed.
- [ ] MCP does not add a required dependency to the engineering core.
- [ ] A connected client reads the active unsaved project, not a stale saved file.
- [ ] Multiple clients see a consistent project ID and revision.
- [ ] Supported edits use the same validated transactional path as desktop operations.
- [ ] Stale writes are rejected with structured conflict information.
- [ ] Read-only is the default permission for a new client.
- [ ] Users can inspect and revoke connected-client permissions.
- [ ] Destructive and external operations use explicit approval policy.
- [ ] Local HTTP binds to loopback by default.
- [ ] Malformed, oversized, unauthorized, timed-out, or disconnected requests fail safely.
- [ ] Long-running jobs are cancellable and do not block the UI or protocol loop.
- [ ] At least two independent MCP clients pass compatibility tests.
- [ ] Tool/resource schemas and supported versions are documented.

## Dependencies and contracts

- **Desktop foundation:** stable project/document and application-service APIs, revision tracking, transactions, and undo/redo.
- **Plugin platform:** capability discovery and authorization; MCP remains separate from plugin loading and plugin IPC.
- **CAD geometry:** stable asset references, safe metadata summaries, cancellable import/export/tessellation jobs.
- **Assembly/kinematics:** serializable assembly snapshots, typed joint/driver commands, solver diagnostics and job lifecycle.
- **Simulation runtime:** bounded telemetry, simulation lifecycle commands, job status and cancellation.
- **Engineering integrations:** verified adapter capabilities, explicit approvals for external side effects, typed job results.
- Read [MCP Server Specification](docs/specifications/MCP_SERVER.md), [ADR-0010](docs/architecture/ADR-0010-mcp-server-and-live-document-control.md), and [Architecture Overview](docs/architecture/OVERVIEW.md).

## Explicit non-goals

- Building or embedding an AI assistant, agent runtime, model router, prompt system, or model-provider integration.
- Requiring a particular vendor, model, API key, or hosted service.
- Exposing the desktop session to the public internet by default.
- Providing unrestricted shell, code-execution, filesystem, or network tools.
- Replacing the plugin system or allowing MCP clients to load plugins.
- Duplicating the project document or implementing domain/solver logic inside the MCP crate.

## Implementation order

1. Wait for stable application-service and domain-operation contracts.
2. Verify the IPC design and security model using a small prototype.
3. Build read-only MCP against a testable application-service adapter.
4. Implement authenticated live-desktop IPC and read-only stdio tools.
5. Validate multi-instance selection, reconnect behavior, and multiple independent clients.
6. Add revision-aware mutation tools only after corresponding domain commands and undo/redo are proven.
7. Add opt-in loopback Streamable HTTP and user-visible client/permission management.
8. Publish developer documentation and complete compatibility/security review.

## Definition of done

An independent MCP-compatible client can inspect the selected live project and, where mature typed application commands exist, perform explicitly permitted, validated, undoable operations. Security, concurrency, failure, cancellation, and compatibility behavior are covered by tests. MCP remains optional and separate from any AI product.
