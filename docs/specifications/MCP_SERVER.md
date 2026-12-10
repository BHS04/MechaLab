# MCP Server and External Automation Integration Specification

**Status:** Planned optional integration; implementation is not present.  
**Product boundary:** MechaLab is professional engineering software. MCP is an open integration interface, not an AI product feature.  
**Scope:** Local external-client access first; remote access requires a separate security design.

## 1. Purpose

MechaLab may expose an optional, documented Model Context Protocol (MCP) interface so compatible external tools—including agentic clients—can inspect and operate supported parts of a MechaLab project.

MCP does not imply that MechaLab contains, embeds, recommends, or integrates a particular AI model or assistant. The desktop application and its engineering capabilities must remain fully usable without an MCP server or any AI software.

The interface should:
- Support independent third-party MCP clients on equal terms.
- Expose only stable, documented application capabilities.
- Read the active in-memory project, including unsaved changes, when connected to a running desktop instance.
- Route any supported edits through the same validation, transactions, concurrency rules, and undo history as normal desktop operations.
- Remain optional and independently versioned from the project file format and engineering domain APIs.

## 2. Product boundaries and non-goals

MCP is:
- An optional adapter for external automation and integration clients.
- A protocol boundary over supported MechaLab application services.
- A way for external agents to use MechaLab without embedding those agents in the application.

MCP is not:
- A built-in AI assistant, agent runtime, model router, or provider integration.
- A requirement for using MechaLab.
- A replacement for the plugin system or engineering APIs.
- A second project/document implementation.
- An unrestricted shell, scripting, filesystem, or network-access tool.
- Permission to expose a desktop session to the public internet by default.

No first-party AI agent or model-provider integration is part of this specification.

## 3. Source of truth and logical architecture

The active desktop document is canonical. The UI and any external automation adapter use the same application-service layer.

```text
External MCP clients (optional)
             |
       MCP protocol adapter
       stdio / Streamable HTTP
             |
   Authenticated local IPC bridge
             |
   Protocol-neutral application services
             |
    Active document / command bus
      |          |           |
  Validation  Transactions  Revisions
      |          |           |
    Canonical project document
             |
    Engineering domain services
```

The MCP adapter must not access GUI widgets, renderer state, geometry-kernel handles, solver internals, or mutable document objects directly. It maps protocol requests to typed application-service requests.

The desktop process remains the single writer for its active project. Any supported mutation is serialized, validated, and committed as a transaction. The UI reflects the resulting canonical document state.

## 4. Process and transport topology

### 4.1 Live desktop session

The preferred design is a separate optional `mechalab-mcp` process that connects to a running desktop instance through a documented local IPC contract. This lets an MCP client operate on the actual active document rather than modifying a stale saved copy.

- On Linux, evaluate Unix domain sockets and a per-user runtime directory with restrictive permissions.
- Keep platform-specific transport details behind an adapter; a Windows equivalent can be selected when Windows support becomes a release target.
- Authenticate local IPC peers using OS-backed peer identity or a scoped per-launch credential.
- Do not place secrets in command-line arguments, logs, or MCP resources.
- Identify desktop instances and active projects explicitly. Multiple open instances must not be guessed or silently conflated.
- If no desktop instance is available, return a clear `desktop_not_connected` response. Do not silently open or mutate arbitrary project files as a fallback.

The exact IPC protocol, authentication, discovery, reconnection, and multi-instance behavior require a separate design review and prototype before implementation.

### 4.2 MCP transports

Use a maintained MCP SDK rather than hand-rolling JSON-RPC.

- **stdio:** for MCP clients that launch a server subprocess.
- **Streamable HTTP:** optional local multi-client transport, explicitly enabled by the user and bound to loopback by default.

Do not implement legacy HTTP+SSE for new work. Verify supported MCP specification versions and transport behavior against the SDK and target clients before declaring compatibility.

Remote network access is not part of the initial scope. It requires explicit opt-in, TLS, authentication, authorization, origin/host validation, rate limits, revocation, and a threat model. Never bind a local service to `0.0.0.0` by default.

References:
- [MCP transports](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports)
- [Rust MCP SDK (rmcp)](https://github.com/modelcontextprotocol/rust-sdk)

## 5. Application-service dependency

MCP must be implemented only after the relevant application-service contracts are stable enough to support as public integration surfaces.

The application layer should expose typed, protocol-neutral services for:
- Immutable active-project/document snapshots.
- Entity queries using stable IDs.
- Application status and supported selection state.
- Validated command submission, when mutations are supported.
- Document revision and structured conflict reporting.
- Diagnostics and cancellable job status.

These contracts are useful independently of MCP and must not be invented solely to satisfy a protocol adapter. Cross-process DTOs require explicit units, coordinate conventions, and versioning.

## 6. Initial MCP surface

Begin with a narrow, read-only surface after stable application services exist.

Candidate tools:
- `get_application_status`
- `get_active_project`
- `list_components`
- `get_component`
- `get_current_selection`, if selection has a stable application contract
- `get_diagnostics`

Candidate resources:
- `mechalab://project/active`
- `mechalab://project/components`
- `mechalab://project/diagnostics`

Expose bounded summaries and stable references. Do not leak credentials, absolute local paths, native handles, or unbounded geometry/simulation payloads.

## 7. Controlled mutation surface

Add mutation tools only after the corresponding engineering operations, document transactions, undo/redo, and concurrency rules are already implemented and tested.

Candidate operations may include create/rename/update/delete for supported entities, but only where MechaLab has a real, validated application command for that operation.

Every mutation must:
1. Validate client authorization and request schema.
2. Carry an expected document revision or equivalent concurrency precondition.
3. Submit a typed application command.
4. Execute as an atomic, validated, undoable transaction.
5. Return an operation ID, resulting revision, changed stable IDs, and diagnostics.
6. Return a structured conflict if the document changed since the client's snapshot.

Do not expose arbitrary expression evaluation, unrestricted property mutation, direct file paths, raw database writes, shell commands, or generic access to internal structs.

## 8. Permissions, approvals, and audit

Protocol metadata is not an authorization system. Enforce permissions in the adapter and application service.

Initial profiles:
- **Read-only:** inspect supported project data and diagnostics.
- **Editor:** submit explicitly supported, validated document commands.
- **Privileged:** perform destructive or externally consequential operations only when separately granted.

Requirements:
- Read-only is the default for a newly connected client.
- Users can inspect connected clients, granted permissions, and revoke access.
- Destructive changes, bulk operations, overwriting exports, and external side effects use an explicit approval policy.
- All edits remain validated, undoable, and auditable.
- Credentials are scoped and revocable.
- Audit logs record client identity as authenticated, tool name, target IDs, permission decision, operation ID, timestamp, and outcome. Do not log secrets or full sensitive payloads by default.
- Enforce message-size limits, timeouts, cancellation, and reasonable rate limits.
- Do not grant arbitrary filesystem, shell, network, or code-execution access.

## 9. Concurrency, notifications, and long-running work

The desktop process is the single writer for an active document. All desktop and MCP writes use one serialized command path.

Use optimistic concurrency with document revisions. A stale mutation must return a conflict; do not silently merge geometry or engineering edits.

Notifications are best-effort. A client must be able to re-fetch a current snapshot and revision after disconnecting or missing an event.

Long-running engineering operations—geometry import, tessellation, constraint solving, simulation, and external integration—must use job IDs, bounded progress, cancellation, and structured diagnostics. They must not block the UI or MCP transport loop.

## 10. Versioning and compatibility

- Version application-service IPC DTOs independently from project schema and MCP protocol versions.
- Treat exposed MCP tool names and JSON schemas as public integration contracts.
- Prefer additive changes; do not silently change argument meaning.
- Return stable machine-readable error codes and human-readable details.
- Publish supported capabilities, tools, resources, transports, permissions, and compatible MechaLab versions.
- Test against at least two independent MCP clients before calling the interface stable.

The Rust `rmcp` SDK is a candidate, not a frozen dependency decision. Evaluate maintenance, compatibility, transport support, and resource cost before pinning a version.

## 11. Implementation sequence and release gates

MCP is intentionally downstream of the core engineering application.

1. Stabilize project/document, application-service, and domain APIs independently of MCP.
2. Define the supported external operations and serializable DTOs for mature capabilities.
3. Prototype local IPC to the active desktop session.
4. Implement read-only MCP tools over stdio.
5. Test interoperability and consistency with multiple independent clients.
6. Add narrowly scoped mutation tools only for operations backed by stable commands and transactions.
7. Add opt-in loopback Streamable HTTP and client/permission management.
8. Consider remote access only after a separate threat model and security review.

MCP must not become a blocker for core CAD, assembly, simulation, validation, or integration milestones. Engineering APIs should be designed cleanly for future clients, but protocol implementation waits until the relevant operations are real and stable.

## 12. Acceptance criteria

- [ ] The desktop works fully with MCP disabled and with no AI software installed.
- [ ] MCP is an optional adapter, not a dependency of the engineering core.
- [ ] A connected client can read the active unsaved project through supported application services.
- [ ] Multiple clients see a consistent project identity and document revision.
- [ ] Supported edits use the same validated, transactional command path as the desktop UI.
- [ ] Stale writes are rejected with structured conflict information.
- [ ] Read-only is the default permission for a new client.
- [ ] Users can inspect and revoke connected-client permissions.
- [ ] Destructive/external operations follow an explicit approval policy.
- [ ] Local HTTP binds to loopback by default.
- [ ] Malformed, oversized, unauthorized, timed-out, or disconnected requests fail safely.
- [ ] At least two independent MCP clients pass documented interoperability tests.
- [ ] Public tool schemas and compatibility guarantees are documented.

## 13. Open design questions

- Exact local IPC framing and peer-authentication mechanism.
- Whether the desktop supervises a shared local service or clients launch independent bridges.
- How multiple desktop instances are selected and represented.
- How to present user approval requests without interrupting ordinary engineering work.
- Which document/job notifications are stable and valuable to external clients.
- How geometry/asset data is referenced without large payloads or arbitrary filesystem access.
- Whether remote MCP access is worth supporting after local security and lifecycle behavior is proven.
