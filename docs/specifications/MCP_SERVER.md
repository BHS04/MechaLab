# MCP Server and Agent Integration Specification

**Status:** Architectural direction; implementation is not yet present.  
**Scope:** Local desktop control first. Remote access is opt-in and later.

## 1. Goals

MechaLab exposes a stable, documented Model Context Protocol (MCP) interface so that compatible AI clients can inspect and operate the engineering project that is currently open in the desktop application.

The interface must:
- Work with the owner's custom AI agent and independent third-party MCP clients.
- Read the live in-memory document, not only a previously saved project file.
- Submit edits through the same application commands, validation, transactions, and undo history used by the desktop UI.
- Support multiple local MCP clients without allowing them to mutate document state concurrently or bypass validation.
- Remain useful when no AI provider is configured. The core application must not depend on a particular model vendor, API key, or agent framework.
- Be versioned, discoverable, testable, and documented for external developers.

## 2. Non-goals

The MCP layer is not:
- A second project/document implementation.
- A backdoor into Rust domain structs or mutable application state.
- An unrestricted shell, scripting, filesystem, or network-access tool.
- An AI model, model router, or provider-specific agent runtime.
- Permission to expose a local desktop session to the public internet by default.

## 3. Source of truth and logical architecture

The active desktop document is canonical. The UI and every MCP client are clients of the same application-service layer.

```text
Custom MechaLab AI agent       Third-party MCP clients
          |                             |
          +------------ MCP ------------+
                         |
              MCP protocol adapter
          stdio / Streamable HTTP
                         |
              Local authenticated IPC
                         |
              Application command bus
                         |
       Active document session / transaction manager
            |            |             |
         Validator    Undo/redo    Revision/events
            |            |             |
              Canonical project document
                         |
              Domain and engineering APIs
```

The MCP adapter maps protocol requests to typed application-service requests. It must not access egui state, mutate the document directly, or hold mutable references into the desktop process.

The desktop application owns the live document session. Mutations are serialized through its command bus and applied as atomic, validated transactions. The UI is notified from the same resulting document events as other application services.

## 4. Process and transport topology

### 4.1 Shared application session

The preferred initial design is a small `mechalab-mcp` executable that communicates with a running desktop instance through a local IPC contract. This keeps protocol handling outside the domain crates and allows the desktop process to retain sole ownership of the live document.

- On Linux, evaluate Unix domain sockets with a per-user runtime directory and restrictive permissions.
- Define the equivalent named-pipe adapter for a future Windows implementation.
- Authenticate local IPC peers with a per-launch capability/token or an OS-backed peer-identity mechanism. Do not put secrets in command-line arguments, logs, or MCP resources.
- Include a desktop-instance identifier and active-project identifier in status responses. If more than one MechaLab instance is open, require explicit instance selection rather than guessing.
- If no desktop instance is available, return a clear `desktop_not_connected` error. Do not silently switch to editing an arbitrary file.

The exact IPC framing, peer authentication, discovery, reconnection, and multi-instance behavior require an ADR/prototype before implementation.

### 4.2 MCP transports

Implement standard MCP transports through a maintained SDK rather than hand-rolling JSON-RPC:

- **stdio:** best for MCP clients that launch a server subprocess. Each launched bridge connects to the same authenticated desktop IPC endpoint.
- **Streamable HTTP:** supports independently running servers and multiple clients. For local desktop control, bind to loopback only by default and require an explicit user action to enable it.

Do not implement the obsolete HTTP+SSE transport for new work. Keep protocol-version compatibility in the SDK/adapter layer and test against more than one real MCP client.

A future remote mode must be explicitly enabled and separately designed. It requires TLS, authentication, authorization, origin/host validation, rate limits, revocation, and a clear threat model. Local mode must never bind to `0.0.0.0` by default.

References:
- [MCP transports](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports)
- [Official Rust MCP SDK (rmcp)](https://github.com/modelcontextprotocol/rust-sdk)

## 5. Application-service contract

The application layer must expose a protocol-neutral interface usable by the desktop UI, MCP adapter, tests, and the custom agent:

- Read immutable document/project snapshots.
- Query entities by stable ID and supported filters.
- Read selection and current application status where the desktop exposes them.
- Submit typed commands through the document transaction manager.
- Subscribe to or retrieve document revision/change summaries.
- Receive structured validation and diagnostic results.
- Cancel supported long-running operations.

The application contract must not expose GUI widgets, renderer handles, CAD-kernel pointers, or internal Rust object references. Cross-process messages use versioned DTOs with explicit units and coordinate conventions.

## 6. MCP surface

Expose small, task-oriented tools with explicit schemas. Tool names and arguments are public API and require versioning discipline.

### Initial read-only surface

Candidate tools:
- `get_application_status` — connection, desktop instance, active project, and document revision.
- `get_active_project` — project metadata and supported schema version.
- `list_components` — stable IDs, names, types, and summary fields.
- `get_component` — one component and its supported properties.
- `get_current_selection` — current selected stable IDs, when selection is available.
- `get_diagnostics` — validation and application diagnostics.

Candidate resources:
- `mechalab://project/active`
- `mechalab://project/components`
- `mechalab://project/diagnostics`

Resources are read-only snapshots. Do not expose secrets, local absolute paths, or internal handles as resource content.

### Mutation surface

After typed document commands and undo/redo are implemented, add narrowly scoped operations such as:
- `create_component`
- `rename_component`
- `update_component_transform`
- `delete_component`
- `undo` and `redo`

Each mutation must:
1. Validate the caller's permission and JSON schema.
2. Include an expected document revision or equivalent concurrency precondition.
3. Submit a typed application command.
4. Execute as one validated, atomic, undoable transaction.
5. Return a structured result with operation ID, resulting revision, changed stable IDs, and diagnostics.
6. Return a conflict when the document has changed since the caller's snapshot. Never silently overwrite a newer edit.

Do not expose arbitrary expression evaluation, raw database writes, direct file paths, shell commands, or unbounded generic property mutation.

## 7. Permissions, approvals, and safety

MCP tool annotations are descriptive metadata, not an authorization system. The server and application must enforce permissions.

Initial permission profiles:
- **Read-only:** inspect the active project and diagnostics.
- **Editor:** submit allowed, validated document commands.
- **Privileged:** destructive or externally consequential operations, only when explicitly granted.

Requirements:
- Read-only access is the default for a newly connected client.
- The user can see connected clients, their granted permissions, and revoke access.
- Destructive changes, bulk operations, exports that overwrite data, and operations with external side effects require an explicit approval policy. The desktop UI should provide a visible approval path.
- Safe edits may later be allowed under a user-configured trust policy, but must remain validated, auditable, and undoable.
- Use scoped, revocable credentials for local HTTP access and future remote access.
- Log client identity (as supplied and authenticated), tool name, target IDs, permission decision, operation ID, timestamp, and outcome. Never log secrets or full sensitive payloads by default.
- Enforce request-size limits, timeouts, cancellation, and rate limits.
- Do not grant arbitrary filesystem, shell, network, or code-execution access through the MCP API.

## 8. Concurrency and live updates

The desktop process is the single writer for its active document. All MCP writes and UI writes pass through one serialized command path.

Use optimistic concurrency with document revisions. A stale write returns a conflict and enough current revision metadata for the client to re-read and decide what to do. Do not automatically merge geometric or engineering edits.

Document-change notifications are a convenience, not a consistency guarantee. Clients must be able to fetch a fresh snapshot and revision after reconnecting or missing notifications.

Long-running operations such as geometry import, solving, and simulation must use cancellable jobs with progress/status resources or notifications. They must not block the UI thread or MCP transport loop.

## 9. Custom AI agent relationship

The custom MechaLab agent is a separate product-layer client of the same documented application/MCP contract. It must not receive a hidden privileged API unavailable to third-party clients.

The agent may provide planning, natural-language interaction, model selection, and engineering workflows. The MCP surface provides controlled access to MechaLab capabilities. Model-provider integration and API keys remain outside the core application and are optional.

This separation lets users bring their own model or agent while keeping MechaLab useful without AI.

## 10. Compatibility and versioning

- Version the application-service IPC DTOs independently from the project file schema and MCP protocol version.
- Keep public MCP tool names and schemas backward compatible where practical.
- Add a new tool or optional field rather than silently changing the meaning of an existing argument.
- Return structured, machine-readable error codes with human-readable explanations.
- Publish a capability/version resource and document supported tools, permissions, transports, and MechaLab versions.
- Test protocol compatibility against multiple MCP clients and SDK versions before calling the surface stable.

The Rust `rmcp` SDK is the first candidate for implementation. Pin a version only after validating its protocol compatibility, transport support, maintenance status, and behavior with target clients.

## 11. Implementation sequence and gates

1. **Application contract:** establish document snapshots, typed commands, revisions, serialized mutation, transactions, and undo/redo without MCP.
2. **Read-only MCP:** add the protocol adapter and stdio transport against a fake/in-memory application service; test schemas, errors, and client interoperability.
3. **Live desktop bridge:** define and test local IPC, peer authentication, multi-instance selection, reconnect behavior, and active-document reads.
4. **Controlled mutations:** expose a small command set with revision preconditions, UI approvals, audit events, and undo/redo integration.
5. **Streamable HTTP:** add opt-in loopback service for multiple local clients, with origin/host validation and scoped authentication.
6. **Public developer surface:** publish setup guides, tool reference, permission model, sample clients, compatibility policy, and integration tests.
7. **Remote access (later):** only after a separate security review and explicit opt-in design.

## 12. Acceptance criteria

- [ ] The desktop remains fully functional when no MCP client or AI provider is configured.
- [ ] An MCP client can read the currently open unsaved project state.
- [ ] Two clients can read the same active document without creating divergent copies.
- [ ] All writes pass through the application command bus and are reflected in the visible desktop UI.
- [ ] Stale revisions are rejected rather than silently overwriting newer edits.
- [ ] Supported writes are atomic, validated, undoable, and auditable.
- [ ] A disconnected desktop, revoked client, denied permission, or malformed request fails clearly and safely.
- [ ] Local network listeners bind to loopback by default and are not reachable from arbitrary remote hosts.
- [ ] At least two independent MCP clients pass documented interoperability tests.
- [ ] The public tool/resource schemas and compatibility policy are documented.

## 13. Open design questions

- Exact local IPC protocol and authentication mechanism.
- Whether the desktop supervises one shared HTTP MCP service or clients launch independent bridge processes.
- How the UI presents and batches approval requests without interrupting ordinary editing.
- Which document events are safe and useful to publish to MCP subscribers.
- How project switching and multiple desktop instances are represented to clients.
- Remote collaboration and hosted access are explicitly deferred until the local security and ownership model is proven.
