# ADR-0010 — MCP as a first-class, client-neutral interface

**Status:** Accepted architectural direction; transport and IPC details remain provisional.  
**Date:** 2026-12-10

## Context

MechaLab is expected to support both a custom AI agent and independent third-party MCP-compatible clients. These clients must be able to inspect and, with permission, modify the project currently open in the desktop application.

A server that only edits saved project files cannot control unsaved in-memory state. Direct access to GUI objects or domain internals would also couple the protocol to implementation details and bypass the editor's validation and transaction rules.

## Decision

1. MCP is a first-class adapter at the application boundary, not a dependency of domain or project crates.
2. The active desktop document remains the single source of truth.
3. The UI, custom agent, and third-party MCP clients use the same protocol-neutral application services and typed command path.
4. MCP writes are serialized by the desktop application, validated, revision-checked, transactional, undoable, and auditable.
5. A local IPC boundary connects protocol processes to the desktop-owned document session. Unix domain sockets are the first Linux candidate; Windows will use a platform-specific equivalent.
6. Support standard MCP stdio for subprocess-based clients and Streamable HTTP for opt-in multi-client local access. New work will not implement legacy HTTP+SSE.
7. Local Streamable HTTP binds to loopback only by default and requires scoped authorization. Remote exposure is a separate future decision, never an implicit default.
8. The custom AI agent is a client of the same documented surface and must not have hidden privileged operations.

## Consequences

- Typed application services, document revisions, and command transactions must be designed before useful mutation tools.
- The MCP process can be restarted without losing the active document; the desktop application owns that state.
- MCP clients may disconnect and reconnect, so snapshots and revision checks are required even when change notifications exist.
- Public tool schemas, permissions, and compatibility become supported product interfaces.
- Additional IPC and security work is required, but the protocol adapter stays replaceable and does not force AI-provider dependencies into MechaLab.

## Rejected alternatives

### Direct mutation from MCP handlers

Rejected because it would bypass the single-writer document model, complicate undo/redo, and create races with UI edits.

### Saved-file-only MCP server

Rejected because it cannot see or edit unsaved changes in the currently open desktop project.

### AI-provider-specific integration in the core

Rejected because it would tie MechaLab to a particular model vendor and make external agent support inconsistent.

### Public unauthenticated network listener

Rejected because it could expose a local user's engineering files and editing capabilities to arbitrary network clients.

## References

- [MCP transports](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports)
- [Official Rust MCP SDK](https://github.com/modelcontextprotocol/rust-sdk)
- [MCP server security guidance](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports)
