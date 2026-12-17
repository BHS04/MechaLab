# ADR-0010 — Optional MCP interface for external automation

**Status:** Accepted product direction; implementation deferred until core APIs are stable.  
**Date:** 2026-12-11

## Context

MechaLab is professional engineering software. It must remain useful as a standalone desktop application, without an AI model, assistant, provider account, or MCP client.

The project owner wants compatible third-party MCP clients and external automation tools to be able to interact with MechaLab. Where live desktop interaction is supported, clients should operate on the active in-memory document rather than a stale saved file.

## Decision

1. MCP is an optional external integration adapter, not a product-level AI feature.
2. MechaLab will not bundle a first-party AI assistant, agent runtime, model router, or model-provider integration as part of this architecture.
3. Third-party clients use documented MCP tools backed by stable application services. No client receives a hidden privileged API.
4. The desktop process remains the single source of truth and single writer for the active project.
5. Any future MCP mutation uses the same typed, validated, revision-aware, transactional command path as desktop operations.
6. MCP protocol handling is kept outside domain crates and GUI internals, with a local IPC bridge considered for access to the active desktop session.
7. stdio is the first transport candidate; Streamable HTTP may be added as opt-in local access bound to loopback by default.
8. Remote access is deferred pending a separate security review.
9. MCP implementation is downstream of core application and engineering API stability. It must not block CAD, assembly, simulation, validation, or other core milestones.

## Consequences

- Application and domain APIs should be clean, typed, serializable where needed, and not coupled to MCP.
- Core development can proceed with MCP disabled or absent.
- The MCP adapter can be implemented and versioned independently once there are real supported operations to expose.
- External MCP clients are independently selected and operated by users; MechaLab does not own their agent behavior, model behavior, or provider choices.
- A live-document bridge, permissions, concurrency handling, and public compatibility tests will be required before exposing editing tools.

## Rejected alternatives

### Built-in or provider-specific AI assistant

Rejected because it is outside the scope of the engineering application and would introduce model/provider dependencies into the product.

### Saved-file-only MCP server as the full integration model

Rejected as insufficient for live desktop operation because it cannot observe unsaved in-memory changes. A file-oriented utility may exist separately, but it is not a substitute for the live application interface.

### Direct mutation from MCP handlers

Rejected because it would bypass validation, transactions, undo/redo, and the desktop's single-writer model.

### MCP as a prerequisite for core engineering work

Rejected because the CAD, assembly, simulation, validation, and integration capabilities must be designed and tested on their own merits. MCP should expose stable capabilities, not drive or distort their design.

### Public unauthenticated network listener

Rejected because it could expose a user's engineering project and editing functions to arbitrary network clients.

## References

- [MCP transports](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports)
- [Rust MCP SDK](https://github.com/modelcontextprotocol/rust-sdk)
