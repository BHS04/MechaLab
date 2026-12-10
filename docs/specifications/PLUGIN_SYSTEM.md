# Plugin System Specification

## 1. Goals

Plugins add capabilities without transferring ownership of the project model. The host owns projects, stable IDs, document transactions, assets, permissions, and simulation orchestration.

A plugin provides capabilities such as geometry import, a kernel backend, a physics adapter, a validator, an external solver adapter, or a robot exporter.

## 2. Execution modes

### Built-in capability
Compiled into the application and registered through the same internal capability interfaces. This is the default for the MVP and has the lowest operational overhead.

### Native dynamic plugin
A trusted shared library loaded through a stable C ABI. Use only when independently versioned deployment is genuinely needed. A native plugin executes with the host process's privileges and is not sandboxed.

### External process plugin
An independent executable using a versioned local IPC protocol. Use for MechaSim, potentially fragile/native-heavy solvers, or plugins requiring process isolation.

## 3. ABI rules

Do not expose Rust's unstable native ABI across independently compiled dynamic libraries. The C-compatible boundary must use:
- `#[repr(C)]` structures.
- Fixed-width integer and floating-point types.
- Opaque handles.
- Pointer-plus-length buffers.
- Explicit ownership and allocator rules.
- Version and structure-size fields.
- Status codes and host-owned error buffers.
- No Rust trait objects, references, `String`, or `Vec` across the boundary.
- No unwinding across FFI; catch panics inside the plugin boundary.

The ABI should expose commands and capability tables, not the entire internal Rust object graph.

## 4. Manifest

Each plugin has a manifest with:
- Unique plugin ID.
- Name and version.
- Host API major/minor compatibility.
- Execution mode and entrypoint.
- Provided capabilities.
- Required capabilities.
- Declared permissions.
- Supported operating systems and architectures.
- Optional dependency/version constraints.

Use TOML for the manifest initially. Validate it before loading executable code.

## 5. Lifecycle

```text
Discover -> Parse manifest -> Validate compatibility
        -> Check dependencies/permissions -> Load
        -> Initialize -> Register capabilities -> Active
        -> Stop -> Shutdown
```

Initialization failures must roll back registrations. A plugin must not leave partial document mutations behind.

Hot-unloading is out of scope until resource ownership, callbacks, threads, GPU resources, and outstanding handles can be proven safe.

## 6. Host API responsibilities

The host may provide:
- Structured logging.
- Read-only project/document snapshots.
- Validated command submission.
- Asset read/write through scoped APIs.
- Capability registration and lookup.
- Event subscription.
- Simulation model registration.
- Telemetry publication.
- Cancellation and shutdown signaling.

Plugins must declare the minimum permissions they need. The host should not grant network or arbitrary filesystem access by default to external processes.

## 7. Capability examples

- `geometry.import.step`
- `geometry.export.step`
- `geometry.kernel.brep`
- `physics.rigid_body`
- `pcb.import.kicad`
- `simulation.external_engine`
- `simulation.fmi3.import`
- `validation.geometry_clearance`
- `robot.export.urdf`
- `robot.export.glb`

Capability IDs are versioned contracts. They must not be renamed casually.

## 8. External IPC

The external adapter protocol must negotiate:
- Protocol version.
- Engine name/version.
- Capabilities.
- Units and coordinate conventions.
- Model load success/failure.
- Time-stepping semantics.
- Supported checkpoint/restore behavior.
- Error and diagnostic reporting.

Use length-delimited messages over a local transport first. Protobuf is a candidate encoding; generated schemas and compatibility tests are required before freezing it.

## 9. MCP integration boundary

MCP is an external application interface, not a plugin loading or execution mechanism.

- MCP clients invoke only the tools/resources exposed by the MechaLab MCP adapter.
- Tool handlers call approved application services and capability APIs; they do not load shared libraries, spawn arbitrary processes, or gain direct access to the plugin host.
- MCP permissions and desktop approvals remain separate from plugin manifest permissions.
- A third-party MCP client cannot register a plugin or obtain a capability merely by requesting it.
- No first-party AI agent or provider integration is implied. Independently selected external clients use the same public MCP/application contract.

See [MCP Server and External Automation](MCP_SERVER.md) for the live-document, transport, permission, and client compatibility contract.

## 10. Security and reliability

A C ABI plugin is trusted native code, not a security sandbox. Use process isolation for untrusted or crash-prone engines. Apply timeouts, message size limits, cancellation, resource limits where supported, and explicit permission scopes.

A crashed plugin must not corrupt project persistence. The host must record the plugin version and failure details in diagnostics.
