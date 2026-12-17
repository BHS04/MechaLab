# Architecture Overview

## 1. Architectural shape

MechaLab starts as a **modular monolith** with explicit internal interfaces. The desktop app, document model, engineering services, and built-in engines run in one application process initially. External engineering tools such as MechaSim communicate through adapters and IPC.

This avoids premature microservices and keeps memory/process overhead under control on the low-end target.

## 2. Logical layers

```text
Desktop UI (egui/eframe)
        |
mecha-application (document commands / session)
        |
mecha-domain + mecha-project (persistent model / validation / sidecar persistence)
mecha-geometry (backend-neutral geometry kernel contract)

mecha-import (STEP / OBJ / STL / glTF / GLB readers)
mecha-kinematics (deterministic mobility / linkage analysis)
Capability registry / plugin host
        |
+--------------------- Engineering capabilities --------------------+
| Geometry | Assembly/Kinematics | Dynamics/Physics | Validation       |
| PCB I/O  | Control ports       | Co-simulation    | Robot export     |
+---------------------------------------------------------------------+
        |
Adapters: Truck / OCCT / Rapier / KiCad / MechaSim / FMI / AgriRobot
```

The UI is a client of application services. It must not own engineering rules or directly mutate solver internals.

## 3. Ownership boundaries

### Core owns
- Project identity and lifecycle.
- Persistent document state and schema migrations.
- Stable component, body, joint, port, and asset IDs.
- Unit and coordinate conventions.
- Validated commands, transactions, and undo/redo.
- Plugin registration and capability authorization.
- Application-level diagnostics.

### Geometry API and backends own
- `mecha-geometry` owns the backend-neutral operation contract, request/result types, and capability vocabulary.
- Each backend adapter owns its native B-rep/topology objects and kernel-specific conversion.
- Backends perform geometric operations, validation, tessellation, and supported neutral-format translation.
- Native shape handles are opaque, process-local, and never serialized into the domain model.
- The project sidecar stores immutable native bytes with a backend ID, versioned serializer format, backend version, byte length, and content hash. Display meshes stay independent and regenerable.

The domain and application layers depend on the contract, never on Truck or OCCT concrete types.

The first Truck adapter is the optional `mecha-geometry-truck` crate. Its base feature contains modeling, extrusion, validation, tessellation, and Truck-native shape serialization. Boolean operations are separately opt-in because they bring in Truck's shape-operations dependency. The adapter does not yet own STEP import or runtime backend selection. See [the Truck adapter specification](../specifications/TRUCK_KERNEL_ADAPTER.md).

### Assembly and kinematics own
- Assembly graph.
- Rigid bodies and reference frames.
- Joint definitions and constraints.
- Mobility/DOF analysis.
- Position constraint solving and motion drivers.

Schema v2 persists rigid bodies, body-local reference frames, and fixed/revolute/prismatic/cylindrical/universal/spherical joints. The Assembly Workbench maps the saved graph to the deterministic nominal mobility service; the Kinematics Workbench remains a standalone four-bar position calculator. General geometric 3D constraint solving and motion are not yet implemented. See [KINEMATICS.md](../specifications/KINEMATICS.md) and [PROJECT_SCHEMA_V2.md](../specifications/PROJECT_SCHEMA_V2.md).

### Physics/dynamics own
- Runtime body state.
- Contact and force integration.
- Actuator and transmission models.
- Simulation stepping and telemetry.

A CAD assembly constraint is not automatically a physical joint implementation. Mapping must be explicit.

### Integrations own
- Format-specific parsing and conversion.

The `mecha-import` crate supports OBJ, STL, glTF, GLB and 3MF in the default build, plus opt-in OCCT/XCAF STEP and IGES import on Linux. The XCAF route preserves source hierarchy, definition-local meshes, uniform definition appearance and validated cylindrical surface descriptors; schema v7 stores those descriptors with reusable geometry assets. The descriptors are not joints or proof of mating intent. The application exposes a read-only world-space query and tolerance-bounded coaxial candidate service; these results never create document joints. See [Analytic Geometry Queries](../specifications/ANALYTIC_GEOMETRY_QUERIES.md) and [IMPORT_FORMATS.md](../specifications/IMPORT_FORMATS.md).
- External process lifecycle.
- Protocol negotiation.
- Mapping external identifiers to MechaLab stable IDs.
- Compatibility diagnostics.

## 4. Dependency direction

Low-level domain crates must not depend on the desktop UI, MechaSim, AgriRobot, or a specific CAD/physics backend.

```text
desktop -> application-services -> domain/document APIs
plugin-host -> capability APIs
kernel adapters -> geometry API
physics adapters -> physics API
external adapters -> IPC/integration API
```

Avoid cyclic dependencies. If two domains need to communicate, define a small neutral contract crate.

## 5. Runtime topology

Default mode:
- One desktop process.
- Lazy-loaded built-in capabilities.
- One simulation coordinator.
- Background worker threads for import, tessellation, solving, and telemetry.
- External process only for independent tools or isolation.

The UI thread must not block on CAD import, IPC, or solver steps. Data crossing thread boundaries should be owned snapshots or messages, not shared mutable document access.

## 6. Data flow

1. A user action becomes a typed application command.
2. The command supplies the document revision it observed; stale revisions are rejected.
3. The application layer applies the command to a candidate document and validates the complete candidate.
4. Only a valid candidate is committed; the revision advances and an inverse command enters bounded undo history.
5. Undo/redo use the same validation-and-commit path.
6. Background readers and writers receive immutable document snapshots; a successful save marks the exact snapshot as the savepoint.
7. The UI displays state and diagnostics without becoming the source of truth.

The first implementation supports project rename, component add/remove/rename, and component transform replacement. The command/session implementation is in the `mecha-application` crate; its exact semantics and limitations are documented in [Document Commands](../specifications/DOCUMENT_COMMANDS.md).

## 7. Failure boundaries

- Geometry backend failure must not corrupt the project file.
- Plugin initialization failure disables that capability and reports why.
- External engine failure stops or marks the affected co-simulation, not the entire editor.
- Incomplete or stale simulation outputs must be marked as such.
- Failed project migrations must preserve the original file and provide a backup/recovery path.

## 8. Optional MCP and external automation

MCP is an optional application-boundary adapter for external automation clients, not a domain-layer dependency or built-in AI feature. The desktop process owns the active in-memory project and is the single writer for document changes. The UI and any future MCP adapter use the same stable application services, typed commands, validation, transaction manager, revision checks, and undo/redo path.

When implemented, the preferred topology is a separate optional MCP bridge connected to the desktop through authenticated local IPC. This can allow standard stdio clients and an opt-in Streamable HTTP endpoint to reach the same active document without exposing GUI internals or creating a second document copy. Local HTTP binds to loopback only by default; remote access requires a separate security design.

MechaLab does not bundle an AI assistant, agent runtime, or model-provider integration. External clients are independently selected and operated by users. MCP implementation is deferred until the relevant application and engineering APIs are stable; it must not block core engineering work. See [MCP Server and External Automation](../specifications/MCP_SERVER.md) and [ADR-0010](ADR-0010-mcp-server-and-live-document-control.md).

## 9. Related documents

- [Geometry asset lifecycle and import transactions](../specifications/GEOMETRY_ASSETS.md)
- [Kinematics and assembly analysis](../specifications/KINEMATICS.md)
- [Engineering assistance interface](../specifications/ENGINEERING_ASSISTANCE.md)
- [ADR-0011 — geometry assets and import transactions](ADR-0011-geometry-assets-and-import-transactions.md)
- [ADR-0012 — deterministic kinematics services](ADR-0012-deterministic-kinematics-services.md)
- [ADR-0016 — backend-neutral geometry kernel contract](ADR-0016-geometry-kernel-contract.md)

- [Decision register](DECISIONS.md)
- [Document commands and transaction contract](../specifications/DOCUMENT_COMMANDS.md)
- [Engineering data model](../specifications/ENGINEERING_MODEL.md)
- [Plugin system](../specifications/PLUGIN_SYSTEM.md)
- [Simulation architecture](../specifications/SIMULATION.md)
- [Performance requirements](../specifications/PERFORMANCE.md)
