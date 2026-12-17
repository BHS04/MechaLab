# Architecture Decision Register

This file is the index of architecture decisions. Detailed changes should be recorded as numbered ADR files under this directory. A decision marked **Provisional** must not be treated as a proven implementation choice.

## ADR-0001 — Rust core and modular monolith

**Status:** Accepted for initial implementation.

Use Rust for the core and begin as a modular monolith with strict crate boundaries. Avoid microservices until there is an observed need for process isolation or independent deployment.

**Reason:** A single-process editor is easier to ship and more memory-efficient on a low-end machine. Internal interfaces preserve future modularity.

## ADR-0002 — Hybrid CAD kernel

**Status:** Geometry API boundary accepted; backend selection remains provisional.

Truck now has an initial opt-in adapter in `mecha-geometry-truck`, behind the `mecha-geometry` contract. The base `truck-kernel` feature includes modeling, profile extrusion, validation, tessellation, and native serialization. Boolean operations require the separate `truck-boolean` feature because they add the Truck shape-operations dependency. OCCT remains the existing optional mature-kernel/STEP-XCAF path. This is an adapter milestone, not a default-kernel selection.

Persist backend ID, serialization format, and backend version separately. Keep backend-native shape handles process-local and opaque; never put kernel-native Rust/C++ objects in the domain model or project manifest. Do not load two kernels unnecessarily or exchange backend-native objects directly.

**Required evidence:** Representative STEP import/export, profile extrusion, Boolean operations, shape validity, analytic-curve support, tessellation quality, memory, performance, and licensing review on the low-end reference machine. A backend is not selected merely because it compiles or can create a simple prism.

References: [Truck](https://github.com/ricosjp/truck), [OCCT documentation and license](https://occt3d.com/dev/doc/overview/html/), [Geometry Kernel Contract](ADR-0016-geometry-kernel-contract.md).

## ADR-0003 — Plugin execution modes

**Status:** Accepted direction; detailed ABI remains to be designed.

Support built-in capabilities first, trusted native plugins through a versioned C-compatible ABI later, and independent external engines through IPC. Native plugins are not sandboxed. External processes are preferred for independent or untrusted engines.

Rust's native ABI is not a stable cross-version plugin contract. Do not expose Rust trait objects, `String`, `Vec`, or references over an FFI boundary.

## ADR-0004 — Units and coordinate conventions

**Status:** Accepted.

Use SI units internally: meters, kilograms, seconds, radians, kelvin, volts, amperes, pascals, and cubic meters per second as applicable. Use right-handed coordinates and Z-up in the canonical scene. Use explicit transforms at import/export boundaries. Quaternion component ordering must be documented in every serialized schema.

## ADR-0005 — Kinematics and physics are separate

**Status:** Accepted.

A CAD assembly solver handles geometric constraints, mobility, and position closure. A physics engine handles dynamic state, forces, contacts, and time integration. Rapier is a candidate interactive physics backend, not the sole source of truth for all CAD assembly constraints.

## ADR-0006 — Simulation coordination

**Status:** Accepted direction; coupling method requires validation.

Use one master simulation time and explicit model communication contracts. Support different model rates and internal substeps. A global clock does not imply that all models use one fixed numerical timestep. Model Exchange, Co-Simulation, and Scheduled Execution have different scheduling responsibilities.

FMI 3.x is a candidate interoperability standard, not a first-milestone dependency. See [FMI 3.0.2](https://fmi-standard.org/docs/3.0.2/).

## ADR-0007 — MechaSim and AgriRobot boundaries

**Status:** Accepted.

MechaSim remains a separate engineering environment and is integrated through verified APIs/formats and a versioned adapter. AgriRobot consumes exported artifacts and metadata; it must not depend on MechaLab's internal CAD kernel.

## ADR-0008 — Project persistence

**Status:** Provisional.

Use a versioned native project directory/package with a human-readable manifest and external geometry assets. Use SQLite only for metadata, indexes, and telemetry where queries justify it. Do not put large CAD solids in a database by default.

## ADR-0009 — Low-end performance

**Status:** Accepted as a design constraint; numeric budgets provisional.

Design for approximately 4 GB RAM and integrated graphics. Lazy-load engines, use simplified collision geometry, bound caches and telemetry, and measure on a named reference machine. Do not claim support based on developer workstation tests alone.

## ADR-0010 — Optional MCP interface for external automation

**Status:** Accepted product direction; implementation deferred until core APIs are stable.

MCP is an optional external integration adapter for independent automation clients, not a built-in AI feature. The desktop remains usable without MCP or AI software. MCP may expose stable application services over a live-document bridge; mutations must use the same validated, revision-aware transaction path as desktop operations. Protocol implementation must not block CAD, assembly, simulation, validation, or other core milestones.

See [ADR-0010 — optional MCP interface](ADR-0010-mcp-server-and-live-document-control.md) and [MCP Server Specification](../specifications/MCP_SERVER.md).

## ADR-0011 — Immutable geometry assets and manifest-last import transactions

**Status:** Partially implemented: schema v2, content-addressed JSON sidecar, source/mesh digest verification, manifest-last save, Save As object copy, and v1 migration exist. A persistent recovery journal, writer arbitration, archive packaging, and orphan garbage collection remain open.

See [ADR-0011](ADR-0011-geometry-assets-and-import-transactions.md), [Geometry Asset Lifecycle](../specifications/GEOMETRY_ASSETS.md), [Project Schema v2](../specifications/PROJECT_SCHEMA_V2.md), and [Import Formats](../specifications/IMPORT_FORMATS.md).

## ADR-0012 — Deterministic kinematics services

**Status:** Accepted for the first numerical slice.

Implement backend-independent mobility analysis and planar linkage position solving as deterministic engineering services, separate from physics and any model runtime. See [ADR-0012](ADR-0012-deterministic-kinematics-services.md) and the [kinematics specification](../specifications/KINEMATICS.md).

## ADR-0015 — Sparse and partitioned sketch constraint solving

**Status:** Proposed; implementation and numerical validation required.

Keep sketch solving CPU-first and bounded. Partition independent constraint-connected components before considering a sparse matrix dependency; preserve deterministic ordering, residual identity, preview-only semantics, revision checks, and undo/redo. Validate parity and benchmark on the low-end reference machine before changing the default solver path. See [ADR-0015](ADR-0015-sparse-sketch-constraint-solving.md).

## Open decisions

- Which Truck operations and STEP cases are sufficiently robust for the first release? The current adapter is experimental; Boolean support is optional and STEP input remains on OCCT/XCAF.
- Should OCCT run in-process through a C++ shim or as a worker process? Prototype both only if required.
- Which exact renderer/backend combination performs acceptably on the reference GPU?
- What constraint solver strategy handles closed-loop mechanisms?
- Which MechaSim API/file format can be supported without duplicating its implementation?
- What is the smallest validated electromechanical co-simulation example?
- Which body/reference-frame and joint representation should schema v2 persist, and which additional constraint types need general loop closure?
- Which numerical solver and Jacobian strategy handles redundant and singular closed loops?
- Which AgriRobot representation and coordinate conventions are actually accepted by that project?
