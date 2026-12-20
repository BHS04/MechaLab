# MechaLab

**A professional, modular desktop engineering environment for mechatronics design, integration, simulation, and validation.**

> Status: Active engineering prototype. The desktop, project lifecycle, assembly/kinematics, viewport, sketch/profile analysis, native BREP persistence, and persistent extrusion feature records exist; deterministic recomputation remains under development.

## Vision

MechaLab connects mechanical design, assemblies and kinematics, electrical/PCB representations, actuators, controls, and simulation into one coherent engineering project. It is intended to complement specialist tools rather than replace every one of them.

MechaLab is a sibling project to:

- **MechaSim** — the existing engineering environment for electrical validation, PCB and PLC design, and hydraulic/pneumatic design. Its actual interfaces and capabilities must be inventoried before integration work begins.
- **AgriRobot** — the robotics environment and eventual interactive/game experience that can consume validated robot assets and behavior models from MechaLab.

## Product goals

1. Provide a native, Ubuntu-first Linux desktop workspace that remains usable on low-end computers.
2. Import, inspect, arrange, and eventually create editable mechanical geometry.
3. Represent assemblies as bodies, joints, constraints, and typed engineering ports.
4. Support kinematic analysis separately from physical dynamics.
5. Simulate rigid-body interactions and actuator models at configurable update rates.
6. Import PCB geometry and connectivity, and associate electrical models with physical components.
7. Coordinate external domain solvers through versioned adapters and a master simulation clock.
8. Validate cross-domain compatibility and produce traceable engineering reports.
9. Export suitable robot assets and descriptions for AgriRobot.
10. Keep the core modular and extensible through versioned plugin contracts.
11. Provide an optional, documented MCP interface for independent external automation tools and compatible clients, without making AI a built-in product dependency.

## Architecture decisions at a glance

| Area | Current direction |
|---|---|
| Primary language | Rust |
| Desktop UI | egui / eframe prototype |
| Rendering | wgpu prototype |
| CAD geometry | Backend-neutral API; opt-in Truck adapter is implemented as a proof-of-concept, with optional Boolean support; OCCT/XCAF remains the STEP import path |
| Interactive rigid-body physics | Rapier adapter candidate |
| Kinematics / assembly constraints | Independent domain layer and solver |
| Project persistence | Versioned documents + asset files; SQLite only where indexing/query needs justify it |
| Plugin model | Built-in capabilities first; versioned C ABI for trusted native plugins; IPC for external engines |
| External integration | MechaSim adapter; AgriRobot export adapter |
| External automation interface | Optional MCP adapter over stable application services (planned; no bundled AI) |
| Minimum target | 4 GB RAM and integrated graphics as a design target, not a verified performance claim |

Technology selections are hypotheses until validated by the proof-of-concept gates in [the roadmap](ROADMAP.md) and [architecture decisions](docs/architecture/DECISIONS.md).

## Start here

- [Project charter](PROJECT_CHARTER.md) — scope, goals, non-goals, principles, and success criteria.
- [Roadmap](ROADMAP.md) — phases, gates, and expected achievements.
- [Architecture overview](docs/architecture/OVERVIEW.md) — system boundaries and dependencies.
- [Decision register](docs/architecture/DECISIONS.md) — accepted decisions and open questions.
- [Engineering data model](docs/specifications/ENGINEERING_MODEL.md) — long-term components, ports, units, and identity.
- [Native project schema v1](docs/specifications/PROJECT_SCHEMA_V1.md) — historical v1 contract and migration source.
- [Native project schema v2](docs/specifications/PROJECT_SCHEMA_V2.md) — historical geometry, assembly, and sidecar persistence contract.
- [Native project schema v3](docs/specifications/PROJECT_SCHEMA_V3.md) — historical import-lineage and source-identity contract.
- [Native project schema v4](docs/specifications/PROJECT_SCHEMA_V4.md) — historical parent-component hierarchy contract.
- [Native project schema v6](docs/specifications/PROJECT_SCHEMA_V6.md) — historical component appearance, source-unit provenance, and strict migration contract.
- [Native project schema v5](docs/specifications/PROJECT_SCHEMA_V5.md) — historical source-unit provenance schema.
- [Geometry import formats](docs/specifications/IMPORT_FORMATS.md) — supported interchange formats, unit rules, and limitations.
- [Document commands](docs/specifications/DOCUMENT_COMMANDS.md) — revision checks, atomic mutation, undo/redo, and savepoints.
- [Kinematics](docs/specifications/KINEMATICS.md) — deterministic mobility analysis and planar four-bar position solving.
- [Geometry assets](docs/specifications/GEOMETRY_ASSETS.md) — content-addressed sidecar storage, manifest-last transactions, and native BREP asset persistence.
- [Native project schema v10](docs/specifications/PROJECT_SCHEMA_V10.md) — historical native BREP persistence contract.
- [Native project schema v12](docs/specifications/PROJECT_SCHEMA_V12.md) — backend-neutral native B-rep metadata and migration contract.
- [Geometry kernel contract](docs/architecture/ADR-0016-geometry-kernel-contract.md) — backend adapter boundary, native shape ownership, and conformance gate.
- [Truck kernel adapter](docs/specifications/TRUCK_KERNEL_ADAPTER.md) — optional features, current operations, limitations, and conformance requirements.
- [Native project schema v11](docs/specifications/PROJECT_SCHEMA_V11.md) — historical persistent extrusion feature schema.
- [Parametric feature system](docs/specifications/PARAMETRIC_FEATURES.md) — feature history, recomputation, dependency, and acceptance contracts.
- [Engineering assistance](docs/specifications/ENGINEERING_ASSISTANCE.md) — optional external model/client boundary for typed CAD proposals.
- [Plugin system](docs/specifications/PLUGIN_SYSTEM.md) — plugin modes, lifecycle, and API boundaries.
- [MCP integration](docs/specifications/MCP_SERVER.md) — optional external-client access, supported operations, transports, permissions, and compatibility.
- [Simulation architecture](docs/specifications/SIMULATION.md) — time, scheduling, co-simulation, and fidelity.
- [File formats](docs/specifications/FILE_FORMATS.md) — native project and interchange formats.
- [Performance requirements](docs/specifications/PERFORMANCE.md) — low-end hardware budget and measurement rules.
- [Validation strategy](docs/specifications/VALIDATION.md) — engineering checks and test requirements.
- [Workstream map](docs/workstreams/README.md) — branch ownership, dependencies, and exit criteria.
- [Contributing guide](CONTRIBUTING.md) — branch, commit, review, and definition-of-done rules.

## Development status

| Capability | Status |
|---|---|
| Repository and architecture baseline | Initialized |
| Desktop shell and project lifecycle | Native dialogs, schema migrations through v15, persistent import lineage, revisioned commands, undo/redo, content-addressed source/mesh/BREP sidecars, manifest-last recovery, interchange import workers, assembly/joint workbench, and four-bar kinematics |
| 3D viewport and geometry import | CPU/WGPU mesh viewport with depth-correct selection and bounded CPU picking; OBJ/STL/glTF/GLB and optional STEP/XCAF import are implemented. The initial OCCT prism proof remains opt-in; schema v12 introduced support for persisting native BREP separately from display meshes with backend identity |
| Parametric CAD authoring | Schema v15 separates generated assets from imports. The Truck worker evaluates rigidly placed extrusions. Enable `truck-boolean` for Pocket. Recompute rebuilds one connected feature tree and publishes it in a single undo step. See [limitations and example](WORKSTREAM.md#placed-pocket-example) |
| Assembly and kinematic solver | V2 persisted bodies, reference frames, six ideal joint types, Assembly Workbench, nominal mobility analysis, and four-bar solver; no general 3D constraint solver or driven-motion timeline yet |
| Rigid-body physics | Not started |
| Motor and actuator models | Not started |
| KiCad / PCB integration | Not started |
| MCP / external automation | Optional future integration; deferred until application and domain APIs are stable |
| CAD intent assistance | Optional external model/client contract documented; no model runtime is bundled |
| MechaSim co-simulation | Interface discovery required |
| AgriRobot export | Not started |
| Automated engineering validation | Not started |

## Development approach

MechaLab will be delivered as small, testable vertical slices. Do not create empty modules merely to match the long-term architecture. Establish a working baseline, benchmark it on the target machine, and add each subsystem only when its interface and acceptance criteria are clear.

See [CONTRIBUTING.md](CONTRIBUTING.md) before opening a workstream branch or pull request.
