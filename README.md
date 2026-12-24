# MechaLab

**A professional, modular desktop engineering environment for mechatronics design, integration, simulation, and validation.**

> Status: Active engineering prototype, not a production release. The [saved-rover workflow](docs/workstreams/FIRST_RELEASE_ROVER.md) is reproducible from checked-in fixtures: create and reopen, drive the inert simulation, run validation, and export a chassis-and-wheels preview. CI also checks native PCB import and a bounded live software-only feedback proof. Interactive reference-machine measurements and AgriRobot application integration are still open.

## Vision

MechaLab connects mechanical design, assemblies and kinematics, electrical/PCB representations, actuators, controls, and simulation into one coherent engineering project. It is intended to complement specialist tools rather than replace every one of them.

MechaLab is a sibling project to:

- **MechaSim** — the existing engineering environment for electrical validation, PCB and PLC design, and hydraulic/pneumatic design. The verified pinned engine supports a recorded electrical demo and a local passive-load feedback proof; neither validates hardware, a full motor circuit, or regeneration.
- **AgriRobot** — the robotics environment and eventual interactive/game experience. The current handoff is a visual-only chassis-and-wheels GLB, tested with an isolated preview but not integrated into the game.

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
| Interactive rigid-body physics | Bundled Rapier 3D rover and bounded fixed/hinge/slider assemblies, including one planar four-bar; general loops remain open |
| Kinematics / assembly constraints | Independent domain layer and solver |
| Project persistence | Versioned documents + asset files; SQLite only where indexing/query needs justify it |
| Plugin model | Built-in capabilities first; versioned C ABI for trusted native plugins; IPC for external engines |
| External integration | Pinned MechaSim electrical examples and inert visual GLB; no deployed external control integration |
| External automation interface | Optional MCP adapter over stable application services (planned; no bundled AI) |
| Minimum target | 4 GB RAM and integrated graphics as a design target, not a verified performance claim |

Technology selections are hypotheses until validated by the proof-of-concept gates in [the roadmap](ROADMAP.md) and [architecture decisions](docs/architecture/DECISIONS.md).

## Start here

- [Project charter](PROJECT_CHARTER.md) — scope, goals, non-goals, principles, and success criteria.
- [Roadmap](ROADMAP.md) — phases, gates, and expected achievements.
- [Assembly Physics](docs/workstreams/NATIVE_ASSEMBLY_PHYSICS.md) — bundled fixed, hinge, and slider dynamics for saved assemblies, plus a bounded planar four-bar demo.
- [Native 3D Physics workbench](docs/workstreams/NATIVE_3D_PHYSICS.md) — built into the default desktop; no ROS, Python, or MuJoCo runtime required.
- [Saved-rover workflow](docs/workstreams/FIRST_RELEASE_ROVER.md) — runnable examples and the evidence and limits of each slice.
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
| Desktop shell and project lifecycle | Native dialogs, schema migrations through v15, persistent import lineage, revisioned commands, undo/redo, content-addressed source/mesh/BREP sidecars, manifest-last recovery, interchange import workers, assembly/joint workbench, and saved planar four-bar playback |
| 3D viewport and geometry import | CPU/WGPU mesh viewport with depth-correct selection and bounded CPU picking; OBJ/STL/glTF/GLB and optional STEP/XCAF import are implemented. The initial OCCT prism proof remains opt-in; schema v12 introduced support for persisting native BREP separately from display meshes with backend identity |
| Component inspection | Expandable virtualized assembly tree with search by name or UUID, matching ancestor paths and reveal-selection controls; inspect parent-relative and project-space origins, geometry metadata, parent/child links, and directly connected bodies, frames and joints. Revision-aware inspection; Edit placement provides undoable local millimeter offsets and incremental parent-axis rotations about the component origin, for ungrounded subtrees without crossing joints. Nonuniform ancestor scales block rotation. A non-mutating preview shows before/proposed origins and cyan wireframe mesh bounds (up to 256 occurrences; unavailable meshes show origins only). No sidecar verification, constraint solving, or fit certification. |
| Duplicate / patterns | Add one to 64 independently placed siblings of an imported part using a signed linear step, rectangular XY/XZ/YZ grid, or circular/arc pattern about a parent axis with explicit relative center and optional orientation rotation. Grid counts include the source at r1 c1; every copy has a unique identity and shares immutable geometry. Live orange wireframe bounds and origin previews use the same placement calculations as Apply. Optional pre-commit fit review compares complete loaded mesh AABBs for new-to-existing and new-to-new pairs, flags copies red when separation is not established, and reports incomplete checks; no exact collision or fit certification. One undo/redo per operation; no copied bodies, joints, frames, native features or import mappings. Parent-relative grids and circles may be distorted in world space under nonuniformly scaled ancestors. Not a linked parametric feature; check clearance separately. |
| Group siblings | Select 2–64 loose sibling leaves and create a named identity-transform subassembly in one undo/redo edit. Original component IDs, geometry, local and world placement are retained. Protects mechanical bodies, managed imports and native feature geometry; dissolve an unbound identity group of loose leaf members with one undo/redo. Rename occurrence labels independently of geometry/body IDs; managed and native output labels are protected. No arbitrary frame-changing reparenting. |
| Remove occurrence | Review and remove one unused leaf occurrence with single-step undo/redo. Blocks child hierarchies, directly linked or ancestor bodies, managed import mappings and native generated features. Keeps shared geometry metadata and sidecar objects; protects the last imported instance because orphaned assets are invalid in schema v15. No automatic cascading deletion. |
| CAD measurements | Measure A/B uses current saved or unsaved placement, complete source-mesh definition bounds, conservative world subtree envelopes, and origin-to-origin distance. Rejects stale or missing mesh bounds; no exact B-rep fit or surface clearance claim. |
| Parametric CAD authoring | Schema v15 separates generated assets from imports. The Truck worker evaluates rigidly placed extrusions. Enable `truck-boolean` for Pocket. Committed edits can schedule automatic recompute, reuse eligible intermediate geometry, and publish one connected feature tree atomically. Pocket supports rigidly placed unique target occurrences. See [limitations and example](WORKSTREAM.md#placed-pocket-example) |
| Kinematic URDF export | Reviewed rooted rigid-body trees with fixed, revolute/continuous and bounded prismatic joints. Preserves body frames through fixed offset links and signed joint axes; checks authored zero alignment, rejects closed loops, unsupported joints and nonrigid transforms. Explicit caller-supplied effort/speed metadata, non-overwriting export (desktop and CLI example; standard-library XML/zero-pose verifier in scripts/verify_kinematic_urdf.py). No visual, collision, inertial or controller data. |
| Assembly and kinematic solver | V2 persisted bodies, reference frames, six ideal joint types, Assembly Workbench, nominal mobility analysis, and driven four-bar preview using saved IDs without changing authored transforms; no general 3D constraint solver |
| Rigid-body physics | Bundled fixed-step 240 Hz 3D physics for bounded rover and assembly snapshots; fixed, revolute, prismatic joints and one planar four-bar; editable per-body mass assumptions and CSV telemetry. Not exact mesh contact or arbitrary assembly dynamics. |
| Motor and actuator models | Bounded SI DC winding model with rear-axle bench coupling; no thermal/hardware validation |
| KiCad / PCB integration | Pinned connector/pin metadata, board-only STEP import, explicitly authored PCB placement and conservative visual clearance; no schematic or continuity verification |
| MCP / external automation | Optional future integration; deferred until application and domain APIs are stable |
| CAD intent assistance | Optional external model/client contract documented; no model runtime is bundled |
| MechaSim co-simulation | Recorded electrical replay and verified two-way passive-load feedback over local simulator processes; not full motor-circuit co-simulation or regeneration |
| AgriRobot export | Selected inert chassis-and-wheels GLB with stable IDs; isolated preview tested, game integration and behavioral export not complete |
| Automated engineering validation | Revision-aware project and assembly reports, optional conservative mesh clearance, and end-to-end fixture checks; not an exact collision or engineering certification system |

## Development approach

MechaLab will be delivered as small, testable vertical slices. Do not create empty modules merely to match the long-term architecture. Establish a working baseline, benchmark it on the target machine, and add each subsystem only when its interface and acceptance criteria are clear.

See [CONTRIBUTING.md](CONTRIBUTING.md) before opening a workstream branch or pull request.
