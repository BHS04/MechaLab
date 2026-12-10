# MechaLab Roadmap

**Status:** Planning baseline. Dates are intentionally omitted until the reference hardware, MechaSim interfaces, and first proof-of-concepts are measured.

## Delivery policy

Work is organized as independently reviewable workstreams. A milestone is complete only when its exit criteria are demonstrated and its tests/docs are merged into `main`. Branch descriptions and this roadmap describe intended achievements, not completed functionality.

## Phase 0 — Architecture and risk reduction

**Objective:** Prove the riskiest technical assumptions before committing to large implementation work.

Achievements:
- [ ] Record the minimum reference machine: CPU, RAM, GPU, OS, graphics driver, and storage.
- [ ] Build a minimal egui/eframe + wgpu viewport and record memory/frame-time baselines.
- [ ] Import and tessellate representative STEP geometry with Truck; document missing/unsupported cases.
- [ ] Run a small OCCT proof-of-concept and define the process/FFI boundary.
- [ ] Run Rapier body, contact, and joint examples on the reference machine.
- [ ] Prototype a separate four-bar position-constraint solver; do not assume the physics engine is a CAD assembly solver.
- [ ] Inventory MechaSim's real APIs, file formats, licensing, and execution model.
- [ ] Decide the first native project schema and plugin boundary after prototypes.
- [ ] Prototype the protocol-neutral application-service boundary and local IPC needed for MCP clients to reach the active document.
- [ ] Evaluate the official Rust MCP SDK against at least two target MCP clients; document protocol/transport compatibility and memory cost.

**Exit gate:** A short decision record contains results, limitations, build instructions, and measured resource use for each experiment.

## Phase 1 — Desktop and project foundation

**Objective:** Deliver a usable application shell, durable engineering document model, and client-neutral application boundary.

Achievements:
- [ ] Rust workspace builds on the Linux reference machine.
- [ ] Desktop opens with a responsive viewport and project/document panels.
- [ ] Create, save, close, and reopen a project.
- [ ] Stable IDs, SI units, coordinate conventions, and schema versioning exist.
- [ ] Document commands support validation, serialized transactions, document revisions, and a basic undo/redo strategy.
- [ ] The UI and future external clients share protocol-neutral application services; no client mutates document state directly.
- [ ] A read-only MCP stdio prototype can inspect the live, unsaved document through a local desktop bridge.
- [ ] CI runs formatting, linting, and tests.

**Exit gate:** A saved sample project can be reopened without losing component identity or transforms; a compatible MCP client can read the active unsaved document through the documented application boundary.

## Phase 2 — Geometry and assembly

**Objective:** Display and assemble real mechanical components.

Achievements:
- [ ] Import STEP and mesh formats with visible import diagnostics.
- [ ] Create a few primitive solids.
- [ ] Cache tessellated display meshes.
- [ ] Create component instances and assembly reference frames.
- [ ] Support fixed, revolute, and prismatic joints.
- [ ] Ground a body and calculate basic mobility.
- [ ] Demonstrate a four-bar linkage with position closure and a driven input.

**Exit gate:** A user can import a small assembly, constrain it, drive a joint, and save/reopen it.

## Phase 3 — Interactive physics and actuators

**Objective:** Move from geometric animation to force-driven behavior.

Achievements:
- [ ] Integrate Rapier behind a physics adapter.
- [ ] Generate or author simplified collision shapes.
- [ ] Add gravity, contact, friction, and simulation pause/reset.
- [ ] Add a documented DC motor model with units and parameter ranges.
- [ ] Couple motor torque to a shaft/wheel and observe speed/current.
- [ ] Store simulation settings and results metadata.

**Exit gate:** A small motor-driven wheeled assembly moves under a bounded, repeatable simulation with telemetry.

## Phase 4 — PCB and MechaSim integration

**Objective:** Connect physical and electrical representations without duplicating MechaSim functionality.

Achievements:
- [ ] Import PCB outline and 3D board/component geometry.
- [ ] Import or consume connectivity/netlist data through a verified KiCad workflow.
- [ ] Map PCB component references and pins to stable MechaLab component/port IDs.
- [ ] Implement a versioned MechaSim adapter using verified interfaces.
- [ ] Define master-clock and data-exchange behavior.
- [ ] Demonstrate a driver/motor electrical-to-mechanical signal path.

**Exit gate:** A saved project contains a traceable PCB-to-driver-to-motor-to-wheel connection and a reproducible co-simulation example.

## Phase 5 — Validation and AgriRobot export

**Objective:** Produce useful engineering diagnostics and portable robot artifacts.

Achievements:
- [ ] Validate joint connectivity, degrees of freedom, and solver status.
- [ ] Check geometry clearances and PCB/enclosure interference.
- [ ] Check configured voltage/current/torque limits against supplied component data.
- [ ] Produce a report that includes assumptions, model versions, and warnings.
- [ ] Export GLB visual assets and an appropriate URDF/SDF representation.
- [ ] Load a sample robot into AgriRobot without reconstructing its assembly by hand.

**Exit gate:** The rover demonstration completes from project creation through validation and AgriRobot hand-off.

## Phase 6 — Extensibility and higher fidelity

Candidate work, not first-release commitments:
- Parametric sketching and feature history.
- More robust closed-loop multibody dynamics.
- FMI 3.x import/export.
- Hydraulic/pneumatic co-simulation via MechaSim.
- Thermal and structural solver adapters.
- Scripting and third-party plugin SDK.
- Custom MechaLab AI agent and public MCP developer ecosystem, built on the same client-neutral tools/resources interface.
- Authenticated remote MCP access only after a dedicated threat model, security review, and explicit opt-in design.
- Additional operating systems and GPU backends.
- Component library and manufacturer-data management.

## Workstream dependencies

1. Desktop foundation establishes project/document APIs and the serialized command/application-service boundary.
2. MCP integration depends on application services, revisions, transactions, and local IPC; it exposes domain capabilities only through approved services.
3. Plugin platform establishes capability discovery and adapter contracts.
4. CAD geometry depends on the project asset model and geometry abstraction.
5. Assembly/kinematics depends on stable body IDs, transforms, and geometry references.
6. Simulation depends on assembly/body identity and explicit units.
7. Engineering integrations depend on project IDs, typed ports, IPC contracts, and simulation lifecycle.
8. AgriRobot export depends on a stable assembly and component model.

Workstreams may prototype in parallel, but merge order must respect the API dependencies above.
