# Workstream: Simulation Runtime

**Branch:** `work/simulation-runtime`  
**Primary owner:** Simulation / dynamics maintainer (assign explicitly in GitHub)  
**Priority:** P2 — after body and assembly contracts  
**Status:** Planned

## Mission

Build a bounded, observable simulation runtime for interactive engineering scenes. Use Rapier as a candidate rigid-body/contact backend while keeping actuator and domain dynamics behind independent models.

## Scope

- Simulation lifecycle: create, initialize, run, pause, step, reset, stop.
- Master simulation clock using integer time ticks.
- Model registry and typed input/output ports.
- Fixed-step interactive physics adapter.
- Rapier integration for rigid-body state, contact, and supported constraints.
- Simplified collision geometry policy.
- DC motor model and wheel/gear load coupling.
- Telemetry collection with bounded buffers.
- Checkpoint/restore capability declaration.
- Simulation provenance and diagnostics.
- Performance benchmarks on reference hardware.

## Separation rule

Rapier is not a full CAD constraint solver and is not a substitute for SPICE, FEM, fluid solvers, or safety controllers. Use the assembly/kinematics workstream for geometric closure. Use domain adapters for external solvers. The coordinator owns time exchange, not the internal integration method of every model.

## Expected achievements

1. The simulation can be started, paused, stepped, reset, and stopped without blocking the UI.
2. Physics advances using a documented fixed-step policy for the first interactive use case.
3. A rigid body falls, collides, and settles in a deterministic same-build test.
4. A DC motor model produces current/torque/speed outputs from documented parameters.
5. Motor torque drives a shaft/wheel and affects a simple chassis.
6. Simulation timestamps and telemetry are traceable to the saved scenario.
7. Slow or failed models produce explicit diagnostics and bounded backpressure.
8. Benchmark reports quantify step latency, frame latency, memory, and simulation-time/wall-time ratio.

## Deliverables

- Simulation runtime and model lifecycle API.
- Rapier adapter.
- Motor model with unit-checked parameters.
- Wheel/gear load example.
- Telemetry schema and bounded collector.
- Fixed-step and multirate scheduling tests.
- Benchmark harness and reproducibility metadata.

## Acceptance criteria

- [ ] Pause/step/reset behavior is covered by tests.
- [ ] UI remains responsive while a simulation runs.
- [ ] Non-finite inputs/states are detected and reported.
- [ ] Simulation clock does not drift due to repeated floating-point accumulation.
- [ ] Motor model is checked against a simple analytical reference case.
- [ ] A motor-driven wheel/chassis example runs and saves a result index.
- [ ] Telemetry buffers have explicit memory limits and overflow policy.
- [ ] Physics step p50/p95/p99 and memory are measured on reference hardware.
- [ ] Claims of cross-platform determinism are not made without dedicated tests.

## MCP integration boundary

**Timing note:** This is a forward-compatibility contract only. It does not make MCP implementation part of this workstream's current milestone or block its engineering deliverables. Prioritize the validated engineering subsystem and stable standalone APIs; optional MCP exposure is owned by `work/mcp-integration` after those APIs mature.



This workstream owns simulation services and lifecycle controls, not the MCP protocol server. MCP clients must interact with simulation through the shared application-service and simulation coordinator APIs.

- Provide read-only projections for simulation state, model/capability summaries, scenario metadata, bounded telemetry summaries, provenance, and diagnostics.
- Controlled operations may start, pause, step, reset, or stop an approved simulation scenario only through typed commands and explicit permission policy.
- A running simulation is an asynchronous job. Tool calls must not hold the MCP request open for an unbounded run or block the desktop UI.
- Return a job ID, simulation/session ID, model revision, bounded progress, and structured result/diagnostic references. Support cancellation and defined timeout behavior.
- Telemetry exposed to clients must be bounded, rate-limited, and summarized or paginated. Do not stream unbounded raw samples in a single tool response.
- Reject stale model revisions and invalid step sizes/configurations. Never let an MCP client manipulate Rapier or model internals directly.
- The MCP integration workstream owns transport/tool schemas; this branch owns simulation lifecycle and client-safe DTOs.

**MCP-related deliverables:** simulation status and telemetry summary DTOs; typed lifecycle command contract; cancellable job/progress API; revision and authorization tests.

**MCP-related acceptance criteria:**
- [ ] Simulation lifecycle commands are permission checked and validated by the coordinator.
- [ ] Long-running operations are cancellable and do not block the UI or MCP transport loop.
- [ ] Telemetry output has explicit size/rate bounds and overflow behavior.
- [ ] Client requests cannot bypass scenario validation or access mutable physics-engine internals.

## Dependencies and contracts
- Read [MCP Server and Agent Integration](docs/specifications/MCP_SERVER.md); this workstream supplies simulation capabilities while the MCP workstream owns protocol adapters and public tool schemas.

- Requires domain units, ports, body IDs, and assembly snapshot contract.
- Coordinates with assembly/kinematics for body and joint mapping.
- Coordinates with integration workstream before freezing external model stepping interfaces.
- See [Simulation](docs/specifications/SIMULATION.md), [Engineering Model](docs/specifications/ENGINEERING_MODEL.md), and [Performance](docs/specifications/PERFORMANCE.md).

## Explicit non-goals

- Hard real-time guarantees.
- Full electrical circuit solver.
- High-fidelity hydraulic/pneumatic solver.
- FEM/CFD or deformable-body engineering analysis.
- Full multi-tool algebraic-loop solver in the first milestone.
