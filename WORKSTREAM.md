# Workstream: Assembly and Kinematics

**Branch:** `work/assembly-kinematics`  
**Primary owner:** Mechanical systems / kinematics maintainer (assign explicitly in GitHub)  
**Priority:** P1 — after document and geometry contracts  
**Status:** Planned

## Mission

Represent mechanical assemblies independently from their visual geometry and solve their kinematic constraints. Deliver a real driven mechanism, not a pre-keyframed animation.

## Scope

- Assembly graph of component instances and rigid bodies.
- Named reference frames and transform convention.
- Joint data model and validation.
- Grounded body/subassembly handling.
- Fixed, revolute, and prismatic joints first.
- Mobility / degrees-of-freedom analysis.
- Position constraint solver and convergence diagnostics.
- Motion drivers and joint limits.
- Four-bar linkage example.
- Extension points for cylindrical, spherical, planar, helical, universal, gear, belt, and cam relationships.

## Separation rule

A kinematic solver answers whether the assembly geometry and constraints are mutually consistent and what configurations satisfy them. A dynamics engine answers how physical states evolve under forces and torques. Do not make Rapier the source of truth for CAD assembly closure.

## Expected achievements

1. Components can be grouped into a persistent assembly.
2. Bodies have stable IDs and reference frames.
3. Fixed, revolute, and prismatic joints can be authored and serialized.
4. A body can be grounded.
5. Mobility analysis identifies the expected degrees of freedom for supported simple mechanisms.
6. A four-bar linkage reaches a valid closed-loop configuration.
7. Driving the input crank updates the solved mechanism configuration.
8. Underconstrained, overconstrained, singular, and non-convergent cases produce diagnostics rather than silent failure.

## Deliverables

- Assembly graph data structures.
- Joint and frame schema.
- Constraint residual representation.
- Initial solver and convergence report.
- Motion driver API.
- Four-bar sample project and automated tests.
- Documentation of solver assumptions and supported joint types.

## Acceptance criteria

- [ ] Joint references always resolve to existing body IDs.
- [ ] Grounding and joint transforms are covered by tests.
- [ ] A non-degenerate planar four-bar test reports the expected one mobility DOF.
- [ ] Constraint residuals are below a documented tolerance for accepted configurations.
- [ ] Solver failure and singular configurations are reported.
- [ ] Motion driver does not rely on manually keyframed component transforms.
- [ ] Save/reopen preserves the assembly and joint definitions.
- [ ] Performance is measured on the reference machine.

## MCP integration boundary

**Timing note:** This is a forward-compatibility contract only. It does not make MCP implementation part of this workstream's current milestone or block its engineering deliverables. Prioritize the validated engineering subsystem and stable standalone APIs; optional MCP exposure is owned by `work/mcp-integration` after those APIs mature.



This workstream owns assembly and kinematics domain capabilities, not the MCP protocol server. Expose stable, protocol-neutral application-service projections for assembly summaries, body IDs, reference frames, joint definitions, mobility results, and solver diagnostics.

- Read-only MCP queries may use immutable assembly snapshots with explicit SI units, right-handed Z-up frames, stable IDs, and solver/version metadata.
- Mutations such as adding or changing joints, grounding bodies, or changing motion drivers must enter through typed document commands and validated transactions with document-revision preconditions.
- Never expose mutable solver objects, backend handles, or raw Rust references to MCP handlers.
- Long-running solves or motion analyses must use cancellable jobs with bounded progress and structured convergence diagnostics.
- The MCP integration workstream owns protocol/tool schemas; this branch owns stable domain operations and DTOs that it can safely call.

**MCP-related deliverables:** immutable assembly query DTOs; typed assembly command contracts; solver job status/cancellation contract; fixtures proving stable IDs and diagnostics.

**MCP-related acceptance criteria:**
- [ ] Assembly snapshots are safe to serialize and include units/frame conventions.
- [ ] Stale document revisions are rejected for assembly mutations.
- [ ] A solver failure returns structured diagnostics rather than a partial silent mutation.
- [ ] MCP-facing operations do not expose solver-native state or bypass command validation.

## Dependencies and contracts
- Read [MCP Server and Agent Integration](docs/specifications/MCP_SERVER.md); this workstream supplies domain/capability operations while the MCP workstream owns protocol adapters and public tool schemas.

- Requires stable component/body IDs and transform conventions from desktop foundation.
- Requires geometry references from CAD geometry, but must not depend on Truck or OCCT native types.
- Publish a neutral assembly snapshot API for the physics adapter.
- See [Engineering Model](docs/specifications/ENGINEERING_MODEL.md) and [Simulation](docs/specifications/SIMULATION.md).

## Explicit non-goals

- Force-driven dynamics.
- Contact/friction simulation.
- Full inverse kinematics for arbitrary robots.
- Full cam contact or flexible-body analysis.
