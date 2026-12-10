# Workstream: Engineering Integrations

**Branch:** `work/engineering-integrations`  
**Primary owner:** Integrations / domain adapters maintainer (assign explicitly in GitHub)  
**Priority:** P2 — after core contracts are stable  
**Status:** Planned

## Mission

Connect MechaLab's canonical engineering model to KiCad, MechaSim, and AgriRobot through explicit, versioned adapters. Preserve each specialist project's ownership and avoid duplicating its domain editor or solver.

## Scope

### KiCad / PCB
- Discover and document the supported KiCad versions and source formats.
- Import board outline and component placement.
- Import 3D component/board geometry using appropriate interchange formats.
- Import connectivity/netlist metadata.
- Map KiCad reference designators, footprints, pads/pins, and nets to stable MechaLab IDs.
- Place the PCB within a mechanical assembly and perform geometry/clearance checks.
- Clearly distinguish geometric imports from electrical connectivity.

### MechaSim
- Inventory actual MechaSim APIs, project formats, simulation capabilities, and process lifecycle.
- Select the least invasive integration boundary.
- Negotiate adapter protocol and version/capability handshake.
- Map electrical, PLC, hydraulic, and pneumatic model ports to MechaLab ports where supported.
- Implement model load, initialize, step, input/output exchange, diagnostics, and shutdown.
- Record unsupported features and unit conversions.

### AgriRobot
- Inspect the actual AgriRobot importer and coordinate convention.
- Export GLB visual assets and simplified collision geometry.
- Export URDF/SDF only for features supported by the target consumer.
- Preserve link/joint identities and supported physical/sensor/actuator metadata.
- Provide a round-trip or consumer-side import fixture.

## Expected achievements

1. A KiCad board can be placed into a MechaLab mechanical assembly.
2. PCB geometry and electrical netlist data remain separate but linked by stable component/pin identities.
3. Clearance checks can identify PCB/enclosure interference when sufficient geometry exists.
4. MechaSim's real integration surface is documented before adapter implementation.
5. A verified MechaSim adapter can exchange typed inputs/outputs using agreed time and unit semantics.
6. The starter motor/driver example demonstrates electrical-to-mechanical coupling.
7. AgriRobot can consume an exported sample robot without manual reconstruction.
8. Unsupported source features are reported rather than silently discarded.

## Deliverables

- KiCad format compatibility note and sample fixture.
- PCB geometry importer and netlist mapper.
- PCB-to-mechanical placement example.
- MechaSim interface inventory and adapter specification.
- IPC/FMI compatibility decision.
- MechaSim sample co-simulation fixture.
- AgriRobot export profile and consumer verification example.

## Acceptance criteria

- [ ] Imported PCB dimensions and placement are compared with the source board.
- [ ] Netlist connectivity is tested independently from 3D geometry.
- [ ] Component and pin identity mapping is persistent and traceable.
- [ ] Missing or ambiguous mappings are surfaced to the user.
- [ ] No MechaSim endpoint or file format is assumed without inspection.
- [ ] Adapter protocol includes version, capabilities, timestamps, units, and error status.
- [ ] External engine timeout/crash is handled without corrupting the project.
- [ ] Exported robot loads in the actual AgriRobot consumer.
- [ ] Coordinate conversion and joint mapping are covered by fixtures.

## MCP integration boundary

**Timing note:** This is a forward-compatibility contract only. It does not make MCP implementation part of this workstream's current milestone or block its engineering deliverables. Prioritize the validated engineering subsystem and stable standalone APIs; optional MCP exposure is owned by `work/mcp-integration` after those APIs mature.



This workstream owns verified integration adapters and their typed operations, not an independent MCP server. The MCP adapter may expose selected integration workflows only through the shared application-service/capability layer.

- Candidate tools may inspect adapter availability and capabilities, validate imported PCB mappings, request supported imports/exports, inspect co-simulation status, and retrieve diagnostics.
- Do not invent MechaSim endpoints, KiCad capabilities, or AgriRobot features. Only expose operations proven by each adapter's compatibility inventory.
- Operations that start/stop external engines, overwrite exports, or create other external side effects require explicit permission and the desktop approval policy.
- Use typed inputs/outputs with stable MechaLab IDs, explicit units, coordinate frames, protocol versions, and structured error states.
- Long-running imports, exports, and co-simulation tasks return operation/job IDs and support progress, cancellation, timeout, and crash diagnostics.
- Never expose arbitrary external process execution, raw shell commands, unrestricted paths, or credentials through MCP.
- The MCP integration workstream owns protocol/tool schemas; this branch owns the verified integration operations.

**MCP-related deliverables:** client-safe adapter capability descriptors; typed operation requests/results; asynchronous job and diagnostic contracts; approval requirements for external side effects.

**MCP-related acceptance criteria:**
- [ ] Every MCP-exposed integration operation maps to a verified adapter capability.
- [ ] External side effects are permission-checked and approved according to policy.
- [ ] Failures/timeouts preserve the project and return structured diagnostics.
- [ ] No tool exposes arbitrary command execution, secrets, or unrestricted filesystem access.

## Dependencies and contracts
- Read [MCP Server and Agent Integration](docs/specifications/MCP_SERVER.md); this workstream supplies domain/capability operations while the MCP workstream owns protocol adapters and public tool schemas.

- Requires the project ID/asset model and typed ports.
- Requires plugin-platform IPC and capability registration.
- Requires a stable simulation model lifecycle.
- Requires assembly body/joint export contract for AgriRobot.
- See [Engineering Model](docs/specifications/ENGINEERING_MODEL.md), [Plugin System](docs/specifications/PLUGIN_SYSTEM.md), [Simulation](docs/specifications/SIMULATION.md), and [File Formats](docs/specifications/FILE_FORMATS.md).

## Explicit non-goals

- Rebuilding KiCad's PCB or schematic editor.
- Rebuilding MechaSim's electrical, PLC, hydraulic, or pneumatic solvers.
- Rebuilding AgriRobot's game/world engine.
- Treating STEP/GLB geometry as a replacement for electrical netlist data.
