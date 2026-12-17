# Workstream Map

All workstream branches are separate areas of responsibility, not separate product forks. Each branch contains a `WORKSTREAM.md` defining its exact deliverables and exit criteria. Workstream branches may be rebased or synchronized as shared contracts evolve; do not assume they are always created from the latest `main`.

## Branch registry

| Branch | Area | Primary achievement | Depends on |
|---|---|---|---|
| `work/desktop-foundation` | Desktop and project core | A launchable desktop app that creates and reopens projects | Phase 0 decisions |
| `work/cad-profile-topology` | CAD profile topology | Preflight closed analytic sketch wires for future solid features | Desktop foundation and persistent sketch model |
| `work/mcp-integration` | Optional MCP integration | Independent external automation clients can access supported MechaLab capabilities | Stable application services and mature domain operations |
| `work/plugin-platform` | Plugin architecture and CI | A tested capability registry, manifest validation, and build/test gates | Desktop/core contracts |
| `work/cad-geometry` | Geometry and CAD backends | STEP/mesh import, display mesh pipeline, and kernel proof-of-concept | Project asset model |
| `work/assembly-kinematics` | Assembly and joints | A saved, constrained, driven four-bar mechanism | Stable body IDs, transforms, geometry references |
| `work/simulation-runtime` | Physics and dynamics | A motor-driven wheel/chassis simulation with telemetry | Body/assembly model |
| `work/engineering-integrations` | KiCad, MechaSim, AgriRobot | A traceable PCB-to-motor connection and robot export path | Project IDs, typed ports, IPC and assembly contracts |

## Ownership and assignment

A branch is owned by the contributor explicitly assigned through GitHub. Until contributors are assigned, the project owner acts as workstream coordinator. Do not infer a person's assignment from branch creation.

## Merge order

1. `work/desktop-foundation`
2. `work/cad-profile-topology` (depends on the desktop sketch and document contracts)
3. `work/plugin-platform` (can be prototyped in parallel, but agree on core interfaces)
4. `work/cad-geometry`
5. `work/assembly-kinematics`
6. `work/simulation-runtime`
7. `work/engineering-integrations`

The optional `work/mcp-integration` branch has no required position in the core engineering merge order. It may be considered only after the relevant application services and engineering-domain operations are stable. MCP implementation is downstream optional integration, not a read-only phase that gates or precedes CAD, assembly, simulation, or integrations.

The merge order is a dependency guide, not a requirement to wait before doing isolated experiments. Interface-changing PRs require agreement from affected workstreams.

## Cross-cutting rules

- Every branch keeps its `WORKSTREAM.md` updated.
- Each achievement needs evidence: tests, a runnable example, benchmark, or integration demonstration.
- A branch plan is not evidence that the feature exists.
- PRs target `main` unless the project owner explicitly approves a temporary integration branch.
- If a branch discovers a change to an accepted architecture decision, submit an ADR update with the implementation PR.
