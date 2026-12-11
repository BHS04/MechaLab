# Engineering Model Specification

## 1. Purpose

The MechaLab Engineering Model (MEM) is the long-term canonical representation linking components across engineering domains. It is not a replacement for each domain's native model. It stores identities, relationships, interface metadata, and references to specialist model assets.

**Important scope distinction:** this document describes the intended engineering model across future milestones. The exact current persistence contract is [Native Project Document Schema v2](PROJECT_SCHEMA_V2.md); [schema v1](PROJECT_SCHEMA_V1.md) is the historical format that migrates in memory on load. Components, geometry assets, rigid bodies, reference frames, and joints are persisted. Typed ports, simulation models, and result sets remain future work.

## 2. Core conceptual entities

The broader engineering model is expected to include:

- **Project:** top-level workspace and schema version.
- **Document:** independently editable engineering content.
- **Component definition:** reusable catalog item or user-defined part.
- **Component instance:** occurrence of a definition in a project.
- **Geometry asset:** persistent reference to a shape file and its metadata.
- **Body:** rigid or later deformable physical representation.
- **Joint:** constrained relationship between bodies.
- **Port:** typed interface through which components connect.
- **Connection:** directed or domain-defined relationship between compatible ports.
- **Simulation model:** executable or external model describing behavior.
- **Result set:** telemetry, solver diagnostics, and provenance for a run.

Project schema v2 currently represents project/component records, geometry asset references, rigid bodies, body-local frames, and joints. The other conceptual entities above are still future work.

## 3. Identity

Every persistent entity must have a stable ID independent of its display name, filename, CAD-kernel handle, or row position.

Use UUIDs or a documented namespaced-ID scheme. IDs must remain stable across rename, save/reopen, export/import where mappings are available, and schema migration.

Schema v2 uses one global UUID uniqueness namespace for project, component, geometry asset, body, reference-frame, and joint records. The v1-to-v2 migration preserves project and component UUIDs.

## 4. Component representations

A fully described component may reference several separate representations:

- Visual geometry.
- Collision geometry.
- Physical properties (mass, center of mass, inertia).
- Mechanical interfaces (mounting frames, shaft axes, sliding axes).
- Electrical interfaces (terminals, pins, voltage/current constraints).
- Control interfaces (digital, analog, fieldbus metadata).
- Hydraulic/pneumatic interfaces (pressure, flow, fluid metadata).
- Thermal interfaces.
- Simulation model references and validity ranges.

Do not assume that a rendered mesh is suitable for CAD operations or collision detection.

Schema v2 adds an optional geometry_asset_id on each component. GeometryAsset metadata points to the original source bytes and derived mesh bytes in a sidecar store. Separate collision meshes and other physical/electrical representations remain future work.

## 5. Typed ports

Ports must carry domain, signal/effort-flow semantics where applicable, direction/causality, unit, and compatible type constraints.

Examples:

| Domain | Example variables |
|---|---|
| Electrical | Voltage (V), current (A) |
| Rotational mechanics | Torque (N·m), angular velocity (rad/s) |
| Translational mechanics | Force (N), velocity (m/s) |
| Hydraulic | Pressure (Pa), volumetric flow (m³/s) |
| Pneumatic | Pressure (Pa), mass flow (kg/s) |
| Thermal | Temperature (K), heat flow (W) |
| Digital control | Boolean / enumerated state |
| Analog control | Voltage (V), current (A), or normalized signal |

Connection validation must reject incompatible domains, units, directions, and unsupported conversions. Any conversion must be explicit and traceable.

Ports and connections are future schema work; no v1 port API or serialized port records exist.

## 6. Motor example

A DC motor is an electromechanical component with:
- Electrical positive and negative terminals.
- A rotational mechanical shaft port.
- Housing/mounting reference frames.
- Physical properties such as mass and rotor inertia.
- Parameters such as armature resistance, inductance, torque constant, back-EMF constant, friction, and permissible operating ranges.
- A documented model implementation and parameter provenance.

The motor's model must identify which parameters are supplied, estimated, or assumed. Missing parameters must not be silently invented. This is a future-domain example, not a v1 built-in component type.

## 7. Units and coordinates

Canonical conventions:
- SI base units internally.
- Length in meters.
- Mass in kilograms.
- Time in seconds.
- Angle in radians.
- Temperature in kelvin.
- Right-handed coordinates.
- Z-up project world.
- Explicitly documented quaternion order and transform convention.

For schema v2:
- Component translations and frame-local offsets are stored in meters.
- Position vectors use `[x, y, z]`.
- Rotations are active local-to-parent quaternions in `[x, y, z, w]` order.
- Scale is dimensionless, positive, and applied on local axes before rotation.
- The project world is right-handed and +Z-up.
- OBJ/STL/STEP units and source up axis are user-confirmed; glTF/GLB uses its declared meter/Y-up convention.

Importers must convert units and coordinate frames at the boundary and preserve source metadata. Never infer units from numeric magnitude alone when the source format supplies no reliable unit metadata; request user confirmation or mark the data as unknown.

## 8. Versioning and validation

Each serialized document has a schema version. Migrations must be deterministic, tested against fixtures, and preserve a backup of the original project. Reject unsupported future schema versions with a useful error instead of attempting a lossy load.

The loader accepts strict v1 and current v2. V1 migrates in memory to v2 without regenerating project/component IDs or rewriting the original file. Saving writes v2. Unknown v1 fields and unsupported future versions are rejected. A persistent migration backup/recovery UI remains future work.

The broader engineering model must eventually validate:
- Required identifiers and references.
- Port compatibility.
- Unit definitions.
- Transform finiteness and normalization.
- Geometry asset availability and hash.
- Joint references and joint-specific parameters.
- Simulation model compatibility and required parameters.

## 9. Current persistence contract

The current serializer is defined by [Native Project Document Schema v2](PROJECT_SCHEMA_V2.md). It uses a UTF-8 JSON manifest and a sibling `.json.assets` content-addressed sidecar for original source and derived triangle-mesh bytes. It contains project/component identity, transforms, geometry references, rigid bodies, reference frames, and joints. It does not yet contain typed ports, simulation models, or result sets.

The schema v1 fixture is [sample-project.json](../../examples/desktop-foundation/sample-project.json). Do not treat conceptual examples elsewhere in this document as serialized v1 structures.

## 10. Kinematics service boundary

The deterministic mecha-kinematics crate is specified in [Kinematics and Assembly Analysis](KINEMATICS.md). The Assembly Workbench maps schema-v2 bodies and joints into the nominal planar/spatial mobility service. The separate Kinematics Workbench solves a local planar four-bar position for a prescribed crank angle.

The mobility formula remains a topological estimate under independent-constraint assumptions, not a geometric constraint-rank solution. General 3D loop closure, joint-frame compatibility, and motion/velocity/acceleration analysis remain future work.

## 11. Future persistence requirements

When richer engineering entities are introduced:
- Use typed Rust structures and explicit serialized names.
- Add a schema version and deterministic migration.
- Preserve the original on migration failure.
- Keep asset data separate from small project metadata.
- Validate IDs, references, units, transforms, and provenance before accepting a document.
- Add golden fixtures and save/load round-trip tests for every new persistent concept.
- Do not add speculative placeholder fields to schema v1.
