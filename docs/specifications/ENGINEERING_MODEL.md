# Engineering Model Specification

## 1. Purpose

The MechaLab Engineering Model (MEM) is the long-term canonical representation linking components across engineering domains. It is not a replacement for each domain's native model. It stores identities, relationships, interface metadata, and references to specialist model assets.

**Important scope distinction:** this document describes the intended engineering model across future milestones. It does not mean every entity below is already implemented or persisted. The exact current on-disk contract is [Native Project Document Schema v1](PROJECT_SCHEMA_V1.md).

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

Only the project, basic metadata, and flat component records are currently represented by native project schema v1. Do not infer that conceptual entities are already implemented.

## 3. Identity

Every persistent entity must have a stable ID independent of its display name, filename, CAD-kernel handle, or row position.

Use UUIDs or a documented namespaced-ID scheme. IDs must remain stable across rename, save/reopen, export/import where mappings are available, and schema migration.

Schema v1 uses UUIDs for the project and component records, with one uniqueness namespace. Future entities must follow the same stable-identity principle.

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

Schema v1 does not yet persist these representations. Its `Component` is a flat project record with a kind and transform only.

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

For schema v1:
- Component translation is stored in meters.
- Position vectors use `[x, y, z]`.
- Rotation is an active local-to-world quaternion in `[x, y, z, w]` order.
- Scale is dimensionless, positive, and applied on local axes before rotation.
- The project world is right-handed and +Z-up.

Importers must convert units and coordinate frames at the boundary and preserve source metadata. Never infer units from numeric magnitude alone when the source format supplies no reliable unit metadata; request user confirmation or mark the data as unknown.

## 8. Versioning and validation

Each serialized document has a schema version. Migrations must be deterministic, tested against fixtures, and preserve a backup of the original project. Reject unsupported future schema versions with a useful error instead of attempting a lossy load.

The current v1 implementation has no migration path: it accepts exactly schema version 1, rejects unknown object fields, and rejects invalid records. Loading is read-only and does not rewrite an unsupported or malformed source file. A migration framework and backup/recovery protocol remain future work.

The broader engineering model must eventually validate:
- Required identifiers and references.
- Port compatibility.
- Unit definitions.
- Transform finiteness and normalization.
- Geometry asset availability and hash.
- Joint references and joint-specific parameters.
- Simulation model compatibility and required parameters.

## 9. Current persistence contract

The current project serializer is defined by [Native Project Document Schema v1](PROJECT_SCHEMA_V1.md). It is a single UTF-8 JSON file using the `.json` extension and the `mechalab-project` format identifier. It contains project identity and metadata plus a flat component list. It does not yet include asset references, assembly relationships, typed ports, simulation metadata, or result sets.

The schema v1 fixture is [sample-project.json](../../examples/desktop-foundation/sample-project.json). Do not treat conceptual examples elsewhere in this document as serialized v1 structures.

## 10. Kinematics service boundary

The first standalone deterministic analysis API is implemented in the mecha-kinematics crate and specified in [Kinematics and Assembly Analysis](KINEMATICS.md). It accepts in-memory body and joint records, calculates a nominal planar or spatial mobility estimate, validates graph references and grounding, and solves a local planar four-bar position for a prescribed crank angle.

This does not mean bodies, joints, reference frames, or assemblies are persisted in the current project schema. Schema v1 remains unchanged. The mobility formula is a topological estimate under independent-constraint assumptions, not a geometric constraint-rank solution. General 3D loop closure, joint-frame compatibility, and motion/velocity/acceleration analysis remain future work.

## 11. Future persistence requirements

When richer engineering entities are introduced:
- Use typed Rust structures and explicit serialized names.
- Add a schema version and deterministic migration.
- Preserve the original on migration failure.
- Keep asset data separate from small project metadata.
- Validate IDs, references, units, transforms, and provenance before accepting a document.
- Add golden fixtures and save/load round-trip tests for every new persistent concept.
- Do not add speculative placeholder fields to schema v1.
