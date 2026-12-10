# Engineering Model Specification

## 1. Purpose

The MechaLab Engineering Model (MEM) is the canonical, versioned representation that links components across engineering domains. It is not a replacement for each domain's native model. It stores identities, relationships, interface metadata, and references to specialist model assets.

## 2. Core entities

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

## 3. Identity

Every persistent entity has a stable ID independent of its display name, filename, CAD-kernel handle, or row position.

Use UUIDs or a documented namespaced-ID scheme. IDs must remain stable across rename, save/reopen, export/import where mappings are available, and schema migration.

## 4. Component representations

A component may reference several separate representations:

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

## 6. Motor example

A DC motor is an electromechanical component with:
- Electrical positive and negative terminals.
- A rotational mechanical shaft port.
- Housing/mounting reference frames.
- Physical properties such as mass and rotor inertia.
- Parameters such as armature resistance, inductance, torque constant, back-EMF constant, friction, and permissible operating ranges.
- A documented model implementation and parameter provenance.

The motor's model must identify which parameters are supplied, estimated, or assumed. Missing parameters must not be silently invented.

## 7. Units and coordinates

Canonical conventions:
- SI base units internally.
- Length in meters.
- Mass in kilograms.
- Time in seconds.
- Angle in radians.
- Temperature in kelvin.
- Right-handed coordinates.
- Z-up world.
- Explicitly documented quaternion order and transform convention.

Importers must convert units and coordinate frames at the boundary and preserve source metadata. Never infer units from numeric magnitude alone when the source format supplies no reliable unit metadata; request user confirmation or mark the data as unknown.

## 8. Versioning and validation

Each serialized document has a schema version. Migrations must be deterministic, tested against fixtures, and preserve a backup of the original project. Reject unsupported future schema versions with a useful error instead of attempting a lossy load.

Validate:
- Required identifiers and references.
- Port compatibility.
- Unit definitions.
- Transform finiteness and normalization.
- Geometry asset availability and hash.
- Joint references and joint-specific parameters.
- Simulation model compatibility and required parameters.

## 9. Persistence example

Illustrative component record (not yet a frozen schema):

```json
{
  "schema_version": "0.1",
  "id": "component:0001",
  "name": "DC geared motor",
  "kind": "electromechanical_actuator",
  "geometry_asset": "assets/geometry/motor.step",
  "physical": {
    "mass_kg": 0.35,
    "center_of_mass_m": [0.0, 0.0, 0.02]
  },
  "ports": [
    { "id": "power", "domain": "electrical", "type": "dc_power" },
    { "id": "shaft", "domain": "mechanical", "type": "rotational" }
  ],
  "simulation_model": {
    "kind": "dc_motor",
    "model_id": "model:dc-motor:001"
  }
}
```

The actual implementation must use typed Rust structures, schema validation, and migration tests rather than treating this example as a final wire contract.
