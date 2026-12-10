# Engineering Validation and Verification

## 1. Purpose

The validation subsystem checks consistency between geometry, assemblies, electrical connections, actuators, controls, and simulation configuration. A successful check is scoped to the rules and models actually evaluated.

A report must never imply that a simplified simulation certifies a real machine as safe.

## 2. Validation classes

### Document integrity
- Missing or duplicate IDs.
- Dangling component/body/port references.
- Invalid asset paths or hashes.
- Unsupported schema version.
- Non-finite transforms or parameters.

### Geometry and packaging
- Invalid geometry according to the active kernel.
- Component-to-component interference.
- PCB-to-enclosure clearance.
- Connector accessibility and keep-out violations where data exists.
- Missing collision representation.

### Assembly and kinematics
- Ungrounded or multiply grounded subassemblies.
- Underconstrained/overconstrained assemblies.
- Redundant or conflicting constraints.
- Joint limit violations.
- Closed-loop solver non-convergence.

### Electrical and control
- Incompatible port domains or units.
- Unconnected required pins.
- Voltage/current rating violations based on supplied component data.
- Missing model parameters.
- Unsupported PLC I/O mapping.
- Driver/motor mismatch.

### Dynamics and system behavior
- Torque/speed limits.
- Inertia/load assumptions.
- Thermal or energy limits only when suitable models/data exist.
- Numerical instability and solver non-convergence.
- Simulation data outside model validity ranges.

## 3. Finding structure

Each finding should include:
- Stable finding ID.
- Rule ID and rule version.
- Severity: info, warning, error, or critical.
- Affected entity IDs.
- Human-readable explanation.
- Evidence/calculated values.
- Expected limits and source/provenance.
- Suggested remediation.
- Whether the rule was skipped and why.

## 4. Provenance

For every calculated result, preserve:
- Source parameter and unit.
- Datasheet/manufacturer/reference metadata if supplied.
- User-entered versus estimated versus default values.
- Model version and solver version.
- Simulation scenario and initial conditions.
- Assumptions and validity range.

Never silently substitute an assumed motor parameter and display a result as manufacturer-verified.

## 5. Test strategy

- Unit tests for geometry transforms, units, IDs, ports, and rule logic.
- Golden fixture tests for representative STEP and PCB imports.
- Property tests for serialization and round trips where applicable.
- Numerical tests against analytical/simple reference cases.
- Integration tests for complete project-to-simulation flows.
- Fault injection for failed plugins, malformed input, timeouts, and truncated files.
- Performance tests on the reference low-end machine.

## 6. First acceptance suite

1. A project with duplicate IDs is rejected.
2. A connection between incompatible port domains is rejected.
3. A four-bar linkage has the expected mobility in a non-singular configuration.
4. A joint referencing a missing body is rejected.
5. A PCB component intersecting a defined enclosure wall yields a clearance finding.
6. A motor-driver current comparison reports pass/fail only when required ratings and motor current assumptions are supplied.
7. An external simulation timeout yields an incomplete/failed run, not a false success.
8. A saved run can be reproduced to the documented tolerance on the supported configuration.

## 7. Reporting language

Use:
- Passed: the specific rule evaluated and passed.
- Warning: a potential issue or missing confidence.
- Failed: a rule was violated.
- Not evaluated: required data or capability is missing.
- Inconclusive: solver or model could not establish a result.

Do not use an overall green status to hide skipped or inconclusive checks.
