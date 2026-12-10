# MechaLab Project Charter

**Document status:** Baseline / approved for prototype planning  
**Product stage:** Pre-alpha; no production functionality is implied by this document.

## 1. Purpose

MechaLab is a lightweight, modular desktop engineering environment for creating and integrating mechatronics systems. Its central value is a shared engineering model that connects physical geometry, mechanical assemblies, kinematic constraints, actuators, electrical/PCB representations, control signals, simulation models, and validation results.

MechaLab is not intended to replace every specialist engineering application. It should orchestrate and exchange models with them.

## 2. Product ecosystem

### MechaLab
Owns the desktop engineering workspace, project/document model, mechanical geometry and assembly context, simulation orchestration, cross-domain connections, validation workflow, and export interfaces.

### MechaSim
An existing companion project described by the project owner as supporting electrical validation, PCB design, PLC design, and hydraulic/pneumatic design. MechaLab must integrate with MechaSim through a documented adapter. The adapter must be based on an actual inventory of MechaSim's existing APIs, file formats, execution model, and license; do not assume endpoints or capabilities that have not been verified.

### AgriRobot
An existing robotics environment and intended eventual game. MechaLab should export game/robot-ready geometry, hierarchy, joints, collision representations, sensor and actuator metadata, and supported robot descriptions. AgriRobot should not depend on MechaLab's internal CAD kernel.

## 3. Product goals

1. A native desktop application designed for low-end computers, with Ubuntu as the first development and validation distribution.
2. Reliable project creation, saving, migration, and asset management.
3. Geometry import and inspection before advanced parametric authoring.
4. A mechanical assembly graph with explicit bodies, reference frames, joints, and constraints.
5. Kinematic analysis kept separate from dynamic physics.
6. Interactive rigid-body simulation and basic electromechanical actuator models.
7. PCB geometry and connectivity import, with explicit mapping between physical and electrical component identities.
8. A versioned plugin/adapter architecture.
9. Co-simulation with external domain engines through explicit time, unit, and signal contracts.
10. Traceable validation findings and repeatable simulation results.
11. Export paths suitable for AgriRobot.
12. Provide an optional, documented MCP interface for independent external automation tools and MCP-compatible clients to access supported MechaLab capabilities.

## 4. Explicit non-goals for the first release

- Replacing SolidWorks, FreeCAD, CATIA, or other mature parametric CAD systems.
- Building a new full-featured PCB editor or schematic editor.
- Implementing a complete SPICE, FEM, CFD, hydraulic, or pneumatic solver from scratch.
- Claiming hard real-time behavior or safety certification.
- Running every solver and plugin in memory at all times.
- Supporting arbitrary third-party native plugins as sandboxed code.
- Guaranteeing physically accurate results without validated component data and solver verification.
- Bundling a first-party AI assistant, agent runtime, model router, or model-provider integration.
- Requiring AI software or an MCP client to use the core application.
- Exposing a user's desktop session through an unauthenticated public network listener.

## 5. Operating constraints

### Hardware
The initial design target is a machine with approximately 4 GB RAM and integrated graphics. This is a design constraint, not a verified performance claim. A named reference machine and repeatable benchmark suite must be recorded before any performance target is called achieved.

### Platform
Ubuntu is the first development and validation distribution. Keep platform-specific behavior behind adapters so other Linux distributions and Windows can be supported later; Windows support is not a release gate for the first prototype.

### Architecture
Use a modular Rust application with replaceable engineering backends. Begin as a modular monolith; introduce process boundaries only where they provide isolation, compatibility, or independent lifecycle value. Keep any future MCP adapter optional and at the application boundary: the desktop owns the active document, while external clients use supported application services. Keep protocol concerns and all AI software outside the engineering core.

## 6. Success criteria

The first meaningful end-to-end demonstration is a small motor-driven rover:

- Import or create a chassis geometry.
- Assemble wheels, shafts, and motor bodies with explicit joints.
- Import a PCB representation and map its connectors/components.
- Associate a motor driver and DC motor model.
- Run a bounded interactive simulation.
- Observe current, torque, angular velocity, and robot motion.
- Produce a validation report with assumptions and model limitations.
- Export a robot representation and visual assets for AgriRobot.

The project is successful only when this workflow is reproducible from a saved project on the minimum reference machine.

## 7. Engineering principles

- **One source of truth:** stable IDs and a canonical project model.
- **Explicit interfaces:** typed ports, units, coordinate frames, and solver capabilities.
- **No hidden coupling:** domain engines communicate through contracts, not direct access to one another's internals.
- **Measured performance:** benchmark on real target hardware.
- **Progressive fidelity:** use simple models first; label assumptions and limitations.
- **Replaceable engines:** isolate geometry, physics, electrical, and external simulation backends.
- **Reproducibility:** record initial conditions, parameters, versions, solver settings, and seeds.
- **Fail safely:** invalid data or a failed plugin must not silently corrupt a project.
- **Open integration ecosystem:** support independent third-party automation clients through documented, versioned interfaces with explicit permissions. No first-party AI is implied.
- **Evidence before claims:** distinguish prototype support, validated behavior, and planned capability.

## 8. Definition of a completed feature

A feature is complete when it has:
- A documented user-facing behavior and domain contract.
- Unit and integration tests appropriate to its risk.
- Error handling and diagnostic messages.
- A small example or fixture where useful.
- Performance measurements if it affects the low-end target.
- Updated documentation and compatibility notes.
- A reviewed pull request merged into `main`.

## 9. Ownership

The project owner is the final product and architecture decision-maker. Workstream branches are areas of responsibility, not assumptions about assigned people. GitHub issues should name a human assignee only when the owner has explicitly selected that contributor.
