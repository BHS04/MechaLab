# Simulation Architecture Specification

## 1. Scope

The simulation system coordinates models from different engineering domains. It does not require every solver to use the same numerical method or timestep.

Separate:
1. **Kinematics:** geometric motion and constraint closure.
2. **Dynamics:** mass, inertia, force, torque, and time integration.
3. **Rigid-body/contact physics:** collisions, contacts, friction, and constrained rigid-body motion.
4. **Domain models:** electrical, motor, control, hydraulic, pneumatic, and thermal behavior.
5. **Co-simulation:** scheduling and exchanging values between models.

## 2. Runtime components

- Simulation coordinator and master clock.
- Model registry and lifecycle manager.
- Task scheduler.
- Signal/port router.
- Solver adapters.
- Event queue.
- Checkpoint/restore manager where supported.
- Telemetry collector.
- Diagnostics and provenance recorder.

The GUI must not own the simulation clock and must not block the UI thread while a model advances.

## 3. Time representation

Use integer master-time ticks (for example, nanoseconds) to avoid accumulating floating-point clock drift. Individual numerical solvers may use floating-point internal time.

Each model declares:
- Required inputs and produced outputs.
- Preferred and minimum communication step.
- Whether it supports variable steps.
- Whether it can return early at an event.
- Whether it supports checkpoint/restore.
- Whether it is deterministic under stated conditions.
- Its initialization and shutdown requirements.

## 4. Multirate scheduling

Models may execute at different rates. The scheduler should support periodic tasks, event-triggered tasks, internal substeps, and communication points.

Illustrative rates only:
- Rigid-body interactive physics: 60–120 Hz.
- PLC logic: application-dependent, e.g. 10–100 Hz.
- Sensors: configured sample rates.
- Electrical circuit solver: solver-dependent; may require smaller adaptive internal steps.
- Rendering: independent of simulation rate.

Do not force a stiff electrical solver into the physics timestep. Do not create one OS thread per simulated rate by default.

## 5. Coupling methods

The first implementation may use explicit data exchange at communication points, with documented sample/hold and latency semantics.

Iterative coupling or rollback may be required for tightly coupled systems and algebraic loops. It must only be enabled when involved models support repeatable stepping/checkpoint restoration and the coupling algorithm has tests.

The coordinator must detect:
- Stale outputs.
- Missed deadlines in wall-clock real-time mode.
- Failed model steps.
- Invalid or non-finite signals.
- Unresolved algebraic dependencies.
- Unit/type mismatches.

## 6. Model interface

Conceptual internal contract:

```rust
pub trait SimulationModel {
    fn initialize(&mut self, config: &ModelConfig) -> Result<(), ModelError>;
    fn describe_ports(&self) -> ModelPorts;
    fn set_inputs(&mut self, inputs: &InputFrame) -> Result<(), ModelError>;
    fn do_step(&mut self, request: StepRequest) -> Result<StepResult, ModelError>;
    fn reset(&mut self) -> Result<(), ModelError>;
    fn shutdown(&mut self);
}
```

This is an internal Rust API example, not the external plugin ABI.

## 7. Rapier boundary

Rapier is a candidate for interactive rigid-body simulation, collision detection, contact, and supported joint constraints. It is not a full parametric CAD assembly solver or a replacement for all multibody/engineering solvers.

A separate kinematics/constraint layer owns CAD assembly closure and mobility analysis. The adapter maps supported body/joint state into the physics runtime. Features that cannot be represented faithfully must be rejected or explicitly approximated.

Rapier documentation: https://rapier.rs/docs/

## 8. Motor and actuator models

The first DC motor model should use documented parameters:
- Armature resistance and inductance.
- Torque constant and back-EMF constant.
- Rotor inertia.
- Friction/damping.
- Gear ratio and efficiency where applicable.
- Voltage/current limits and parameter provenance.

A basic model may use:

```text
V = R*i + L*(di/dt) + Ke*omega
J*(domega/dt) + b*omega = Kt*i - load_torque
```

This is a simplified model. Saturation, nonlinear friction, thermal effects, gearbox backlash, and current limiting are later extensions.

## 9. FMI interoperability

FMI 3.0.2 is a candidate external model interchange interface. Model Exchange, Co-Simulation, and Scheduled Execution have different responsibilities. The importer must follow the relevant interface's time and event rules; FMI does not supply MechaLab's entire co-simulation algorithm.

Official specification: https://fmi-standard.org/docs/3.0.2/

Do not make FMI a required dependency for the first desktop milestone.

## 10. Real-time claims

Interactive real-time means the simulation can keep pace with wall-clock time for a specified model and hardware profile. It is not a guarantee of hard real-time deadlines or safety-critical behavior.

Record both:
- Simulation time / wall-clock time ratio.
- Step latency distribution, including p95 and p99.
- Dropped or delayed updates.
- Solver error and convergence status.

## 11. Reproducibility

Persist:
- Initial state.
- Component/model parameter values and sources.
- Solver and plugin versions.
- Step sizes and scheduling settings.
- Random seeds.
- Platform/build metadata where relevant.
- Warnings and model validity ranges.

Never label results deterministic across platforms unless that exact configuration has been tested.
