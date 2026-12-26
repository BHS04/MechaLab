# MechaLab production gap review — 2026-12-26

**Scope:** active `work/cad-stabilize-v15` at `bd79ab2` plus the
constraint-review slice. This is a source, documentation and existing
test-evidence audit, not an independent release certification.
Main is not a substitute for this active work branch; the earlier roadmap
and README contain historical status entries (including "no bundled AI"
and incomplete physics/export). Treat branch-specific tests and current
capability limits as the evidence. No package build or merge is authorized
in this slice.

## Where the large gap really is

The product has many vertical slices, but they do not yet form a
complete, independently verified engineering workbench. Prioritize the
following in order; do not spend all remaining development on the
autocomplete classifier.

| Priority | Area | Current practical capability | Gap / next acceptance test |
|---|---|---|---|
| P0 | CAD sketch and design constraints | Planar point/segment/circle/arc, bounded dense solver, residual annotations, undoable edits, authored group and bounded per-entity local DOF review, reviewed single and pair suggestions | general nonlinear conflicting/redundant constraint diagnosis beyond witnessed same-measure contradictions; sparse component solving and dimension-driven drag. Test mixed disjoint/connected profiles, redundant/contradictory relations, repeated edit/undo/reopen. |
| P0 | Native solid CAD and topology | Truck extrusion/Pocket feature proof, opt-in Boolean, revision-checked recompute, imported mesh patterns, verified immutable-result topology catalog and addresses, desktop list selection, X-ray edge/vertex picking and trimmed front-face picking within one occurrence | Full scene-depth-aware selection, semantic topology evolution across recomputation; dependable fillet/chamfer/revolve/sweep, hole and feature editing; dimensional references surviving recompute. Establish kernel conformance, exact bounds/volume and representative failure cases before expanding UI. |
| P0 | Assembly/mates | Persistent bodies, frames, joints, nominal mobility, mating-frame correction and planar four-bar | General 3D constrained assembly solver, cylindrical/concentric/planar mates, constraint-driven drag, closed-loop branch handling. Verify an imported multi-body arm and independent closed chain through save/reopen with residual and actual DOF agreement. |
| P0 | PCB–mechanical fit | KiCad board geometry/reference mapping, saved conservative mesh checks, coworker destination and straight swept bounds | Complete actual board/component envelope and connector/ribbon/cable-aware geometry, exact B-rep or qualified mesh distance/interference, stable PCB pin/body mapping and sidecar reconciliation. Validate one board/enclosure assembly end-to-end; no manufacturing decision from AABB alone. |
| P0 | Engineering runtime and reliability | Rapier fixed/hinge/slide plus bounded planar loop, replay, sensors, motor limits, headless datasets | Robust generic multi-body contact/mass/inertia/friction and actuator qualification, more joint types, stable closed loops; compare with analytic and MuJoCo reference traces for multiple parameter ranges and compare with measured hardware only when available. Never infer hardware accuracy from a simulated benchmark. |
| P1 | URDF/ROS interoperability and controls | Rooted model exports, visual/physical qualification scripts, local ROS 2 telemetry/clock/TF examples | Complete round-trip import/export/transforms, independent ROS RobotModel/TF validation of nonzero poses, simulator sensor/actuator APIs, controller and launch workflows; no requirement for external ROS to use native mechanics. Verify on supported installations and preserve frame/axis/units. |
| P1 | Movement learning and coworker | Local CPU forecasts on bounded simulated datasets, joint motion rehearsal, explicit typed intent/fit workflows and opt-in feedback | Generalized multi-joint observations/actions, reliable sensor timing, reward/task design and offline training/replay validation for unseen robot geometry and parameters; position forecast is not a learned controller. Provide context-aware reviewed operations, uncertainty and per-task metrics instead of making an LLM the solver. |
| P1 | MechaSim co-simulation | Bounded recorded and local passive-load feedback proof | Persistent bidirectional signed-energy motor/driver coupling, synchronization, electrical fault and regeneration handling; realistic board-to-motor mapping and reproducible co-simulation with energy balance. Do not call a frozen load full co-simulation. |
| P1 | Release reliability/UX | UI, content-addressed persistence, undo/redo, save journal and headless regressions | Real desktop smoke tests including WGPU picking and constraint overlays, cancellation/crash recovery, dependency reconciliation, accessibility/keybindings, interaction latency and memory on 16 GB laptop and eventual low-memory target. Reference machine metrics remain unmeasured; package/release is explicitly deferred. |
| P2 | Ecosystem/extended analysis | Visual GLB/robot descriptions; optional package-management interface | AgriRobot integration, broader native CAD imports, material/component library, engineering reports/BOM, structural/thermal and hydraulic adapters, plugin/MCP surface. Do after core deterministic workflow is reliable; preserve separate MechaSim/MechaLab roles. |

## Focused next milestones

1. **Constraint UX:** group and individual local mobility flags plus
   rank-checked single/pair suggestions are implemented. The individual
   estimate is the dimension of the group's linearized nullspace projected
   onto each entity; the counts are not additive. Violated groups withhold
   entity estimates. To bound UI work, mixed groups over 48 parameters or
   128 equations retain group-only estimates (unless the rank trivially
   determines individual mobility). The constraint list now distinguishes
   equivalent definitions (including reversed symmetric and signed
   references), incompatible targets of one measurement with disjoint
   tolerance intervals, authored violations, and bounded local rank-neutral
   relations. Tooltips identify the witness and residuals. These are not
   general nonlinear conflict proofs or automatic deletion proposals.
   Next validate drag, edit, solve, undo and save on a representative sketch,
   and progress native solid topology and feature editing.
2. **CAD identity and editing:** immutable native-result vertex/edge/face
   addresses now bind to verified payload and feature provenance. The
   desktop selects catalog elements and highlights their native outlines,
   with explicit X-ray native edge/vertex picking and trimmed front-face
   selection within the inspected occurrence, including holes. A verified
   analytic planar face can now author a fixed body-local sketch datum
   with a selectable normal and outward offset. This is not a semantic
   cap attachment and does not follow a thickness change. Shared results
   and non-rigid or stale selections are refused.
   Next add stable feature-dependency remapping where
   provable, and demonstrate a revision-safe fillet/hole or other reliable
   native solid operation on a closed sketch.
3. **Assembly review and solve:** accurate body/joint constraint-state
   graphics, mate candidate preview, then general nonlinear position solve
   with tested fixed/hinge/slide and closed-chain examples.
4. **Physical fit + motion release gate:** one non-user-owned synthetic
   board/enclosure and articulated robot fixture exercises import, sketch
   edit, recompute, assembly, verified geometry, simulation, sensor
   recording, save/reopen, and reproducible export. Separately test on
   reference hardware. Only then evaluate Linux packaging and first-release
   scope with the owner.

References: [roadmap](../../ROADMAP.md), [CAD stabilization](../../WORKSTREAM.md),
[Assembly Physics](NATIVE_ASSEMBLY_PHYSICS.md),
[Engineering coworker](ENGINEERING_COWORKER.md),
[reference machine baseline](../performance/REFERENCE_MACHINE.md), and
[interoperability contract](../specifications/CAD_INTEROPERABILITY_AND_KINEMATIC_ASSISTANCE.md).
