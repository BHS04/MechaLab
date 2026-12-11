# Kinematics and Assembly Analysis

**Status:** Deterministic mobility and four-bar services are implemented; schema v2 persists assembly topology and the desktop Assembly Workbench uses saved bodies/joints for mobility diagnostics. General geometric constraint solving remains future work.

## 1. Purpose and boundary

Kinematics answers geometric motion questions: which relative motions are permitted, how many independent motions nominally remain, and where connected links move for a prescribed input. It is separate from dynamics, which calculates the effects of mass, force, torque, contact, and time integration.

The mecha-kinematics crate is backend-independent. It does not depend on egui, a CAD kernel, Rapier, a renderer, or any model provider. It accepts stable body/joint IDs and explicit dimensions/angles. The desktop, test harnesses, and future external clients can call the same functions.

Implemented contracts:

- Planar and spatial Grübler–Kutzbach nominal mobility estimates.
- Validation of body/joint identities, grounded-body count, references, and analysis-mode compatibility.
- Diagnostics for disconnected bodies and positive/negative nominal mobility.
- A planar four-bar linkage position solver that returns both circle-intersection branches for a crank input angle.
- Link-length closure residual and a toggle/singularity indicator.

The desktop also provides a standalone Kinematics Workbench for the planar four-bar example (see Section 5). It is exploratory analysis only and does not create or modify saved project components.

Not implemented: general 3D loop closure, a general nonlinear constraint solver, joint-axis/frame geometry checks, collision/interference checks, joint limits, motion laws, velocity/acceleration analysis, or dynamic simulation.

## 2. Coordinate and unit contract

- Lengths are meters.
- Angles are radians.
- The persistent project convention remains right-handed, +Z-up, with component transforms stored as active local-to-world quaternions in [x, y, z, w] order.
- The current four-bar solver is a local planar 2D calculation in the XY plane. Its ground pivots are (0, 0) and (ground_m, 0). It does not modify project component transforms.
- Callers must convert degrees/mm and assembly-local coordinates at the UI or import boundary. The numerical core must not guess units.

## 3. Mobility model

The kinematics crate accepts an AssemblyModel containing rigid Body entries, ideal Joint entries, and a KinematicMode. The project layer persists the corresponding AssemblyBody, AssemblyJoint, and ReferenceFrame records in schema v2. The Assembly Workbench maps the saved graph into the numerical input model for mobility analysis.

Exactly one body must be grounded. Every joint must have a unique ID, non-empty name, two distinct body references that exist in the model, and a type supported by the selected mode. Body and joint IDs share one uniqueness set.

Supported ideal joint freedoms:

| Joint | Planar DOF | Spatial DOF |
|---|---:|---:|
| Fixed | 0 | 0 |
| Revolute | 1 | 1 |
| Prismatic | 1 | 1 |
| Cylindrical | Not supported | 2 |
| Universal | Not supported | 2 |
| Spherical | Not supported | 3 |

The first mobility estimate uses the classical Grübler–Kutzbach forms:

- Planar: M = 3 (n - 1 - j) + Σ fᵢ
- Spatial: M = 6 (n - 1 - j) + Σ fᵢ

n is the number of bodies, j is the number of joints, and fᵢ is the relative DOF of each joint. One grounded body is included in n. The report labels positive results Underconstrained, zero NominallyConstrained, and negative NominallyOverconstrained.

This is a topological estimate under the formula's independence assumptions. It is not proof that a physical mechanism has that many independent motions. Special geometry, dependent constraints, redundant loops, singular positions, and non-generic joint-axis arrangements can change actual mobility. A negative result is a diagnostic for further analysis, not an automatic rejection.

Graph connectivity is checked independently. Bodies not reachable from the grounded body are returned explicitly; the service does not auto-ground or delete them.

## 4. Four-bar position solver

FourBarSolver accepts four positive finite lengths:

- Ground link between fixed pivots.
- Input crank.
- Coupler.
- Output rocker.

The four lengths must satisfy the strict polygon inequality so that a non-degenerate loop is geometrically possible at some pose. For a supplied crank angle, the solver intersects a circle centered on the crank pin (radius = coupler length) and a circle centered on the fixed output pivot (radius = rocker length).

Both PositiveNormal and NegativeNormal configurations are available. The branch is a geometric circle-intersection choice, not a claim about which assembly branch is physically installed. A caller should preserve a chosen branch across a motion sequence and handle branch merging at a toggle configuration.

Each solution returns crank/coupler/rocker angles, the two moving pin positions, a maximum link-length closure residual, and is_singular when the two intersection points merge within the numerical tolerance.

Errors are explicit for invalid lengths, impossible link sets, non-finite input, coincident circle centers, and an input angle with no closed configuration. The solver never fabricates a nearby pose to hide a failed closure.

## 5. Desktop Kinematics Workbench

The desktop toolbar's **Kinematics** action opens a standalone four-bar analysis window. It accepts ground, crank, coupler, and rocker lengths in millimeters plus a crank input angle in degrees. The UI converts these values at the boundary to meters/radians; the numerical core remains SI/radian-only.

The user can select the positive- or negative-normal circle-intersection branch. The workbench displays nominal planar mobility for the four-link/four-revolute topology, solved coupler and rocker angles, rocker-pin coordinates, maximum link-closure error, and a warning at a toggle/singular pose. A schematic preview draws the four links and pivots.

The Kinematics Workbench itself remains a standalone four-bar calculator and does not modify saved component geometry. The separate Assembly Workbench persists bodies, reference frames, and joints and feeds that saved topology to mobility analysis. Neither workbench currently solves 3D mating-frame coincidence or generates a driven-motion timeline. GUI interaction has compile/CI coverage but has not yet received manual interactive Ubuntu testing.

## 6. Engineering-assistance boundary

A small language model may eventually help translate a natural-language request into a typed proposal, for example: “make a four-bar with a 40 mm crank and estimate its mobility.” It must not be the source of numerical truth.

The safe flow is:

1. An optional external client/model reads a versioned tool description and submits a structured proposal.
2. MechaLab validates units, IDs, references, and the current document revision.
3. Deterministic kinematics services calculate mobility or linkage positions.
4. The application returns numeric results, assumptions, diagnostics, and unsupported conditions.
5. Any document-changing proposal is shown to the user and only becomes a command after explicit confirmation.

Models must not create a constraint solution, silently infer unspecified dimensions, or label an unverified result as safe/certified. Core kinematics must remain fully usable with no model or network connection. The product does not bundle a model runtime in this milestone.

## 7. Verification and next solver gate

The initial tests cover a planar four-bar mobility count, joint freedom mapping, missing/multiple grounds, disconnected bodies, invalid joint references, unsupported planar joint types, both four-bar assembly branches, link-length closure residuals, impossible poses, and invalid dimensions/angles.

Before adding a general loop solver, benchmark and compare a small position-constraint implementation against independently computed mechanisms, including a four-bar through toggle positions. Add analytic Jacobians or automatic differentiation only after the target mechanism set and numerical tolerances are specified. A CAD kernel is not a substitute for a constraint solver.
