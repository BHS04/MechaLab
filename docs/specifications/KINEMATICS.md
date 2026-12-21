# Kinematics and Assembly Analysis

**Status:** Deterministic mobility, four-bar position analysis, project-aware mobility and mating-frame diagnostics, plus revision-checked single-joint mating correction preview/apply with connected-joint impact reporting, are implemented. General nonlinear constraint solving and driven motion remain future work.

## 1. Purpose and boundary

Kinematics answers geometric motion questions: which relative motions are permitted, how many independent motions nominally remain, and where connected links move for a prescribed input. It is separate from dynamics, which calculates the effects of mass, force, torque, contact, and time integration.

The mecha-kinematics crate is backend-independent. It does not depend on egui, a CAD kernel, Rapier, a renderer, or any model provider. It accepts stable body/joint IDs and explicit dimensions/angles. The desktop, test harnesses, and future external clients can call the same functions.

Implemented contracts:

- Planar and spatial Grübler–Kutzbach nominal mobility estimates.
- Validation of body/joint identities, grounded-body count, references, and analysis-mode compatibility.
- Application queries that adapt persisted project bodies/joints into the deterministic mobility service.
- Project-aware mating-frame checks that compose nested component-parent transforms with body-local reference-frame transforms, then report translation, orientation, axis, and permitted axial-offset residuals for each saved joint.
- Absolute user-configurable translation and angular tolerances; compatibility checks are read-only and never move components or frames.
- Diagnostics for disconnected bodies and positive/negative nominal mobility.
- A planar four-bar linkage position solver that returns both circle-intersection branches for a crank input angle.
- Link-length closure residual and a toggle/singularity indicator.

The desktop also provides a standalone Kinematics Workbench for the planar four-bar example (see Section 5). It is exploratory analysis only and does not create or modify saved project components.

Not implemented: general 3D loop closure, a general nonlinear constraint solver, collision/interference checks, joint-limit enforcement, motion laws, velocity/acceleration analysis, or dynamic simulation.

## 2. Coordinate and unit contract

- Lengths are meters.
- Angles are radians.
- The persistent project convention remains right-handed, +Z-up, with component transforms stored as active local-to-world quaternions in [x, y, z, w] order.
- The current four-bar solver is a local planar 2D calculation in the XY plane. Its ground pivots are (0, 0) and (ground_m, 0). It does not modify project component transforms.
- Callers must convert degrees/mm and assembly-local coordinates at the UI or import boundary. The numerical core must not guess units.

## 3. Mobility model

The kinematics crate accepts an AssemblyModel containing rigid Body entries, ideal Joint entries, and a KinematicMode. The project layer persists the corresponding AssemblyBody, AssemblyJoint, and ReferenceFrame records. The application service validates the project snapshot and maps saved bodies/joints into the numerical input model; the desktop does not reconstruct a second solver model.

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

## 4. Mating-frame compatibility checks

The application service validates the saved project before evaluating each joint. It composes the component's parent chain from root to leaf, then composes the reference-frame transform in body-local coordinates. The resulting world poses use meters and active [x,y,z,w] quaternions.

Scaled components or reference frames are rejected for rigid-body analysis. The current rigid-body solver does not model scale in the body transform. Invalid project topology, missing body/frame references, and frame ownership mismatches are reported as errors; a geometrically incompatible but structurally valid pair returns a residual report.

The implemented ideal-geometry checks are:

| Joint | Required alignment |
|---|---|
| Fixed | Origins coincide and full orientations coincide |
| Revolute | Origins coincide and local +Z axes are collinear; spin about the axis is free |
| Prismatic | Local +Z axes are collinear and the origins lie on the same axis line; axial separation is free |
| Cylindrical | Same axis-line requirement as prismatic; spin and axial translation are free |
| Spherical | Origins coincide; relative orientation is free |
| Universal | Origins coincide and the local +Z axes are perpendicular |

Axis-line alignment treats parallel and anti-parallel directions as equivalent. The report includes translation residual, orientation/axis angular residual, and permitted axial separation where relevant. The Assembly Workbench exposes independent translation tolerance in millimeters and angular tolerance in degrees, converts them to SI/radians at the boundary, and labels every joint as compatible or needing adjustment.

The compatibility service is read-only. It does not infer a joint from touching geometry, move a component, or snap a frame.

### 4.1 Single-joint correction preview

`preview_mating_frame_correction` creates a deterministic, read-only proposal for one selected joint. The caller selects a non-grounded endpoint body; the opposite endpoint is held stationary. If the selected body belongs to a part nested inside an assembly, the application repositions the nearest containing assembly as a rigid subassembly. If the selected body is attached directly to an assembly component, that assembly itself is repositioned. Descendant-local transforms are preserved. The proposed correction preserves the joint's permitted freedoms (for example, axial separation for prismatic/cylindrical joints and spin about the revolute axis).

The proposal is not just a transform. It is bound to the project revision and mating-frame tolerance used to calculate it. It includes:
- The identity and original/proposed component-local transforms of the component being repositioned (which may be a containing assembly rather than the leaf part).
- The selected joint's before/after mating-frame residual report.
- Every descendant component that moves with the selected component.
- Every joint connected to a body on that descendant set, with before/after compatibility, constrained translation residual, and angular residuals where applicable.

The Assembly Workbench displays this impact report and discards the preview when the document revision or tolerance changes. The user sees which component/subassembly will move and is warned that the entire descendant subtree moves rigidly. Universal joints whose current axes do not define a unique minimum-change perpendicular target are rejected as ambiguous; grounded bodies and non-endpoint bodies cannot be selected for movement.

This is a one-joint geometric proposal, not a simultaneous assembly solver. A joint may improve while another connected joint becomes incompatible; that effect is shown in the impact list and is not optimized away. Preview is read-only. Applying a proposal is a separate operation that requires explicit user confirmation, recomputes the proposal against the current document revision, rejects tampered/stale previews, and commits one undoable component-transform command. Apply does not alter bodies, frames, joints, or geometry assets.

### 4.2 Deterministic geometric candidate screening

The kinematics crate exposes an initial `suggest_coaxial_joint_candidates` service. It accepts analytic cylindrical-feature descriptors supplied by a CAD adapter, expressed in one MechaLab assembly frame in meters. It screens pairs on distinct occurrences using four explicit measurements:

- Axis angular residual, treating parallel and anti-parallel axes as equivalent.
- Distance between the two infinite axis lines.
- Difference between the two cylinder radii.
- Overlap of their finite axial intervals.

Candidates are ranked by normalized geometric residuals and overlap, with hard limits on feature count, pair evaluations and retained candidate count. A bounded heap retains the best-ranked results without storing every possible pair. Each feature carries the persisted MechaLab component UUID plus the exact source-asset SHA-256; source occurrence/definition/feature IDs remain provenance only. The result records both component UUIDs, source digests, CAD IDs, and the exact tolerances and residuals used. This keeps two separate imports of the same source file distinct. Feature IDs are ephemeral and scoped to the exact source asset; they are not persistent component identities or re-import matching keys.

A coaxial cylindrical pair does not determine whether the intended joint is revolute, prismatic or cylindrical. The service therefore returns those as possible joint kinds without selecting one. It does not create a joint, infer a mating frame, ground a body, or mutate the project. The user must choose the intended relationship and review a separate mating-frame/constraint preview.

This is an initial deterministic screening API. The native XCAF protocol-v3 helper now extracts analytic cylindrical faces into definition-local import staging; the remaining integration is to compose each occurrence path, bind the feature to the reconciled project component UUID, and present candidates in the desktop. Triangle meshes are not reverse-engineered into analytic cylinders for this feature, and names, face-array order, centroids or approximate proximity are not accepted as identity evidence.

## 5. Four-bar position solver

FourBarSolver accepts four positive finite lengths:

- Ground link between fixed pivots.
- Input crank.
- Coupler.
- Output rocker.

The four lengths must satisfy the strict polygon inequality so that a non-degenerate loop is geometrically possible at some pose. For a supplied crank angle, the solver intersects a circle centered on the crank pin (radius = coupler length) and a circle centered on the fixed output pivot (radius = rocker length).

Both PositiveNormal and NegativeNormal configurations are available. The branch is a geometric circle-intersection choice, not a claim about which assembly branch is physically installed. A caller should preserve a chosen branch across a motion sequence and handle branch merging at a toggle configuration.

Each solution returns crank/coupler/rocker angles, the two moving pin positions, a maximum link-length closure residual, and is_singular when the two intersection points merge within the numerical tolerance.

Errors are explicit for invalid lengths, impossible link sets, non-finite input, coincident circle centers, and an input angle with no closed configuration. The solver never fabricates a nearby pose to hide a failed closure.

## 6. Desktop Kinematics Workbench

The desktop toolbar's **Kinematics** action opens a standalone four-bar analysis window. It accepts ground, crank, coupler, and rocker lengths in millimeters plus a crank input angle in degrees. The UI converts these values at the boundary to meters/radians; the numerical core remains SI/radian-only.

The user can select the positive- or negative-normal circle-intersection branch. The workbench displays nominal planar mobility for the four-link/four-revolute topology, solved coupler and rocker angles, rocker-pin coordinates, maximum link-closure error, and a warning at a toggle/singular pose. A schematic preview draws the four links and pivots.

The Kinematics Workbench itself remains a standalone four-bar calculator and does not modify saved component geometry. The separate Assembly Workbench persists bodies, reference frames, and joints. It uses application-layer project queries for nominal mobility and mating-frame residuals, with configurable tolerances, and offers single-joint correction preview and explicit revision-checked apply with connected-joint impact reporting. Neither workbench currently solves general loop closure. The standalone four-bar has a 0.1–60 second driven-motion timeline with play, pause, reset, and scrub. The input law is constant angular acceleration; the core differentiates loop closure analytically to report crank, coupler, and rocker angular rates and accelerations, plus rocker-pin linear motion. The desktop reports rocker rates and pin speed and pauses at sampled failed or singular poses; it does not substitute another branch or certify reachability between samples. The schematic is not a saved assembly preview. GUI interaction has compile/CI coverage but has not yet received manual interactive Ubuntu testing.

## 7. Engineering-assistance boundary

A small language model may eventually help translate a natural-language request into a typed proposal, for example: “make a four-bar with a 40 mm crank and estimate its mobility.” It must not be the source of numerical truth.

The safe flow is:

1. An optional external client/model reads a versioned tool description and submits a structured proposal.
2. MechaLab validates units, IDs, references, and the current document revision.
3. Deterministic kinematics services calculate mobility or linkage positions.
4. The application returns numeric results, assumptions, diagnostics, and unsupported conditions.
5. Any document-changing proposal is shown to the user and only becomes a command after explicit confirmation.

Models must not create a constraint solution, silently infer unspecified dimensions, or label an unverified result as safe/certified. Core kinematics must remain fully usable with no model or network connection. The product does not bundle a model runtime in this milestone.

## 8. Verification and next solver gate

The tests cover a planar four-bar mobility count, joint freedom mapping, missing/multiple grounds, disconnected bodies, invalid joint references, unsupported planar joint types, both four-bar assembly branches, link-length closure residuals, impossible poses, and invalid dimensions/angles. Project-adapter tests cover nested transform composition, mating-frame translation/axis residuals, scaled rigid-body rejection, frame ownership, and non-mutating mobility reports. Correction tests cover grounded-body guards, fixed and prismatic alignment, preserved axial freedoms, leaf-body correction through a containing assembly, direct assembly-owned bodies, preserved descendant-local transforms, connected-joint impact reports, revision/tampering rejection, undo/redo, and ambiguous universal-axis rejection.

Before adding a general loop solver, benchmark and compare a small position-constraint implementation against independently computed mechanisms, including a four-bar through toggle positions. Add analytic Jacobians or automatic differentiation only after the target mechanism set and numerical tolerances are specified. A CAD kernel is not a substitute for a constraint solver.
