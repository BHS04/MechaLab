# CAD Interoperability and Kinematic Assistance

**Status:** Architecture specification for the next MechaLab workstream. This document describes planned capabilities; it does not claim that unsupported importers or future solvers are implemented.

## 1. Product contract

MechaLab must be useful as a standalone engineering application. Import, document editing, validation, kinematics, save/load, and export must not require an AI model, network access, or an MCP client.

Three boundaries are mandatory:

1. **Interchange adapters** translate external files and application-specific metadata into MechaLab's stable document model.
2. **Deterministic engineering services** validate geometry references, assembly topology, mating frames, constraints, and motion.
3. **Optional assistants and agents** explain workflows and submit typed proposals through reviewed application APIs. They never become the source of engineering truth.

## 2. Interoperability levels

An import operation must tell the user which level was achieved. Never imply that a triangle mesh is editable CAD or that a geometric assembly import preserved source mates.

| Level | Imported information | Typical route |
|---|---|---|
| Visual geometry | Triangle meshes, units, coordinate conversion | STL, OBJ, glTF, GLB, 3MF |
| Solid geometry | B-rep solids and faces/edges where the backend supports it | STEP AP203/AP214/AP242, IGES, Parasolid |
| Assembly structure | Product hierarchy, part instances, names, placements, units, colors and supported metadata | STEP assembly/product structure; application adapters |
| Kinematic intent | Grounded component, joints/mates, joint limits, coordinate systems and motion drivers | Source-application adapter or explicitly mapped companion manifest |
| Parametric editability | Native features, sketches, constraints, dimensions and dependency history | Native application adapter; never inferred from a mesh |

Every import report must list preserved, converted, omitted, and unsupported data, with warnings attached to the affected entities.

## 3. Format and application strategy

### First-class neutral formats

- **STEP (.step/.stp):** Keep as the preferred mechanical CAD exchange route. Target AP242 first, while accepting common AP203/AP214 files. Preserve product hierarchy, instance placements, names, units, colors and supported metadata when the backend exposes them. Keep B-rep as a separate geometry representation from the display tessellation.
- **IGES (.igs/.iges):** Add as a geometry exchange route for legacy surfaces/curves. Report healing and sewing outcomes; do not silently claim a watertight solid.
- **Parasolid (.x_t/.x_b):** Candidate high-value solid exchange route, subject to kernel availability and licensing review.
- **3MF (.3mf):** Add for manufacturing/mesh workflows, preserving units and component transforms where available.
- **DXF (.dxf):** Separate 2D importer for layers, blocks, polylines, arcs, circles and closed profiles. It must not be routed through the 3D triangle importer. Sketch/profile creation is a separate operation with explicit plane and units.
- **URDF/SDF:** Add robot-description import/export for links, joints, origins, axes, limits and inertial metadata. Validate unsupported joint types and report losses.
- **glTF/GLB, OBJ, STL:** Keep as visual/mesh routes; these do not provide reliable parametric history or general mate semantics.

### Native application adapters

Prioritize adapters by user value and feasible automation, not by extension-name coverage alone:

1. **FreeCAD (.FCStd):** Optional headless adapter using FreeCAD's own document API to export B-rep/STEP and a companion MechaLab metadata document. Extract assembly structure and supported joints only when the installed workbench/API exposes them.
2. **SolidWorks, Inventor and Fusion:** Use vendor-supported APIs or neutral export workflows. Do not reverse-engineer proprietary formats or promise native feature-history preservation without a verified adapter.
3. **Blender:** Use glTF/GLB for scene geometry and transforms; a dedicated adapter may export object names, hierarchy and custom properties.

Native adapters are optional external processes. The core importer consumes a versioned, validated interchange package and remains independent of the source application.

## 4. Format-neutral import staging model

The import crate now defines a backend-independent `ImportedAssembly` staging model. It is deliberately separate from the persisted project schema and from the current geometry-only `ImportResult`.

- `ImportedDefinition` represents a reusable source part or subassembly definition. A definition may map to one imported geometry-part index, or have no direct geometry when it represents a subassembly.
- `ImportedOccurrence` represents one placement of a definition. Its source occurrence ID is distinct from the definition ID, so repeated uses of one part remain distinct.
- Each occurrence stores its parent occurrence ID and a local-to-parent transform. Root occurrences have no parent.
- The optional geometry-part index is an explicit adapter-provided mapping. Array order, display-name similarity, and centroid proximity are not accepted as proof of source-solid identity.
- `ImportedAssembly::validate` checks unique IDs, definition and parent references, geometry index bounds, hierarchy cycles, finite transform values, unit quaternions, and non-zero scale components.

The STEP XCAF adapter now emits this staging contract and schema v3 persists the original definitions, occurrence paths, parent references, and local transforms as a CAD provenance graph. Geometry-bearing occurrences can be explicitly added or mapped to engineering components; each linked component stores a source-occurrence reference and a composed world-space transform. Assembly-only occurrences remain provenance nodes and do not create rigid bodies. This is not yet a native editable component/subassembly hierarchy, and it does not reconstruct source mates, source constraints, face/instance colors, or parametric history. Geometry mappings remain valid only when the helper supplies an explicit definition-to-mesh record reference.

## 5. Assembly interchange package

A source application may export a neutral geometry file plus a companion manifest. The manifest is versioned and contains:

- Source application name/version and source document fingerprint.
- Source component/instance identifiers and stable MechaLab UUID mapping.
- Part references, instance hierarchy and transforms.
- Explicit length/angle units and coordinate-system conventions.
- Body grounded state.
- Joint kind, endpoint body IDs, endpoint mating-frame transforms, axes, limits and source constraint identifier.
- Provenance for each mapped field and an import warning/status.

The companion manifest is advisory input, not trusted truth. Validate all identifiers, units, transforms, references, frame ownership, joint compatibility and limits before commit. Unknown fields/versions fail clearly. Never synthesize a revolute joint merely because two cylindrical faces touch. If a source mate cannot be mapped unambiguously, import the bodies and mark the relationship unresolved for user review.

The import preview must show a diff: new parts, updated parts, removed parts, changed transforms, imported joints, unresolved constraints and geometry-only entities. Re-import must support explicit create-new or update-mapped-components modes. No silent destructive replacement.

## 6. Geometry representation and identity

Keep source bytes immutable and content-addressed in the schema-v3 sidecar lifecycle. The current schema stores source CAD hierarchy as provenance separately from engineering components; future schema changes should extend this model rather than silently changing existing world-space component transforms:

- Source asset: original exchange/native package bytes and provenance.
- Display representation: normalized triangle mesh for viewport performance.
- Exact representation: optional B-rep/kernel-neutral geometry payload with backend/version metadata.
- Derived representations: tessellation settings, tolerance, units, coordinate convention and source hash.

Component, body, frame, joint and geometry UUIDs remain independent of source filenames, source CAD IDs, array positions and kernel handles. A re-import mapping table is required to maintain identity across changed source files.

## 7. Kinematic intelligence roadmap

Kinematic assistance is a deterministic engineering capability, not an AI feature. Implement in layers:

### Layer A — Assembly diagnostics

- Grounded-body and disconnected-subgraph checks.
- Planar/spatial nominal mobility with explicit assumptions.
- Joint endpoint/frame ownership and reference validation.
- Frame transform finiteness, unit consistency and axis normalization.
- Joint-type compatibility with the selected analysis mode.
- Duplicate/redundant relationship warnings where detectable.
- Clear explanation of why nominal mobility is not a geometric proof.

### Layer B — Mating-frame validation

- Compute relative transforms between mating frames.
- Report translational and angular residuals.
- Check revolute/prismatic/cylindrical axis alignment and allowed relative motion.
- Provide a preview of the proposed correction without mutating the document.
- Require explicit user confirmation before applying any mate/frame adjustment.

### Layer C — Constraint solving

- Define scalar/vector residuals for supported joint constraints.
- Use a documented nonlinear solver with tolerances, iteration limits and convergence status.
- Compute Jacobian rank and distinguish underconstrained, constrained, redundant and singular configurations.
- Support open chains and selected closed loops, starting with planar four-bar fixtures.
- Return residuals and failure diagnostics; never silently snap to a nearby pose.

### Layer D — Motion analysis

- Joint drivers and bounded motion laws.
- Position timeline and branch continuity.
- Velocity and acceleration analysis from the constraint system.
- Joint limit checks and singularity warnings.
- Geometry-backed animation only after a solved configuration is available.
- Dynamics, forces, torque, contact and friction remain a separate simulation subsystem.

### Layer E — CAD workflow assistance

- Explain assembly diagnostics and solver assumptions.
- Suggest likely missing constraints only as ranked hypotheses with evidence.
- Generate a typed proposal for creating bodies, frames, joints or drivers.
- Show the exact affected entities, units, expected DOF change and solver preview.
- Require user confirmation and route changes through revision-checked application commands.
- Preserve an audit trail of proposal, validation, result and user approval.

## 8. Optional model and MCP boundary

A small local or external model may:
- Translate natural language into a typed request.
- Ask for missing units or dimensions.
- Explain deterministic diagnostics in accessible language.
- Propose candidate joint/frame mappings for review.

It may not:
- Invent dimensions, units, axes or joint types.
- claim that geometry contact proves a mechanical joint.
- write project files or bypass command validation.
- override a solver failure or hide residuals.
- upload geometry to a remote service without explicit user consent.

Expose reviewed document queries, import-preview operations, validation and kinematics analysis through versioned application services. MCP is an optional adapter over those services, not the application architecture. Keep it open to external agents; use scoped capabilities, explicit mutation confirmation, document-revision checks, audit logs and local-first data handling.

## 9. Import transaction and security requirements

- Parse untrusted input off the UI thread and preferably in a restricted helper process for complex native/kernel parsers.
- Enforce source, decompressed-resource, entity-count, mesh-size, recursion and time limits.
- Reject path traversal, absolute external references and symlink escapes.
- Normalize to meters and the right-handed +Z-up convention at the import boundary; never guess ambiguous units.
- Preserve original source bytes and record importer/backend versions.
- Validate geometry indices, finite coordinates, transforms, topology references and hashes before application commit.
- Preview first; commit all document records atomically through the application command session.
- Publish immutable asset objects before the manifest, as the current save contract requires.
- Add persistent staging/recovery journal, progress/cancellation, writer arbitration, crash-injection tests and conservative orphan collection before claiming robust multi-file recovery.

## 10. Delivery order and acceptance gates

1. Maintain schema-v3 migration, CAD source-object persistence, and Save/Save As round-trip tests alongside the established schema-v2 engineering records.
2. Expand STEP XCAF fixtures beyond the currently CI-tested single-part and repeated-part subset: nested repeated subassemblies, multiple roots, multi-solid definitions, non-millimeter units, and malformed/oversized documents.
3. Decide and implement the next project-model step: promote selected source CAD nodes into native editable component/subassembly relationships without changing the existing world-space transform contract accidentally.
4. Add source color/appearance channels, complete source-unit/schema reporting, and only those source mate semantics that have explicit, testable mappings.
5. Add 3MF and IGES after format-specific test corpora exist; build DXF as a separate sketch/profile workstream. Add a FreeCAD adapter only with explicit provenance and a companion assembly manifest.
6. Add mating-frame residual diagnostics and visual frame inspection.
7. Add a bounded planar loop-constraint solver and compare it against analytical four-bar fixtures through toggle positions.
8. Add joint drivers, motion timeline, velocity and acceleration analysis.
9. Expand MCP/tool contracts only as the corresponding deterministic services become stable.

A format is not considered supported because a file picker accepts its extension. It is supported only when representative fixtures, explicit information-loss reporting, resource-limit tests, malformed-file tests, and documented build/runtime dependencies pass. The current STEP bridge is an optional, CI-tested subset—not an assertion of complete AP203/AP214/AP242 assembly fidelity.

## 11. Import reconciliation and persisted CAD provenance

The application layer exposes a non-mutating reconciliation preview between an incoming `ImportResult` / `ImportedAssembly` and a validated project snapshot.

- A byte-identical mesh SHA-256 is shown only as a candidate signal. It is not treated as source occurrence identity.
- Candidate matches are never applied automatically. A unique candidate still requires an explicit user mapping; duplicate candidates are shown as ambiguous.
- Each geometry-bearing part occurrence must be explicitly added or mapped to an existing component. Assembly-only occurrences are automatically represented as provenance-only hierarchy nodes and do not create components or rigid bodies.
- Parent-child relationships and repeated source occurrences are preserved in the CAD import graph. A part occurrence may be nested, and its component's world pose is composed from the original root-to-leaf local transform chain.
- Component transforms remain world-space for existing renderer, assembly and kinematics consumers. The source CAD graph retains the original local-to-parent transforms and is not silently flattened into a fake native assembly tree.
- No component removal is inferred or planned. Absence from an import is not sufficient evidence that the user intended deletion.
- Names, array order, centroids, and spatial proximity are not matching keys.

The application exposes `apply_reconciliation_preview` as the commit path. It revalidates the project snapshot fingerprint, source digest, mesh payloads, assembly-to-part references, composed world transforms and reviewed actions. It creates one schema-v3 CAD source record, links mapped components to exact source occurrence IDs, stages the original CAD source and required mesh objects, and submits the project changes through one expected-revision `DocumentSession` command batch. Undo/redo includes the CAD import graph and component provenance links; the source and mesh bytes use the existing manifest-last sidecar save contract.

The desktop "Review imported CAD structure" window displays hierarchy depth, parent names, local and world placements, and each proposed action. Assembly-only nodes are labelled as source-hierarchy records with no rigid body. Part rows let the user add a new component or explicitly map an existing component. Duplicate component mappings and invalid decisions block Apply; cancelling leaves the project unchanged. Document-level editing commands remain locked while the review is open.

Schema v3 persists CAD definitions, occurrences and component-to-source-occurrence links as **source provenance**. It does not yet create a first-class editable parent-child relationship between engineering components, and it does not import source mates, colors or parametric B-rep history. See [ADR-0014](../architecture/ADR-0014-persisted-cad-import-hierarchy.md) and the [schema-v3 contract](PROJECT_SCHEMA_V3.md).
