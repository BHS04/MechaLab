# CAD Interoperability and Kinematic Assistance

**Status:** Living architecture and delivery contract. Standard-build 3MF Core hierarchy-aware mesh import plus opt-in Linux STEP/IGES XCAF tessellated import, schema-v6 component appearance, source provenance, reviewed reconciliation and non-destructive detachment are implemented. External IGES vendor coverage, per-face/layer/instance appearance, editable B-rep persistence, source mates, general constraint solving and motion analysis remain open until their acceptance gates pass.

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
| Assembly structure | Product hierarchy, part instances, names, placements and units; appearance and other metadata only where an adapter explicitly verifies preservation | STEP assembly/product structure; application adapters |
| Kinematic intent | Grounded component, joints/mates, joint limits, coordinate systems and motion drivers | Source-application adapter or explicitly mapped companion manifest |
| Parametric editability | Native features, sketches, constraints, dimensions and dependency history | Native application adapter; never inferred from a mesh |

Every import report must list preserved, converted, omitted, and unsupported data, with warnings attached to the affected entities.

## 3. Format and application strategy

### First-class neutral formats

- **STEP (.step/.stp):** Keep as the preferred mechanical CAD exchange route. Target AP242 first, while accepting common AP203/AP214 files. Preserve product hierarchy, instance placements, names, units, colors and supported metadata when the backend exposes them. Keep B-rep as a separate geometry representation from the display tessellation.
- **IGES (.igs/.iges):** Basic opt-in OCCT/XCAF tessellated import is implemented, including global-section unit provenance and XCAF hierarchy where present. Expand the external IGES fixture corpus and explicitly report healing/sewing outcomes before making topology or watertight-solid claims. The current route does not promise editable B-rep.
- **Parasolid (.x_t/.x_b):** Candidate high-value solid exchange route, subject to kernel availability and licensing review.
- **3MF (.3mf):** Implemented for Core package mesh objects, reusable component resources, build items, parent-local transforms, explicit model units and uniform base-material appearance. This remains mesh-only; textures and non-uniform face/vertex material assignments are reported as omitted.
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

This is an interchange staging contract, separate from the persisted project schema. The optional native STEP/IGES XCAF route now maps validated definitions and occurrences into schema-v6 parented components and records source definition/occurrence identities in the import lineage. Repeated part occurrences share the definition geometry asset while retaining distinct component/component-instance UUIDs. The current legacy geometry-only STEP route and mesh formats still produce flat imports. Neither route reconstructs source mates or editable parametric feature history. Adapters must not populate geometry mappings until they can correlate source geometry and source definitions deterministically.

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

Keep source bytes immutable and content-addressed as the current schema v6 content-addressed asset lifecycle does. Extend the geometry registry in a future schema only after a migration decision:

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

The first deterministic geometric screening API is implemented in `mecha-kinematics`: it ranks coaxial cylindrical-feature pairs using explicit axis-angle, axis-offset, radius-difference and axial-overlap evidence. It returns a set of possible revolute/prismatic/cylindrical joint kinds without choosing among them. Native XCAF protocol v3 now extracts definition-local cylindrical-face evidence into import staging. Composing nested occurrence transforms, binding descriptors to reconciled project component UUIDs, and desktop presentation remain unfinished integration gates; the current service does not analyze tessellated meshes or mutate projects.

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

1. Complete and test schema v6 persistence and current OBJ/STL/glTF/GLB plus optional native STEP/IGES XCAF import.
2. Verify STEP assembly hierarchy/placement preservation with generated and externally authored fixtures; record actual kernel limitations.
3. Extend native XCAF appearance beyond uniform definition-level color to face/edge colors, layer-derived appearance and instance overrides only after specifying precedence and persistence; then add a broader IGES fixture corpus from independent source applications and validate surface/solid healing outcomes without implying watertightness from tessellation alone.
4. Add a FreeCAD native-document adapter package with explicit provenance and a companion assembly manifest; keep DXF as a separate sketch/profile workstream.
5. Add per-face/edge appearance, layer and visual-material staging/persistence only after defining instance-vs-definition overrides and a versioned migration.
6. Add mating-frame residual diagnostics and visual frame inspection.
7. Add a bounded planar loop-constraint solver and compare it against analytical four-bar fixtures through toggle positions.
8. Add joint drivers, motion timeline, velocity and acceleration analysis.
9. Expand MCP/tool contracts only as the corresponding deterministic services become stable.

A format is not considered supported because a file picker accepts its extension. It is supported only when representative fixtures, explicit information-loss reporting, resource-limit tests, malformed-file tests, and documented build/runtime dependencies pass.

## 11. Import reconciliation preview

The application layer exposes a non-mutating reconciliation preview between an incoming `ImportResult` / `ImportedAssembly` and a validated project snapshot.

- A byte-identical mesh SHA-256 is shown only as a candidate signal. It is not treated as source occurrence identity.
- Candidate matches are never applied automatically. A unique candidate still requires an explicit user mapping; duplicate candidates are shown as ambiguous.
- The caller must explicitly choose to keep a component, update its placement, replace its geometry, or add a new component. The preview itself does not execute document commands or write project data.
- Unmatched geometry is unresolved by default because it could be either a new component or a changed existing component.
- No destructive component removal is inferred or planned. Absence from an import is not sufficient evidence that the user intended deletion.
- Schema v6 persists per-component display appearance; schema v5+ persists source definition/occurrence mappings, explicit occurrence-to-definition references, component parent links, and original STEP/IGES file-unit contexts. The opt-in XCAF route can therefore represent nested occurrences without flattening; the legacy geometry-only import route remains flat.
- When a reviewed update no longer maps a previously managed component, the desktop offers explicit provenance detachment with body/frame/joint dependency counts. Detachment removes source ownership only; the component, geometry and mechanical dependencies remain in the document. Source-complete destructive CAD deletion is a separate, unimplemented workflow.
- Names, array order, centroids, and spatial proximity are not matching keys.

The application exposes `apply_reconciliation_preview` for unmanaged imports and `apply_reconciliation_preview_with_lineage` for source-managed imports. The lineage-aware path revalidates the project snapshot fingerprint, source digest, definition/occurrence references, geometry mapping, parent relationships and planned actions; rejects unresolved entries; stages immutable source/mesh objects; and submits component/geometry changes plus lineage approval in one expected-revision `DocumentSession` command batch. Geometry replacement is undoable and restores the previous asset record when the old geometry becomes unreferenced. The staged objects are returned only after a successful document commit and are persisted later through the existing manifest-last project save contract.

The desktop "Import 3D Geometry" entry point now has two routes. Legacy importers provide flat-root geometry and continue through the generic review. With `step-xcaf-native-helper` enabled on Linux, STEP/STP imports receive the real XCAF definition/occurrence graph and open the same review with explicit new-lineage or existing-lineage selection. The preview displays the proposed Keep, Update placement, Replace geometry, or Add action for each occurrence. Duplicate mappings, unresolved parents and other invalid decisions leave Apply disabled; cancelling the window leaves the project unchanged. The lineage-aware Apply submits component/geometry changes and provenance mappings through the same one-batch service.

The XCAF route preserves hierarchy, repeated definitions, distinct occurrence identities, names, local placements, definition-local tessellated meshes, and uniform definition-level sRGBA surface/generic color on component instances. It does not preserve editable B-rep/parametric history, per-face/layer/instance appearance overrides, visual-material textures, source mates/constraints or stable source identities across CAD edits. It has passed a generated nested-assembly round-trip and an independently authored FreeCAD STEP-part fixture in native-helper CI; broader external CAD-vendor assemblies and OCCT-version coverage remain open.

The generic interchange package and native application adapters remain future work. They should submit a validated `ImportedAssembly` plus source metadata and reviewed mapping decisions to the same reconciliation service, rather than creating separate document-mutation logic.
