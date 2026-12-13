# ADR-0013 — STEP Assembly Structure and Geometry Correlation

**Status:** Accepted architecture; opt-in native OCCT/XCAF helper and Rust adapter are implemented, integrated into the desktop review/reconciliation path, and validated by generated and external STEP/IGES fixtures in CI. Switching the default STEP importer, broad CAD-vendor validation, edge/layer/SHUO/material fidelity, viewport consumption of stored face ranges, and source-mate mapping remain open.

## Implementation status (2026-12-12)

Implemented behind the optional `step-xcaf-native-helper` feature (which enables the Rust `step-xcaf-protocol-poc` support):

- A versioned, length-delimited decoder for the helper manifest and geometry frames, with configured resource limits, source digest verification, hierarchy/reference checks, rigid-transform validation, and geometry mapping checks.
- A Rust-side adapter that converts a decoded bundle into MechaLab `ImportResult` and `ImportedAssembly` values.
- A native C++ Open CASCADE/XCAF helper that reads STEP into one XCAF document, traverses definitions and occurrences, tessellates local definition geometry once, records local-to-parent placements, and emits the versioned bounded wire protocol.
- A redistributable external FreeCAD-project AP214 assembly fixture covering ten product definitions and nine assembly-use relationships; the native helper test asserts one root, nine child occurrences, unique IDs, valid parent/definition links, local placements, source units, and geometry mappings.
- An opt-in desktop import path that feeds the native `ImportedAssembly` graph to the existing reconciliation preview and revision-checked lineage approval service.
- Analytic cylindrical-face extraction in definition-local coordinates. The application transfers validated axis/radius/extent descriptors to shared geometry assets under project schema v7; instances reuse the asset without duplicating feature metadata.
- Per-face surface/generic sRGBA colors are stored as validated triangle-index ranges on the shared geometry asset in schema v8; the native XCAF helper writes protocol-v4 face ranges and Rust validates and migrates them. The desktop viewport has not yet been wired to render these ranges.
- Validation tests for feature source IDs, normalized axes, finite positive radii, ordered axial extents, duplicate IDs, schema-v6 migration, save/load persistence, and repeated-occurrence asset sharing.
- A read-only application query composes complete nested affine transforms and exposes world-space cylinders; non-circular results after scale/shear are skipped with diagnostics.
- An explicit-tolerance candidate query ranks coaxial surface pairs by axis offset, angular residual, radius difference, and finite axial overlap. It never creates joints or asserts mating/fit intent.
- A bounded process supervisor that starts a configured helper executable directly, passes `--input <source-path>`, caps stdout to the decoder's exact frame budget, drains bounded stderr diagnostics, and terminates the helper process group on timeout/pipe failure so descendants cannot hold pipes open indefinitely. Fake-process tests cover success, output overflow, non-zero exit, timeout, empty input, and inherited-pipe descendants.
- A private temporary source copy is staged from the exact bytes already held by MechaLab; the helper never receives the mutable user-selected source path. The copy is read-only by default, SHA-256 checked before and after helper execution, and removed automatically on exit. This is integrity checking and process lifecycle control, not a same-user security sandbox: a helper with the same OS account could attempt to change permissions, so untrusted helper binaries must not be run.
- Definition-local mesh conversion from the declared STEP document unit into meters, and local-to-parent occurrence translation conversion into meters exactly once.
- Matrix-to-`[x,y,z,w]` quaternion conversion with rigid-transform validation.
- Synthetic tests for repeated instances sharing one definition mesh, 10 mm local translations, millimeter mesh vertices, identity and 90-degree rotation quaternions, source digest/file-name validation, unsupported coordinate conventions, and inconsistent unit metadata.

The native helper is available as an opt-in Linux feature and is wired to the desktop importer. CI builds the helper against system OCCT libraries and round-trips an OCCT-generated STEP fixture with a repeated shared part definition, plus an externally authored AP214 assembly export from a FreeCAD project. The existing `step-import` feature remains the default geometry-only route; the native helper does not silently replace it. The generated fixture proves the protocol and hierarchy path, but does not establish compatibility with external CAD-vendor STEP files or every supported OCCT release.

## Context

The optional STEP path uses `tridi-step` and Open CASCADE. Its public Rust API returns a `StepMesh` containing triangle positions, normals and optional per-vertex colors. It does not expose source definition IDs, occurrence IDs, local transforms or the assembly tree.

A source inspection of `tridi-step` 3.2.0 on 2026-12-11 changes the diagnosis of where that information is lost:

- The C++ helper already uses `STEPCAFControl_Reader`, transfers into one XCAF document, and traverses the resulting `XCAFDoc_ShapeTool` tree.
- Its traversal distinguishes assembly labels from component-reference labels, resolves each component to its referred definition, and reads the component's `GetLocation` transform.
- It caches each unique part shape label once and keeps a list of every placement at which that shape is used.
- It meshes the part shape, then applies every stored placement before returning the mesh.
- The helper's private wire protocol includes a temporary numeric part ID. The Rust parent consumes that ID and discards it before invoking the public callback. Occurrence IDs, parent links and local placements are never sent over the wire.

Consequently, this is not a failure of two kernel readers to correlate. The existing single-kernel XCAF pass already knows the relationship; the information is discarded at the helper boundary. The returned mesh is a part-definition mesh with all of that definition's occurrences flattened into it. It is not necessarily one STEP solid: an XCAF part shape may contain multiple solids.

Relevant upstream implementation:
- [tridi-step C++ XCAF traversal](https://github.com/rccnroll/tridi/blob/main/crates/tridi-step/helper/occt.cpp)
- [tridi-step Rust helper protocol](https://github.com/rccnroll/tridi/blob/main/crates/tridi-step/src/parent.rs)
- [tridi-step 3.2.0 API](https://docs.rs/tridi-step/3.2.0/tridi_step/)

## Decision

Do not join `stepq` metadata to `tridi-step` meshes by mesh order, names, centroids, bounding boxes or approximate geometry matching.

The preferred implementation is to extend or maintain a MechaLab-compatible fork of the existing XCAF helper protocol. Keep the STEP parse, XCAF document, definition geometry and occurrence tree in one Open CASCADE process. Do not move the kernel into the desktop process.

The existing `stepq` proof of concept remains useful as an independent Part 21 metadata cross-check and parser fixture generator. It is not the production source of occurrence-to-geometry correlation.

The current public `tridi-step` API remains geometry-only until the extended protocol and MechaLab adapter pass the fixture gate below. No current STEP import fidelity claim changes as a result of this source inspection.

## Required bridge behavior

The extended helper must return:

1. One definition record per unique XCAF shape definition, with an opaque source ID, name, definition kind and optional exact geometry-record reference.
2. One occurrence record per placed use, with a distinct source ID, definition reference, parent occurrence reference and local-to-parent rigid transform.
3. Root free shapes as root occurrences, preserving their root placement.
4. One local-coordinate mesh per geometry-bearing definition, not one mesh per placed occurrence. A definition used many times must still map to one geometry record.
5. Explicit source-document fingerprint, helper/backend version, unit metadata, coordinate convention and bounded diagnostics.
6. Explicit loss reports for information MechaLab cannot store yet, including edge/layer/SHUO instance appearance, textures, viewport material rendering, and source mates.

Source IDs from XCAF label entries are scoped to the exact source-document fingerprint. They are provenance keys for that import, not persistent MechaLab UUIDs and not assumed stable after a CAD edit.

Definition IDs use the reusable XCAF definition label entry. Occurrence IDs encode the full instantiation path from the root free-shape label through each component label, with the label-entry grammar serving as the path segment boundary. A reusable subassembly definition has the same internal component labels when placed more than once; therefore the same child label beneath two distinct parent instances must produce two distinct occurrence IDs. The native acceptance fixture exercises this case and verifies distinct IDs under both parents. MechaLab enables XCAF name transfer before STEP document transfer and verifies UTF-8 assembly/occurrence names in the native round-trip fixture.

The helper wire format must be versioned and length-delimited. It must reject unknown protocol versions, truncated frames, duplicate IDs, missing references, oversized metadata/mesh frames, non-finite numbers, invalid indices and unexpected trailing bytes. The helper must remain killable as a separate process with parse, idle and total time limits.

## Units and transforms

The bridge records the STEP file's original length-unit contexts separately from the transferred XCAF document unit. Mesh vertices and local placement translations are scaled using the transferred document unit exactly once; the original source-unit metadata is retained for provenance. Synthetic adapter tests cover differing source/document units, and the native fixture verifies millimeter mesh and placement scaling. No scale inference from bounding boxes is permitted.

The contract to MechaLab is:
- Geometry vertices are local to the source definition.
- Occurrence transforms map occurrence-local coordinates to the immediate parent occurrence frame.
- Root occurrence transforms map into the MechaLab world.
- Translation and geometry coordinates are converted to meters exactly once.
- Rotation is converted consistently with the selected source-axis to MechaLab right-handed +Z-up mapping.
- Placement composition is performed by the application when needed; the importer must not both bake and return the same placement.

Only rigid placements are expected from STEP assembly occurrences. Non-rigid or unsupported placement data must be rejected or explicitly reported, never approximated as a scale transform.

## Required proof-of-concept fixtures

Use version-controlled, redistributable fixtures covering:

- A single part containing multiple solids.
- A top-level assembly with differently placed parts.
- One part definition used by multiple occurrences at different transforms.
- A nested subassembly used more than once.
- Multiple top-level/free-shape roots.
- A file with product names and colors.
- At least one AP214 and one AP242 file, plus AP203 where available.
- Declared millimeter and non-millimeter source units.
- Missing or malformed placement references.

For every fixture, record source file hash, STEP schema, source units, OCCT/helper version, definition count, occurrence count, geometry-record count, hierarchy, transform residuals, warnings and resource use.

Acceptance tests must prove:
1. Repeated occurrences remain distinct while sharing exactly one geometry definition.
2. Nested hierarchy and local transform composition match known fixture placements.
3. Root placements are preserved.
4. Multiple solids belonging to one part definition remain one exact definition-to-geometry mapping.
5. Every geometry-bearing definition maps to one local mesh record produced from that same XCAF label.
6. Units are detected/overridden explicitly and converted exactly once.
7. Color and name retention is either demonstrated or reported as lost.
8. Deep/cyclic structures, huge occurrence expansion, malformed geometry and oversized files fail safely with bounded work.

## MechaLab document mapping

The current `ImportedAssembly` staging model already represents reusable definitions, individual occurrences and local-to-parent transforms. Its `geometry_part_index` must be assigned from the helper's explicit definition-to-mesh reference, never inferred from array order.

At the time this decision was made, schema v2 had flat components, rigid bodies, frames and joints. Schema v4 subsequently added parent-component relationships, allowing nested source occurrences to be materialized as parented components. Do not flatten nested source assembly nodes into fake joints or force every source occurrence into an unrelated grounded body. The current limitation is editable B-rep/feature history and source mates, not parent hierarchy.

STEP source mates and constraints are not imported by this bridge. They remain unresolved metadata until a separate, explicit, validated mate adapter exists.

## Acceptance gate

The implementation is approved only after the fixtures pass identity, hierarchy, placement, repeated-instance, multi-solid, unit-conversion, information-loss and resource-limit tests.

The native XCAF path may preserve definition/occurrence hierarchy and local placements, but it still imports tessellated meshes only. It stores supported uniform and per-face colors, but it must not claim editable B-rep/parametric history, complete CAD appearance/material fidelity, source mates or constraints, or stable source identities across CAD edits.
