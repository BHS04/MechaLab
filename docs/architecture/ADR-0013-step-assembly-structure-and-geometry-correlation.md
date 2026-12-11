# ADR-0013 — STEP Assembly Structure and Geometry Correlation

**Status:** XCAF helper implemented and initial fixture subset CI-tested; schema-v3 CAD provenance persistence and nested world-transform reconciliation are implemented on `work/step-xcaf-helper`. Full STEP fixture acceptance and native editable assembly semantics remain open.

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

The MechaLab branch vendors the `tridi-step` helper under `crates/vendor/tridi-step`, preserving its embedded, killable process and OCCT build detection. A new `--xcaf` helper mode emits a versioned `MLXCAF01` frame with unique XCAF definitions, path-qualified occurrences, local transforms, source STEP unit declarations, a distinct internal OCCT document-unit scale, and one local-coordinate `MLMESH01` mesh per geometry-bearing definition. The source units come from `STEPControl_Reader::FileUnits()`; the post-transfer internal scale comes from `XCAFDoc_DocumentTool::GetLengthUnit()`. The Rust adapter uses the internal scale for geometry and placement conversion and source declarations for import provenance. The Rust side checks the source digest before and after extraction, bounds the helper response, decodes/validates the manifest, and builds the existing `ImportedAssembly` staging model. The existing geometry-only API remains available within the vendored crate.

The optional `step-import` path now uses this XCAF prototype rather than the flattened public `tridi-step::load` callback. The desktop review consumes the actual source assembly tree. On 2026-12-11, CI run [48805798677](https://github.com/BHS04/MechaLab/actions/runs/48805798677) passed formatting, Clippy, workspace tests, the existing `stepq` proof of concept, the native Open CASCADE helper build, both XCAF integration fixtures, the wire decoder tests, and the desktop binary check on the supported Linux CI image. The end-to-end fixtures currently cover a millimeter-unit single-part file and a repeated part instance with distinct placements, including a 90-degree rotation and a check that definition geometry stays local.

This validates the implemented subset, not the full STEP acceptance matrix. Generated coverage now exercises nested repeated subassemblies, multiple solids in one part definition, multiple free-shape roots, and a centimeter source file transferred into a millimeter OCCT document; AP203/AP214/AP242 diversity, mixed-unit source representations, imperial units, and malformed placement/resource stress fixtures remain open. Schema v3 now persists the source CAD definition/occurrence graph and links geometry-bearing part occurrences to engineering components. The existing engineering component/body list remains flat: assembly-only source nodes are provenance records, not native subassembly bodies or editable component groups. Face/instance appearance is not retained, source mates are not imported, and AP schema detection is not implemented. Therefore the branch does not yet satisfy the full assembly-import acceptance gate.

## Required bridge behavior

The helper bridge returns:

1. One definition record per unique XCAF shape definition, with an opaque source ID, name, definition kind and optional exact geometry-record reference.
2. One occurrence record per placed use, with a distinct source ID, definition reference, parent occurrence reference and local-to-parent rigid transform.
3. Root free shapes as root occurrences, preserving their root placement.
4. One local-coordinate mesh per geometry-bearing definition, not one mesh per placed occurrence. A definition used many times must still map to one geometry record.
5. Explicit source-document fingerprint, helper/backend version, unit metadata, coordinate convention and bounded diagnostics.
6. Explicit loss reports for information MechaLab cannot store yet, including face/instance appearance and source mates.

Source IDs from XCAF label entries are scoped to the exact source-document fingerprint. They are provenance keys for that import, not persistent MechaLab UUIDs and not assumed stable after a CAD edit.

Definition IDs may use the reusable definition label path. Occurrence IDs must instead encode the full instantiation path from the root free-shape label through each component label. A reusable subassembly definition has the same internal component labels when placed more than once; therefore the same child label beneath two distinct parent instances must produce two distinct occurrence IDs. Use an unambiguous length-prefixed path encoding or a collision-resistant hash of that canonical path. The bridge must also enable XCAF name transfer before STEP document transfer; the currently inspected upstream helper disables name transfer.

The helper wire format must be versioned and length-delimited. It must reject unknown protocol versions, truncated frames, duplicate IDs, missing references, oversized metadata/mesh frames, non-finite numbers, invalid indices and unexpected trailing bytes. The helper must remain killable as a separate process with parse, idle and total time limits.

## Units and transforms

The bridge must retain source representation units and the OCCT document/system unit as separate values. `STEPControl_Reader::FileUnits()` reports source unit names; `XCAFDoc_DocumentTool::GetLengthUnit()` reports the transferred document scale. Do not substitute one for the other or use bounding-box heuristics. Geometry and placement conversion must use only the document scale after STEP transfer.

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
6. Source STEP unit declarations are retained separately from the internal OCCT transfer unit; geometry and placement values are converted exactly once using the transferred document scale.
7. Color and name retention is either demonstrated or reported as lost.
8. Deep/cyclic structures, huge occurrence expansion, malformed geometry and oversized files fail safely with bounded work.

## MechaLab document mapping

The `ImportedAssembly` staging model represents reusable definitions, individual occurrences and local-to-parent transforms. Its `geometry_part_index` is assigned from the helper's explicit definition-to-mesh reference, never inferred from array order.

Schema v3 adds a CAD provenance graph (`CadImport`, `CadDefinition`, and `CadOccurrence`) while retaining the existing flat engineering component/body model. Each mapped part occurrence links to one component, whose transform is the composed world transform; the original local-to-parent transforms remain in the source graph. Assembly-only occurrences do not create rigid bodies. This preserves and traces the source hierarchy without claiming native editable subassembly semantics. See [ADR-0014](ADR-0014-persisted-cad-import-hierarchy.md).

STEP source mates and constraints are not imported by this bridge. They remain unresolved metadata until a separate, explicit, validated mate adapter exists.

## Acceptance gate

The implemented subset has passed CI for the single-part and repeated-part fixtures listed above. Full acceptance remains open until the additional fixture matrix passes identity, hierarchy, placement, repeated-instance, multi-solid, source-vs-transfer unit handling, information-loss and resource-limit tests.

The branch now persists source STEP definition/occurrence structure and component-to-occurrence links in schema v3. Nested part occurrences can be applied after explicit user decisions, with local transforms retained in provenance and composed world transforms stored on components. Assembly-only nodes remain provenance-only. This is not a native editable subassembly model. Do not claim that STEP mates, face/instance appearance, parametric B-rep, or complete source-unit declarations are preserved. The production acceptance gate remains open until the required fixture matrix, broader OCCT-version testing and native-assembly design pass.
