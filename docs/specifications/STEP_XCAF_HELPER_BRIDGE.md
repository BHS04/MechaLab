# STEP XCAF Helper Bridge Specification

**Status:** The XCAF helper, generated multi-root/nested/repeated/multi-solid fixture, schema-v3 provenance persistence, nested part reconciliation, save/reopen, and initial desktop source-tree browser are implemented on `work/step-xcaf-helper`. The XCAF test stage passed in CI run [48869717114](https://github.com/BHS04/MechaLab/actions/runs/48869717114) at commit `756e2cf`; the subsequent desktop browser and persisted-hierarchy resource-bound changes are undergoing a fresh full CI run. Native editable subassembly semantics, full unit/schema/color/mate fidelity, and additional OCCT-version coverage remain open. See [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md) and [ADR-0014](../architecture/ADR-0014-persisted-cad-import-hierarchy.md).

## Purpose

Expose the assembly information that Open CASCADE already constructs inside the current tridi-step helper, without combining results from independent STEP readers and without running OCCT in the desktop process.

The bridge is an import-adapter boundary, not a CAD feature-history importer or mate/constraint importer. Its decoded staging records are persisted by the separate schema-v3 `CadImport` provenance model; that project model still does not make source subassemblies into native engineering bodies.

## Current behavior and exact information-loss point

The current tridi-step C++ helper:

1. Creates STEPCAFControl_Reader and enables color transfer.
2. Reads the STEP document and transfers it into a TDocStd_Document.
3. Obtains XCAFDoc_ShapeTool and the color tool.
4. Walks free-shape roots and recursively follows assembly components through GetComponents and GetReferredShape.
5. Reads each component's GetLocation transform.
6. Caches each unique part shape label once and appends each placement to that part's placement list.
7. Tessellates the definition shape once, then bakes every accumulated placement into the returned triangle positions.

The private wire protocol sends a temporary part ID and a flattened geometry payload. The Rust parent discards the part ID before calling the public closure. Parent links, occurrence labels and local transforms never leave the helper.

The MechaLab-maintained helper fork preserves the same XCAF traversal and process isolation. Its `--xcaf` mode emits an `MLXCAF01` response containing definition records, full occurrence paths, local placements and definition-local geometry. The original geometry-only helper mode remains available to other `tridi-step` callers. The production STEP adapter uses the XCAF mode.

## Data contract

The helper returns a source-document manifest plus one mesh record for each geometry-bearing definition. The MechaLab fork enables XCAF name transfer (`STEPCAFControl_Reader::SetNameMode(true)`) before document transfer. Source instance/definition names are preserved where the source STEP and OCCT transfer expose them; missing names fall back to explicit XCAF label-entry identifiers.

### Manifest

The current prototype manifest contains:

- protocol_version: implemented integer version 1.
- source_document_sha256: hash of the exact original STEP bytes supplied to the helper.
- backend: OCCT version, helper build ID and adapter version.
- step_schema: currently null; exact AP203/AP214/AP242 schema detection is not implemented.
- file_length_units: the distinct length-unit names reported by `STEPControl_Reader::FileUnits()` for source shape representations, with a known meters-per-unit factor where the unit name can be mapped safely. Unknown conversion-based units are retained by name with a null factor. This is source-file metadata.
- document_length_unit and `document_meters_per_unit`: the internal OCCT document unit and its meters-per-unit scale after STEP transfer. This is the scale used to normalize XCAF geometry and placements; it is distinct from the source file units.
- coordinate_convention: source right-handed basis and explicit axis-conversion policy.
- definitions: all referenced XCAF definitions, including assembly-only definitions.
- occurrences: one row per placed use, including root uses.
- diagnostics: skipped/unresolved labels, unsupported data and warning codes.
- geometry_records: exact mapping from a definition ID to one mesh-record ID.

IDs are opaque strings scoped to this source fingerprint. The current implementation uses `definition:` plus the definition label entry path. Occurrence IDs use the root free-shape label plus the complete ordered component-label path, separated by `/`; therefore repeated subassembly instances produce different child occurrence IDs even though the child label is shared. IDs are not persistent application identities.

### Definition record

A definition record contains:

- source_id: unique source ID for this XCAF definition label.
- name: source name where available, otherwise an explicit generated display label.
- kind: part or assembly.
- geometry_record_id: optional exact reference to a local mesh record.
- appearance_status: preserved, partially_preserved, not_supported or not_present.
- source_label: diagnostic XCAF label path, not a stable UUID.

A definition may represent a compound with multiple solids. It remains one definition and one geometry record unless the downstream geometry abstraction explicitly supports multiple independently addressable bodies. Never split one source definition into fake occurrences based on the number of solids.

### Occurrence record

An occurrence record contains:

- source_id: unique source component/instance label ID.
- definition_id: exact reference to the definition used by this occurrence.
- parent_occurrence_id: parent occurrence, or null for a top-level root occurrence.
- name: instance name when supplied by the source.
- transform_local_to_parent: a rigid transform represented by an explicitly documented 4x4 matrix convention.
- placement_status: resolved or unresolved.

One definition may be referenced by any number of distinct occurrences. A nested subassembly used twice creates distinct child occurrence IDs for each instantiated path, even though the XCAF child component label inside the reusable subassembly definition is the same label. Occurrence identity must not be collapsed when the referenced geometry or component label is identical.

The source root is represented as an occurrence with no parent. Its root placement must not be silently replaced with identity.

### Geometry record

A geometry record contains:

- record_id: unique ID within the helper invocation.
- definition_id: exact XCAF definition that produced this mesh.
- mesh_encoding: explicit version, initially the existing MLMESH01 mesh layout if the current geometry limits are met.
- vertex_count, index_count, and payload length.
- local-coordinate triangle mesh bytes.

The geometry is meshed from the definition shape before instance placements are applied. The mesh record must not contain any occurrence transform. If the helper cannot produce local-coordinate geometry for a definition, that definition is returned without a geometry record and receives a diagnostic; the bridge must not attach another definition's mesh.

The present geometry asset format has no face/vertex appearance channels. The first bridge implementation may report colors as not retained in MechaLab, but it must preserve color-presence diagnostics. A separate mesh/appearance format revision is required before claiming face-color retention.

## Implemented wire framing

The protocol does not depend on C++ struct layout, host endianness, padding or native pointer width. The helper emits this stdout framing:

1. Eight-byte magic: MLXCAF01.
2. Unsigned 32-bit little-endian protocol version.
3. Unsigned 64-bit little-endian manifest byte length.
4. UTF-8 JSON manifest of exactly that length.
5. Unsigned 32-bit little-endian geometry-record count.
6. For each geometry record:
   - Unsigned 32-bit little-endian record-ID byte length.
   - UTF-8 record ID.
   - Unsigned 64-bit little-endian mesh payload length.
   - Exact mesh payload bytes.

Standard error is diagnostic text only. Standard output is exclusively protocol bytes. The helper exit code indicates success, invalid STEP, no usable geometry, cancellation or protocol/write failure. The parent must drain stderr concurrently so a full diagnostics pipe cannot deadlock the helper.

Every length/count is validated before allocation. The parser enforces configured maximum manifest size, definition count, occurrence count, hierarchy depth, geometry-record count, individual mesh size and aggregate output bytes. Checked arithmetic is required for every size calculation. The parser rejects truncated frames, unknown versions, duplicate record IDs, invalid UTF-8, trailing bytes, invalid JSON fields and mesh records not referenced by exactly the intended definition(s).

The protocol version and magic are independent of MLMESH01, which versions the mesh payload itself.

## Coordinate and unit policy

The helper exposes both source representation units through `STEPControl_Reader::FileUnits()` and the internal transfer unit through `XCAFDoc_DocumentTool::GetLengthUnit()`. The two values must never be conflated. The parent must not infer units from model extents.

The current adapter reads the source file's declared length-unit names through `STEPControl_Reader::FileUnits()` before transfer, and separately reads the transferred XCAF document scale through `XCAFDoc_DocumentTool::GetLengthUnit()`. The source unit enum comes from the STEP file declarations. The internal document scale is applied once to definition-local mesh vertices and occurrence translations. For the generated centimeter fixture, OCCT transfers the source data into a millimeter document: the manifest must therefore report a source `CENTI_METRE` unit factor of 0.01 m/unit and a separate internal document scale of 0.001 m/unit. The integration test checks that the imported local two-solid mesh spans 0.3 m × 0.1 m × 0.1 m and that the 10 cm occurrence offset becomes 0.1 m. Multiple distinct source length units are preserved by name; if they cannot be represented as one project-level `LengthUnit`, the import metadata uses `Unknown` rather than inventing a single unit.

The adapter converts definition-local vertices and occurrence translations into meters once. Rotation is converted with the selected source-axis mapping; no scale is inferred from STEP geometry. The matrix convention must state row/column layout, vector convention, handedness and multiplication order. Transform matrices must be finite, affine and rigid within the documented tolerance. Non-rigid matrices are rejected or classified unresolved.

MechaLab's ImportedOccurrence stores a local-to-parent rigid transform as position, unit quaternion and scale. Scale must remain [1, 1, 1] for STEP occurrences.

## Process and resource boundary

- Keep OCCT work in a helper child process. A parser crash or unbounded heal/mesh operation must not crash or permanently block the desktop process.
- The parent owns the wall-clock deadline, cancellation and child reaping.
- The current helper emits one complete response at process completion, so the Rust runner applies a 600-second total deadline rather than an idle-between-records timeout. A user-facing desktop cancellation control is not wired yet.
- Enforce source-byte, metadata-byte, depth, count, mesh and total-output limits before commit.
- Reject malformed geometry, non-finite coordinates, invalid indices, duplicate IDs, dangling definition/parent references and cyclic occurrence trees.
- Do not write project assets from the helper. The application validates the completed import, previews it, then uses the existing revision-checked transaction and manifest-last save path.

## MechaLab adapter mapping

The Rust adapter converts the manifest into the existing staging types:

- Each definition becomes one ImportedDefinition.
- Each occurrence becomes one ImportedOccurrence.
- The manifest's explicit geometry_record_id to part-array mapping becomes geometry_part_index.
- Each geometry record becomes one ImportedPart with local mesh vertices and identity part transform.
- The ImportedAssembly is validated against the geometry-part count before returning.
- The source SHA-256 is recomputed from the exact original file bytes and must match the helper manifest.

The importer returns `ImportResult.assembly = Some(ImportedAssembly)` for STEP, with one typed definition per XCAF definition, one occurrence per placed use, and an exact geometry-part mapping from the helper's geometry-record reference. Definition meshes have identity part transforms; placements remain on occurrences. The desktop review displays this source tree. Schema v3 persists the source definitions, all occurrences and parent links, the original local transforms, source-file digest, importer/unit metadata and warnings. Each explicitly added or mapped geometry-bearing part occurrence links its engineering component to that source occurrence. The component transform remains world-space: the application composes the root-to-leaf transform chain for the engineering component while retaining the unmodified local transform in the CAD provenance graph. Assembly-only occurrences are persisted without creating components or rigid bodies. This is hierarchy provenance and traceability, not yet a native editable component/subassembly tree.

No STEP mates are inferred from geometry, colors or labels. No source constraint is converted into a joint without a separately specified mapping and validation.

## Test plan and exit criteria

Before describing the XCAF bridge as full-fidelity STEP assembly support:

- Unit-test the Rust wire decoder with golden frames, every truncation boundary, invalid lengths, invalid JSON, duplicate IDs and trailing data.
- CI now generates an OCCT-written STEP fixture containing a two-solid part definition, one reusable nested subassembly instantiated twice, repeated child-part occurrences, and a second independent root. The test checks distinct path-qualified occurrence IDs, shared definition/mesh identity, parent paths, local placements, and mesh bounds. Copied single-part and repeated-part Part 21 fixtures remain as additional tests.
- Verify the local geometry mesh bounds independently from the placed assembly bounds.
- Verify local-to-parent transforms and composed world transforms against known expected coordinates, including rotations and nested placements.
- Verify millimeter and centimeter handling, and one-time conversion, against generated XCAF fixtures. Mixed-unit and imperial-unit source fixtures remain an acceptance gap.
- Verify XCAF source label IDs produce unique definitions and occurrences for the same source file.
- Verify colors/names are either preserved or explicitly reported as not retained.
- Decoder bounds, source digest checks, helper output limits, parent timeout, and child reaping are implemented. Dedicated integration tests for timeout, cancellation callback, child crash, and every resource-bound failure remain open; the desktop does not yet expose a user-facing cancel control.
- Run all fixture tests with the exact CI OCCT version and at least one supported system Open CASCADE installation.

The STEP feature calls the XCAF helper path. The generated nested/repeated/multi-root/multi-solid fixture and schema-v3 provenance workflow are implemented; nested part occurrences can be explicitly added or mapped, their world transforms are composed without modifying local mesh coordinates, and the source graph is persisted independently from the existing flat engineering component/body graph. Do not describe this as full-fidelity or native editable STEP assembly import. Face/instance colors, source mates/constraints, parametric B-rep, full source-unit declarations, and native editable subassembly groups are not preserved. Remaining acceptance gates include mixed-unit and imperial-unit fixtures, protocol/process failure tests, broader OCCT-version testing, and explicit color/mate-loss reporting. The original geometry-only helper protocol remains available inside the vendored crate, but MechaLab has not yet added an automatic fallback if the XCAF helper fails.
