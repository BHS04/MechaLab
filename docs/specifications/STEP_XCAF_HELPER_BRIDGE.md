# STEP XCAF Helper Bridge Specification

**Status:** Native OCCT/XCAF helper, Rust decoder/adapter, bounded process supervisor, and opt-in desktop STEP/IGES import path are implemented. CI builds the helper against Ubuntu and Arch Linux OCCT installations and round-trips generated STEP assembly and IGES fixtures, an independently authored FreeCAD STEP part, and an external AP214 assembly exported from a FreeCAD project. The legacy `step-import` path remains available; the native XCAF route is opt-in via `step-xcaf-native-helper`. See [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md).

## Implemented native bridge

The opt-in `step-xcaf-native-helper` feature now builds and embeds `mecha-step-xcaf-helper` using the system Open CASCADE development libraries. The native executable performs STEP reading, one XCAF document transfer, original source-file and transferred document-unit extraction, definition/occurrence traversal, definition-local tessellation, analytic cylindrical-face extraction, and bounded `MLXCAF01` protocol-v3 framing. The Rust side stages the executable and exact source bytes privately, validates the source hash, decodes the frame, converts definition meshes and local translations into meters once, carries original file-unit contexts through `ImportResult`, extracts uniform XCAF definition-level surface/generic colors, and persists the colors on per-instance components in schema v6 when the user approves reconciliation.

The helper is compiled and exercised by CI on Linux with OCCT development packages. The generated STEP acceptance fixture contains one assembly, one shared cylindrical definition, two separately placed occurrences, and a reusable nested subassembly instantiated twice. A separate generated IGES fixture verifies the IGES XCAF reader/writer path and global-section unit reporting. The generated test verifies the shared definition ID, distinct occurrence IDs, parent links, nested reusable-subassembly instances, local translations, a 90-degree instance rotation, millimeter-to-meter conversion, original source-file unit contexts, and UTF-8 names. The external FreeCAD-project assembly test exercises ten product definitions, one root, nine assembly-use occurrences, non-identity placements, AP214 unit provenance, mesh-to-definition mappings, and source style data. Additional native tests import an independently authored FreeCAD single-part STEP file and an externally authored Mayo IGES file, reject invalid STEP input, and reject source-digest mismatches. The IGES fixture asserts the units actually declared in its written global section rather than assuming the in-memory XCAF document unit. The complete Rust/desktop/native workflow passed on commit `4924691f3b47a0873e8026f9858abf6bc7fdf447`, including the native STEP and IGES fixtures and the desktop build with `step-xcaf-native-helper` enabled. Subsequent commits in this branch update documentation only; their CI runs are being rechecked.

The native route is opt-in. A normal build does not link OCCT; `step-xcaf-native-helper` is Linux-only and requires compatible OCCT headers and libraries at build time. The existing geometry-only `step-import` feature is not removed.

**Fidelity boundary:** this is still a tessellated mesh import, not editable B-rep or parametric CAD. Uniform definition-level sRGBA surface/generic color is preserved on component instances. Per-face sRGBA surface/generic color is preserved on shared geometry assets as ordered, non-overlapping triangle-index ranges; the viewport renderer does not yet consume these ranges. Edge color, layer-derived colors, SHUO instance overrides, textures/visual materials, and source mates/constraints are not imported, and the helper reports snapshot completeness conservatively. XCAF definition/occurrence labels are snapshot-scoped provenance IDs, not persistent identities across source edits. The helper process boundary and source staging provide bounded execution and integrity checks, not an OS security sandbox against malicious same-user binaries.

Default limits are 32 MiB manifest, 50,000 definitions, 250,000 occurrences, depth 512, 50,000 geometry records, 4,096 cylindrical features per definition, 50,000 cylindrical features per document, 4 KiB record IDs, 128 MiB per mesh, and 512 MiB aggregate payload. The adapter consumes decoded geometry payloads one at a time to avoid retaining an additional full raw-payload copy throughout conversion.

No production default switch has been made: applications must opt into the native feature and install/package a compatible OCCT runtime. The remaining acceptance work is testing externally authored STEP and IGES files from multiple CAD systems, unusual/mixed units, large models, and more than one supported OCCT installation.

## Purpose

Expose the assembly information that Open CASCADE already constructs inside the current tridi-step helper, without combining results from independent STEP readers and without running OCCT in the desktop process.

The bridge is an import-adapter boundary. It is not a project persistence schema, not a CAD feature-history importer, and not a mate/constraint importer.

## Legacy flattened reader and native replacement

The optional legacy `step-import` feature still uses the public `tridi-step` geometry-only API. It tessellates XCAF part shapes after accumulating occurrence placements, so it cannot return reusable definition IDs, individual occurrence IDs, parent links, or local transforms. Keep that path as a compatibility fallback; do not use it when assembly fidelity is required.

The opt-in `step-xcaf-native-helper` feature builds a separate MechaLab C++ helper against system OCCT libraries. The helper transfers one STEP or IGES source into one XCAF document, enumerates free-shape roots, caches definitions by XCAF label, recursively walks assembly component links, and emits one geometry payload per geometry-bearing definition. Each placed use is a separate occurrence with its own full instance-path ID and local-to-parent transform. Repeated occurrences therefore reuse local geometry without sharing component identity.

The helper runs out of process. It never writes project data; Rust validates the bounded frame, converts the result into `ImportResult` and `ImportedAssembly`, and routes it through the desktop's ordinary preview, reconciliation, and atomic lineage-approval path.

## Data contract

The helper returns a source-document manifest plus one mesh record for each geometry-bearing definition. MechaLab explicitly enables XCAF name transfer (`STEPCAFControl_Reader::SetNameMode(true)`) before document transfer; the generated native STEP fixture verifies UTF-8 names on the assembly and component occurrences. Other importers must preserve the same behavior before they can claim name fidelity.

### Manifest

The manifest contains:

- protocol_version: integer version, currently 3.
- source_document_sha256: hash of the exact original STEP bytes supplied to the helper.
- backend: OCCT version, helper build ID and adapter version.
- source_format: `step` or `iges`; step_schema is the detected AP203/AP214/AP242 identifier when available.
- file_length_units: source unit names and conversion factors read from the STEP document.
- document_length_unit: OCCT document/system unit used for transferred shapes.
- coordinate_convention: source right-handed basis and explicit axis-conversion policy.
- definitions: all referenced XCAF definitions, including assembly-only definitions; a uniform sRGB RGBA source surface/generic color may be supplied as `surface_color_rgba_srgb`, and geometry-bearing part definitions may include bounded analytic `cylindrical_features`.
- occurrences: one row per placed use, including root uses.
- diagnostics: skipped/unresolved labels, unsupported data and warning codes.
- geometry_records: exact mapping from a definition ID to one mesh-record ID.

IDs are opaque strings scoped to this source fingerprint. Definition IDs can use the XCAF definition label entry path with a definition namespace. Occurrence IDs must encode the complete instantiation path, not just the component label entry: an assembly definition reused twice shares the same child component labels, but those children are distinct occurrences under each parent instance. Derive an occurrence ID from the root free-shape label plus the ordered component-label path, using an unambiguous length-prefixed encoding or a collision-resistant hash of that canonical path. The source component-label path may also be retained separately for diagnostics. IDs are not persistent application identities.

### Definition record

A definition record contains:

- source_id: unique source ID for this XCAF definition label.
- name: source name where available, otherwise an explicit generated display label.
- kind: part or assembly.
- geometry_record_id: optional exact reference to a local mesh record.
- appearance_status: preserved, partially_preserved, not_supported or not_present.
- source_label: diagnostic XCAF label path, not a stable UUID.
- surface_color_rgba_srgb: optional uniform definition-level display color, normalized to sRGB channels; absent when no supported uniform color exists.
- cylindrical_features: zero or more analytic cylinder-face descriptors in definition-local document units; each has an ephemeral face ID, axis origin/direction, radius, and finite axial interval.

A definition may represent a compound with multiple solids. It remains one definition and one geometry record unless the downstream geometry abstraction explicitly supports multiple independently addressable bodies. Never split one source definition into fake occurrences based on the number of solids.

### Analytic cylindrical feature record

Protocol v3 optionally carries analytic cylindrical-face descriptors on each geometry-bearing part definition. The helper uses OCCT surface adaptors and includes the face's local placement transform. It emits only finite, trimmed cylindrical faces; unsupported or unbounded surfaces are skipped with diagnostics. Axis origin, radius, and axial interval are in the transferred document's length unit; direction is a unit vector. Rust converts all lengths to meters exactly once.

Protocol v4 adds `face_appearances` to each geometry record. Each entry contains an ephemeral source face token, `first_index`, `index_count`, and normalized sRGBA. Ranges address the geometry record's triangle index buffer, must be triangle-aligned, sorted, non-overlapping, bounded by the index count, and unique by source token. Uncolored faces are allowed, so gaps are valid. Ranges use the deterministic face traversal order used by the tessellator and are not stable topological identities across source edits.

A feature ID such as `face:17` is only an opaque token scoped to the exact source SHA-256 and definition. It is not stable across edits, re-exports, OCCT versions, or topology changes, and must never be used as a re-import identity key. The feature list is bounded to 4,096 entries per definition and 50,000 per document, in addition to the existing manifest and payload limits.

The descriptors are evidence for the deterministic coaxial-cylinder candidate service in `mecha-kinematics`. They are not B-rep persistence, a complete topology graph, or proof of a mechanical connection. The desktop must transform definition-local features through each occurrence path and associate them with actual project component UUIDs before screening. No joint is created automatically.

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

The project model stores one uniform definition-level sRGBA display color per component instance, separately from shared geometry. Schema v8 also stores per-face colors on the shared `GeometryAsset`, so repeated occurrences reuse the same source face styling. Component-level uniform appearance remains an instance override and is not overwritten by face colors. The viewport renderer still needs a material-range implementation. Layer colors, SHUO instance overrides, and edge colors require separate precedence/identity rules.

## Proposed wire framing

The protocol must not depend on C++ struct layout, host endianness, padding or native pointer width.

Proposed stdout framing:

1. Eight-byte magic: MLXCAF01 (protocol version 2).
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

The helper must expose the unit actually used by OCCT after STEP or IGES transfer. The parent must not infer units from model extents.

STEP file units are read from the STEP reader's source-unit metadata. IGES file units are read from the IGES Global Section. The XCAF document length unit is queried separately after transfer. These source-file contexts are provenance metadata and are not required to equal OCCT's transferred document unit. Definition mesh vertices and local placement translations use the transferred document unit and are converted to meters exactly once.

The adapter converts definition-local vertices and occurrence translations into meters once. Rotation is converted with the selected source-axis mapping; no scale is inferred from STEP geometry. The matrix convention must state row/column layout, vector convention, handedness and multiplication order. Transform matrices must be finite, affine and rigid within the documented tolerance. Non-rigid matrices are rejected or classified unresolved.

MechaLab's ImportedOccurrence stores a local-to-parent rigid transform as position, unit quaternion and scale. Scale must remain [1, 1, 1] for STEP occurrences.

## Process and resource boundary

- Keep OCCT work in a helper child process. A parser crash or unbounded heal/mesh operation must not crash or permanently block the desktop process.
- The parent owns the wall-clock deadline, cancellation and child reaping.
- Apply parse timeout, idle-between-records timeout and total import deadline.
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

The current project schema persists parent-component identity. The desktop review maps each source occurrence explicitly, and the application creates assembly/part components with validated parent links through the atomic document transaction. Each geometry-bearing definition is stored once as a content-addressed asset; every occurrence receives a distinct component UUID. Reconciliation rejects children whose parent is unresolved, is not an assembly, or would be created implicitly while an existing child is being reused.

No STEP mates are inferred from geometry, colors or labels. No source constraint is converted into a joint without a separately specified mapping and validation.

## Test plan and exit criteria

Before switching the default STEP path:

- Unit-test the Rust wire decoder with golden frames, every truncation boundary, invalid lengths, invalid JSON, duplicate IDs and trailing data.
- Test multiple solids in one definition, repeated part occurrences, nested repeated subassemblies and multiple roots. In the nested repeated-subassembly fixture, assert that the same source child component label produces different occurrence IDs beneath the two parent instances.
- Verify the local geometry mesh bounds independently from the placed assembly bounds.
- Verify local-to-parent transforms and composed world transforms against known expected coordinates, including rotations and nested placements.
- Verify source-unit handling with millimeter and non-millimeter fixtures and prove conversion occurs once.
- Verify XCAF source label IDs produce unique definitions and occurrences for the same source file.
- Verify uniform definition-level colors are preserved on component instances. (Implemented and covered by native helper fixtures.)
- Verify native per-face sRGBA colors are emitted as bounded, non-overlapping triangle-index ranges, decoded, persisted in schema v8, and do not duplicate across repeated occurrences. (Importer/storage path implemented; viewport rendering remains open.)
- Verify timeout, cancellation, child crash, malformed input and each resource bound.
- Run all fixture tests with the exact CI OCCT version and at least one supported system Open CASCADE installation. (CI currently builds and tests against Ubuntu's packaged OCCT; other supported installations remain to be tested.)

The old geometry-only path remains the default compatibility path until external vendor coverage, mixed/unusual unit coverage, larger-model resource testing, and additional OCCT-version checks pass. The native XCAF path is already available by explicit opt-in.
