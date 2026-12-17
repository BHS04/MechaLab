# Geometry Interchange Import Formats

**Status:** Implemented multi-format interchange import with hierarchy-aware native XCAF and 3MF routes.  
**Desktop entry:** \`Import model\`.  
**Output:** Original source asset plus normalized MechaLab triangle-mesh assets and component/body/origin-frame records.

MechaLab does not require the source CAD application to be installed. Export a neutral interchange file from the source application, then use \`Import model\`. Parsing happens on a background worker. The importer checks resource limits, normalizes coordinates, and returns mesh representations. All imported parts are added to the active document in one atomic application batch. Saving publishes and verifies source/mesh objects before committing the project manifest.

## 1. Supported formats

| Format | Default build | Imported content | Important limitations |
|---|---|---|---|
| STEP (.step, .stp) | Opt-in `step-xcaf-native-helper` (Linux); legacy `step-import` also available | XCAF definitions, placed occurrences, nested hierarchy, definition-local tessellated geometry, uniform definition-level color, cylindrical-face descriptors, source file preserved | Native route requires system OCCT libraries. Geometry remains a triangle mesh, not editable B-rep; per-face materials and source mates are not imported. Legacy route is flattened geometry-only. |
| IGES (.igs, .iges) | Opt-in `step-xcaf-native-helper` (Linux) | XCAF definitions, placed occurrences when present, tessellated geometry, uniform definition-level color and cylindrical-face descriptors, original source file preserved | Requires system OCCT libraries. IGES global-section units and transferred document units are recorded separately. No editable B-rep, per-face materials, or source mates. |
| STL (.stl) | Yes | ASCII or binary triangle mesh, one part | User must select length unit and source up axis. STL does not provide standard units, assembly hierarchy, materials, or feature history. |
| OBJ (.obj) | Yes | Each parsed OBJ object/group mesh becomes a component | User must select length unit and source up axis. MTL material libraries and textures are not imported in this first slice. |
| glTF (.gltf) | Yes | All declared scenes, reusable mesh definitions, nested node hierarchy, distinct placed occurrences, local transforms, and uniform PBR base color when supported primitives agree | Uses glTF's meter and Y-up convention; transforms are converted into MechaLab's +Z-up basis. Per-primitive material assignments, texture images/UVs, skins, morph targets, and animations are not preserved in this slice. External resources are restricted to the selected model directory and subject to per-file and aggregate byte limits. |
| GLB (.glb) | Yes | Embedded-buffer binary glTF with the same all-scene hierarchy, reusable mesh, local-transform, and uniform base-color handling | Same fidelity and resource-budget limits as glTF. |
| 3MF (.3mf) | Yes | Core package model units, reusable mesh objects, component resources, build items, parent-local transforms, uniform base-material color | Triangle-mesh only; no B-rep or parametric history. Non-uniform per-triangle/per-vertex materials and texture resources are reported as omitted; required extensions not implemented by this importer are rejected. |

### Optional native OCCT/XCAF build

The opt-in `step-xcaf-native-helper` path uses a MechaLab native Open CASCADE/XCAF helper for STEP and IGES. It transfers each source into one XCAF document, exposes reusable definitions and placed occurrences, and tessellates each geometry-bearing definition once. Open CASCADE is a native system/build dependency and is not installed by the standard Rust build. The older `step-import` feature remains available for STEP-only flattened geometry.

On Arch Linux, install the official Extra repository's `opencascade` SDK plus a C++ toolchain and OpenSSL headers. The package installs OCCT headers under `/usr/include/opencascade` and libraries under `/usr/lib`, which the build script detects automatically. On Debian/Ubuntu, install the Open CASCADE development and runtime packages for data exchange, OCAF, modeling algorithms, modeling data, and foundation libraries.

    cargo run -p mechalab-desktop --features step-import

Build/run the native XCAF STEP/IGES route with:

    # Arch Linux prerequisites
    sudo pacman -S --needed base-devel openssl opencascade

    cargo check -p mechalab-desktop --features step-xcaf-native-helper
    cargo run -p mechalab-desktop --features step-xcaf-native-helper

The native helper is built against system Open CASCADE headers and libraries supplied through standard include/library locations or `OCCT_INCLUDE_DIR` and `OCCT_LIB_DIR`. For STEP, original file length-unit contexts come from the STEP reader; for IGES, they come from the IGES global section. Both are recorded separately from OCCT's transferred XCAF document unit. Mesh vertices and local occurrence translations use the transferred document unit once; original file-unit contexts remain import provenance and are persisted in schema v6 lineage. The native XCAF coordinate contract is right-handed +Z-up. The legacy `step-import` path continues to require explicit length-unit and source up-axis selection. Neither path guesses scale from bounding-box dimensions.

The standard build can import STL, OBJ, glTF, GLB, and 3MF without OCCT. STEP and IGES are shown in the file picker, but report that the optional native OCCT/XCAF helper is not included unless the application was built with `step-xcaf-native-helper` (or STEP alone with the legacy `step-import` feature).

## 2. Formats not yet supported

DXF, native FreeCAD documents (.FCStd), native SolidWorks part/assembly files, Autodesk Inventor native files, Fusion native projects, and proprietary cloud project formats are not directly imported by this slice.

For unsupported native formats, export STEP from the source application when solid geometry is required. Export OBJ, STL, or glTF/GLB when a triangle-mesh visual representation is sufficient. Use a dedicated converter for formats not listed as supported. Do not rename an unsupported file extension to make it appear supported.

DXF is a 2D exchange format and needs a separate sketch/profile importer; this 3D import pipeline does not parse it as a solid.

## 3. Units and coordinate conversion

3MF reads its model unit from the package and uses its right-handed +Z-up coordinate convention; micron units are converted exactly but summarized as `unknown` in the existing unit enum while the full unit name and conversion factor are preserved in provenance. OBJ and STL require explicit length-unit and source up-axis selection. The legacy geometry-only STEP route also requires explicit unit/up-axis selection. The native XCAF route uses OCCT's transferred document unit for geometry and stores every reported original file-unit context in the approved schema v6 import lineage; its `source_unit` summary is `unknown` when a single recognized unit cannot represent a mixed or unsupported set. MechaLab supports meters, millimeters, centimeters, inches, and feet, converted to meters. The original source-unit summary and full file-unit contexts are provenance, not a second coordinate conversion.

glTF/GLB uses meters and Y-up by specification. The importer reads every declared scene, preserves reusable mesh/node definitions and distinct scene-qualified occurrences, retains node-local transforms, and converts coordinates to the MechaLab right-handed +Z-up convention. A uniform PBR base-color factor is carried to the component when all supported primitives in that reusable mesh agree and no base-color texture is required. Mixed primitive colors and texture-driven appearance are reported as omitted. The import dialog does not override glTF metadata.

Unknown units are a blocking error for OBJ and STL and for the legacy geometry-only STEP path. Native XCAF requires a supported transferred document unit; if source-file unit contexts are mixed or unsupported by the summary enum, it retains the complete reported contexts and records an `unknown` summary with a warning. The importer never infers units from object size.

## 4. Assembly behavior

Each geometry-bearing imported part becomes a MechaLab component, a rigid-body record, and an identity origin reference frame. For native XCAF imports, assembly definitions become assembly components and placed occurrences become distinct child components. For 3MF imports, reusable mesh objects and component resources become definitions and parented occurrences, while build items become root occurrences with their own placements. Repeated uses of one definition retain distinct instance identities and reuse one content-addressed geometry asset. If the active project has no grounded body, the first imported body is grounded and the remaining imported bodies float. If the project already has a grounded body, newly imported bodies are floating.

The importer does not infer fixed/revolute joints from touching geometry or source assembly labels. The 3MF route preserves hierarchy and transforms but has no standard mechanical mate/joint semantics. Use the Assembly Workbench to create mating frames and joints after import. The legacy `step-import` route remains flattened geometry-only. The opt-in native XCAF route retains reusable definitions, distinct placed occurrences, parent links, names, and local transforms and materializes those as a native MechaLab component hierarchy. Uniform definition-level sRGBA surface/generic color is preserved per component instance in schema v6; user appearance is retained for Keep/placement-only decisions, while an explicit geometry replacement applies the reviewed source appearance and can be undone. Per-face/edge colors, layer-derived appearance, SHUO occurrence overrides, visual materials/textures, and source mates/constraints are not currently imported. This remains tessellated mesh CAD, not editable parametric B-rep/feature history.

### Import adapter assembly contract

The import crate exposes a format-neutral `ImportedAssembly` staging model for future hierarchy-aware adapters. It distinguishes reusable part/subassembly definitions from individual placed occurrences, so repeated instances can share a definition without sharing occurrence identity. Occurrence transforms are local to their parent; root occurrences have no parent.

The staging model validates IDs, definition/parent references, hierarchy cycles, explicit geometry-part index bounds, and rigid transforms. The opt-in `step-xcaf-native-helper` feature builds a native OCCT helper and composes the bounded process supervisor, protocol decoder, and bundle adapter into `ImportResult` plus `ImportedAssembly`. The desktop routes STEP files through this helper when the feature is enabled, then sends the resulting graph through the existing reconciliation preview and atomic lineage approval. Approved hierarchy is materialized as parented components; repeated part occurrences share one definition geometry asset while retaining distinct component identities. CI validates an OCCT-generated STEP fixture with UTF-8 names, a root assembly, a reusable subassembly definition instantiated twice, a shared box part, seven distinct occurrence records, nested local placements, a real 90-degree instance rotation, millimeter-to-meter conversion, and source digest checks. The source's declared length-unit contexts are asserted and flow into the schema v5 approved lineage. The source copy is privately staged, read-only by default, fingerprint-checked around helper execution, and cleaned automatically. The process runner bounds stdout, drains bounded diagnostics, scrubs inherited environment variables, and terminates helper process trees on timeout. These are integrity/lifecycle controls, not a security sandbox against a malicious same-user executable. The feature is Linux-only and requires system OCCT libraries; the legacy `step-import` fallback remains flattened. Default protocol budgets are 32 MiB manifest, 50,000 definitions, 250,000 occurrences, 50,000 geometry records, 128 MiB per mesh, and 512 MiB aggregate payload. Broad external CAD-vendor compatibility, per-face/layer/instance appearance and visual materials, source mates/constraints, and switching the default STEP import route remain open. See [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md) and the [STEP XCAF helper bridge specification](STEP_XCAF_HELPER_BRIDGE.md).

## 5. Safety and resource limits

- One source file is limited to 512 MiB.
- Canonical mesh output is limited to 20 million vertices and 60 million indices per part.
- glTF external buffer/image URIs must be relative and resolve inside the selected model directory; absolute paths, URLs, parent-directory traversal, and symlink escapes are rejected.
- External glTF resources are individually limited to 512 MiB and collectively limited to 512 MiB per model. Repeated URIs are counted once.
- Unsupported non-triangle glTF primitives are skipped with warnings.
- Parser output is treated as untrusted until geometry counts, finite coordinates, triangle indices, and asset digests validate.
- Original source bytes are preserved separately from derived mesh bytes.

These are initial safeguards, not a substitute for future sandboxed parser processes and broader adversarial file-format fuzzing.

## 6. What import does not mean

A successfully imported part is not automatically editable parametric CAD. The neutral display representation remains a triangle mesh. The native XCAF path additionally preserves a limited set of analytic cylindrical-surface descriptors on reusable geometry assets, but does not preserve the source feature tree, sketch constraints, general editable B-rep topology, per-face/edge materials, textures, manufacturing metadata, or original assembly mates. The read-only [Analytic Geometry Queries](ANALYTIC_GEOMETRY_QUERIES.md) service transforms supported cylinder descriptors into assembly space and reports coaxial surface-pair candidates under explicit tolerances; it does not infer joints or fit classes. STEP is preferred over STL/OBJ when the source CAD system can export solid geometry.
