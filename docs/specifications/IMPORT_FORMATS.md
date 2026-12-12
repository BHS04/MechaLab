# Geometry Interchange Import Formats

**Status:** Implemented first interchange import slice.  
**Desktop entry:** \`Import model\`.  
**Output:** Original source asset plus normalized MechaLab triangle-mesh assets and component/body/origin-frame records.

MechaLab does not require the source CAD application to be installed. Export a neutral interchange file from the source application, then use \`Import model\`. Parsing happens on a background worker. The importer checks resource limits, normalizes coordinates, and returns mesh representations. All imported parts are added to the active document in one atomic application batch. Saving publishes and verifies source/mesh objects before committing the project manifest.

## 1. Supported formats

| Format | Default build | Imported content | Important limitations |
|---|---|---|---|
| STEP (.step, .stp) | Optional \`step-import\` feature | Each STEP solid becomes a component; source file preserved; OCCT tessellation returns assembly-placed triangles | Requires a Linux build with the optional Open CASCADE-backed feature. The first output is a triangle mesh, not editable B-rep or source feature history. |
| STL (.stl) | Yes | ASCII or binary triangle mesh, one part | User must select length unit and source up axis. STL does not provide standard units, assembly hierarchy, materials, or feature history. |
| OBJ (.obj) | Yes | Each parsed OBJ object/group mesh becomes a component | User must select length unit and source up axis. MTL material libraries and textures are not imported in this first slice. |
| glTF (.gltf) | Yes | Mesh primitives from default scene (or first scene); node transforms baked into mesh vertices | Uses glTF's meter and Y-up convention. Source hierarchy, skins, animations, and materials are not retained as editable data. External resources are restricted to the selected model directory. |
| GLB (.glb) | Yes | Binary glTF with same mesh handling | Same limitations as glTF. |

### Optional STEP build

The STEP reader uses \`tridi-step\`, which calls an Open CASCADE helper and returns one triangulated mesh per solid with assembly placement baked in. It is opt-in because Open CASCADE is a native system/build dependency and is not installed by the standard Rust build.

On Arch Linux, install the distribution's Open CASCADE package (commonly \`opencascade\`). On Debian/Ubuntu, install the Open CASCADE development and runtime packages for data exchange, OCAF, modeling algorithms, modeling data, and foundation libraries. Then build/run the desktop with:

    cargo run -p mechalab-desktop --features step-import

The helper can use system Open CASCADE 7.6+ or the crate's bundled Open CASCADE build (which needs CMake and a C++ compiler and is slower on the first build). STEP length unit and source up axis are explicitly selected in the MechaLab import dialog. The importer does not guess millimeters/meters from bounding-box size.

The standard build includes STEP in the picker but responds with an explicit message that the optional STEP reader is not included. The standard build can still import STL, OBJ, glTF, and GLB.

## 2. Formats not yet supported

IGES, DXF, 3MF, native FreeCAD documents (.FCStd), native SolidWorks part/assembly files, Autodesk Inventor native files, Fusion native projects, and proprietary cloud project formats are not directly imported by this slice.

For native CAD documents, export STEP from the source application when solid geometry is required. Export OBJ, STL, or glTF/GLB when a triangle-mesh visual representation is sufficient. Use your source CAD application or a dedicated converter to convert IGES into a supported interchange file before importing. Do not rename an unsupported file extension to make it appear supported.

DXF is a 2D exchange format and needs a separate sketch/profile importer; this 3D import pipeline does not parse it as a solid.

## 3. Units and coordinate conversion

OBJ, STL, and STEP require explicit length-unit and source up-axis selection. MechaLab supports meters, millimeters, centimeters, inches, and feet, converted to meters. The selected source unit and source up axis are recorded in asset provenance.

glTF/GLB uses meters and Y-up by specification. The importer applies scene-node transforms and converts coordinates to the MechaLab right-handed +Z-up convention. The import dialog does not override glTF metadata.

Unknown units are a blocking error for OBJ, STL, and STEP. The importer never infers units from object size.

## 4. Assembly behavior

Each imported part becomes a MechaLab component, a rigid-body record, and an identity origin reference frame. If the active project has no grounded body, the first imported body is grounded and the remaining imported bodies float. If the project already has a grounded body, newly imported bodies are floating.

The importer does not infer fixed/revolute joints from touching geometry or source assembly labels. Use the Assembly Workbench to create mating frames and joints after import. OBJ/STL/glTF/GLB preserve only the hierarchy explicitly described in their respective first-slice limitations. STEP currently returns one mesh per unique XCAF part-shape record, with all placements of that definition baked into the mesh. The helper internally traverses the XCAF product tree, but the current public protocol discards occurrence IDs, parent links and local transforms. A part-shape record may contain multiple solids. The resulting separate components are geometry parts, not a reconstructed mechanical assembly. Every STEP import carries a warning describing this distinction. The source CAD application's constraint graph is not currently preserved.

### Import adapter assembly contract

The import crate exposes a format-neutral `ImportedAssembly` staging model for future hierarchy-aware adapters. It distinguishes reusable part/subassembly definitions from individual placed occurrences, so repeated instances can share a definition without sharing occurrence identity. Occurrence transforms are local to their parent; root occurrences have no parent.

The staging model validates IDs, definition/parent references, hierarchy cycles, explicit geometry-part index bounds, and transform validity. The optional `step-xcaf-protocol-poc` feature contains a bounded decoder, a bundle adapter, and `import_step_xcaf_with_helper`, which composes the process supervisor, protocol decoder and adapter into `ImportResult` plus `ImportedAssembly`. Synthetic fixtures cover repeated occurrences, millimeter-to-meter mesh conversion, local translations, and XYZW quaternion conversion. This optional path is not called by the production STEP importer, and `ImportedAssembly` is not yet persisted in the project document. The process supervisor launches a configured helper directly (without a shell), passes `--input <source-path>`, clears unrelated inherited environment variables, caps stdout to the decoder's frame budget, drains bounded diagnostics, and terminates helper process trees on timeout. It stages a private read-only copy of the exact source bytes; the copy is fingerprint-checked before/after execution and cleaned up automatically. This is integrity checking and lifecycle control, not a security sandbox against a malicious same-user executable. No OCCT helper executable is included yet, so the supervisor is exercised with fake process fixtures and the production STEP import path remains unchanged. Default protocol budgets are 32 MiB for the manifest, 50,000 definitions, 250,000 occurrences, 50,000 geometry records, 128 MiB per mesh record and 512 MiB aggregate payload. The missing capability is the native Open CASCADE helper that emits the manifest/mesh frames and production wiring that consumes them. See [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md) and the [STEP XCAF helper bridge specification](STEP_XCAF_HELPER_BRIDGE.md). Do not infer occurrence mappings from flattened mesh order or names.

## 5. Safety and resource limits

- One source file is limited to 512 MiB.
- Canonical mesh output is limited to 20 million vertices and 60 million indices per part.
- glTF external buffer/image URIs must be relative and resolve inside the selected model directory; absolute paths, URLs, parent-directory traversal, and symlink escapes are rejected.
- External glTF resources are individually limited to 512 MiB.
- Unsupported non-triangle glTF primitives are skipped with warnings.
- Parser output is treated as untrusted until geometry counts, finite coordinates, triangle indices, and asset digests validate.
- Original source bytes are preserved separately from derived mesh bytes.

These are initial safeguards, not a substitute for future sandboxed parser processes and broader adversarial file-format fuzzing.

## 6. What import does not mean

A successfully imported part is not automatically editable parametric CAD. The initial neutral representation is a triangle mesh. It does not preserve the source feature tree, sketch constraints, exact analytic faces/edges, material appearance, manufacturing metadata, or original assembly mates. STEP is preferred over STL/OBJ when the source CAD system can export solid geometry, but MechaLab's first viewport consumes the derived mesh representation.
