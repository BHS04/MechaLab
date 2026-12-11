# Geometry Interchange Import Formats

**Status:** Implemented first interchange import slice.  
**Desktop entry:** \`Import model\`.  
**Output:** Original source asset plus normalized MechaLab triangle-mesh assets and component/body/origin-frame records.

MechaLab does not require the source CAD application to be installed. Export a neutral interchange file from the source application, then use \`Import model\`. Parsing happens on a background worker. The importer checks resource limits, normalizes coordinates, and returns mesh representations. All imported parts are added to the active document in one atomic application batch. Saving publishes and verifies source/mesh objects before committing the project manifest.

## 1. Supported formats

| Format | Default build | Imported content | Important limitations |
|---|---|---|---|
| STEP (.step, .stp) | Optional \`step-import\` feature | XCAF definitions map to reusable local-coordinate mesh parts; distinct root/child occurrences and local placements are returned in \`ImportResult.assembly\` and persisted in the schema-v3 CAD provenance graph | Requires the optional Open CASCADE-backed feature. Engineering components remain a flat component/body list; imported subassemblies are preserved as source hierarchy nodes, not native rigid-body groups. Face/instance colors, source mates, parametric history and exact B-rep are not retained. |
| STL (.stl) | Yes | ASCII or binary triangle mesh, one part | User must select length unit and source up axis. STL does not provide standard units, assembly hierarchy, materials, or feature history. |
| OBJ (.obj) | Yes | Each parsed OBJ object/group mesh becomes a component | User must select length unit and source up axis. MTL material libraries and textures are not imported in this first slice. |
| glTF (.gltf) | Yes | Mesh primitives from default scene (or first scene); node transforms baked into mesh vertices | Uses glTF's meter and Y-up convention. Source hierarchy, skins, animations, and materials are not retained as editable data. External resources are restricted to the selected model directory. |
| GLB (.glb) | Yes | Binary glTF with same mesh handling | Same limitations as glTF. |

### Optional STEP build

The STEP reader uses the MechaLab-maintained \`tridi-step\` helper fork, which calls Open CASCADE in a separate killable process. The XCAF bridge returns one definition-local mesh per geometry-bearing XCAF part definition, plus distinct root/child occurrence records and local-to-parent transforms. Repeated instances share a geometry definition without sharing occurrence identity. A definition mesh may contain multiple solids. The \`MLXCAF01\` response is decoded and validated before it reaches the application. The project schema-v3 path persists the complete source definition/occurrence graph and source bytes. Nested part occurrences are composed into world-space engineering component transforms and linked to their exact source occurrence; assembly-only nodes are persisted without creating rigid bodies. The graph is a provenance structure, not yet a native editable engineering assembly tree. CI has validated the helper and initial repeated-part fixture; broader AP203/AP214/AP242, multi-solid, nested repeated-subassembly, multi-root, color, and non-millimeter fixtures remain open. It is opt-in because Open CASCADE is a native system/build dependency and is not installed by the standard Rust build.

On Arch Linux, install the distribution's Open CASCADE package (commonly \`opencascade\`). On Debian/Ubuntu, install the Open CASCADE development and runtime packages for data exchange, OCAF, modeling algorithms, modeling data, and foundation libraries. Then build/run the desktop with:

    cargo run -p mechalab-desktop --features step-import

The helper can use system Open CASCADE 7.6+ or the crate's bundled Open CASCADE build (which needs CMake and a C++ compiler and is slower on the first build). It records source representation unit names from `STEPControl_Reader::FileUnits()` separately from the internal XCAF document scale returned by `XCAFDoc_DocumentTool::GetLengthUnit()`. The importer applies the internal document scale exactly once to local mesh vertices and occurrence translations, while the `LengthUnit` provenance field describes the source STEP declaration where it can be represented. When a source file uses multiple distinct or unknown units, a single `LengthUnit` is not fabricated; the names and diagnostics are retained. If the internal document scale is unavailable, an explicit import unit selection is required. The importer never guesses units from bounding-box size. Source up axis remains an explicit import setting.

The standard build includes STEP in the picker but responds with an explicit message that the optional STEP reader is not included. The standard build can still import STL, OBJ, glTF, and GLB.

## 2. Formats not yet supported

IGES, DXF, 3MF, native FreeCAD documents (.FCStd), native SolidWorks part/assembly files, Autodesk Inventor native files, Fusion native projects, and proprietary cloud project formats are not directly imported by this slice.

For native CAD documents, export STEP from the source application when solid geometry is required. Export OBJ, STL, or glTF/GLB when a triangle-mesh visual representation is sufficient. Use your source CAD application or a dedicated converter to convert IGES into a supported interchange file before importing. Do not rename an unsupported file extension to make it appear supported.

DXF is a 2D exchange format and needs a separate sketch/profile importer; this 3D import pipeline does not parse it as a solid.

## 3. Units and coordinate conversion

OBJ and STL require explicit length-unit and source up-axis selection. STEP records source file length-unit declarations separately from the internal OCCT transfer unit. MechaLab supports meters, millimeters, centimeters, inches, and feet in the source-unit provenance enum. Mesh vertices and occurrence translations are normalized using the internal XCAF document scale, not by reapplying the source-unit factor. If the file declares multiple different length units, source-unit provenance is `Unknown` and the declared names are retained in import diagnostics.

glTF/GLB uses meters and Y-up by specification. The importer applies scene-node transforms and converts coordinates to the MechaLab right-handed +Z-up convention. The import dialog does not override glTF metadata.

Unknown units are a blocking error for OBJ and STL, and for STEP only when the XCAF document does not expose a usable internal transfer scale and the user has not selected an explicit override. The importer never infers units from object size.

## 4. Assembly behavior

Each imported part becomes a MechaLab component, a rigid-body record, and an identity origin reference frame. If the active project has no grounded body, the first imported body is grounded and the remaining imported bodies float. If the project already has a grounded body, newly imported bodies are floating.

The importer does not infer fixed/revolute joints from touching geometry or source assembly labels. Use the Assembly Workbench to create mating frames and joints after import. OBJ/STL/glTF/GLB preserve only the hierarchy explicitly described in their respective first-slice limitations. STEP's source hierarchy is persisted in schema v3 as a separate CAD provenance graph. Each geometry-bearing part occurrence can be explicitly added or mapped to a component; its local-to-parent transforms are retained in the provenance graph and composed into the component's existing world-space transform. Assembly-only occurrences remain source nodes and do not create rigid bodies. This does not yet create a native editable component hierarchy, subassembly rigid bodies, or joints. The source CAD application's constraint graph and face/instance colors are not currently preserved.

### Import adapter assembly contract

The import crate exposes a format-neutral `ImportedAssembly` staging model, and the STEP XCAF adapter emits it using exact definition-to-mesh references from the helper. Reusable part/subassembly definitions are distinguished from individual placed occurrences. Repeated uses can share one definition/mesh while retaining distinct occurrence identities. Occurrence transforms are local-to-parent; roots have no parent.

The application persists this graph in schema v3 (`CadImport`, `CadDefinition`, and `CadOccurrence`) and links each mapped engineering component to its source occurrence. The original source STEP bytes are stored in the content-addressed sidecar and verified during load/save/Save As. Component transforms remain world-space for existing renderer/solver compatibility; the source graph separately retains the original local transforms. Assembly-only nodes do not produce components or rigid bodies. This is source hierarchy persistence, not yet a native editable engineering hierarchy. The schema migration and undoable command path are covered by project/application tests. See [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md), [ADR-0014](../architecture/ADR-0014-persisted-cad-import-hierarchy.md), and the [STEP XCAF helper bridge specification](STEP_XCAF_HELPER_BRIDGE.md). Do not infer occurrence mappings from flattened mesh order or names.

The staging model validates IDs, definition/parent references, hierarchy cycles, explicit geometry-part index bounds, parent definition kind, and transform validity. Schema v3 persists the exact source definition/occurrence graph, including repeated nested subassemblies. The application composes the full root-to-leaf transform for each linked part component while retaining original local transforms in the CAD provenance graph. The engineering component/body graph remains flat; subassemblies are preserved as source hierarchy nodes rather than native rigid-body groups. See [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md), [ADR-0014](../architecture/ADR-0014-persisted-cad-import-hierarchy.md), and the [STEP XCAF helper bridge specification](STEP_XCAF_HELPER_BRIDGE.md). Do not infer occurrence mappings from flattened mesh order or names.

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
