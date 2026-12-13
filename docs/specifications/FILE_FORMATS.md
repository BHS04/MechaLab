# Project and Interchange File Formats

## 1. Current native project format

MechaLab uses a UTF-8 JSON manifest with the `.json` extension and the `mechalab-project` format identifier. The current schema is v6.

- [Schema v1](PROJECT_SCHEMA_V1.md) is the historical strict flat-component contract.
- [Schema v2](PROJECT_SCHEMA_V2.md) added geometry metadata/references, rigid bodies, body-local reference frames, and assembly joints.
- [Schema v3](PROJECT_SCHEMA_V3.md) added source-import lineage and occurrence-to-definition mappings.
- [Schema v4](PROJECT_SCHEMA_V4.md) added parent-component hierarchy.
- [Schema v5](PROJECT_SCHEMA_V5.md) preserved original CAD-file length-unit contexts.
- [Schema v6](PROJECT_SCHEMA_V6.md) added optional uniform sRGBA component appearance.

Schema v1-v5 files load through deterministic sequential in-memory migrations. Project/component UUIDs, hierarchy, geometry references, and transforms are preserved; the source file is not rewritten until a successful save writes v6. Unknown fields and unsupported future schema versions are rejected.

Geometry source/mesh bytes are stored in a sibling directory formed by appending `.assets` to the manifest path. For example, `Rover.json` uses `Rover.json.assets/sha256/<prefix>/<digest>`. See [Geometry Asset Lifecycle](GEOMETRY_ASSETS.md) for the storage layout, transaction journal, recovery, writer arbitration, and sidecar collection contract.

A project save uses a manifest fingerprint captured when the desktop opens or last saves the project. A stale desktop session cannot silently overwrite a newer manifest. Save As records the selected destination's current state and rejects it if another process changes that destination before commit.

## 2. Interchange import

The desktop `Import model` action currently supports:

| Format | Availability | Main use |
|---|---|---|
| STEP (.step, .stp) | Optional Linux `step-xcaf-native-helper` feature with Open CASCADE/XCAF; older `step-import` route is flattened geometry-only | CAD solids, reusable definitions, assembly hierarchy, placed occurrences |
| IGES (.igs, .iges) | Optional Linux `step-xcaf-native-helper` feature with Open CASCADE/XCAF | IGES curves/surfaces/solids and available XCAF assembly structure, tessellated for display |
| OBJ (.obj) | Default build | Object/group triangle meshes |
| STL (.stl) | Default build | Triangle mesh exchange |
| glTF (.gltf) | Default build | Scene mesh exchange |
| GLB (.glb) | Default build | Binary glTF mesh exchange |

The native STEP/IGES route retains XCAF definition identity, distinct occurrence identity, names, parent relationships, local placements, and repeated uses of shared definition geometry. It preserves uniform definition-level sRGBA appearance on component instances. It does not currently import editable B-rep/parametric feature history, source mates/constraints, per-face/edge colors, layer-derived appearance, SHUO occurrence overrides, textures, or full material semantics.

The importer preserves original source bytes and creates normalized triangle meshes as separate content-addressed assets. Source-file unit contexts are stored as provenance separately from the OCCT transferred document unit. The latter determines the scale used to convert definition-local mesh coordinates and local occurrence translations into meters exactly once. See [Geometry Import Formats](IMPORT_FORMATS.md) and [STEP/XCAF Helper Bridge](STEP_XCAF_HELPER_BRIDGE.md) for format-specific fidelity, resource limits, build instructions, and acceptance gates.

The current importers do not produce editable B-rep or parametric feature history. STEP is preferred when the source application can export solid geometry, but the first MechaLab result is still a triangle mesh. IGES may include curves and surfaces that are not closed solids; those records are retained only where the current tessellation path can produce usable display geometry, with diagnostics for unsupported or empty records.

## 3. Not supported directly yet

DXF, 3MF, native FreeCAD documents, native SolidWorks part/assembly files, Autodesk Inventor native files, Fusion native projects, and proprietary cloud project formats are not directly supported by this slice.

For native CAD documents, export STEP from the source application when solid geometry is required. Export OBJ, STL, or glTF/GLB when a triangle-mesh visual representation is sufficient. DXF is a 2D exchange format and needs a separate sketch/profile importer.

Do not rename an unsupported file extension to make it appear supported.

## 4. Future formats and packages

Potential later work includes DXF/profile, 3MF, native application adapters, a directory-native `.mechalab` package or ZIP container, per-face/material/texture handling, editable B-rep exchange, source mates/constraints, parser sandboxing, and broader cross-version/vendor CAD fixture coverage.

Each importer must explicitly declare what source semantics it preserves and what it drops. A supported filename extension is not evidence that all source semantics have been retained.
