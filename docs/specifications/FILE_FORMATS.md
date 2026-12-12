# Project and Interchange File Formats

## 1. Current native project format

MechaLab uses a UTF-8 JSON manifest with the \`.json\` extension and the \`mechalab-project\` format identifier. The current schema is v2.

- [Schema v1](PROJECT_SCHEMA_V1.md) is the historical strict flat-component contract.
- [Schema v2](PROJECT_SCHEMA_V2.md) is the current contract. It stores geometry metadata/references, rigid bodies, body-local reference frames, and assembly joints.
- A v1 file loads through deterministic in-memory migration. Project/component UUIDs and transforms are preserved; the source file is not rewritten until a successful save writes v2.
- Unknown fields and unsupported future versions are rejected.

Geometry source/mesh bytes are stored in a sibling directory formed by appending \`.assets\` to the manifest path. For example, \`Rover.json\` uses \`Rover.json.assets/sha256/<prefix>/<digest>\`. See [Geometry Asset Lifecycle](GEOMETRY_ASSETS.md).

## 2. Interchange import

The desktop \`Import model\` action currently supports:

| Format | Availability | Main use |
|---|---|---|
| STEP (.step, .stp) | Optional Linux \`step-import\` feature with Open CASCADE | CAD solids and assembly-placed triangulated output |
| OBJ (.obj) | Default build | Object/group triangle meshes |
| STL (.stl) | Default build | Triangle mesh exchange |
| glTF (.gltf) | Default build | Scene mesh exchange |
| GLB (.glb) | Default build | Binary glTF mesh exchange |

The importer preserves original source bytes and creates normalized triangle meshes as separate assets. See [Geometry Import Formats](IMPORT_FORMATS.md) for source-unit selection, coordinate conversion, format-specific information loss, resource limits, and build instructions.

The current importers do not produce editable B-rep or parametric feature history. STEP is preferred when the source application can export solid geometry, but the first MechaLab result is still a triangle mesh.

## 3. Not supported directly yet

IGES, DXF, 3MF, native FreeCAD documents, native SolidWorks part/assembly files, Autodesk Inventor native files, Fusion native projects, and proprietary cloud project formats are not directly supported by this slice.

For native CAD documents, export STEP from the source application when solid geometry is required. Export OBJ, STL, or glTF/GLB when a triangle-mesh visual representation is sufficient. Use the source CAD application or a dedicated converter to convert IGES into a supported interchange format before importing. DXF is a 2D exchange format and needs a separate sketch/profile importer.

Do not rename an unsupported file extension to make it appear supported.

## 4. Future formats and packages

Potential later work includes IGES, DXF/profile, 3MF, native application adapters, a directory-native \`.mechalab\` package or ZIP container, richer material/texture handling, editable B-rep exchange, and full source-assembly mate mapping.

Each importer must explicitly declare what source semantics it preserves and what it drops.
