# Project and Interchange File Formats

## 1. Native project format

Working proposal: `.mechalab` project package.

For the first version, prefer a directory with a clear manifest and external assets. A ZIP/container form may be added later after atomic save, recovery, and large-project behavior are designed.

Illustrative layout:

```text
robot-project.mechalab/
├── project.json
├── documents/
│   ├── assembly.json
│   ├── components.json
│   ├── connections.json
│   └── simulation.json
├── assets/
│   ├── geometry/
│   ├── meshes/
│   ├── pcb/
│   └── textures/
├── integrations/
│   ├── mechasim.json
│   └── agrrobot.json
├── results/
│   └── run-index.json
└── cache/                 # disposable; never required to reopen the project
```

The directory names are proposals. Final names must be established by the schema implementation.

## 2. Format responsibilities

| Format | Role |
|---|---|
| JSON | Versioned project and domain documents |
| TOML | Plugin manifests and developer configuration |
| STEP | Neutral CAD solid/surface exchange |
| IGES | Legacy geometry exchange where needed |
| STL | Mesh import/export, not editable B-rep |
| GLB/glTF | Rendering and game/robot asset exchange |
| KiCad native files | Source PCB/schematic design where available |
| KiCad netlist | Connectivity import |
| Gerber/drill files | Manufacturing output and board fabrication data, not a substitute for the schematic/netlist |
| URDF | Robot link/joint description |
| SDF | Simulation/world/robot description where supported by the consumer |
| Protobuf | Versioned IPC messages |
| FMI FMU | Optional external simulation model package |

Do not assume one format contains all engineering information. For example, STEP carries geometry but not complete PCB electrical connectivity.

## 3. Asset integrity

Every asset should have:
- Stable asset ID.
- Relative project path.
- Media/format type.
- Content hash.
- Unit and coordinate metadata when applicable.
- Source application and source version where known.
- Import warnings and conversion history.

Use content hashes to deduplicate immutable assets. Do not store absolute machine-specific paths in a portable project.

## 4. Persistence and transactions

Saving must be atomic where practical:
1. Write updated documents and assets to temporary paths.
2. Validate references and hashes.
3. Flush and close files.
4. Replace the manifest/index last.
5. Retain a recovery or backup path if a save fails.

A project should reopen even when disposable caches are deleted.

## 5. Database policy

SQLite may be used for search indexes, component catalogs, run metadata, and telemetry indexes. Large CAD geometry assets should remain external files by default.

The native project must not require a running database server.

## 6. Schema compatibility

Every persistent document includes a schema version. Migrations are explicit and tested. Unknown future versions are rejected safely rather than silently rewritten.

## 7. Coordinate and unit metadata

Canonical project convention:
- SI units internally.
- Right-handed, Z-up world.
- Explicit source units.
- Explicit transforms and quaternion order.
- Explicit mesh scale and origin.

Never infer unit scale solely from a model's bounding-box size if source metadata is absent.
