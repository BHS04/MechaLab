# Project and Interchange File Formats

## 1. Current native project format

**Implemented in the desktop foundation:** a single UTF-8 JSON document with the `.json` extension.

- Format identifier: `mechalab-project`.
- Schema version: integer `1`.
- Normative contract: [Native Project Document Schema v1](PROJECT_SCHEMA_V1.md).
- Typed domain model: `crates/domain`.
- Validation and persistence: `crates/project`.
- Fixture: `examples/desktop-foundation/sample-project.json`.

Schema v1 stores the project UUID, name, creation timestamp, and a flat array of component records with UUIDs, a small kind enum, and transforms. It has no geometry asset registry or references to external assets.

Unknown JSON members and unsupported schema versions are rejected. No automatic migration is implemented.

## 2. Future native project package

See the proposed [Geometry Asset Lifecycle and Import Transactions](GEOMETRY_ASSETS.md) contract and [ADR-0011](../architecture/ADR-0011-geometry-assets-and-import-transactions.md). It defines immutable content-addressed source/derived assets, explicit provenance and unit conversion, staging, and manifest-last publication. It is a design contract only; it does not implement a package store or modify schema v1.

A directory-based `.mechalab` package is a **future design candidate**, not a current file format. It should be reconsidered when MechaLab has real persistent external assets (for example, STEP sources, tessellated caches, PCB files, or simulation results) and has designed atomic multi-file transactions, recovery, and large-project behavior.

An illustrative future layout, not an accepted contract:

```text
robot-project.mechalab/
├── project.json
├── documents/
├── assets/
│   ├── geometry/
│   ├── meshes/
│   ├── pcb/
│   └── textures/
├── integrations/
├── results/
└── cache/                 # disposable; never required to reopen the project
```

Do not implement this layout or expose it in the UI until the package format, asset registry, save/recovery semantics, and migration strategy are reviewed together. A ZIP/container form may be considered later.

## 3. Format responsibilities

| Format | Role |
|---|---|
| JSON | Current v1 project document; future versioned domain documents |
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

## 4. Future asset integrity requirements

When external assets are introduced, every asset should have:
- Stable asset ID.
- Project-relative path.
- Media/format type.
- Content hash.
- Unit and coordinate metadata when applicable.
- Source application and source version where known.
- Import warnings and conversion history.

Use content hashes to deduplicate immutable assets. Do not store absolute machine-specific paths in a portable project.

## 5. Persistence and transactions

The v1 single-file implementation writes a temporary sibling file, synchronizes the file, then renames it to the destination. On Linux, a same-filesystem rename atomically replaces the destination name.

This is not a multi-file transaction or a complete crash-recovery protocol. The parent directory is not synchronized, no backup generation is maintained, and multi-process locking is not implemented. These limitations must be addressed before adopting a package format or allowing concurrent external writers.

## 6. Database policy

SQLite may be used for search indexes, component catalogs, run metadata, and telemetry indexes. Large CAD geometry assets should remain external files by default.

The native project must not require a running database server.

## 7. Schema compatibility

Schema v1 is strict: every required member is explicit, unknown members are rejected, and versions other than 1 are rejected. A schema change must include a versioning decision, migration behavior where appropriate, and fixtures/tests. Never silently drop unknown data or rewrite a future-version project.

## 8. Coordinate and unit metadata

Canonical project convention:
- SI units internally.
- Right-handed, Z-up world.
- Explicit source units.
- Explicit transforms and quaternion order.
- Explicit mesh scale and origin.

Schema v1 stores component translations in meters, quaternion rotation in `[x, y, z, w]` order, and dimensionless positive local-axis scale. Never infer unit scale solely from a model's bounding-box size if source metadata is absent.
