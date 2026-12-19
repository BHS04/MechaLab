# Generated geometry asset provenance

## Status

Architecture contract for the schema-v15 generated-geometry work. This document
does not claim that generated geometry publication is implemented.

## Why a separate provenance contract is required

The current `GeometryAsset` record is import-shaped: it requires a source
filename, source format and digest, importer identity, source units, and a
display-mesh digest. A feature-generated solid has no external source file and
must not fabricate import metadata to satisfy that record.

The feature record is already the editable design intent. Its result asset is
an immutable evaluation output. These two identities must remain distinct:
editing a feature creates a new evaluation result, while the prior asset remains
available to undo/history and to any other references.

## Schema-v14 contract

Schema v15 must distinguish imported and generated geometry explicitly. The
migration from v13 must preserve every existing project, component, asset,
feature, import-lineage UUID and content digest. Every existing geometry asset
must migrate as imported; the migration must not infer generated origin from
names, importer strings, or feature references.

Generated asset provenance must record, at minimum:

- stable geometry asset UUID;
- producing feature UUID;
- canonical input fingerprint (SHA-256);
- evaluator contract/version;
- kernel identifier, kernel version and BREP serialization format;
- output mesh and BREP SHA-256 digests and byte lengths;
- upstream feature/result asset references for Boolean operations.

A generated asset must not require a fabricated source filename, source format,
source-file digest, importer, or source units. Shared immutable geometry payload
metadata (mesh/BREP hashes, lengths, counts, face metadata) should remain common
to both origins. Imported-source provenance remains unchanged for imported
assets.

## Validation invariants

1. Every generated record references exactly one existing asset and one
   existing feature; IDs are unique in the project-wide UUID namespace.
2. The feature's `result_geometry_asset_id` points back to that generated asset.
3. The feature's stored input fingerprint and evaluator version exactly match
   the generated provenance record.
4. SHA-256 values are lowercase 64-character hexadecimal strings; lengths and
   topology counts are bounded and internally consistent.
5. Kernel ID, BREP format and kernel version are non-empty, bounded identifiers.
6. Pocket provenance references the target feature's committed result asset;
   no transient kernel handles are persisted.
7. Imported assets remain valid without generated provenance. A v13/v14 migration
   must not change their serialized source metadata or object digests.
8. A failed recompute must leave the last committed result asset and provenance
   untouched. Publication replaces the feature/result association atomically.

## Implementation sequence

1. Introduce origin-specific asset records and the v14-to-v15 migration. **Implemented.**
2. Add strict validation and migration tests, including v13 imported-asset
   identity/digest preservation and v14 generated-asset migration. **Implemented in part; broader provenance rejection tests remain.**
3. Update project sidecar reference collection, verification, Save As copying,
   and lazy generated mesh/BREP loading. **Implemented.** Undoable application
   commands for generated asset records are in place; end-to-end transaction
   coverage remains.
4. Add a staging API that validates worker output and produces content-addressed generated mesh/BREP objects without mutating the document. **Implemented.**
5. Share the bounded CPU viewport decoder between imported and generated mesh assets, including lazy sidecar loading, cache accounting, and a generated-mesh decoder test. **Implemented.**
6. Add a stale-safe desktop worker completion staging API and an application publication helper that commits feature/provenance history while returning immutable objects to the desktop save queue. **Implemented; the live workbench request/poll UI path remains pending.**
7. Add end-to-end Truck extrusion and Pocket save/reopen tests.
6. Add end-to-end Truck extrusion and Pocket save/reopen tests.

Do not implement mesh-boolean fallback, do not treat display tessellation as
authoritative geometry, and do not couple this contract to an embedded AI model.
