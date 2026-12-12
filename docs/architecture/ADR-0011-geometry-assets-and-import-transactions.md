# ADR-0011 — Immutable Geometry Assets and Manifest-Last Import Transactions

**Status:** Implemented in part: the geometry asset registry and sidecar transaction design began in schema v2; later schema v3 added import lineage, v4 added parent-component hierarchy, and v5 retained original CAD file unit contexts. Content-addressed JSON sidecar, manifest-last save, digest verification, and sequential v1-v4 migrations are implemented. A single-file/native directory archive, persistent recovery journal, writer arbitration, and orphan collection remain future work.

## Context

Schema v1 was a strict JSON manifest with flat component records. It had no asset registry or assembly graph. Geometry import creates external source/derived files, so the in-memory document command session alone cannot make those filesystem writes atomic.

## Decision

1. Keep project, component, geometry asset, rigid-body, reference-frame, and joint IDs distinct and stable.
2. Treat original source bytes and derived representations as immutable, content-addressed assets.
3. Persist metadata and asset hashes in a versioned JSON manifest; never persist absolute workstation paths or CAD-kernel handles.
4. Preserve original source bytes separately from canonical triangle-mesh bytes.
5. Parse and normalize geometry asynchronously; only validated import results reach the application transaction layer.
6. Publish and verify content-addressed objects before atomically replacing the manifest.
7. Make undo remove document references, not immediately delete immutable objects that may be shared.
8. Preserve strict schema v1 and migrate to v2 in memory without regenerating project/component IDs.

## Implemented behavior

- Schema v2 stores geometry asset records/references and assembly bodies, body-local frames, and joints.
- The sibling sidecar uses \`<manifest>.assets/sha256/<prefix>/<digest>\`; imported filenames never choose the object path.
- OBJ/STL/glTF/GLB import is available in the default build. STEP is behind the optional Linux \`step-import\` feature.
- Import parsing runs on a worker. Each imported part is committed as component + asset record + rigid body + origin frame in a revision-checked application batch.
- Save writes/synchronizes assets before atomically replacing and synchronizing the manifest. Save As copies still-referenced sidecar objects from the source project.
- Open validates the manifest and verifies every referenced source/mesh object's byte length and SHA-256 before activating the project.

## Consequences and limitations

- A failed import parse or application validation leaves the active project unchanged.
- A failed manifest commit may leave orphan sidecar objects, but the old manifest remains valid.
- Undo removes document references but does not immediately delete sidecar objects.
- The current sidecar is not a single .mechalab directory archive or ZIP.
- There is no persistent import staging/recovery journal, cross-process writer lock, or automatic orphan-object garbage collection.
- Full power-loss/crash-injection tests and sandboxed parsing remain future work.
- The derived display representation is a triangle mesh, not editable B-rep or parametric feature history.

## Rejected alternatives

- Storing large geometry bytes inline in the JSON manifest.
- Persisting arbitrary absolute source paths.
- Treating display meshes as editable B-rep.
- Deleting shared immutable objects immediately on undo.
- Extending schema v1 with speculative optional fields.
- Claiming the in-memory document command session alone rolls back filesystem operations.

## Remaining gates

- Add a persistent multi-file staging/recovery journal and crash-injection tests.
- Add cross-process writer arbitration.
- Add conservative mark-and-sweep garbage collection after snapshot/manifest reachability tracking.
- Decide whether a directory-native package or ZIP container is useful after measuring project size and recovery needs.
- Add parser sandboxing, progress reporting, and cancellation.
