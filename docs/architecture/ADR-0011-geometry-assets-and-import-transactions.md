# ADR-0011 — Immutable Geometry Assets and Manifest-Last Import Transactions

**Status:** Implemented on `work/desktop-foundation`, with the expanded recovery/concurrency tests in CI. The geometry asset registry and sidecar transaction design began in schema v2; later schema v3 added import lineage, v4 added parent-component hierarchy, v5 retained original CAD file unit contexts, and v6 added uniform sRGBA component appearance. Content-addressed sidecar persistence, a durable manifest-last save journal, cross-process writer locks, recovery, optimistic manifest fingerprints, digest verification, and conservative orphan collection are implemented. A single-file/native directory archive and destructive import-staging recovery remain separate future decisions.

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
- Save validates staged object digests, acquires cross-process writer locks in deterministic order, and checks the target manifest against the fingerprint last observed by the desktop. A stale session receives an explicit external-modification conflict instead of overwriting newer work.
- A durable transaction journal is written and synchronized before new sidecar objects are published. Each newly created content-addressed object is recorded in the journal; the manifest is written to a unique temporary file, synchronized, renamed atomically as the final commit point, and its parent directory synchronized.
- Recovery under the project lock recognizes a committed target manifest, rolls back objects created by an uncommitted transaction only when the previous manifest is still authoritative, and fails closed if the manifest fingerprint matches neither state. It never guesses which project version to keep.
- Save As locks both source and target projects and copies only source/mesh/snapshot objects referenced by the target document. Unreferenced staged buffers are ignored rather than published.
- Open recovers pending save transactions, validates the manifest, verifies every referenced source/mesh object's byte length and SHA-256, and returns the exact manifest fingerprint for the next optimistic save.
- Explicit sidecar collection marks references from the current manifest and outstanding journals, then removes only unreferenced regular files whose SHA-256 matches the content-addressed filename. Malformed files, symlinks, temporary files, and hash mismatches are retained.

## Consequences and limitations

- A failed import parse or application validation leaves the active project unchanged.
- A failed/interrupted manifest commit may leave extra sidecar objects or a recoverable journal, but the old manifest remains authoritative unless the new manifest was fully committed.
- Undo removes document references but does not immediately delete sidecar objects.
- The current sidecar is not a single .mechalab directory archive or ZIP.
- The journal protects manifest/sidecar save transactions, not temporary parser workspaces or import-worker progress. Parser staging recovery and process-kill/power-loss fault injection remain future work.
- Writer locks are advisory OS file locks; optimistic manifest SHA-256 checks additionally detect a sequential stale-session overwrite even when a previous writer has already released its lock.
- Full process-kill and power-loss crash-injection tests, filesystem-specific guarantees, and sandboxed parsing remain future work.
- The derived display representation is a triangle mesh, not editable B-rep or parametric feature history.

## Rejected alternatives

- Storing large geometry bytes inline in the JSON manifest.
- Persisting arbitrary absolute source paths.
- Treating display meshes as editable B-rep.
- Deleting shared immutable objects immediately on undo.
- Extending schema v1 with speculative optional fields.
- Claiming the in-memory document command session alone rolls back filesystem operations.

## Remaining gates

- Add parser/import-worker staging recovery and process-kill/power-loss crash-injection tests for the save journal.
- Validate advisory lock behaviour and atomic replacement on Windows and supported network filesystems; the current CI exercises Linux/Arch.
- Evaluate a single-file/native directory archive separately after measuring project sizes and Save As/recovery behaviour.
- Decide whether a directory-native package or ZIP container is useful after measuring project size and recovery needs.
- Add parser sandboxing, progress reporting, and cancellation.
