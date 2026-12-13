# Geometry Asset Lifecycle and Import Transactions

**Status:** Implemented JSON-manifest + content-addressed sidecar store with schema v6, durable manifest-last save journal, cross-process project locks, optimistic stale-writer detection, interrupted-save recovery, and explicit conservative sidecar collection. A native directory/ZIP package and import-parser staging recovery remain future work.

## 1. Identity and representation

A component is an engineering occurrence with a stable MechaLab UUID. A geometry asset is immutable source or derived bytes with separate identity and provenance. Multiple components can reuse equivalent content. Component transforms and assembly bodies are not embedded in mesh objects.

Schema v2 GeometryAsset records identify original source bytes and the canonical triangle-mesh object independently. Schema v3 adds import lineage/source identity, schema v4 adds parent-component hierarchy, schema v5 preserves the original CAD file's complete length-unit contexts, and schema v6 stores a uniform sRGBA display appearance on each component instance. A display mesh is not editable B-rep geometry or parametric feature history.

## 2. Current storage layout

For a manifest named \`Rover.json\`, the sidecar store is \`Rover.json.assets\`:

    Rover.json
    Rover.json.assets/
      sha256/
        ab/
          <full-sha256>
        6f/
          <full-sha256>

Each object name is derived from the lowercase SHA-256 digest. Imported filenames are provenance metadata only; arbitrary source paths are never persisted.

The application currently supports a JSON manifest plus sibling asset directory. It does not yet pack those files into one ZIP or \`.mechalab\` directory archive.

## 3. Import pipeline implemented

1. The desktop opens a file picker for STEP, STL, OBJ, glTF, or GLB.
2. STEP is read only in builds with the optional Open CASCADE \`step-import\` feature. OBJ/STL/glTF/GLB are available in the default build.
3. The user selects length unit and source up axis for STEP/OBJ/STL. glTF/GLB use the format's meter/Y-up convention.
4. A background worker parses source data, applies resource limits, and produces normalized triangle-mesh data in the MechaLab \`MLMESH01\` payload.
5. Original source bytes and each derived mesh are independently hashed with SHA-256.
6. The application creates component, GeometryAsset, AssemblyBody, and origin ReferenceFrame records, then submits the full set as one revision-checked application transaction.
7. Save publishes source and mesh objects and verifies them before committing the JSON manifest.
8. Load verifies every referenced object's presence, byte length, and SHA-256 before accepting the project.

A failed parse does not modify the active project. A failed application transaction leaves document records and undo history unchanged. A failed/interrupted save is recovered from its journal on the next open/save: only objects created by a transaction whose previous manifest is still authoritative can be rolled back. Objects orphaned by undo or earlier operations remain harmless until the user explicitly runs conservative sidecar collection.

## 4. Manifest-last save and Save As

The application sends immutable project snapshots and staged asset objects to the save worker. The worker acquires advisory OS writer locks in deterministic order, verifies the target manifest fingerprint against the desktop's last observed version, writes and synchronizes a transaction journal, publishes newly referenced content-addressed objects, verifies them, writes a temporary manifest, then atomically renames and synchronizes the manifest directory. A stale desktop session receives an explicit external-modification conflict; it cannot overwrite a newer manifest merely because the first writer has released its lock.

The journal records the previous and target manifest SHA-256 fingerprints, target object references, and objects created by the transaction. On recovery, a target fingerprint means the save committed and only journal cleanup is needed; a previous fingerprint means the save did not commit and newly created unreferenced objects can be rolled back; any third fingerprint is treated as an ambiguous conflict and is left untouched. Save As locks both source and target projects and streams still-referenced immutable objects into the new sidecar, verifying the destination before publication. The source manifest and sidecar remain unchanged.

An explicit collection API performs conservative reachability-based cleanup. It retains all objects referenced by the current manifest or outstanding journals and deletes only unreferenced regular files whose bytes hash to the digest in their filename. Symlinks, temporary files, malformed names, and hash mismatches are never deleted.

Loading fails if an object is missing, has a different byte length, is not a regular sidecar file, or fails SHA-256 verification. Source basenames never decide storage paths; an object is never overwritten with different bytes under a claimed digest. The journal protects save transactions, not in-flight parser/import-worker state.

## 5. Application command boundary

Import parsing happens outside the synchronous document-command executor. The worker returns an immutable in-memory import result. After validating import options and parser output, the application executes one aggregate ImportGeometry command per imported part inside a single revision-checked batch.

The batch adds component, asset metadata, rigid body, and origin frame as one undo step. Undo removes the document references and metadata; it does not immediately delete immutable sidecar objects. If another component still references the same asset record, that record remains.

The application also has revision-checked commands for adding/removing rigid bodies, reference frames, and joints, and changing the grounded body. Removing a body or frame while dependent frames/joints remain is rejected.

## 6. Recovery and security boundaries

Implemented:
- SHA-256 verification for source and derived mesh objects, using fixed-size streaming reads for sidecar verification and collection.
- Digest-derived object paths; the manifest carries no arbitrary filesystem path.
- Per-object temporary file, sync, rename, and durable journal update before manifest publication.
- Manifest temporary sibling, sync, atomic rename, and parent-directory sync where supported.
- Exclusive advisory project writer locks and optimistic manifest-fingerprint checks for separate desktop sessions.
- Recovery for committed and interrupted manifest-last save transactions; conflicts fail closed.
- Explicit conservative mark-and-sweep sidecar collection.
- Save As locks source and destination and streams required sidecar objects into an independent store.
- Sequential v1-to-v6 in-memory migration with strict legacy field validation.
- glTF external resource traversal/absolute/URL/symlink escape checks.

Not yet implemented:
- Persistent parser/import-worker staging and progress recovery journal.
- ZIP/native directory package.
- Sandboxed importer process with OS-enforced CPU/memory/time quotas.
- Full process-kill and power-loss fault-injection tests on all supported filesystems.
- Windows/network-filesystem validation of advisory locks and atomic manifest replacement.

## 7. Schema and migration

Schema v1-v5 remain unchanged as historical contracts. V2 adds geometry metadata/references, rigid bodies, body-local reference frames, and joints; v3 adds import lineage; v4 adds component parentage; v5 preserves original CAD-file length-unit contexts; v6 adds optional uniform sRGBA component appearance. Loading v1-v5 migrates sequentially in memory to v6 while preserving existing UUIDs. The source file is not rewritten until the user saves.

See [PROJECT_SCHEMA_V1.md](PROJECT_SCHEMA_V1.md), [PROJECT_SCHEMA_V2.md](PROJECT_SCHEMA_V2.md), [PROJECT_SCHEMA_V3.md](PROJECT_SCHEMA_V3.md), [PROJECT_SCHEMA_V4.md](PROJECT_SCHEMA_V4.md), [PROJECT_SCHEMA_V5.md](PROJECT_SCHEMA_V5.md), and [IMPORT_FORMATS.md](IMPORT_FORMATS.md).
