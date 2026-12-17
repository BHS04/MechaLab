# Geometry Asset Lifecycle and Import Transactions

**Status:** Implemented JSON-manifest + content-addressed sidecar storage with schema v10, durable manifest-last save transactions, cross-process writer locks, optimistic stale-writer detection, interrupted-save recovery, and explicit conservative sidecar collection. A native directory/ZIP package and import-parser staging recovery remain future work.

## 1. Identity and representation

A component is an engineering occurrence with a stable MechaLab UUID. A geometry asset is immutable source or derived bytes with separate identity and provenance. Multiple components can reuse equivalent content. Component transforms and assembly bodies are not embedded in mesh objects.

Schema v2 GeometryAsset records identify original source bytes and the canonical triangle-mesh object independently. Schema v3 adds import lineage/source identity, schema v4 adds parent-component hierarchy, schema v5 preserves the original CAD file's complete length-unit contexts, schema v6 stores an optional uniform sRGBA display appearance on each component instance, schema v7 stores reusable definition-local cylindrical descriptors, and schema v8 stores definition-local face-color ranges against the immutable mesh index buffer, schema v9 adds native sketches, and schema v10 adds optional content-addressed native B-rep objects. A display mesh is not editable B-rep geometry or parametric feature history.

## 2. Current storage layout

For a manifest named `Rover.json`, the sidecar store is `Rover.json.assets`:

    Rover.json
    Rover.json.assets/
      transactions/
        <transaction-uuid>.json
      sha256/
        ab/
          <full-sha256>
        6f/
          <full-sha256>

Each object name is derived from the lowercase SHA-256 digest. Imported filenames are provenance metadata only; arbitrary source paths are never persisted. Transaction journals contain only basenames for their temporary manifest and the manifest's original filename; asset paths are always derived from validated SHA-256 digests.

The application currently supports a JSON manifest plus sibling asset directory. It does not yet pack those files into one ZIP or `.mechalab` directory archive.

## 3. Import pipeline implemented

1. The desktop opens a file picker for STEP/STP, IGES/IGS, STL, OBJ, glTF, or GLB.
2. STEP and IGES assembly import uses the opt-in Linux `step-xcaf-native-helper` feature and a separately built Open CASCADE/XCAF helper. The older `step-import` feature remains a flattened geometry-only compatibility route. OBJ/STL/glTF/GLB are available in the default build.
3. The user selects length-unit and up-axis metadata for formats that require explicit choices. The XCAF helper reports STEP/IGES source-file unit contexts separately from the transferred OCCT document unit. Mesh vertices and local placement translations are converted from the transferred document unit to meters exactly once. glTF/GLB use the format's meter/Y-up convention.
4. A background worker parses source data under format-specific resource limits and produces normalized triangle-mesh data in the MechaLab `MLMESH01` payload. For native XCAF imports, reusable definitions, distinct occurrences, parent relationships, names, and local transforms are retained for reconciliation.
5. Original source bytes and each derived mesh are independently identified by SHA-256. Repeated occurrences of one source definition share a geometry asset but keep distinct component UUIDs.
6. The application creates component, GeometryAsset, AssemblyBody, and origin ReferenceFrame records, then submits the reviewed set as one revision-checked application transaction. The native XCAF path preserves uniform definition-level sRGBA appearance and per-face sRGBA surface/generic colors as triangle-index ranges on shared geometry assets. These ranges are stored but are not yet consumed by the desktop viewport renderer. Edge styling, layer overrides, SHUO occurrence overrides, textures/visual materials, and source mates/constraints are not imported.
7. Save acquires source/target writer locks, checks the target manifest fingerprint last observed by the desktop, journals the target object set, publishes and verifies referenced source, display-mesh, and optional native B-rep objects, and commits the manifest last.
8. Load recovers interrupted save journals, then verifies every referenced source, mesh, and optional B-rep object's presence, byte length, and SHA-256 before accepting the project. The loaded manifest fingerprint becomes the next save's optimistic-concurrency token.

A failed parse does not modify the active project. A failed application transaction leaves document records and undo history unchanged. A failed/interrupted save is recovered from its journal on the next open/save: only objects created by a transaction whose previous manifest is still authoritative can be rolled back. Objects orphaned by undo or earlier operations remain harmless until the user explicitly invokes conservative sidecar collection.

## 4. Manifest-last save, recovery, and Save As

The application sends immutable project snapshots and staged asset objects to the save worker. The worker acquires advisory OS writer locks in deterministic order, verifies the target manifest fingerprint against the desktop's last observed version, writes and synchronizes a transaction journal, publishes newly referenced content-addressed objects, verifies them, writes a temporary manifest, then atomically renames and synchronizes the manifest directory. A stale desktop session receives an explicit external-modification conflict; it cannot overwrite a newer manifest merely because the first writer has released its lock.

The journal records the previous and target manifest SHA-256 fingerprints, target object references, the temporary manifest basename, and objects created by the transaction. On recovery, a target fingerprint means the save committed and only journal cleanup is needed; a previous fingerprint means the save did not commit and newly created unreferenced objects can be rolled back; any third fingerprint is treated as an ambiguous conflict and is left untouched. The recovery path never guesses which project version to keep.

Save As locks both source and target projects and streams still-referenced immutable objects from the source sidecar into the new sidecar, verifying the destination object before publication. The source manifest and sidecar remain unchanged. Staged objects that the final target document does not reference are not published.

An explicit collection API performs conservative reachability-based cleanup. It retains all objects referenced by the current manifest or outstanding journals and deletes only unreferenced regular files whose bytes hash to the digest in their filename. Symlinks, temporary files, malformed names, and hash mismatches are never deleted. Sidecar hashing and Save As copying use fixed-size streaming buffers rather than loading complete mesh files into memory.

Loading fails if an object is missing, has a different byte length, is not a regular sidecar file, or fails SHA-256 verification. Source basenames never decide storage paths; an object is never overwritten with different bytes under a claimed digest. The save journal protects manifest/sidecar transactions, not in-flight parser/import-worker state.

## 5. Application command boundary

Import parsing happens outside the synchronous document-command executor. The worker returns an immutable in-memory import result. After validating import options and parser output, the application executes the reviewed import through revision-checked application services.

The batch adds or updates component, asset metadata, rigid body, origin frame, source mappings, and lineage approval as one undoable transaction. Repeated source occurrences have distinct component identity while reusing their definition's content-addressed geometry. Undo removes document references and metadata; it does not immediately delete immutable sidecar objects. If another component still references the same asset record, that record remains.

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

The native XCAF helper runs as a separate process with bounded protocol output and timeout/process-tree cleanup. The source is staged in a private read-only temporary copy and fingerprint-checked before and after execution. This is integrity/lifecycle control, not an OS sandbox against a malicious executable running as the same user. Do not run an untrusted helper binary.

## 7. Schema and migration

Schema v1-v8 are versioned historical/current contracts. V2 adds geometry metadata/references, rigid bodies, body-local reference frames, and joints; v3 adds import lineage; v4 adds component parentage; v5 preserves original CAD-file length-unit contexts; v6 adds optional uniform sRGBA component appearance; v7 adds definition-local cylindrical descriptors; v8 adds definition-local face-color index ranges. Loading v1-v7 migrates sequentially in memory to v8 while preserving existing UUIDs, source hashes, and mesh hashes. The source file is not rewritten until the user saves.

See [PROJECT_SCHEMA_V1.md](PROJECT_SCHEMA_V1.md), [PROJECT_SCHEMA_V2.md](PROJECT_SCHEMA_V2.md), [PROJECT_SCHEMA_V3.md](PROJECT_SCHEMA_V3.md), [PROJECT_SCHEMA_V4.md](PROJECT_SCHEMA_V4.md), [PROJECT_SCHEMA_V5.md](PROJECT_SCHEMA_V5.md), and [PROJECT_SCHEMA_V6.md](PROJECT_SCHEMA_V6.md).


## 8. Native B-rep asset persistence (schema v10)

A geometry asset may reference an optional native B-rep object through the all-or-none metadata fields documented in [PROJECT_SCHEMA_V10.md](PROJECT_SCHEMA_V10.md). The B-rep is stored in the same content-addressed sidecar namespace as source and mesh objects, but it has an independent digest and byte length.

The project layer exposes a lazy B-rep read by geometry asset UUID. It verifies the object before returning bytes. Save, Save As, manifest-last recovery, full project verification, and conservative collection all include the B-rep reference. Missing B-rep metadata is explicit; the project layer never reconstructs a B-rep from a display mesh.

The current OCCT prism preview is still transient until an application feature command creates and references the B-rep asset. Persistent feature intent and deterministic recomputation are specified separately in [PARAMETRIC_FEATURES.md](PARAMETRIC_FEATURES.md).
