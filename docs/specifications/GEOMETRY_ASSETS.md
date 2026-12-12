# Geometry Asset Lifecycle and Import Transactions

**Status:** Implemented initial JSON-manifest + sidecar asset store. A native directory/ZIP package and full recovery journal remain future work.

## 1. Identity and representation

A component is an engineering occurrence with a stable MechaLab UUID. A geometry asset is immutable source or derived bytes with separate identity and provenance. Multiple components can reuse equivalent content. Component transforms and assembly bodies are not embedded in mesh objects.

V2 GeometryAsset records identify original source bytes and the canonical triangle-mesh object independently. Schema v3 adds import lineage/source identity, schema v4 adds parent-component hierarchy, and schema v5 preserves the original CAD file's complete length-unit contexts. A display mesh is not editable B-rep geometry or parametric feature history.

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

A failed parse does not modify the active project. A failed application transaction leaves document records and undo history unchanged. Published sidecar objects can remain unreferenced if the manifest commit fails or if the user later undoes an import; they are harmless but not automatically collected yet.

## 4. Manifest-last save and Save As

The application sends immutable project snapshots and staged asset objects to the save worker. Content-addressed files are synchronized before the manifest is atomically renamed into place. The containing directory is synchronized where the platform supports it.

Save As copies still-referenced immutable objects from the original project's sidecar into the new sidecar before committing the destination manifest. The original manifest and sidecar remain unchanged.

Loading fails if an object is missing, has a different byte length, or fails SHA-256 verification. Source basenames never decide storage paths; an object is never overwritten with different bytes under a claimed digest.

## 5. Application command boundary

Import parsing happens outside the synchronous document-command executor. The worker returns an immutable in-memory import result. After validating import options and parser output, the application executes one aggregate ImportGeometry command per imported part inside a single revision-checked batch.

The batch adds component, asset metadata, rigid body, and origin frame as one undo step. Undo removes the document references and metadata; it does not immediately delete immutable sidecar objects. If another component still references the same asset record, that record remains.

The application also has revision-checked commands for adding/removing rigid bodies, reference frames, and joints, and changing the grounded body. Removing a body or frame while dependent frames/joints remain is rejected.

## 6. Recovery and security boundaries

Implemented:
- SHA-256 verification for source and derived mesh objects.
- Digest-derived object paths; the manifest carries no arbitrary filesystem path.
- Per-object temporary file, sync, and rename before manifest publication.
- Manifest temporary sibling, sync, atomic rename, and parent-directory sync where supported.
- V1-to-v2 read-only migration with strict legacy field validation.
- glTF external resource traversal/absolute/URL/symlink escape checks.

Not yet implemented:
- Persistent multi-file import staging journal.
- Automatic orphan-object garbage collection.
- Cross-process writer arbitration or project lock.
- ZIP/native directory package.
- Sandboxed importer process with explicit CPU/memory/time quotas.
- Full crash-injection and power-loss tests.

## 7. Schema and migration

Schema v1 and v2 remain unchanged as historical contracts. V2 adds geometry metadata/references, rigid bodies, body-local reference frames, and joints; v3 adds import lineage; v4 adds component parentage; v5 preserves original CAD-file length-unit contexts. Loading v1-v4 migrates sequentially in memory to v5 while preserving existing UUIDs. The source file is not rewritten until the user saves.

See [PROJECT_SCHEMA_V1.md](PROJECT_SCHEMA_V1.md), [PROJECT_SCHEMA_V2.md](PROJECT_SCHEMA_V2.md), [PROJECT_SCHEMA_V3.md](PROJECT_SCHEMA_V3.md), [PROJECT_SCHEMA_V4.md](PROJECT_SCHEMA_V4.md), [PROJECT_SCHEMA_V5.md](PROJECT_SCHEMA_V5.md), and [IMPORT_FORMATS.md](IMPORT_FORMATS.md).
