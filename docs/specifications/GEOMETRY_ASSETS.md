# Geometry Asset Lifecycle and Import Transactions

**Status:** Architecture contract for the next native package generation. Not implemented by schema v1.

## 1. Why this is separate from component identity

A component is an engineering occurrence with a stable MechaLab UUID. A geometry asset is an immutable byte representation with its own identity and provenance. They must not be conflated:

- One component may reference a source CAD file, a kernel-neutral representation, a render mesh, and a simplified collision mesh.
- Multiple components may reuse the same immutable geometry asset.
- A geometry-kernel handle, triangle-buffer address, cache filename, or original absolute path is never a persistent identity.
- A render mesh is not automatically editable B-rep geometry or a suitable collision model.

Schema v1 has no geometry references or asset registry. Do not add unrecognized fields to v1 JSON or change its validation behavior.

## 2. Proposed project package

When the schema migration and multi-file recovery design are approved, introduce a directory-based native package with a manifest as the commit point. Proposed layout:

    Rover.mechalab/
      manifest.json
      assets/
        objects/
          sha256/
            ab/
              <full-sha256>.<format>
      cache/
        tessellation/
      staging/
      recovery/

The manifest contains project/schema metadata, component and assembly records, and a registry mapping stable asset UUIDs to immutable objects. It stores relative object keys only. The package must be relocatable; no absolute host paths are persisted.

A ZIP/container representation is a later packaging choice. The initial package directory must be inspectable and recoverable without a running database server.

## 3. Asset record contract

Each persistent asset record should include:

- Stable asset UUID, distinct from component/body IDs.
- Role: original source, canonical geometry, render mesh, collision mesh, or material/texture.
- Content digest: SHA-256, lowercase hexadecimal, 64 characters.
- Byte length and media type.
- Detected format and source filename as display/provenance metadata only.
- Source unit declaration and canonical conversion to meters where applicable.
- Source handedness/up axis and explicit source-to-project transform.
- Importer identity/version, kernel adapter/version, and conversion settings.
- Warnings and validation outcome.
- Optional parent/source asset ID for derived representations.

The content-addressed object key is derived from the digest, not supplied by untrusted input. Asset IDs express project-level references; digests express immutable byte identity. Re-importing identical bytes can reuse an object while retaining separate provenance records where required.

Unknown units must remain unknown until the user chooses a unit or confirms format metadata. Bounding-box size heuristics must never silently decide millimeters versus meters.

## 4. Import pipeline

Import should be a two-phase operation coordinated by an asset service:

1. **Prepare:** Open the user-selected file read-only, enforce size/resource limits, stream bytes to a private staging area, and compute the content digest. The extension is advisory; inspect content signatures before selecting a parser.
2. **Parse:** Run the format adapter on a worker, not the UI thread. Produce structured diagnostics and explicit unsupported-entity warnings. Cancellation and resource limits must be observable.
3. **Normalize:** Obtain source units and coordinate metadata. Ask the user when they are absent or ambiguous. Convert into MechaLab's SI, right-handed, +Z-up convention and record the exact conversion.
4. **Build representations:** Preserve the original source as an immutable object. Produce canonical kernel-neutral geometry only when a validated representation exists. Produce render/collision meshes as separately typed derived assets; caches are disposable and reproducible.
5. **Validate:** Verify output hashes, lengths, media types, asset IDs, component references, and importer provenance. No manifest reference may point to a missing or unverified object.
6. **Stage commit:** Write immutable objects under a transaction-specific staging directory and synchronize their contents.
7. **Publish objects:** Atomically move each content-addressed object into the package object store. Existing identical objects are reused after hash verification.
8. **Commit manifest last:** Write and synchronize a complete new manifest, then atomically replace the prior manifest. This is the logical package commit point. The previous manifest remains usable until this step succeeds.
9. **Finalize:** Return a receipt and publish change notifications. Failed imports preserve the active document and old manifest.

This ordering prefers harmless orphan objects over a manifest that references absent files. Recovery/garbage collection must be a separate, conservative operation.

## 5. Application command boundary

File parsing is not a document command and must not run inside the synchronous command executor.

The intended flow is:

- PrepareGeometryImport is an asynchronous application operation that returns a validated, immutable StagedGeometryImport value with a transaction ID and asset metadata.
- User confirmation creates a revision-checked ImportGeometry application request.
- The future transaction coordinator validates a candidate document and coordinates the asset-store participant with the manifest commit.
- The commit receipt identifies affected component and asset IDs and the new document revision.
- Undo removes the document reference, but does not immediately delete content-addressed objects. Assets may be shared by multiple components, older snapshots, undo history, or another saved manifest.
- A later mark-and-sweep collector deletes only objects proven unreachable from every retained manifest/snapshot and after an explicit safety grace period.

The current DocumentSession only atomically mutates and validates the in-memory ProjectDocument. It cannot roll back filesystem operations. Do not implement import by writing files first and then pretending execute_batch makes the combined operation atomic.

## 6. Failure, recovery, and security requirements

- Resolve every object key under the package root; reject traversal, absolute paths, symlinks, and path escape.
- Verify the digest when an object is first read or imported into the package.
- Never overwrite an immutable object with different bytes.
- Keep staging isolated per transaction and clean abandoned staging only after recovery checks.
- If object publication succeeds but manifest commit fails, the old project remains valid; orphan objects are safe to collect later.
- If manifest commit succeeds, all referenced objects must already be durable and available.
- Use atomic manifest replacement, file and parent-directory synchronization, and a recovery record for operations where the platform requires it.
- Define locking or writer arbitration before multiple processes can write the same package.
- Keep import adapters behind explicit format/capability boundaries and resource limits.

## 7. Schema/version plan

Schema v1 remains a single JSON file and remains immutable. The package manifest is a later schema generation, not a reinterpretation of v1.

The migration must be explicit and deterministic:

1. Load and validate the complete v1 document read-only.
2. Create a new package in a sibling staging directory.
3. Translate v1 project/component identity and transforms without regenerating UUIDs.
4. Validate the new manifest and all asset references.
5. Synchronize package files and publish the package directory.
6. Preserve the original .json file as a backup until the user accepts the migration.

A failed migration must leave the v1 source untouched. No geometry asset is fabricated for a v1 placeholder or part record.

## 8. Not yet implemented

This document does not claim a .mechalab package, STEP/IGES/STL importer, geometry kernel, asset registry, garbage collector, manifest transaction coordinator, or schema migration exists. Those are separate implementation gates.
