# Native Project Document Schema v10 (historical)

**Status:** Historical schema; superseded by schema v11.  
**Format identifier:** mechalab-project  
**Schema version:** 10  
**Manifest:** UTF-8 JSON with a .json extension.  
**Geometry sidecar:** sibling directory formed by appending .assets to the manifest filename.

Schema v10 adds optional native boundary-representation (B-rep) object references to each GeometryAsset. Existing source snapshots and display meshes remain independent immutable objects. No existing mesh is promoted to a B-rep during migration.

## Geometry asset additions

| Field | Type | Meaning |
|---|---|---|
| brep_sha256 | optional SHA-256 | Content-addressed native B-rep object key |
| brep_byte_length | optional integer | Exact serialized object length |
| brep_format | optional string | Versioned serialization contract; currently occt-brep-v1 |
| brep_kernel_version | optional string | OCCT version/build identifier used to produce the object |

The four fields must either all be present or all be absent. A present object must have a valid lowercase SHA-256 digest, nonzero byte length, supported format identifier, and nonempty kernel version (maximum 128 bytes).

The B-rep object is stored under the same SHA-256 sidecar namespace as source and mesh objects. The manifest stores only its digest and byte length; it does not contain a filesystem path. The display mesh remains separately available for lightweight viewport rendering.

## Load and save behavior

- Save publishes and verifies the source, display mesh, and optional B-rep objects before committing the manifest last.
- Save As copies referenced B-rep objects into the destination sidecar and verifies them independently.
- Project load verifies all referenced B-rep objects, including byte length and SHA-256.
- load_project_geometry_brep lazily loads one B-rep by geometry asset UUID and re-verifies its bytes before returning it.
- Sidecar collection protects B-rep references exactly like source and mesh references.
- Missing B-rep metadata is an explicit GeometryBrepNotFound result. The application must never silently synthesize a solid from a triangle mesh.

## Migration

Schema v9 migrates to v10 by adding four null B-rep metadata fields to every geometry asset. Project, component, geometry asset, body, frame, joint, import-lineage, and sketch identities remain unchanged. Migration is in memory; the source manifest is rewritten only after a successful save.

Schemas v1-v8 continue through their existing sequential migrations and then pass through the v9-to-v10 migration.

## Validation and tests

The project validator rejects partial B-rep metadata, malformed digests, zero-length objects, unsupported serialization identifiers, and invalid kernel version strings. Persistence tests cover sidecar round-trip, lazy reload, missing B-rep behavior, hash tampering, and schema-v9 migration.

This schema stores kernel geometry only. Persistent parametric feature records, dependency references, and deterministic recomputation are a later schema increment; they are specified in PARAMETRIC_FEATURES.md.
