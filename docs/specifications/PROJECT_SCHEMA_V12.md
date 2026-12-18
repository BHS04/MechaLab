# Native Project Document Schema v12

**Status:** Historical schema; superseded by [PROJECT_SCHEMA_V13.md](PROJECT_SCHEMA_V13.md).  
**Format identifier:** `mechalab-project`  
**Schema version:** 12  
**Manifest:** UTF-8 JSON. Geometry objects remain in the sibling `.assets` sidecar.

Schema v12 adds the native B-rep backend identifier to each geometry asset. This removes the previous assumption that all serialized native shapes use OCCT while preserving the existing content-addressed asset lifecycle.

## GeometryAsset native shape metadata

| Field | Meaning |
|---|---|
| `brep_sha256` | SHA-256 digest of immutable native B-rep bytes |
| `brep_byte_length` | Exact byte length of those bytes |
| `brep_kernel_id` | Stable backend identity, such as `occt` or `truck` |
| `brep_format` | Versioned backend serialization contract, such as `occt-brep-v1` |
| `brep_kernel_version` | Kernel build/version that produced the payload |

The five fields are either all absent (mesh-only asset) or all present. Backend IDs and format identifiers are lowercase stable identifiers. The project layer validates metadata shape and hashes but does not parse or reinterpret backend bytes.

The old `occt-brep-v1` format is retained exactly. It migrates to `brep_kernel_id: "occt"`; its payload is not converted or relabelled. New adapters must use their own versioned format identifier and backend ID.

## Display mesh and native shape are separate

The display mesh remains the lightweight render/interchange representation. The native B-rep is the authoritative geometry payload for exact operations supported by its owning backend. Either may be missing only where the surrounding asset contract allows it; a persistent native shape is never inferred from a display mesh. Display meshes may be regenerated at different levels of detail without changing the native shape identity.

## Migration

- Schema v11 migrates to v12 by adding `brep_kernel_id` to each geometry asset.
- Existing `occt-brep-v1` payloads are assigned backend ID `occt`.
- Assets without native B-rep metadata receive a null backend ID.
- All existing asset IDs, object digests, byte lengths, sketches, extrusion feature records, and source provenance are preserved.
- Schema v9 and earlier continue through their existing sequential migrations before schema v12 migration.

A schema-v12 manifest with incomplete native-shape metadata or an unknown backend/format identifier is rejected.

## Deliberate limitations

Schema v12 records backend identity but does not force-load a CAD kernel when opening a project. The application can display its cached mesh without the originating backend. Exact editing/recompute requires a compatible backend and serializer. Backend conversion is explicit and must never mutate the original asset in place.
