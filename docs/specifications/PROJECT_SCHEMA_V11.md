# Native Project Document Schema v11

**Status:** Historical schema; superseded by [Project Schema v12](PROJECT_SCHEMA_V12.md).  
**Format identifier:** mechalab-project  
**Schema version:** 11  
**Manifest:** UTF-8 JSON. Geometry objects remain in the sibling .assets sidecar.

Schema v11 adds persistent extrusion design-intent records to the schema-v10 project format. It does not synthesize feature history for imported geometry or for legacy solids.

## Project field

extrude_features is a required array of ExtrudeFeature records. Schema v10 migration adds an empty array and preserves all existing project, sketch, component, and geometry-asset identities. A schema-v11 manifest that omits the field is rejected.

## ExtrudeFeature fields

| Field | Meaning |
|---|---|
| id, name | Stable project-wide feature identity and display name |
| source_sketch_id | Required source sketch UUID |
| source_reference_frame_id | Captured optional sketch frame dependency |
| profile_entity_ids | Stable selected sketch entity UUIDs |
| profile_signature_sha256 | Digest identifying the selected profile topology contract |
| distance_m | Positive extrusion distance in SI metres |
| direction | Currently sketch_normal_positive |
| operation | Currently new_solid |
| state | needs_recompute, up_to_date, stale, or failed |
| result_geometry_asset_id | Optional last successfully generated geometry asset UUID |
| input_fingerprint_sha256 | Optional digest of the exact evaluated inputs |
| evaluator_version | Optional bounded evaluator contract/version identifier |
| last_error | Optional bounded diagnostic retained on failure |

The first evaluator supports one-sided, positive sketch-normal, new-solid extrusion. Additional direction and operation semantics require explicit schema/API changes rather than reinterpretation of existing values.

## Validation

- Feature IDs share the project-wide UUID namespace.
- The source sketch must exist; its captured reference-frame ID must match the sketch.
- At least three unique profile entity IDs must be stored. For non-failed features they must resolve to non-construction boundary entities; failed features may retain missing selections with a diagnostic so the user can repair the profile.
- Profile signature and optional input fingerprint must be lowercase SHA-256 digests.
- Distance must be finite, positive, and within the project coordinate bound.
- A result geometry asset, when present, must exist in the manifest.
- Up-to-date features require a result asset, input fingerprint, and evaluator version.
- Failed features require a diagnostic. A previous result asset may remain referenced while stale/failed so the last valid solid is not discarded. Missing profile entities are permitted only while Failed.
- Feature and sketch edits use application commands; a sketch referenced by a feature cannot be removed.

## Migration

Schema v10 migrates to v11 by adding an empty extrude_features array and updating schema_version. Schema v9 and earlier continue through their existing sequential migrations, including v9-to-v10 BREP metadata migration, before v10-to-v11 migration.

## Deliberate limitations

This schema increment stores feature intent and references. It does not yet provide deterministic dependency scheduling, automatic recomputation, atomic result publication, or analytic arc/circle extrusion. Those remain subsequent implementation gates in PARAMETRIC_FEATURES.md.
