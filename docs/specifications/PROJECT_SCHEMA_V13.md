# Native Project Document Schema v13

**Status:** Current schema on `work/cad-pocket-feature`.  
**Format identifier:** `mechalab-project`  
**Schema version:** 13  
**Manifest:** UTF-8 JSON. Geometry objects remain in the sibling `.assets` sidecar.

Schema v13 formalizes Pocket as a supported operation in the existing persistent
parametric feature record. It does not add a second feature collection or duplicate
the sketch/profile identity model.

## Feature operation

The `ExtrudeFeature.operation` field supports:

- `"new_solid"`: create a new solid from the sketch profile.
- `{"pocket":{"target_feature_id":"<uuid>"}}`: subtract the sketch-normal cutter
  volume from the result of the referenced upstream feature.

Pocket target references use stable feature UUIDs, not native kernel handles or
geometry asset array positions. The project validator rejects missing targets,
self-references, and dependency cycles. The source sketch and target feature remain
unchanged; a successful recompute publishes a new immutable result asset.

## Migration

- Schema v12 migrates to v13 by validating that existing feature operations are
  `new_solid` and advancing the schema version.
- All project, sketch, feature, component, and geometry asset identities are preserved.
- Schemas v1-v11 continue through their existing sequential migrations and then
  through v12-to-v13 migration.

A schema-v12 manifest containing an unknown feature operation or unknown project
field is rejected rather than reinterpreted.

## Compatibility and limitations

A reader that supports schema v12 but not v13 must not attempt to edit a v13 project.
The display mesh remains the lightweight viewport representation; Pocket evaluation
requires a compatible exact geometry backend with Boolean Difference capability.
Truck Boolean operations are optional at build time and may reject tangent or
coincident face intersections. Such failures must remain explicit and preserve the
last valid feature result.
