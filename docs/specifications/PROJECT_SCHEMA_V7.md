# Native Project Document Schema v7

**Status:** Current schema on the desktop foundation branch.  
**Format identifier:** `mechalab-project`  
**Schema version:** `7`  
**Manifest:** UTF-8 JSON with a `.json` extension.  
**Geometry sidecar:** sibling directory formed by appending `.assets` to the manifest filename.

Schema v7 retains the schema-v6 component appearance contract and adds optional analytic cylindrical-surface metadata to each reusable `GeometryAsset`. The metadata is definition-local and stored beside the immutable mesh reference, not on each placed component occurrence.

## 1. Geometry asset addition

Each `GeometryAsset` adds:

| Field | Meaning |
|---|---|
| `cylindrical_features` | Zero or more validated analytic cylindrical-surface descriptors extracted from the source geometry. Missing fields in a v7-compatible in-memory object deserialize as an empty array. |

Each feature contains:

| Field | Type | Meaning |
|---|---|---|
| `source_id` | string | Adapter-provided identity within this geometry definition, such as an OCCT face label. It is not guaranteed stable across source-file revisions. |
| `axis_origin_m` | 3 finite numbers | Point on the cylinder axis in definition-local coordinates, meters. |
| `axis_direction` | 3 finite numbers | Unit-length axis direction in definition-local coordinates. |
| `radius_m` | positive finite number | Cylinder radius, meters. |
| `axial_extent_m` | 2 finite numbers | Ordered lower/upper axial parameters, meters, relative to the descriptor's axis origin and direction. |

Example:

```json
{
  "cylindrical_features": [
    {
      "source_id": "face:17",
      "axis_origin_m": [0.0, 0.0, 0.012],
      "axis_direction": [0.0, 0.0, 1.0],
      "radius_m": 0.004,
      "axial_extent_m": [0.0, 0.024]
    }
  ]
}
```

The feature array belongs to the geometry asset because the descriptors are measured in reusable definition-local coordinates. Multiple component occurrences that reference the same geometry asset therefore share one copy of the analytic metadata; their component transforms determine where that geometry sits in the assembly.

The data is analytic geometry metadata, not a physical material, editable B-rep, parametric feature history, or kinematic constraint. A cylinder may describe a bore, shaft surface, roller, or unrelated curved wall. MechaLab must not infer a revolute/cylindrical joint or mating intent from this descriptor alone.

## 2. Validation

For each geometry asset:

- `cylindrical_features` must be an array with at most 4096 entries.
- `source_id` must be non-empty, at most 4096 UTF-8 bytes, and unique within the asset.
- Axis origin, direction, radius, and both axial extent values must be finite.
- The axis direction must have unit length within a tolerance of (10^{-6}).
- Radius must be greater than zero.
- The lower axial extent must be strictly less than the upper extent.
- Unknown feature fields remain rejected.
- These descriptors are stored in the JSON manifest; they do not change mesh bytes or the mesh SHA-256.

The descriptors are normalized to meters by the import adapter before they reach the application service. STEP/IGES source-file unit contexts remain separate provenance metadata. The OCCT transferred document unit is applied exactly once to the analytic values, just as it is for mesh vertices and occurrence translations.

## 3. Migration

- V1 migrates sequentially through v2, v3, v4, v5, v6 and v7.
- V2 migrates through v3, v4, v5, v6 and v7.
- V3 migrates through v4, v5, v6 and v7.
- V4 migrates through v5, v6 and v7.
- V5 migrates through v6 and v7.
- V6 migration adds an empty `cylindrical_features` array to every geometry asset and updates the schema version to 7.
- A schema-v6 asset that already contains the schema-v7 field is rejected rather than silently accepting data that is not legal in that schema version.
- Migration is in memory only. Existing project, component, geometry asset, body, frame, joint and lineage UUIDs are preserved. The original manifest is rewritten only after a successful save.

## 4. Interchange semantics

The optional native OCCT/XCAF STEP and IGES helper extracts analytic cylindrical surfaces from definition-local B-rep faces and emits their axis, radius and axial extent in the protocol manifest. The Rust adapter converts those values to SI meters and attaches them to the matching `ImportedDefinition`. The reconciliation service transfers the descriptors to the resulting `GeometryAsset`.

Only the geometric surface parameters are currently retained. The import does not determine whether a cylinder is an internal bore or external shaft, does not infer clearances or fasteners, and does not create joints. Future application queries may transform these local descriptors through nested component placements and rank possible interfaces; every such result must remain a reviewable candidate rather than an automatic assembly constraint.

See [Analytic Geometry Queries](ANALYTIC_GEOMETRY_QUERIES.md), [Schema v6](PROJECT_SCHEMA_V6.md), [Geometry Interchange Import Formats](IMPORT_FORMATS.md), [STEP/XCAF Helper Bridge](STEP_XCAF_HELPER_BRIDGE.md), and [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md).
