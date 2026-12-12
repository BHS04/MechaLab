# Native Project Document Schema v5

**Status:** Current schema on the desktop foundation branch.  
**Format identifier:** `mechalab-project`  
**Schema version:** `5`  
**Manifest:** UTF-8 JSON with a `.json` extension.  
**Geometry sidecar:** sibling directory formed by appending `.assets` to the manifest filename.

Schema v5 preserves the original CAD file's length-unit contexts as lineage provenance, independently of any normalized unit used by an importer or CAD kernel.

## 1. Document additions

All schema v4 fields and contracts remain unchanged. Each `ImportLineage` adds:

| Field | Meaning |
|---|---|
| `source_file_length_units` | Array of unit contexts declared by the original interchange file. Each entry contains a non-empty `name` and a positive finite `meters_per_unit` conversion factor. |

Example:

```json
{
  "source_file_length_units": [
    { "name": "INCH", "meters_per_unit": 0.0254 },
    { "name": "MILLIMETER", "meters_per_unit": 0.001 }
  ]
}
```

An empty array means the importer did not report source-file unit contexts. It does not imply that the effective geometry unit was unknown.

The lineage's existing `source_unit` field remains a summary for the original file when the contexts are uniform and recognized by MechaLab. It is `unknown` when the source declares multiple or unsupported contexts. The OCCT transferred document unit used to scale mesh vertices and occurrence translations is distinct: it is recorded by the importer as the effective normalization unit and is not substituted for the original file metadata.

## 2. Validation

- At most 256 source-file unit contexts may be persisted per lineage.
- Each context name must be non-empty and at most 128 UTF-8 bytes.
- Each `meters_per_unit` value must be finite and greater than zero.
- Unknown root and nested fields remain rejected.
- Existing source snapshot hashes, source byte lengths, lineage mappings, component UUIDs, geometry references, and assembly relationships retain the v4 contracts.

## 3. Migration

- V1 migrates sequentially through v2, v3 and v4 to v5.
- V2 migrates through v3 and v4 to v5.
- V3 migrates through v4 to v5.
- V4 migration inserts an empty `source_file_length_units` array into every lineage and updates the schema version to 5.
- Every migration is in memory only. Existing project, component, geometry, body, frame, joint and lineage UUIDs are preserved. The original manifest is rewritten only after a successful save.

## 4. Interchange semantics

For STEP/XCAF, the original file can declare one or more length-unit contexts while OCCT transfers geometry into a document unit. MechaLab retains the file contexts for provenance and uses the transferred document unit for coordinate normalization. Mesh and occurrence transforms are converted to meters exactly once. A multi-unit STEP file is not falsely summarized as one source unit.

The importer does not infer units from bounding-box size. Unsupported or mixed source contexts remain recorded; the importer reports a summary warning when a single `source_unit` value cannot represent them.

See [Geometry Interchange Import Formats](IMPORT_FORMATS.md), [STEP/XCAF Helper Bridge](STEP_XCAF_HELPER_BRIDGE.md), and [Schema v4](PROJECT_SCHEMA_V4.md).
