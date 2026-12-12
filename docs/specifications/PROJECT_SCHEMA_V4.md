# Native Project Document Schema v4

**Status:** Historical schema; migrated in memory to schema v5.  
**Format identifier:** `mechalab-project`  
**Schema version:** `4`  
**Manifest:** UTF-8 JSON with a `.json` extension.  
**Geometry sidecar:** sibling directory formed by appending `.assets` to the manifest filename.

Schema v4 adds persisted parent-component relationships to the v3 document. All v3 fields and validation rules remain unchanged.

## 1. Document additions

The `components` record adds:

| Field | Meaning |
|---|---|
| `parent_component_id` | Optional UUID of the immediate parent component. `null` denotes a project-space root. |

The component transform is local to its immediate parent when this field is present. A root component transform is relative to project space. Parent references must resolve to an existing component; self-parenting and cycles are invalid. The project document may contain multiple roots.

## 2. Migration

- V1 migrates through v2 and v3 before v4.
- V2 migrates through v3 before v4.
- V3 migration inserts `parent_component_id: null` for every component, preserving all existing UUIDs, transforms, geometry assets, bodies, frames, joints, and import lineage records.
- Migration is in memory only. The original source manifest is not rewritten until a successful save.

## 3. Limitations

Schema v4 does not persist the source file's complete set of length-unit contexts separately from the effective source-unit summary. That provenance field is added in schema v5.

See [Schema v5](PROJECT_SCHEMA_V5.md) for the current project contract.
