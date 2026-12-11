# Native Project Document Schema v3

**Status:** Implemented on `work/step-xcaf-helper`; CI validation of the hierarchy-persistence increment is in progress.  
**Format identifier:** `mechalab-project`  
**Schema version:** `3`  
**Manifest:** UTF-8 JSON with a `.json` extension.  
**Sidecar:** sibling directory formed by appending `.assets` to the manifest filename.

Schema v3 adds persistent CAD source-structure provenance while preserving the established engineering component/body graph. It is a deliberate additive migration from schema v2. Schema v1 and v2 files migrate in memory; the original manifest is not rewritten until a successful save.

See [PROJECT_SCHEMA_V2.md](PROJECT_SCHEMA_V2.md) for the historical body/frame/joint and geometry-asset contract, and [ADR-0014](../architecture/ADR-0014-persisted-cad-import-hierarchy.md) for the hierarchy decision.

## 1. Top-level document

Schema v3 retains all schema-v2 fields and adds:

- `cad_imports: CadImport[]` — source CAD documents and their definition/occurrence graphs.

The existing top-level collections remain:

- `components`
- `geometry_assets`
- `bodies`
- `reference_frames`
- `joints`

All persistent UUIDs remain globally unique within the project. Source definition and occurrence IDs are strings scoped to one CAD import; they are not project UUIDs.

Unknown fields are rejected. Collection defaults are applied only where the versioned migration contract explicitly allows them.

## 2. Component source provenance

A component retains the existing fields and adds nullable `source_occurrence`:

```json
{
  "cad_import_id": "persistent CAD import UUID",
  "occurrence_source_id": "source occurrence ID within that import"
}
```

The link is optional. A component without CAD provenance stores `null`.

**Transform rule:** `Component.transform` remains a project-world transform. The CAD graph stores source-local-to-parent transforms independently. On import, MechaLab composes the root-to-leaf chain and stores the resulting world pose on a mapped component. The mesh remains in definition-local coordinates; placement is not baked into the mesh.

A source occurrence can be linked to at most one engineering component. A linked component must be a `part`, must reference a geometry asset, and that asset's mesh SHA-256 must match the source definition's `geometry_sha256`.

Component transform edits after import do not rewrite the source CAD occurrence data. The original source placement remains available as provenance.

## 3. CAD import record

Each `CadImport` stores:

| Field | Meaning |
|---|---|
| `id` | Persistent project UUID for this imported source record. |
| `source_file_name` | Safe basename for display/provenance; no absolute path. |
| `source_format` | Source interchange format, currently STEP for hierarchy-aware imports. |
| `source_sha256` | SHA-256 of the exact original source bytes. |
| `source_byte_length` | Exact source length in bytes. |
| `source_unit` | Source/document length unit when known. |
| `source_up_axis` | Source up-axis conversion setting. |
| `importer`, `importer_version` | Adapter identity and version. |
| `warnings` | Import diagnostics and fidelity limitations. |
| `definitions` | Reusable source part/subassembly definitions. |
| `occurrences` | Distinct placed uses of those definitions. |

The source bytes are stored as an immutable sidecar object at `sha256/<first-two-hex>/<full-lowercase-sha256>`. They are verified on load and copied on Save As. The manifest is still published last.

## 4. CAD definitions

Each `CadDefinition` contains:

- `source_id`: non-empty unique source identifier within the CAD import.
- `name`: source display name or explicit fallback label.
- `kind`: `part` or `assembly`.
- `geometry_sha256`: optional digest of the normalized, definition-local triangle mesh emitted for this part definition.

Assembly definitions do not carry direct geometry hashes in this first schema-v3 contract. A part definition may have no geometry hash when the importer could not produce a usable mesh; an occurrence of such a part cannot be committed as a component until geometry is available.

Repeated occurrences of the same definition retain the same definition ID and geometry digest while maintaining distinct occurrence IDs.

## 5. CAD occurrences

Each `CadOccurrence` contains:

- `source_id`: unique within the import; repeated placements have distinct IDs.
- `definition_id`: exact reference to one CAD definition.
- `parent_occurrence_id`: parent occurrence ID or `null` for a root.
- `name`: source instance name or explicit fallback label.
- `transform_local_to_parent`: original source-local-to-parent transform. A root transform is relative to project world.

Occurrence transforms are finite, normalized rigid transforms in meters and the project right-handed +Z-up coordinate convention. Scale must be exactly unit scale within the project validator's tolerance. Non-rigid scale/shear is rejected; it is never approximated or silently discarded.

Every parent must exist and must refer to an assembly definition. Part occurrences cannot contain children. Self-parenting, duplicate IDs, dangling references, and cycles are rejected.

The schema stores the source definition/occurrence tree, not a native editable parent-child component hierarchy. The current renderer and engineering workbench continue to use the existing flat component/body model.

## 6. Import application rules

The reconciliation application service:

1. Revalidates the import source digest, each canonical mesh payload, the source occurrence graph, and the reviewed project snapshot.
2. Creates one `CadImport` for a hierarchy-aware source.
3. Persists every source definition and occurrence, including assembly-only nodes.
4. Allows a part occurrence to be explicitly added or mapped to an existing component, including when nested.
5. Composes its root-to-leaf local transform chain into the component's world-space transform.
6. Links the component to the exact source occurrence.
7. Creates a rigid body and origin frame only for a newly added geometry part. Assembly-only source nodes never become fake rigid bodies.
8. Stages source and mesh sidecar objects and commits the records through one revision-checked, undoable document transaction.

No source mates or kinematic joints are inferred. Missing geometry, invalid source hierarchy, non-rigid placement, stale preview, or invalid user mapping rejects the entire transaction.

## 7. Migration

- **v1 → v3:** preserves project and component UUIDs; adds null geometry and source-occurrence links; creates empty geometry, body, frame, joint, and CAD import collections.
- **v2 → v3:** preserves all existing schema-v2 records and UUIDs; adds null component source-occurrence links and an empty CAD import registry.
- **v3 → v3:** strict deserialization and validation.

Migration occurs in memory. The original v1/v2 file remains byte-for-byte unchanged until a successful save publishes a v3 manifest. A failed migration, validation, or save does not replace the previous manifest.

## 8. Validation and persistence

The project validator checks:

- global UUID uniqueness for projects, components, assets, bodies, frames, joints, and CAD imports;
- source and mesh SHA-256 syntax, metadata, and object byte lengths;
- unique, non-empty definition and occurrence IDs within each import;
- definition kind/geometry consistency;
- valid definition and parent references, assembly-only parents, no part children, no self-parent, and no hierarchy cycles;
- finite normalized transforms and unit CAD occurrence scale;
- valid component-to-CAD-import and component-to-occurrence links;
- part component kind and exact linked geometry hash agreement;
- at most one component link per source occurrence.

Persisted CAD provenance is resource-bounded by the project validator: at most 4,096 CAD imports, 100,000 definitions per import, 1,000,000 occurrences per import, and 512 occurrence levels. These limits are applied before the hierarchy is exposed to the desktop tree browser. Occurrence-depth validation is iterative, memoized, and independent of record ordering.

Load verifies all geometry source/mesh objects and every CAD source object. Save and Save As publish or copy required immutable objects before replacing the manifest. Orphan sidecar objects are not automatically collected in this increment. The desktop project panel provides a read-only source CAD tree, expands nested assemblies, and selects engineering components through their source-occurrence links.

## 9. Explicit limitations

Schema v3 preserves the STEP source hierarchy and occurrence placements as provenance. It does not yet provide:

- native editable component/subassembly parent-child records;
- source CAD mates, constraints, or motion drivers;
- face/instance color channels in the current mesh asset format;
- exact B-rep or parametric feature history;
- a persistent import staging journal, crash recovery, or cross-process writer lock;
- conservative sidecar orphan garbage collection.

The STEP XCAF helper's fixture acceptance status and exact source-unit limitations are documented in [STEP_XCAF_HELPER_BRIDGE.md](STEP_XCAF_HELPER_BRIDGE.md).
