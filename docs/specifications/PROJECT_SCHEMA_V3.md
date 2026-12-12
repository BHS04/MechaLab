# Native Project Document Schema v3

**Status:** Historical schema; migrated in memory through v4 to current schema v5.  
**Format identifier:** `mechalab-project`  
**Schema version:** `3`  
**Manifest:** UTF-8 JSON with a `.json` extension.  
**Geometry sidecar:** sibling directory formed by appending `.assets` to the manifest filename.

Schema v3 added persistent import lineage and source-identity mappings to the strict v2 project document. It is retained as a historical contract. Current projects migrate sequentially through schema v4 and schema v5; source files are not rewritten until a successful save. Existing project, component, geometry asset, body, frame, joint and lineage UUIDs are preserved.

## 1. Document additions

All v2 document fields and their contracts remain unchanged. V3 adds:

- `import_lineages`: zero or more approved source-import snapshots.
- Each lineage stores the exact source snapshot fingerprint and byte length, source basename/format/unit/up axis, importer and importer version, identity namespace and contract version, identity-stability class, completeness flag, approved lineage revision and timestamp, and source-to-project mappings.

Unknown fields remain rejected at the document and nested-record levels.

## 2. Import lineage

An `ImportLineage` represents one source ownership boundary and the last snapshot explicitly approved by the user. It is provenance state; it is not a CAD kernel object, not an editable feature tree, and not an assembly solver result.

Required metadata:

| Field | Meaning |
|---|---|
| `id` | Stable MechaLab UUID in the project-wide UUID namespace. |
| `name` | User-facing label for this import lineage. |
| `source_file_name` | Basename only; never an absolute or relative path. |
| `source_format` | STEP, STL, OBJ, glTF, or GLB. |
| `source_sha256` | SHA-256 of the exact imported source bytes; also the content-addressed sidecar object key for this approved snapshot. |
| `source_byte_length` | Exact source byte length; zero is invalid and the sidecar object must match it. |
| `source_unit`, `source_up_axis` | Explicit source interpretation used by the adapter. |
| `source_document_id` | Optional adapter ID/fingerprint; scope is governed by the identity contract. |
| `importer`, `importer_version` | Parser identity and version used for the approved snapshot. |
| `identity_namespace`, `identity_contract_version` | Defines the meaning and scope of source IDs. |
| `identity_stability` | `snapshot_scoped` or `stable_across_revisions`. |
| `snapshot_complete` | Whether absence in a later complete parse may be considered for a removal proposal. |
| `approved_revision` | Monotonic per-lineage approval counter, starting at 1. |
| `approved_at_unix_ms` | Timestamp of the approved snapshot. |
| `mappings` | Explicit mapping from source definitions/occurrences to MechaLab UUIDs. |

A lineage is created or advanced only by an approved reconciliation transaction. Parsing a file or opening a preview must not change it. The exact source bytes are published to the content-addressed sidecar store before the manifest commit. Project loading verifies the lineage source object digest and byte length, and Save As copies it to the destination sidecar.

## 3. Source identity mappings

Source IDs are opaque adapter data, never MechaLab UUIDs. They are namespaced by the lineage's `identity_namespace` and `identity_contract_version`.

Each mapping contains:

- `source_id`: non-empty opaque source identifier (maximum 4096 UTF-8 bytes).
- `entity_kind`: `definition` or `occurrence`.
- `component_id`: required for an occurrence; absent for a definition.
- `definition_source_id`: required for an occurrence and absent for a definition. It identifies the reusable source definition instantiated by that occurrence.
- `geometry_asset_id`: optional for a definition; absent for an occurrence.

Definition mappings may have no geometry asset when they represent a subassembly/container definition. A geometry-bearing definition maps to the exact asset created from that definition. Occurrences map to their own MechaLab component identities and explicitly reference the definition they instantiate. Multiple occurrences may refer to one definition and therefore reuse its exact geometry asset without sharing component identity.

Validation rules:

1. `(entity_kind, source_id)` must be unique within one lineage.
2. Every mapped occurrence must target an existing component.
3. Every mapped definition asset, when present, must target an existing geometry asset.
4. Every occurrence must reference a definition mapping in the same lineage.
5. The occurrence's component geometry reference must exactly match the referenced definition's optional geometry asset; this preserves shared definition geometry across repeated occurrences.
6. One MechaLab component may be claimed by only one import occurrence mapping across the project.
7. Lineage UUIDs share the same global uniqueness namespace as project, component, asset, body, frame and joint UUIDs.
8. Source IDs are bounded, non-empty strings; they are never used as filesystem paths.
9. The source filename is a basename only. Source paths are not persisted.

## 4. Identity stability and safe reconciliation

### Snapshot-scoped

The source key is valid only for the exact approved source snapshot. A STEP/XCAF label path or identifier is snapshot-scoped unless an adapter contract proves otherwise. When source bytes change, such keys cannot be silently carried forward as identity.

### Stable across revisions

This mode is reserved for an adapter whose versioned contract guarantees that the source key survives edits and exports. MechaLab does not infer this property from names, geometry hashes, bounding boxes, hierarchy paths, or spatial proximity.

Exact geometry hashes and structural evidence may be shown as candidate-match hints. They are not authoritative identity.

### Completeness

If `snapshot_complete` is false, records absent from a later parse must not be classified as removed. Even for a complete snapshot, removal is a proposed change only and requires explicit user approval. User-authored records outside the lineage are never owned by that import.

## 5. Migration

- **V1 → V2:** Existing migration adds geometry references and empty geometry/body/frame/joint collections, preserving project and component UUIDs.
- **V2 → V3:** Adds an empty `import_lineages` array and increments the schema version, preserving every existing v2 record and UUID.
- **V3 → V4:** Adds a null parent-component reference to each component while preserving the source assembly/component hierarchy semantics available at that schema boundary.
- **V4 → V5:** Adds an empty `source_file_length_units` array to every existing lineage.

The loader never rewrites a source project during migration. The next successful save writes the current schema v5. A failed migration or validation leaves the source file unchanged.

## 6. Explicit limitations

Schema v3 persists lineage metadata and identity maps, but does not by itself implement:
- Automatic matching of snapshot-scoped IDs across changed source files.
- Automatic deletion or replacement of imported records.
- A complete review UI for additions, changes, removals and dependency impact.
- General nested source-assembly persistence where the native document cannot represent the source hierarchy losslessly.
- Imported CAD mates/constraints or editable B-rep/parametric feature history.

These remain separate implementation tasks. See [ADR-0014 — Import Reconciliation, Preview, and Approval](../architecture/ADR-0014-import-reconciliation-preview-and-approval.md).
