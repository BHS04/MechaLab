# Native Project Document Schema v1

**Status:** Implemented contract for the current desktop foundation.  
**Schema identifier:** `mechalab-project`  
**Schema version:** `1` (integer generation; independent of the application release version)  
**File representation:** UTF-8 JSON document with a `.json` extension.

This document is normative for the current project serializer and validator. The Rust structures in `crates/domain` define the typed representation; `crates/project` defines validation and persistence behavior. Changes to this contract require an explicit schema-version decision and fixture/test updates.

## 1. Scope

Schema v1 is intentionally small. It stores:
- One project identity and its basic metadata.
- A flat collection of component records.
- A component's kind and placement transform.

It does not yet store reusable component definitions and instances, document trees, geometry assets, joints, ports, connections, simulation models, result sets, revisions, or transaction history. A v1 component record is not proof that CAD geometry exists. The `placeholder` kind is an editor placeholder.

The application currently saves one JSON file. The proposed directory package and external asset registry are not part of v1.

## 2. Top-level document

All six members below are required. Unknown members are rejected.

| Member | JSON type | Contract |
|---|---|---|
| `format` | string | Exact value `mechalab-project`. |
| `schema_version` | unsigned integer | Exact value `1`. |
| `project_id` | string | UUID string. The serializer emits standard hyphenated representation. |
| `name` | string | Must not be empty or whitespace-only. |
| `created_at_unix_ms` | unsigned integer | Creation timestamp in milliseconds since the Unix epoch (UTC). Zero is accepted for deterministic fixtures/imported documents with unknown time. |
| `components` | array | Zero or more component records, in presentation order. Array position is not identity. |

JSON object member order and whitespace are not significant. Schema v1 does not define canonical JSON bytes and consumers must not use serialized whitespace/member order as identity or integrity evidence.

## 3. Component record

Every component record requires exactly these members:

| Member | JSON type | Contract |
|---|---|---|
| `id` | string | UUID string, unique across the entire document, including `project_id`. The serializer emits standard hyphenated representation. |
| `name` | string | Must not be empty or whitespace-only. |
| `kind` | string | One of `placeholder`, `part`, `assembly`, or `reference`. |
| `transform` | object | Placement values defined in section 4. |

The kind values are deliberately descriptive only. In v1:
- `placeholder` means an editor-created placeholder without geometry.
- `part` does not imply a B-rep, mesh, or editable CAD representation is attached.
- `assembly` does not imply a saved subassembly graph or joint solver.
- `reference` does not imply an external-file reference or a linked source document.

There is no parent ID or definition ID. The component array is flat; hierarchy and reusable definitions are deferred.

## 4. Transform and coordinate convention

A transform requires exactly these members:

| Member | JSON type | Contract |
|---|---|---|
| `position_m` | array of 3 numbers | Translation `[x, y, z]` in meters. Every value must be finite. |
| `rotation_xyzw` | array of 4 numbers | Unit quaternion `[x, y, z, w]`; every value must be finite and its norm must differ from 1 by no more than `1.0e-3`. |
| `scale` | array of 3 numbers | Dimensionless local-axis scale `[sx, sy, sz]`; values must be finite and strictly positive. |

The project world frame is right-handed and +Z-up. The component-local frame uses the same handedness. The quaternion represents an active rotation that maps component-local axes into the project world frame. Scale is applied along component-local axes before rotation.

For a component-local point `p_l`, the intended mapping is:

`p_w = t + R(q)(s \odot p_l)`

where `t` is `position_m`, `q` is `rotation_xyzw`, `s` is `scale`, and `R(q)` is the active quaternion rotation. This is a serialization convention; geometry backends must add numerical tests for point mapping, composition, and round trips before depending on transform operations.

In v1 each component transform is interpreted directly in the project world frame. Parent-relative transforms and assembly-frame composition are not represented.

## 5. Identity rules

- The project and each component have stable UUID identity.
- IDs are independent of names, file names, array positions, display order, and future CAD-kernel handles.
- IDs must remain unchanged when a component is renamed, reordered, saved, or reopened.
- `project_id` and all component IDs share one uniqueness namespace.
- UUIDs are not regenerated during load or save.
- The validator rejects duplicate identities.

The schema does not prescribe a particular UUID generation algorithm for imported documents; newly created records currently use UUID v4.

## 6. Validation and compatibility

The current validator rejects:
- An incorrect format identifier.
- Any schema version other than 1.
- Empty or whitespace-only project/component names.
- Duplicate project/component UUIDs.
- Non-finite transform values.
- Non-normalized quaternions (tolerance `1.0e-3`).
- Zero or negative scale values.
- Unknown JSON object fields at the project, component, or transform level.
- Unknown component-kind strings and malformed/missing required fields (during JSON deserialization).

Schema v1 has no migration path. Older or newer schema versions are rejected rather than guessed, coerced, or silently rewritten. A future incompatible field, enum value, or semantic change requires a new schema version and explicit migration policy. The current loader is read-only: a failed load does not modify the source file.

## 7. Persistence behavior and limitations

The current save path:
1. Validates the in-memory project.
2. Serializes the document as pretty-printed JSON.
3. Writes a temporary sibling file.
4. Calls `sync_all` on that temporary file.
5. Renames the temporary file to the destination on the same filesystem.

On Linux, the same-filesystem rename atomically replaces the destination name. This is not yet a complete crash-recovery protocol: the parent directory is not synchronized, no backup generation is maintained, and no multi-process project lock is implemented. The desktop currently serializes its own project I/O operations; external writers are not coordinated.

## 8. Deferred schema areas

Do not add speculative fields to v1 merely to reserve names. The following need domain-specific requirements and migration design before they become persistent contract:
- Component definitions versus placed instances.
- Document hierarchy and assembly graph.
- Geometry asset IDs, relative paths, hashes, source metadata, and import provenance.
- Bodies, frames, joints, constraints, typed ports, and connections.
- Physical properties and material data with explicit units/provenance.
- Simulation configuration, external model references, results, and solver provenance.
- Document revisions, command history, transactions, and undo/redo metadata.

These are future engineering-model work, not missing optional members in the current v1 document.

## 9. Reference fixture and implementation

The canonical example is [sample-project.json](../../examples/desktop-foundation/sample-project.json).

Implementation:
- Domain structures and schema constants: `crates/domain/src/lib.rs`.
- Validation, load/save, and extension handling: `crates/project/src/lib.rs`.

Any change to the example, structures, or validation rules must run the full workspace formatting, Clippy, and library test checks.
