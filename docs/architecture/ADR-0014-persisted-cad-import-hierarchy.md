# ADR-0014 — Persisted CAD Import Hierarchy

**Status:** Accepted and implemented as the first hierarchy-persistence increment on `work/step-xcaf-helper`; current CI validation is in progress. This is source-provenance persistence, not native editable subassembly support.

## Context

The STEP XCAF adapter returns reusable definitions, distinct placed occurrences, parent links, and local-to-parent transforms. The import staging types validate this graph. Before this decision, schema v2 stored only a flat component list. Schema v3 now adds a separate CAD provenance graph, while the existing renderer and assembly workbench continue to interpret `Component.transform` as a world-space transform.

Changing every existing component transform to local-to-parent coordinates in one migration would silently change the meaning of all existing projects and require immediate changes to every renderer, selection, solver, command, and export consumer.

## Decision

Schema v3 adds an explicit **CAD import provenance graph**, separate from the existing flat engineering component/body graph:

- A `CadImport` record stores the immutable source-document identity, importer metadata, unit/axis settings, diagnostics, reusable source definitions, and placed source occurrences.
- A `CadDefinition` stores the source definition ID, name, part/assembly kind, and the exact hash of its local-coordinate mesh when present.
- A `CadOccurrence` stores its source occurrence ID, definition reference, parent occurrence reference, instance name, and the original local-to-parent transform.
- An optional `ComponentSourceOccurrence` on a component points back to one occurrence in one persisted CAD import.

This keeps the CAD source hierarchy intact and traceable without pretending it is already a fully editable native assembly hierarchy.

### Transform contract

The persisted CAD occurrence transform is the source-local-to-parent transform.

The existing `Component.transform` remains a world-space transform for compatibility with schema v2 consumers. When an occurrence is mapped to a component, the import service composes the complete root-to-leaf occurrence chain and stores that world transform in the component. It must not bake the same transform into the local mesh.

The first increment supports rigid CAD placements only (unit scale). A non-rigid transform or a transform composition that cannot be represented exactly as the current rigid transform must reject the whole apply operation. No approximation or silent scale/shear loss is permitted.

### Reconciliation semantics

- Assembly-only occurrences are persisted as hierarchy nodes and do not create rigid bodies.
- Geometry-bearing part occurrences can be explicitly added or mapped to existing components, including nested occurrences.
- Each linked component records its exact source occurrence reference.
- Repeated occurrences may share one definition/mesh hash but must retain distinct occurrence IDs and distinct component identities.
- The original CAD source bytes are staged as a content-addressed sidecar object even when all geometry is mapped to existing components, because the `CadImport` record points to that source object.
- The CAD import record, component commands, and geometry registry changes are committed as one validated, undoable document transaction.
- Removing a component does not erase the source occurrence tree; it only removes the component-to-occurrence link as part of the component record. Undo restores the component and its link.

### Explicit non-goals

This increment does **not** claim that source CAD hierarchy is already the native editable engineering component tree. It does not create rigid bodies for subassemblies, infer mates, preserve source face colors, or import exact B-rep/parametric history. A later native-assembly schema can promote these persisted source nodes into first-class component hierarchy records with an explicit migration and updated world-transform consumers.

## Schema migration

- Schema v1 migrates directly to v3 in memory, preserving project/component UUIDs and adding empty v2 and v3 records.
- Schema v2 migrates to v3 in memory by adding empty `cad_imports` and null component source-occurrence references.
- The original file is not rewritten until a successful save, preserving the existing migration contract.
- Unknown fields remain rejected.

## Validation and persistence requirements

The project validator must check:
- unique project, component, geometry-asset, body, frame, joint, and CAD-import UUIDs;
- valid SHA-256 and byte-length metadata for each CAD source document;
- unique non-empty definition/occurrence source IDs within each import;
- valid definition and parent references, no self-parent or hierarchy cycle;
- finite normalized rigid transforms and unit scale for CAD occurrence placements;
- valid component source-occurrence references, with no occurrence linked to more than one component;
- a linked component's geometry mesh hash matches the source definition's geometry hash;
- source CAD imports remain valid if a linked component is later deleted (the source occurrence remains unlinked).

The sidecar store must verify and copy CAD source objects during load, save, and Save As, just as it does for geometry assets. The manifest remains the last-published commit point.

## Exit criteria

- v1 and v2 migration tests pass and preserve stable IDs.
- invalid CAD references, duplicate IDs, cycles, non-rigid transforms, source-hash mismatches, and invalid component links reject without mutating the active project.
- applying a nested/repeated fixture stores every source definition/occurrence, maps each geometry part to its occurrences, composes correct component world transforms, and stages the source/mesh sidecar objects.
- save/reopen preserves the source hierarchy and source-occurrence links exactly.
- undo removes the CAD import record and restores component/asset state atomically; redo restores it.
- existing v2 project behavior, component transforms, and non-STEP imports remain unchanged.
