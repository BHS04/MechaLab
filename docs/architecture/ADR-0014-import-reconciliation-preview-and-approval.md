# ADR-0014 — Import Reconciliation, Preview, and Approval

**Status:** Schema v3 lineage, schema v4 parent hierarchy, and schema v5 source-unit provenance are implemented. Atomic application approval, desktop lineage selection, native XCAF hierarchy reconciliation, and explicit non-destructive provenance detachment are implemented. Dependency-aware destructive CAD removal, lossless B-rep, and source mate/constraint import remain open.

## Implementation status (2026-12-12)

Implemented on `work/desktop-foundation`:

- Schema v3 import-lineage records with strict source metadata and definition/occurrence mappings.
- Schema v4 parent-component relationships for nested occurrence hierarchies.
- Schema v5 original source-file length-unit contexts, distinct from transferred document units.
- V1 → V2 → V3 → V4 → V5 and V2/V3/V4 sequential in-memory migrations without regenerating existing UUIDs.
- Project validation for source-key uniqueness, mapping targets, component ownership, source basenames, and approved snapshot metadata.
- Content-addressed persistence of each lineage's exact approved source file; load verifies the source digest/length and Save As copies the object.
- Undoable lineage add/update/detach commands and an atomic `commit_import_approval` application service.
- `apply_reconciliation_preview_with_lineage`, which commits approved CAD component/geometry changes and their source mappings in one revision. It also retains a changed source file when geometry and placement are unchanged, without duplicating the mesh.
- Desktop review controls that explicitly create a new lineage or select an existing lineage to update; the native XCAF route uses snapshot-scoped identity and marks the parsed snapshot incomplete.
- A pure application query builds deterministic, non-destructive provenance-detachment candidates and reports each component's body/frame/joint dependency counts.
- Explicit per-component provenance detachment for previously managed components that are not mapped by the reviewed update. The desktop requires a checkbox; the service rejects batches that remove the component or any of its mechanical dependencies.
- Tests for migrations, validation, mapping generation, monotonic lineage revision, atomic undo/rollback, source-only updates, sidecar load verification, and Save As.

Still open:

- The desktop supports explicit new/existing lineage selection and non-destructive provenance detachment with dependency counts. The preview does not yet present a dedicated hierarchical tree, and destructive CAD deletion remains unsupported; detachment does not delete native project data.
- The preview currently does not produce a complete, user-confirmable removal/dependency plan.
- Cross-revision stable IDs remain adapter-declared; STEP/XCAF IDs remain snapshot-scoped.
- Schema v4 persists parent-component relationships, and the native XCAF route materializes nested source occurrences as parented project components. Lossless editable B-rep and arbitrary source feature-history persistence remain unavailable.
- Source CAD mates, feature history, and B-rep editability are not claimed.

## Context

MechaLab now has a format-neutral `ImportedAssembly` staging model with reusable definitions, placed occurrences, parent links, local-to-parent transforms, and explicit definition-to-geometry references. Import adapters validate their output before it can enter a project. The next required capability is updating an existing imported assembly without blindly duplicating components or silently deleting user work.

A raw source identifier is not automatically a durable identity. In particular, STEP/XCAF label-derived IDs are scoped to the exact source-document fingerprint and are not guaranteed to survive a CAD edit. Names, array order, centroids, and approximate geometry similarity are not identity contracts.

At the time this decision was drafted, schema v2 stored components, geometry assets, bodies, frames, and joints but no import lineage or parent hierarchy. Schema v3 added lineage, schema v4 added component parentage, and schema v5 added source-file unit contexts. The current native XCAF importer preserves nested occurrence hierarchy as parented components, but does not preserve editable B-rep or source feature history.

## Decision

Implement import reconciliation as a pure, deterministic planning stage between adapter output and application commands:

1. Parse the source into immutable staged geometry and assembly data.
2. Validate all staged references, transforms, resource limits, and source metadata.
3. Load the prior approved import snapshot and identity mapping for the selected import lineage.
4. Build a reconciliation plan without mutating the active project or publishing asset objects.
5. Present a reviewable preview of added, unchanged, changed, removed, and unresolved/ambiguous records.
6. Require explicit user approval of the complete plan (including identity resolutions and provenance detachments; destructive CAD deletion is outside the current supported path).
7. Revalidate the project revision and source snapshot, then commit the approved changes as one revision-checked application transaction / one undo step.
8. Publish immutable sidecar objects before the manifest commit, following the existing manifest-last persistence contract.

A failed parse, validation, preview, approval, revision check, or application transaction must leave the active project document and undo history unchanged. No source change may silently delete project records.

## Import lineage and identity

The original lineage decision was implemented in schema v3; later schema v4 and v5 migrations extended the project document without rewriting historical records.

Each lineage records:
- A MechaLab UUID identifying the import lineage.
- Source format, importer/adapter identity and version, source-document fingerprint, and source unit/axis metadata.
- The last approved source snapshot and the mapping between source definitions/occurrences and MechaLab component/body/asset UUIDs.
- The source identity stability class and the exact identity-key contract used by that adapter.
- The last approved import revision and timestamp.

Identity rules:
- A byte-identical source snapshot with the same adapter contract can be recognized as unchanged.
- An adapter may declare a cross-revision stable identity key only when its format/backend contract guarantees it. The key must be versioned and namespaced by source lineage.
- STEP/XCAF label paths and IDs documented in ADR-0013 are snapshot-scoped provenance keys, not cross-revision stable identities. Never silently equate them across changed STEP documents.
- Names, hierarchy paths, transforms, bounding boxes, tessellation hashes, and geometric similarity may produce candidate matches for human review. They are evidence, not authoritative identity.
- A one-to-one exact geometry fingerprint plus compatible structural evidence may be shown as a high-confidence suggestion, but it still must not silently reassign a MechaLab UUID unless the adapter contract explicitly guarantees identity.
- If one source record could map to multiple prior records, or multiple new records compete for one prior identity, mark the mapping ambiguous and require resolution.
- User-created components and records outside the import lineage are never considered import-owned and must not be modified or removed by reconciliation.

## Reconciliation result

The planner returns a stable, serializable preview containing:
- Source lineage and source snapshot fingerprints.
- The project revision against which the plan was computed.
- Added definitions/occurrences.
- Unchanged records.
- Changed records, with field-level differences for name, hierarchy, transform, and geometry fingerprint.
- Removed source records, clearly separated from user-authored project records.
- Unresolved identity mappings and candidate evidence.
- Warnings and unsupported/lost source information.
- The exact set of project commands that approval would produce, or a deterministic summary from which those commands are constructed.

Each item has a stable preview ID derived from the plan, not from a transient UI row index. Preview generation must be deterministic for the same project snapshot, source snapshot, adapter contract, and options.

## Classification semantics

- **Unchanged:** The approved source identity is unambiguous and all tracked source-controlled fields match.
- **Changed:** The identity is unambiguous but one or more tracked source-controlled fields differ. Show the before/after values.
- **Added:** No prior import-owned identity matches and no unresolved candidate competes for one.
- **Removed:** A previously approved import-owned identity is absent from the new complete source snapshot. Removal is proposed only; never applied automatically.
- **Ambiguous:** More than one plausible mapping exists, identity stability is not guaranteed, or source completeness is insufficient to distinguish a removal from an omission.
- **Invalid:** Source or mapping validation fails. Invalid plans cannot be approved.

An importer that cannot prove the source snapshot is complete must not classify absent records as removed. It must report the relevant scope as incomplete and block destructive reconciliation for that scope.

## Approval and conflict handling

The preview is bound to:
- The active project ID and revision.
- The prior approved lineage revision.
- The exact source bytes/fingerprint.
- The importer and identity-contract versions.
- The selected mapping resolutions and removal decisions.

Approval is invalidated if any bound value changes. On approval, the application reconstructs and validates the complete candidate document and applies it as one transaction. The transaction must reject stale project revisions. The user must rerun preview after a conflict.

Removal choices must be explicit. A removed imported occurrence may have user-authored joints, frames, annotations, or downstream references. The preview must show these dependencies and block approval until the user resolves them. Never cascade-delete user-authored data.

## Geometry and asset handling

- Geometry is immutable and content-addressed as already specified in ADR-0012 / the geometry asset lifecycle contract.
- Reuse an existing asset when its verified content digest matches.
- A changed mesh creates a new immutable asset; do not overwrite an existing object.
- A transform-only change must not duplicate geometry.
- A shared definition used by multiple occurrences must continue to reference one definition geometry asset where the adapter proves that relationship.
- Unreferenced assets may remain as harmless orphans until explicit garbage collection is implemented.
- The preview stage must not publish assets or mutate the sidecar store.

## Desktop review experience

The import preview must expose:
- A summary count for added, unchanged, changed, removed, ambiguous, and invalid items.
- A hierarchical tree preserving source assembly nesting and repeated occurrences.
- Per-item before/after property comparison.
- A geometry preview for new/changed geometry, with source and project transforms clearly distinguished.
- Identity-resolution controls for ambiguous mappings.
- Explicit check/confirmation for each removal and dependency impact.
- Warnings for unsupported CAD data, lost mates/constraints, colors, materials, and parametric history.
- A final transaction summary before approval.

The UI must not present a changed STEP assembly as a fully editable parametric model. Mesh geometry remains display geometry; source feature history and mates remain unavailable unless a separate adapter explicitly imports them.

## Required tests

1. Same source snapshot produces an all-unchanged plan and no document mutations.
2. Added occurrence is classified as added.
3. Changed transform is classified as changed without duplicating its geometry asset.
4. Changed geometry produces a new content-addressed asset and retains the prior asset until no longer referenced.
5. Removed occurrence is proposed but not applied before approval.
6. Incomplete source scope cannot produce destructive removals.
7. Ambiguous candidate mappings block approval until resolved.
8. STEP snapshot-scoped label IDs are not treated as stable across changed file fingerprints.
9. A format adapter with an explicitly versioned stable identity contract preserves mapped MechaLab UUIDs across revisions.
10. User-authored records and dependencies are never silently removed.
11. A stale project revision invalidates approval and causes no partial transaction.
12. A failed candidate validation rolls back the complete batch and creates no undo entry.
13. Repeated occurrences sharing one definition remain distinct while reusing the correct geometry asset.
14. Save/reopen preserves lineage, mappings, and the last approved source snapshot.
15. Deterministic preview serialization is byte-identical for identical inputs.

## Implementation sequence

1. Define the versioned import-lineage and source-identity types; add schema migration tests.
2. Implement the pure reconciliation planner and exhaustive classification tests.
3. Add approval binding, revision checks, and atomic application commands.
4. Add the desktop hierarchical preview and conflict/dependency review.
5. Connect STEP/XCAF extended-protocol output and other format adapters to the same planner.
6. Add redistributable real-world fixtures and run the full fixture/CI gate.

## Non-goals

- No AI-based identity matching or autonomous approval.
- No automatic deletion of removed source records.
- No heuristic matching treated as authoritative identity.
- No automatic conversion of imported CAD contacts into mechanical joints.
- No claim that tessellated meshes are editable B-rep or parametric CAD.
