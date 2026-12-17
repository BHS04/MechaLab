# Parametric Feature System

**Workstream:** work/cad-parametric-features  
**Current milestone:** Native B-rep persistence foundation (schema v10).  
**Principle:** A parametric feature is the source of design intent; a B-rep is a derived, verifiable result. Neither is a substitute for the other.

## Current vertical slice

The OCCT sketch-prism proof currently returns transient serialized B-rep bytes. Schema v10 now allows those bytes to be stored as a content-addressed geometry object, independently from the display mesh. The project layer verifies, saves, reloads, copies on Save As, and protects the B-rep object during conservative sidecar collection.

The B-rep remains in sketch-local coordinates. Component/body placement transforms must not be baked into the reusable definition asset.

## Planned data model

The next schema increment will add a persistent ExtrudeFeature record with at least:

- Stable feature UUID and owning component/body UUID.
- Source sketch UUID and optional reference-frame UUID.
- Profile selection identity and profile-analysis contract version.
- Extrusion direction, distance in SI meters, and operation mode.
- Stable ordered dependency references.
- Feature state, last successful input fingerprint, and result geometry asset UUID.
- Kernel/serialization provenance and structured failure diagnostics.

The feature record stores intent and dependency identity. Its result references a B-rep geometry asset; the display mesh is separately derived for viewport use. Feature evaluation must not overwrite source sketch data.

## Recompute contract

1. Validate the document and resolve feature dependencies.
2. Build a deterministic topological evaluation order.
3. Compute an input fingerprint from the feature parameters, referenced sketch/profile data, relevant upstream result fingerprints, and evaluator contract version.
4. Reuse a cached result only when the fingerprint and compatible kernel/format contract match.
5. Otherwise evaluate in an isolated candidate result; validate the returned solid count, kernel validity, bounds, volume, and byte limits.
6. Publish the immutable B-rep and display mesh objects, then commit the updated feature/result references as one document transaction.
7. On failure, preserve the last valid result and mark the feature as failed/stale with actionable diagnostics. Never replace a valid solid with a partial result.

Evaluation order and serialization metadata must not depend on hash-map iteration, wall-clock time, thread completion order, or display names.

## Undo/redo

Undo/redo operates on feature parameters and document references, not by mutating B-rep bytes. Immutable geometry objects remain in the sidecar until conservative collection proves they are unreferenced. Recompute after undo/redo uses the same deterministic input fingerprint contract.

## CPU-first constraints

- Kernel calls and tessellation run off the UI thread.
- Bound profile edge counts, B-rep byte length, execution time, and tessellation budgets.
- Keep viewport rendering on the lightweight display mesh path.
- Avoid per-frame B-rep loading or retessellation.
- Cache kernel objects only behind bounded, explicit lifetime policies; do not retain every historical solid in RAM.

## Acceptance gates

| Gate | Required evidence |
|---|---|
| B-rep persistence | Save/reopen and Save As preserve exact bytes; corruption fails closed |
| Feature records | Schema migration, strict validation, stable IDs, and round-trip tests |
| Dependency graph | Cycle rejection, missing-reference diagnostics, deterministic topological order |
| Recompute | Same inputs produce same fingerprint and equivalent validated result |
| Undo/redo | Feature edits restore exact prior parameters and result references |
| Viewport | Generated display mesh renders and selects by stable component/feature identity |
| Analytic curves | Circle/arc extrusion uses analytic kernel curves; no silent polygonization |
| Revolve/Boolean | Kernel-valid results, explicit operation semantics, robust failure handling |

## Non-goals

- Do not bundle an AI model or put AI in the CAD core.
- Do not treat a mesh as editable B-rep.
- Do not claim general-purpose CAD-kernel behavior from the initial polygonal prism proof.
- Do not add Revolve or Boolean operations before the feature/dependency/persistence contract is stable.
