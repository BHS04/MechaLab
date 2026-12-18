# Parametric Feature System

**Workstream:** work/cad-pocket-feature  
**Current milestone:** Persistent sketch-extrusion and pocket operations with validated kernel Boolean Difference (schema v13).  
**Principle:** A parametric feature is the source of design intent; a B-rep is a derived, verifiable result. Neither is a substitute for the other.

## Current vertical slice

The OCCT sketch-prism proof currently returns transient serialized B-rep bytes. Schema v10 stores those bytes as content-addressed geometry objects independently from the display mesh. Schema v11 adds persistent ExtrudeFeature records, a kernel-independent feature factory with deterministic profile signatures, strict source/profile/result validation, and revision-checked undoable add/update/remove commands. Schema v13 formalizes Pocket as a feature operation targeting an upstream feature by stable UUID. The project layer verifies, saves, reloads, copies on Save As, and protects B-rep objects during conservative sidecar collection.

The B-rep remains in sketch-local coordinates. Component/body placement transforms must not be baked into the reusable definition asset.

## Implemented persistent feature record (schema v11)

The next schema increment will add a persistent ExtrudeFeature record with at least:

- Stable feature UUID and name.
- Source sketch UUID and captured optional reference-frame UUID.
- Stable selected profile entity UUIDs and a profile signature SHA-256.
- Positive sketch-normal direction, SI distance in metres, and an explicit NewSolid or Pocket operation. Pocket stores its upstream target feature UUID.
- Explicit source sketch/profile references.
- NeedsRecompute, UpToDate, Stale, or Failed state; optional last successful result geometry asset UUID; optional input fingerprint and evaluator version.
- Bounded last-error diagnostics.

The application exposes add/update/remove feature commands and a kernel-independent create_extrude_feature factory that derives selected profile entity IDs and a deterministic profile signature from validated sketch topology. They run through the existing candidate-document validation, revision checks, and inverse-command history, so feature edits are undoable and redoable. Validation rejects missing source sketches, mismatched reference frames, missing/duplicate profile entities, invalid fingerprints, and an UpToDate record without a result asset and evaluation provenance. Sketch geometry edits invalidate dependent features: a valid prior result becomes Stale, while a missing/deleted selected profile entity marks the feature Failed with a reselect-profile diagnostic. Undoing a full-sketch update restores the exact previous sketch and dependent feature states. Granular entity undo revalidates the selection and conservatively leaves the feature stale or needing recompute. A sketch cannot be removed while a feature references it. The feature result references a B-rep geometry asset; display mesh data remains separate. Feature evaluation must not overwrite source sketch data.

## Pocket operation (schema v13)

Pocket reuses the existing persistent sketch-extrusion feature record. Its operation is
`Pocket { target_feature_id }`, which identifies the upstream solid-producing feature
whose result is the Boolean Difference target. The sketch profile and depth define a
cutter volume; the result is a new immutable B-rep asset. The target feature and source
sketch remain unchanged.

The application factory `create_pocket_feature` validates the sketch profile and
creates deterministic feature intent. Project validation rejects missing/self targets
and cyclic feature dependency chains. `evaluate_pocket` resolves the persistent sketch profile into analytic cutter geometry, verifies the stored profile signature and matching target/sketch reference frame, requires an up-to-date upstream solid, and runs the cutter through the selected kernel. `subtract_pocket_volume` is the lower-level kernel boundary:
it checks the backend's declared BooleanDifference capability, validates both input
solids, runs Difference into an isolated result, and validates the result before it can
be published. A backend without the capability fails explicitly.

The first evaluator slice currently assumes the sketch's local XY plane and
positive sketch-normal direction, with the pocket and target sharing the same
reference frame. Arbitrary face-attached sketch offsets, rotated sketch planes,
and reversed cut direction are not yet represented by the sketch/geometry request
contract. These are explicit follow-on requirements before Pocket is presented as
a general-purpose face-selection tool.

A pure rigid-placement resolver now composes sketch-local and target-local transforms and exposes the resolved plane origin, basis, and normal. It rejects non-finite transforms, non-unit quaternions, and scaled attachment chains. This is the transform foundation only: the current kernel extrusion request still consumes an XY profile and direction vector, so the resolver is not yet wired into pocket cutter creation. The full backend-neutral plane-frame request and face-reference persistence remain follow-on implementation work. A deterministic feature evaluation planner now produces upstream-before-downstream order with UUID ordering for independent features and rejects missing targets, duplicate identities, and dependency cycles.

Truck's Boolean Difference implementation is already available behind the
`truck-boolean` feature. Its upstream algorithm has documented limitations for
tangent/coincident face intersections. Those cases must surface as failed recomputes;
the application must preserve the last valid result and never silently substitute a
mesh boolean or an approximate cut.

Schema v13 is a strict sequential migration from v12. Existing v12 documents may
contain only NewSolid operations; the migration preserves every feature and geometry
identity while advancing the schema version. Older schemas continue through the
existing migration chain.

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
