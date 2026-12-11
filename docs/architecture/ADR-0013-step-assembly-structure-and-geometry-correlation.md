# ADR-0013 — STEP Assembly Structure and Geometry Correlation

**Status:** Accepted as an investigation boundary; implementation choice remains open.

## Context

The current optional STEP path uses `tridi-step` with Open CASCADE. Its callback returns one `StepMesh` per solid. The mesh contains triangle positions, normals, and optional per-vertex colors. Positions are already placed in assembly coordinates. It does not expose source product-definition IDs, occurrence IDs, local component transforms, or assembly hierarchy.

The current MechaLab adapter therefore stores each returned solid as a separate mesh part with an identity component transform. This is acceptable for a geometry-only preview, but it is not an assembly reconstruction and must not be used as the basis for source-mate or kinematic import.

A separate STEP Part 21 parser can expose product structure and placements. The `stepq` crate currently documents:
- Product definitions, product names/IDs and assembly usages.
- Occurrence paths and nested assembly structure.
- Usage names, reference designators and quantities.
- Placement transforms in millimetres, composed from assembly root to occurrence.
- Shape-representation IDs and diagnostics for unresolved placements.

These metadata capabilities do not by themselves solve the critical join: correlating each Open CASCADE tessellated solid to the exact source product definition and occurrence that produced it.

## Decision

Do not claim or implement faithful STEP assembly import by simply combining two independent parser outputs.

Keep the current STEP route explicitly geometry-only until a proof-of-concept demonstrates stable, unambiguous geometry-to-occurrence correlation on real AP203/AP214/AP242 files.

Investigate two candidate routes in parallel:

1. **Single-kernel route:** use an Open CASCADE XCAF/document reader that can return product definitions, assembly occurrences, local placements, colors, and geometry under stable document labels in one import session.
2. **Dual-reader route:** use a Part 21 metadata parser such as stepq for product hierarchy and placements, paired with the tessellator. This route is acceptable only if geometry can be correlated to source shape representations and repeated occurrences without guessing based on mesh order, names, or floating-point centroid matching.

The current `tridi-step` tessellator is not a sufficient source of correlation keys: its documented `StepMesh` payload has positions, normals and optional colors, but no STEP entity/representation identifier.

## Required proof-of-concept

Use a version-controlled, redistributable fixture set covering:

- A single part with multiple solids.
- A top-level assembly with differently placed parts.
- A repeated instance of the same part at two transforms.
- A nested subassembly used more than once.
- A file with colors and product names.
- At least one AP214 and one AP242 file, plus AP203 where available.
- Missing or malformed placement references.

For every fixture, record source file hash, parser/backend versions, imported product tree, part-definition count, occurrence count, transform residuals, tessellated solid count, warnings and resource use.

The POC must prove:
1. Product definition and occurrence identity remain distinct. One part definition may have many occurrences.
2. Nested occurrence transforms compose correctly from component coordinates to the assembly root.
3. STEP millimetres convert to MechaLab metres exactly once; coordinate handedness/up-axis conversion is explicit and tested.
4. Every tessellated geometry item maps to one source definition/representation, or is explicitly classified as unresolved.
5. Repeated occurrences reuse definition geometry while preserving independent occurrence transforms.
6. Colors, names, quantities and source IDs are either preserved or reported as lost.
7. Cycles, excessive depth, huge occurrence expansion, dangling references and malformed geometry fail safely or produce bounded diagnostics.

## MechaLab document mapping

Do not map source STEP IDs directly to MechaLab UUIDs. Store source identifiers as provenance and maintain a deterministic import mapping scoped to the source document fingerprint.

The intended mapping is:
- STEP product definition → reusable geometry/part definition.
- STEP assembly usage / occurrence path → component occurrence with its own stable MechaLab component UUID and transform.
- STEP product hierarchy → MechaLab assembly/component relationships.
- STEP placement → component-local-to-parent transform after unit and coordinate conversion.
- STEP source shape representation → geometry provenance key.
- STEP mates/constraints → unresolved metadata until a separate, explicit and validated mate adapter exists.

Schema v2 currently has flat components plus rigid bodies, frames and joints. A faithful nested occurrence model may require a schema evolution. Do not flatten a nested source assembly into fake joints or force every imported occurrence into an unrelated grounded body to fit the current schema.

## Acceptance gate

The implementation is approved only after all fixtures pass round-trip identity, hierarchy, placement, repeated-instance, unit-conversion and information-loss tests. A file picker accepting STEP is not the acceptance criterion.

Until then, the STEP importer must keep emitting its explicit geometry-only fidelity warning.
