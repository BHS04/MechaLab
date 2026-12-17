# Sketch Profile Topology Preflight

## Purpose

The profile analyzer is the boundary between planar sketch authoring and future solid-feature authoring. It answers a narrow question: do the sketch's non-construction line, arc, and circle entities form one or more structurally closed analytic wires?

It is a kernel-independent application service. It does not create B-rep faces or solids and does not mutate or heal the source sketch.

## Current contract

- Coordinates and radii are interpreted in sketch-local SI metres.
- Endpoint welding is analytical only and uses an explicit linear tolerance supplied by the caller (default: 1e-7 m).
- Point entities and construction geometry do not participate in profile boundaries.
- Lines, circular arcs, and circles remain analytic; they are not tessellated to discover closure.
- Each edge in a returned loop carries its entity UUID and a traversal direction.
- Signed loop area is reported in square metres. Positive area is counter-clockwise; negative area is clockwise.
- Open chains, branched vertices, invalid curves, and near-zero-area loops return structured diagnostics.
- Disjoint closed wires are returned as separate loops with deterministic ordering.

## Important limits

A closed wire is only a topology preflight result. It is not proof that a profile is safe to extrude or revolve. The current analyzer does **not** perform self-intersection detection, nested-loop/hole classification, region boolean operations, face construction, shell validation, or solid validation. It does not change entity coordinates to close gaps; tolerance is used only to connect endpoints during analysis.

The current application intentionally does not treat a viewport triangle mesh as an editable CAD solid. Display tessellation, collision geometry, and authoritative CAD topology remain separate representations.

## Next gates

1. Add robust planar self-intersection and loop containment tests, then classify outer boundaries and holes.
2. Surface profile preflight results and per-entity diagnostics in the Sketch Workbench.
3. Select and validate the first solid-kernel backend against representative profiles before exposing Extrude/Revolve commands.
4. Add feature records, dependency references, recompute status, and undoable feature commands only after the kernel operation and persistence contracts are demonstrated.

No Extrude or Revolve command should be enabled merely because the analyzer reports structurally closed wires.
