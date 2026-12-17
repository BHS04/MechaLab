# Workstream: CAD Profile Topology

**Branch:** work/cad-profile-topology  
**Priority:** P1 — mechanical CAD phase  
**Base:** work/desktop-foundation at commit 6b9efcd204518474b415721e78c77100f7e28f8a  
**Status:** Initial kernel-independent analytic profile preflight is implemented. Solid features are not yet implemented.

## Mission

Establish a reliable transition from the persistent planar sketch model to future solid-feature operations. The first step is to recognize analytic closed boundaries and explain why invalid contours cannot be used as profiles.

This workstream depends on the desktop-foundation project, sketch, units, and application-command contracts. It must not duplicate or destabilize those systems.

## Initial implementation

- Renderer- and kernel-independent service in crates/application/src/sketch_profile.rs.
- Lines, circular arcs, and circles are inspected analytically; point entities and construction geometry are ignored.
- Endpoints are connected for analysis using an explicit SI linear tolerance and a bounded-neighbour spatial hash.
- Closed wires preserve stable entity IDs, per-edge traversal direction, signed area, and winding.
- Open chains, branched vertices, invalid curves, and degenerate loops produce structured diagnostics.
- The sketch is never modified or geometrically healed by profile analysis.

## Acceptance criteria

- A rectangle produces one closed loop with correct signed area and orientation.
- A circle, a full-turn arc, and a semicircle closed by a chord are recognized analytically.
- Disjoint loops are reported independently.
- Open chains and branched boundaries are not silently treated as closed profiles.
- Near endpoints may be connected within a caller-supplied tolerance without changing source geometry.
- Construction geometry is excluded.
- Invalid numeric inputs are reported without panic or unbounded endpoint pair scans.
- Tests cover each supported primitive and the failure cases above.

## Explicit non-goals

This milestone does not implement self-intersection detection, nested-loop/hole classification, region booleans, B-rep face construction, solid validation, extrusion, revolve, parametric feature history, or kernel-dependent CAD editing.

A closed-wire result is not an extrusion-validity guarantee. Do not expose solid operations until the next validation gates are implemented.

## Next gates

1. Self-intersection and loop-containment analysis, including reliable hole classification.
2. Sketch Workbench diagnostics and clear visualization of open/branched boundaries.
3. Truck and optional Open CASCADE proof-of-concept for creating an editable face/solid from validated profiles.
4. Versioned feature records, recompute/dependency state, persistence migration, and undoable Extrude/Revolve commands.
5. Reference-machine measurements for modelling, recompute, and geometry memory costs.

## Test policy

Run application unit tests, workspace formatting, Clippy, and the existing desktop-foundation CI suite. A branch plan is not evidence of completion; record actual CI results and hardware benchmarks separately.
