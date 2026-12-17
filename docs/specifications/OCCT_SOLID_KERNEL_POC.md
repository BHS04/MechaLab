# OCCT Polygonal Prism Proof of Concept

## Purpose

Demonstrate the first actual solid operation in MechaLab using the existing Open CASCADE installation and native helper boundary. This is a proof of kernel construction and validation, not yet the production feature-history system.

## Request contract

The opt-in `occt-solid-poc` feature exposes a polygonal prism API through `mecha-import`. The request contains one outer 2D boundary, zero or more inner hole boundaries, and a positive extrusion height. Coordinates and height are SI metres.

The Rust side validates finite coordinates, nonzero edges, loop area, request size, and vertex/hole limits. Loop winding is normalized for the kernel request: outer boundary counter-clockwise, holes clockwise.

The native helper consumes a bounded binary request (`MLPRSM01`, version 1), constructs an OCCT planar face with inner wires, and extrudes it along +Z. It rejects malformed requests and incomplete or invalid topology.

## Kernel verification

The helper returns a small JSON report and writes a native BREP file. The Rust adapter accepts the result only when:

- OCCT reports a valid shape.
- Exactly one solid exists, with at least six faces.
- Volume is finite and positive.
- Bounds are finite, with the Z range matching the requested height.
- The OCCT volume matches the polygonal net-area × height result within a strict tolerance.
- The BREP file is nonempty and at most 128 MiB.

The result includes BREP bytes, SHA-256, OCCT version, solid/face counts, volume and bounds. The BREP remains in sketch-local coordinates; the application result retains the sketch's optional body-local reference-frame ID so later placement does not require baking assembly transforms into the geometry asset. The helper is run with the existing supervised process boundary: an isolated environment, timeout, process-group termination, and bounded stdout/stderr.

## Sketch adapter scope

The application service re-runs sketch profile analysis before conversion. The first adapter accepts exactly one outer material region and direct child holes made from line segments. It rejects:

- Multiple disjoint outer regions.
- Nested material islands.
- Arcs and circles (no tessellation fallback).
- Endpoints that would require geometric healing or gap snapping.
- Any profile with open, intersecting, or unclassifiable topology.

The sketch and project are never mutated. The returned BREP is transient and is not yet inserted into a project geometry asset or feature tree.

## Explicit non-goals

This proof does not implement persistent Extrude features, dependency/recompute history, undo/redo integration, sketch-plane transforms, draft angle, symmetric extrusion, multi-region solids, or curved boundary construction. It does not expose a general-purpose CAD kernel API to untrusted plugins.

## Next gates

1. Compare OCCT output against additional polygon, hole, tangency and tolerance fixtures.
2. Add native BREP re-open verification, then a stable geometry-asset representation and persistence contract.
3. Add an undoable parametric Extrude feature with body-local placement and deterministic recompute.
4. Add analytic arc/circle wire construction without tessellating sketch geometry.
5. Add Revolve and boolean features only after the feature graph and kernel semantics are established.
