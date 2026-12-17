# Workstream: CAD Profile Topology

**Branch:** work/cad-profile-topology  
**Priority:** P1 — mechanical CAD phase  
**Base:** work/desktop-foundation sketch/document contracts  
**Status:** Analytic wire preflight, intersection diagnostics, and even/odd loop classification are implemented. Kernel-backed face/solid operations are not yet implemented.

## Mission

Establish a reliable transition from persistent planar sketches to future solid-feature operations. The profile service must recognize closed boundaries, detect ambiguous intersections, and classify nested loops without relying on display tessellation.

This workstream must preserve the desktop-foundation document, sketch, units, and application-command contracts.

## Implemented

- Renderer- and kernel-independent service in `crates/application/src/sketch_profile.rs`.
- Lines, circular arcs, and circles are inspected analytically; points and construction geometry are ignored.
- Endpoint matching uses a caller-supplied SI tolerance and bounded-neighbour spatial hashing without mutating sketch geometry.
- Closed wires preserve stable entity IDs, edge traversal direction, signed area, and winding.
- A spatial sweep broadphase plus analytic line/line, line/arc, and arc/arc intersection routines detect self-intersections, touching loops, tangencies, and overlapping curves.
- Expected adjacent endpoints are allowed, including both joints of a two-edge semicircle/chord profile.
- Fixed budgets cap every intersection sweep pair comparison and the combined containment curve visits/parent candidate comparisons; nested parent depths are memoized to avoid repeated ancestry walks.
- Non-intersecting loops are classified by analytic winding-number containment using the even/odd rule: outer boundary, hole, nested island.
- Loop metadata records parent index and nesting depth.
- Sketch Workbench exposes the result, loop roles, area, parent, and structured topology diagnostics.

## Regression coverage

Tests cover clockwise/counter-clockwise rectangles, circles, semicircle plus chord, full-turn arcs, disjoint wires, open chains, branches, endpoint tolerance, construction geometry, invalid inputs, self-intersecting star contours, nested rectangles, three nested circles, overlapping rectangles, tangent circles, coincident circles, disjoint outer loops, line/arc and arc/arc crossings, containment-budget enforcement, and adversarial intersection/parent-candidate budget exhaustion.

## Explicit non-goals

This milestone does not implement region boolean operations, B-rep face construction, solid validation, extrusion, revolve, parametric feature history, or kernel-dependent CAD editing.

A topology-valid profile is not a kernel-valid face or solid. Do not expose solid operations until the kernel proof and validation gates are complete.

## Next gates

1. Broaden property-based and adversarial tests for near-tangent, near-coincident, and high-curvature cases.
2. Compare these analytic results against a B-rep kernel on representative profiles.
3. Add viewport selection/highlighting for specific loops and intersections.
4. Create editable faces/solids, then introduce versioned feature records, dependency/recompute state, persistence migration, and undoable Extrude/Revolve commands.
5. Measure memory and recompute costs on the low-memory reference machine.

## Test policy

Run application unit tests, workspace formatting, Clippy, desktop checks, and the existing native OCCT helper checks. A branch plan is not evidence of completion; record actual CI results and kernel-comparison fixtures separately.
