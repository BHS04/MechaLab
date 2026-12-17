# Sketch Profile Topology Preflight

## Purpose

The profile analyzer is the transition between planar sketch authoring and future solid-feature authoring. It determines whether non-construction sketch geometry forms closed analytic wires, whether those wires intersect, and how non-intersecting nested loops are related.

It is a kernel-independent application service. It does not create B-rep faces or solids and does not mutate or heal the source sketch.

## Supported geometry and units

- Coordinates and radii are sketch-local SI metres.
- Native line segments, circular arcs, and circles remain analytic; no display-mesh tessellation is used for topology decisions.
- Point entities and construction geometry do not contribute to profile boundaries.
- Endpoint welding is analytical only and uses the caller-supplied linear tolerance (default: 1e-7 m). Source geometry is never moved.
- Each loop preserves stable entity IDs, edge traversal direction, signed area, and winding.
- Loops are sorted deterministically by their stable entity IDs.

## Intersection validation

A spatial bounding-box sweep finds potentially intersecting curve pairs before exact curve tests. Every pair inspected by the sweep counts against the work budget, including pairs rejected by the second-axis bounds test. The analyzer handles:

- Line/line intersections, including endpoint touches and collinear overlap.
- Line/circle and line/arc intersections, including tangency.
- Circle/circle and circular-arc/circular-arc intersections, including coincident-curve overlap.
- Self-intersections within a loop and intersections/touches between separate loops.

Diagnostics identify the loop(s), entity pair, intersection coordinate, and relationship kind (crossing, tangent, endpoint touch, or overlap). Expected adjacent-edge endpoints are ignored, including both shared endpoints of a two-edge arc/chord loop.

Intersection broadphase work is capped at 500,000 inspected curve pairs. Point-in-loop sampling and parent-loop classification share a 5,000,000-step budget covering curve contributions and candidate parent comparisons. Exceeding either cap returns an explicit error rather than allowing unbounded work on a dense or pathological sketch. Parent depths are resolved once and reused, avoiding repeated ancestry walks.

## Nested-loop and region classification

When no curve intersections or ambiguous contacts are found, an analytic winding-number point-in-loop query establishes containment. Each loop receives:

- `parent_loop_index`: the smallest enclosing loop, if one exists.
- `nesting_depth`: the number of enclosing loops.
- `role`: `OuterBoundary` at depth 0, `Hole` at odd depth, and `Island` at even depth greater than 0.

This uses the even/odd material rule. Loop orientation and containment are reported separately; a clockwise loop is not automatically a hole unless it is nested inside another loop.

## Important limits

A valid region-topology result is still not proof that a profile is safe to extrude or revolve. This service does **not** perform region booleans, face construction, shell/solid validation, or kernel-specific healing. Complex numerical near-coincidence and degeneracy cases still require broader property-based testing and comparison against the chosen B-rep kernel.

The application intentionally does not treat a viewport triangle mesh as an editable CAD solid. Display tessellation, collision geometry, and authoritative CAD topology remain separate representations.

## Next gates

1. Expand property-based and adversarial intersection tests, including near-tangent and near-coincident cases.
2. Validate profile regions against a B-rep kernel using representative externally authored sketches.
3. Surface per-loop selection/highlighting and actionable diagnostics in the Sketch Workbench.
4. Add face/solid creation, feature dependency records, recompute status, persistence migration, and undoable Extrude/Revolve only after the kernel proof and validation contract are demonstrated.

No Extrude or Revolve command should be enabled merely because a sketch has closed wires or a valid even/odd region classification.
