# Viewport Workplanes and Construction-Plane Semantics

**Status:** Initial view-only workplane implementation is committed. Arbitrary body-local reference-frame selection, bounded grid generation, major/minor spacing, and visibility control are implemented. Snapping and construction geometry are not implemented.

## Purpose

Extend the existing XY ground-grid reference into an explicit, view-only workplane overlay without coupling viewport presentation to the engineering document or silently creating geometric constraints.

The first implementation is an inspection aid. It must behave consistently on WGPU, integrated-GPU, and bounded CPU-preview paths.

## Coordinate contract

- Project world coordinates are meters in a right-handed, +Z-up frame.
- A workplane is an orthonormal frame represented by an origin in project-world meters and a right-handed basis: u, v, n.
- u cross v equals n; all three basis vectors must be finite, unit length within a documented tolerance, and mutually orthogonal.
- The default ground workplane is origin (0, 0, 0), u = +X, v = +Y, n = +Z.
- A displayed body-local reference frame may be used as the source of a workplane, but the derived world frame is resolved from the same cached component-world transform used by the viewport. The source frame is not mutated.
- Workplane identity and source (global, body-local, or explicitly placed view frame) must remain distinct from the display mesh and from persistent B-rep topology.

## Display model

A workplane overlay consists of:
1. A plane frame (origin, u, v, n).
2. A finite visible grid rectangle in plane coordinates.
3. Minor and major line intervals selected from a bounded, deterministic spacing ladder.
4. Optional axis/origin emphasis.
5. A display state (hidden, visible, or active-view) that is presentation-only.

Grid lines are generated in plane coordinates and transformed to world coordinates. They are not project components, geometry assets, bodies, joints, constraints, or selectable CAD edges.

## Grid spacing and bounds

- Choose grid spacing from a fixed 1-2-5 decade ladder in meters. The current implementation targets a 16 px minor interval; the design target range is 8–32 px.
- Major lines occur at a fixed integer multiple of the minor interval (initial default: 5).
- Compute visible plane extents from the orthographic camera footprint projected onto the plane. If the camera footprint is nearly parallel to the plane, clamp the visible extent and avoid unstable division.
- Bound generated line count before allocation. The current implementation generates at most 510 line segments for the single active plane; the hard global cap across multiple simultaneously visible workplanes remains future work.
- Use a deterministic origin-centered integer index range. Do not accumulate floating-point line positions by repeated addition.
- Reject non-finite transforms, invalid basis vectors, non-positive spacing, and overflowed line counts by omitting the overlay rather than affecting scene rendering.

## Rendering contract

- WGPU: use a dedicated line pass that loads scene color and depth, tests against scene depth, and does not write depth. Workplane lines behind opaque geometry must be occluded.
- CPU preview: draw bounded projected workplane lines before face fills, preserving the established painter-layering rule. This is an approximation and does not provide per-pixel depth testing.
- Grid rendering must not alter the scene depth buffer, mesh cache keys, geometry LOD, CPU BVH, or component picking results.
- Workplane overlays are not part of the GPU component-ID pass. Clicking a grid line must not select a component or create a joint.
- Keep the existing XY grid behavior as the default workplane so existing projects do not lose their orientation cue.

## Interaction boundary

The first increment is display-only:
- No snapping.
- No automatic joint creation.
- No inferred mates or constraints.
- No geometry creation or modification.
- No change to project schema or save files.
- No model/agent/MCP command is emitted by merely showing, hiding, or changing the displayed workplane.

Later snapping must be a separate explicit interaction contract with unit-aware tolerances, deterministic candidate ranking, undoable commands, and a clear distinction between visual grid snapping and geometric constraint creation.

## Performance and accessibility

- Workplane generation is CPU-bounded and independent of source mesh triangle count.
- Reuse line buffers and scratch capacity across frames.
- The Grid toggle hides or shows the active plane; the default ground grid remains enabled.
- Software/CPU adapters must not require WGPU line rendering or allocate GPU-only resources.
- Avoid per-frame heap allocation in steady-state rendering.

## Acceptance tests

1. Default ground workplane reproduces the current XY grid orientation and remains +Z-up. (Implemented.)
2. A 90-degree rotated workplane produces the expected world-space basis and grid orientation. (Implemented through the reference-frame transform test.)
3. A body-local frame under nested translation, rotation, and non-uniform scale resolves using the cached component transform.
4. Invalid, non-orthogonal, non-finite, or degenerate frames are rejected safely.
5. Spacing follows the fixed 1-2-5 ladder and remains within the target pixel range where the camera permits.
6. Very large and very small zoom levels remain bounded by the line-count cap.
7. Grid line positions are deterministic and origin-centered.
8. WGPU grid lines are depth-tested but never write scene depth.
9. CPU preview output stays within the same global segment cap and retains scratch capacity across frames.
10. Grid display does not affect component selection, BVH traversal, mesh cache residency, document revision, dirty state, or serialized project bytes.
11. Hiding all workplanes produces no overlay geometry and no change to document state.

## Non-goals

- Persistent construction geometry.
- Sketcher constraints or dimensional annotations.
- Workplane-based snapping.
- B-rep or topology selection.
- Perspective camera support.
- Occlusion culling or general clip-volume redesign.
