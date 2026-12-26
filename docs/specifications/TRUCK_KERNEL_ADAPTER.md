# Truck Geometry Kernel Adapter

**Status:** Initial adapter implementation; not a selected default kernel.  
**Adapter crate:** `mecha-geometry-truck`  
**Contract crate:** `mecha-geometry`

## Purpose and boundary

MechaLab uses the upstream Rust Truck CAD kernel instead of implementing a second B-rep kernel. The adapter translates MechaLab's neutral requests into Truck's native modeling/topology types and returns neutral measurements/meshes or an explicitly tagged Truck serialization payload.

Truck topology stays inside the adapter's worker-confined `BackendShape`. The domain model stores design intent and project asset references, not Truck-native handles. A cached viewport mesh is not a substitute for the native solid.

## Dependencies and build features

The adapter pins these upstream library versions:

| Upstream crate | Version | Purpose |
|---|---:|---|
| `truck-modeling` | `0.6.0` | Analytic geometry, topology construction and sweeps/extrusion |
| `truck-meshalgo` | `0.4.0` | Display tessellation |
| `truck-shapeops` | `0.4.0` | Boolean operations; optional feature only |

Build the base adapter and its tests:

```bash
cargo test -p mecha-geometry-truck
cargo check -p mechalab-desktop --features truck-kernel
```

Enable the additional Boolean dependency only when needed. Upstream `truck-shapeops` itself depends on `truck-meshalgo` with its default feature set, which enables more than tessellation (including VTK support in the current upstream manifest). Cargo feature unification means that dependency expansion is present in the Boolean-enabled build, even though the direct MechaLab meshing dependency disables defaults:

```bash
cargo test -p mecha-geometry-truck --features boolean-ops
cargo check -p mechalab-desktop --features truck-boolean
```

The default desktop build does not enable Truck. The `truck-kernel` feature makes the adapter available to application code. `truck-boolean` enables both the adapter and Boolean stack. These are build-time features, not a runtime backend selector.

## Current operations

- **Profile extrusion:** Builds a planar profile from ordered line segments and circular arcs, including inner loops, then sweeps it along the requested unit direction and distance.
- **Solid checks:** Verifies Truck's closed/manifold topology construction and its geometric-consistency predicate.
- **Tessellation:** Uses Truck's chordal-deviation triangulator and converts triangle positions/indices into the neutral `TriangleMesh`.
- **Native serialization:** Encodes Truck's serde-backed compressed-solid representation as JSON and tags it as backend `truck`, format `truck-solid-json-v1`, and the adapter's pinned version string.
- **Boolean operations (optional):** Maps union and intersection to Truck's `or`/`and`; difference intersects the left solid with an inverted right solid. Requests fail with diagnostics when Truck cannot construct a valid result.

The adapter tests cover a rectangular extrusion, an analytic full-circle profile, a circular inner loop, validation, tessellation, serialization round-trip, foreign-backend rejection, and (when enabled) Boolean operations on overlapping solids.

## Known limitations

1. **No STEP import through Truck yet.** Existing STEP/IGES import remains on the optional OCCT/XCAF route. Do not represent STEP import as a Truck capability until there is a supported published input implementation and interoperability tests.
2. **Boolean robustness is limited.** Truck's upstream shape-operations algorithm requires transversal face intersections; tangent or coincident faces may fail. These failures are returned instead of silently approximated.
3. **Tessellation settings differ.** Truck consumes chordal deviation; the neutral angular-deflection hint is currently not consumed. The configured maximum-triangle count is checked after tessellation, not as an allocation-time safety guarantee.
4. **Validation measurements are incomplete.** The adapter currently reports topological/geometric consistency, but does not provide volume or exact bounds.
5. **No runtime dispatcher yet.** The adapter is not wired to persistent `ExtrudeFeature` recomputation or a user-selectable runtime kernel. This must be completed before describing the desktop as using Truck for authored CAD.
6. **No performance claim yet.** Low-end CPU time, peak memory, mesh quality, and serialization size must be benchmarked against OCCT on a named 4 GB-class reference machine before choosing a default.

## Persistent asset metadata

Native Truck shape payloads use:

- `brep_kernel_id = "truck"`
- `brep_format = "truck-solid-json-v1"`
- `brep_kernel_version = "truck-modeling/0.6.0;truck-meshalgo/0.4.0"` for the base adapter.
- `brep_kernel_version = "truck-modeling/0.6.0;truck-shapeops/0.4.0;truck-meshalgo/0.4.0"` when `boolean-ops` is compiled in.

The version string identifies the actual adapter dependency set used to create the payload. A payload must never be relabelled as an OCCT BREP. Backend conversion must be explicit and create a new immutable asset.

## Next conformance gate

Before runtime integration, extend the common backend suite to cover non-rectangular arcs, multiple holes, reversed extrusion, Boolean failure cases, serialization corruption/version rejection, tessellation deviation/limits, and STEP interop through the actual supported importer. Then compare CPU/RAM against OCCT and route only successful Truck capabilities through the application service.

## Upstream references

- [Truck source](https://github.com/ricosjp/truck)
- [Truck modeling crate](https://docs.rs/truck-modeling/0.6.0/truck_modeling/)
- [Truck mesh algorithm crate](https://docs.rs/truck-meshalgo/0.4.0/truck_meshalgo/)
- [Truck shape operations crate](https://docs.rs/truck-shapeops/0.4.0/truck_shapeops/)

### Native topology addresses (v1)

The adapter now exposes a separate **TopologyInspection** capability. Its
owned catalog enumerates the validated solid's shells, native vertex
positions, edges (vertex indices and curve class), and oriented face wires
(including holes and shared edges). It is independent of render-triangle
ordering or tessellation. The neutral catalog checks index bounds, closed
wires, and opposite oriented edge incidence. The Truck decoder checks
compressed edge and vertex indices before calling the upstream extractor.

`NativeTopologyReview` reads the verified immutable native sidecar (or
staged native object) for an up-to-date feature result. The address envelope
includes project, feature and result asset UUID, input fingerprint,
evaluator, actual B-rep SHA-256 and byte length, backend/format/version,
plus shell, kind and catalog index. A reference survives saving and
reopening that exact result. Stale features, changed result assets,
different projects, missing elements and mismatching object bytes are
rejected. No reference is automatically remapped after recomputation,
including Boolean split/merge: semantic topology naming is a separate
milestone. These are definition-local addresses, not component placements.

Read-only command (requires the matching Truck feature configuration):
```sh
cargo run -p mecha-application --features truck-kernel --example inspect_native_topology -- project.json FEATURE_UUID
```
Use `truck-boolean` instead of `truck-kernel` when inspecting a project whose
payload was produced by the Boolean-enabled kernel. This command lists
native face references and shell counts. Persistent feature references
across recompute are not yet implemented.

### Desktop native topology workbench

In a Truck-enabled desktop build, open **Extrude Feature → Feature history
→ Inspect native topology** on an up-to-date feature. A bounded background
worker reads the staged result or its verified saved sidecar (32 MiB native
payload limit); a stale session/revision/result is discarded. The panel
browses shells, face/edge/vertex indices and can copy the verified native
reference JSON. A selected visible occurrence displays an X-ray purple
outline using its actual component world transform. Straight edges use their
native vertices, and curved edges use up to 33 native parametric samples
(display only, global sample budget). If curve sampling is unavailable,
only endpoints are shown and the outline is explicitly marked partial.
Upstream hidden solid results remain catalog-only. The overlay does not
replace display meshes or determine dimensions. For direct edge or vertex selection, choose that category, choose a visible
occurrence, and enable **Pick in viewport (X-ray)** (close Sketch Workbench
first). The picker uses projected vertices/straight edges and sampled native
curves, not display triangle IDs. It is bounded to 32,768 pick primitives and
an eight-logical-pixel search radius. Multiple different addresses within one
pixel of the nearest candidate are deliberately refused; rotate/zoom or use the
catalog. Multiple segments of one curve count as one edge. Unavailable curved
edges are excluded and counted. Native picking supersedes ordinary component
picking, and stale session/result/category/occurrence events are rejected.
For faces, select **Face → Pick front face of selected occurrence**. The
kernel tessellates individual trimmed B-rep faces in compressed topology
order at the same 0.5 mm chord tolerance used by the desktop feature worker;
each tessellated face's oriented wire indices are checked against the native
face. A global 32,768-triangle retained-data budget and a topology complexity
preflight withhold picking for large or incomplete results. If any face lacks
valid trimmed triangles, face picking is disabled for the whole occurrence
rather than selecting a rear face behind a missing front face. Screen-space
triangle containment and interpolated camera depth select the frontmost
native face of the inspected occurrence. Coincident depth candidates are
refused. Through holes have no cap triangles across the opening; no
pixel-radius dilation is applied to face picks. Other components are not
occlusion-tested, and tessellated boundaries remain approximate. Full
scene-depth-aware selection remains separate work.

The exact Top camera now derives its horizontal basis directly from yaw;
it no longer normalizes a nearly-zero horizontal view vector at a vertical
pitch. Regression tests check an orthonormal basis and actual face clicks
through the desktop viewport.

### Fixed planar-face sketch datum

A verified planar native face exposes its analytic plane origin, unit local
basis and oriented normal (not a fitted mesh normal). In Native topology,
select one visible occurrence with an existing rigid assembly body. Choose
outward or inward normal and an optional outward offset in millimetres.
**Create fixed datum and sketch** creates the body-local reference frame
and empty sketch in one undoable transaction, then opens Sketch.

This is an **authored fixed datum**. It follows the body's rigid placement,
not an extrusion thickness change or a face's new position after rebuild.
Reinspect and author a new datum if the intended surface moves. A shared
generated asset, superseded occurrence, curved face, missing body, non-rigid
placement or stale document revision cannot create the datum. The selected
occurrence is displayed explicitly; picking still does not check occlusion
by other components. For a blind Pocket with inward orientation, include
the outside-start offset in the total cutter length. Trimmed-profile
clearance and Boolean validity are checked by the existing feature workflow;
the plane alone does not guarantee a legal cut. No general topological
naming or semantic cap attachment is claimed.

Regression fixture: a 60 × 35 × 6 mm native plate, rotated 90° about Z
and translated in its assembly. A 0.2 mm outward start and inward normal,
with a 2.2 mm cutter, produce a 12 × 8 mm off-center relief with a floor
at target-local Z = 4 mm. The native result includes all four expected
floor corners. The datum/sketch transaction survives undo and redo,
the project and native sidecars reopen, and a stale transaction is refused.
A translated twin sharing the generated asset, a missing rigid body,
an edge selection and nonfinite offset all refuse datum creation.
