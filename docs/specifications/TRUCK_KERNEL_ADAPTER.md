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
