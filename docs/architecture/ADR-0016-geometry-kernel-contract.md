# ADR-0016 — Backend-neutral geometry kernel contract

**Status:** Accepted for the initial geometry boundary; backend implementations and backend selection remain provisional.

## Context

MechaLab needs editable parametric CAD and persistent native B-rep results. Reimplementing a B-rep kernel inside the application would duplicate a large, specialised body of geometry, topology, tolerance, Boolean, healing, and interchange work. A kernel's native types also cannot become part of the stable project schema or plugin boundary.

The earlier hybrid-kernel decision evaluates Truck and OCCT. That comparison must remain evidence-driven: a library's Rust implementation or a successful prism example is not proof that it covers the complete CAD workload.

## Decision

1. The `mecha-geometry` crate defines a backend-neutral, object-safe `GeometryKernel` contract. It owns request/result types, capability reporting, SI-unit conventions, shape-validation reports, tessellation output, and serialized-shape metadata.
2. Backend adapters own their native topology and keep it inside opaque, process-local `BackendShape` handles. A handle is tagged with its owning backend and cannot be passed to another backend without an explicit supported serialization/conversion path.
3. Persistent B-rep bytes are immutable content-addressed project assets. The manifest records the backend ID separately from the versioned serialization format and backend version. The lightweight display mesh is a separate asset and can be regenerated at another level of detail.
4. The domain model remains backend-independent. It stores design intent, stable MechaLab IDs, provenance, and references to geometry assets—not Truck or OCCT native objects.
5. The API v1 contract includes analytic line/circular-arc profile segments, extrusion requests, Boolean operation requests, shape validation, tessellation, and native serialization/deserialization. Adapter capability declarations are authoritative; unsupported operations must return a typed error rather than silently approximate.
6. Truck is the first Rust-native adapter candidate and now has an opt-in implementation in `mecha-geometry-truck`. The adapter uses pinned upstream Truck modeling and meshing crates; its shape-operations dependency is behind a separate `boolean-ops` feature. OCCT remains an optional comparison/fallback candidate. Neither backend is declared the default until the same conformance cases and low-end resource measurements have been run.
7. The desktop exposes opt-in `truck-kernel` and `truck-boolean` build features. This currently makes the adapter available to application code; it does not yet select a kernel at runtime or route the persistent ExtrudeFeature evaluator through it.
8. The application loads only the selected backend(s) required by the active operation. Two kernels must not be resident just to render an existing mesh.

## Consequences

- The application must not grow a parallel B-rep implementation. MechaLab-specific feature history, sketch constraints, document commands, dependency scheduling, viewport interaction, and engineering workflows remain application responsibilities.
- Native payload migrations must preserve existing OCCT bytes and annotate them as `occt`; bytes must never be relabelled as a Truck format.
- Conformance tests can be shared across adapters while allowing documented capability differences.
- A backend-neutral contract is not a promise that every backend implements every operation. UI availability is derived from adapter capabilities.
- Truck's Boolean implementation is opt-in because its shape-operations stack adds cost and has geometric case limitations. The base Truck adapter does not advertise Boolean capabilities unless the feature is compiled in.
- Truck's current adapter has no STEP import/export implementation. Keep the existing OCCT/XCAF STEP path until a supported Truck STEP input path is available and verified.
- Truck's current tessellator consumes chordal deviation but not the API's angular-deflection hint. Its triangle limit is checked after tessellation, so a hard pre-allocation budget remains future work.

## Initial Truck adapter scope

The optional Truck adapter currently implements analytic line/circular-arc profile wires, linear extrusion with inner loops, closed-solid/geometric-consistency checks, triangle tessellation, and versioned JSON serialization of Truck's compressed solid representation. The optional Boolean feature maps union/intersection to Truck's `or`/`and` operations and difference to intersection with an inverted right-hand solid.

The adapter pins `truck-modeling 0.6.0`, `truck-meshalgo 0.4.0`, and (only with Boolean support) `truck-shapeops 0.4.0`. The project manifest stores the backend ID `truck`, format `truck-solid-json-v1`, and the adapter's pinned version string. This format is specific to Truck; it must never be assigned to OCCT payload bytes.

The adapter's validation report currently confirms closed/manifold topology and geometric consistency, but does not report volume or exact bounds. Tessellation's maximum-triangle limit is currently enforced on the generated result, not as an allocation-time guarantee. These are known follow-up items, not claims of bounded worst-case work.

Truck's upstream Boolean algorithm requires transversal face intersections; tangent or coincident faces can fail. Failure is propagated as an error, not silently approximated. STEP import/export is not part of this adapter. Existing STEP/XCAF import remains on the OCCT route.

## Initial conformance gate

For each adapter, evaluate: polygon extrusion with a hole; analytic arc extrusion; Boolean union/intersection/difference; shape validity; tessellation error and topology seams; STEP read/write where supported; save/reload round-trip; deterministic measurements; peak resident memory; CPU time; and behaviour on the low-end reference machine.

Truck-specific evaluation must include both `truck-modeling` and the relevant optional shape-operation/interchange crates. Missing fillet/chamfer or healing capabilities remain visible product limitations, not reasons to invent local substitutes before the kernel comparison is complete.

## Build and test

```bash
cargo test -p mecha-geometry-truck
cargo test -p mecha-geometry-truck --features boolean-ops
cargo check -p mechalab-desktop --features truck-kernel
cargo check -p mechalab-desktop --features truck-boolean
```

## References

- [Truck source](https://github.com/ricosjp/truck)
- [Truck modeling API](https://docs.rs/truck-modeling/latest/truck_modeling/)
- [Truck shape operations](https://docs.rs/truck-shapeops/latest/truck_shapeops/)
- [Open CASCADE documentation](https://occt3d.com/dev/doc/overview/html/)
- [Project Schema v12](../specifications/PROJECT_SCHEMA_V12.md)
