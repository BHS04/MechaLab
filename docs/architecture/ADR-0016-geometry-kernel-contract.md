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
6. Truck is the first Rust-native adapter candidate. OCCT remains an optional comparison/fallback candidate. Neither backend is declared the default until the same conformance cases and low-end resource measurements have been run.
7. The application loads only the selected backend(s) required by the active operation. Two kernels must not be resident just to render an existing mesh.

## Consequences

- The application must not grow a parallel B-rep implementation. MechaLab-specific feature history, sketch constraints, document commands, dependency scheduling, viewport interaction, and engineering workflows remain application responsibilities.
- Native payload migrations must preserve existing OCCT bytes and annotate them as `occt`; bytes must never be relabelled as a Truck format.
- Conformance tests can be shared across adapters while allowing documented capability differences.
- A backend-neutral contract is not a promise that every backend implements every operation. UI availability is derived from adapter capabilities.

## Initial conformance gate

For each adapter, evaluate: polygon extrusion with a hole; analytic arc extrusion; Boolean union/intersection/difference; shape validity; tessellation error and topology seams; STEP read/write where supported; save/reload round-trip; deterministic measurements; peak resident memory; CPU time; and behaviour on the low-end reference machine.

Truck-specific evaluation must include both `truck-modeling` and the relevant optional shape-operation/interchange crates. Missing fillet/chamfer or healing capabilities remain visible product limitations, not reasons to invent local substitutes before the kernel comparison is complete.

## References

- [Truck source](https://github.com/ricosjp/truck)
- [Truck modeling API](https://docs.rs/truck-modeling/latest/truck_modeling/)
- [Truck shape operations](https://docs.rs/truck-shapeops/latest/truck_shapeops/)
- [Open CASCADE documentation](https://occt3d.com/dev/doc/overview/html/)
- [Project Schema v12](../specifications/PROJECT_SCHEMA_V12.md)
