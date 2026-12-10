# Workstream: CAD Geometry

**Branch:** `work/cad-geometry`  
**Primary owner:** Geometry / CAD maintainer (assign explicitly in GitHub)  
**Priority:** P1 — after project asset contract is agreed  
**Status:** Planned

## Mission

Create a backend-independent geometry interface and prove that MechaLab can import, validate, tessellate, display, and persist representative mechanical geometry. Keep kernel-specific objects out of the project model.

## Scope

- Geometry API and opaque shape handles.
- Truck proof-of-concept and adapter.
- OCCT proof-of-concept and adapter boundary.
- STEP import and export investigation.
- STL/OBJ/GLB mesh import as appropriate.
- Shape validation and import diagnostics.
- Tessellation into render meshes with tolerances/quality settings.
- Bounding boxes, units, transforms, and geometric metadata.
- Content-addressed asset storage or another documented cache policy.
- Licensing and distribution notes for each backend.

## Hybrid strategy

Truck is the Rust-native candidate; OCCT is the optional mature backend candidate. Do not assume feature parity. Do not load both kernels for every project. Each backend must advertise capabilities and limitations. Cross-backend transfer should use a neutral exchange representation such as STEP where possible; do not pass backend-owned topology objects across the boundary.

Do not select the production default solely from a README feature list. Use representative models and measured results.

## Expected achievements

1. A small geometry API separates the application from Truck and OCCT types.
2. A representative STEP test fixture imports with documented units and diagnostics.
3. Imported solids can be tessellated and displayed in the desktop viewport.
4. Geometry asset IDs and hashes survive project save/reopen.
5. The same sample can be processed by the available backends or clearly report which operations are unsupported.
6. A decision report compares import success, geometry validity, tessellation, memory, runtime, and licensing.
7. Meshes are not mistaken for editable B-rep solids.

## Deliverables

- `mecha-geometry-api`.
- Truck adapter prototype.
- OCCT adapter proof-of-concept; it may initially be an optional worker or feature-gated build.
- STEP and mesh import fixture suite.
- Render-mesh/tessellation contract.
- Geometry benchmark and backend comparison.
- User-facing import error diagnostics.

## Acceptance criteria

- [ ] No Truck/OCCT native object is serialized as a persistent project reference.
- [ ] Geometry handles are backend-scoped and invalidated safely when backend instances close.
- [ ] STEP import records units/source metadata and warnings.
- [ ] Mesh import and tessellation are tested on valid, invalid, and unusually large fixtures.
- [ ] Shape bounds and transforms are numerically checked.
- [ ] Asset content hash and project-relative path are validated.
- [ ] Memory and import time are recorded on the reference machine.
- [ ] OCCT license notice/obligations are documented before distributing an OCCT-enabled build.
- [ ] Backend selection and unsupported operations are visible to callers.

## Dependencies and contracts

- Requires the project asset and stable-ID contract from desktop foundation.
- Coordinate with viewport/rendering before freezing mesh buffers.
- See [File Formats](docs/specifications/FILE_FORMATS.md), [Performance](docs/specifications/PERFORMANCE.md), and ADR-0002.

## Test strategy

Fixture-based import/export tests, round-trip geometric comparisons using tolerances, shape validity tests, transform/unit tests, malformed-file tests, and memory/time profiling.

## Explicit non-goals

A full parametric sketcher, feature tree, surface repair suite, or complete production CAD kernel is not part of this branch's first milestone.
