# Viewport Rendering — Initial Geometry Preview

**Status:** Implemented initial bounded desktop preview. This is not yet the production CAD renderer.

## Current implementation

The desktop viewport reads the canonical `MLMESH01` triangle-mesh objects referenced by project geometry assets. Imported meshes can be consumed from the in-memory staging objects immediately; reopened projects lazily load only referenced geometry through `load_project_geometry_mesh`, which verifies the sidecar object against its manifest digest and byte length.

The current preview:

- Decodes vertex/index counts and validates payload length, index bounds, finite coordinates, and face-appearance ranges.
- Applies the full nested component transform chain (scale, quaternion rotation, translation) to geometry in SI coordinates.
- Uses per-instance uniform appearance when present; otherwise it displays persisted definition-local per-face sRGBA ranges.
- Provides orbit, pan, zoom, and view reset controls with a camera-relative XYZ triad and grid.
- Supports approximate screen-space triangle picking; clicking a projected triangle selects its owning MechaLab component and updates the existing selection highlight.
- Uses a bounded display LOD per mesh and a hard frame triangle budget; large source meshes are sampled for display while the immutable source mesh remains unchanged in the project.
- Keeps a shared preview cache within a fixed triangle budget and prioritizes the selected component. A changed mesh SHA invalidates the old cached preview; stale background load results cannot replace the new content.

## Resource budgets

The current desktop preview defaults are:

| Limit | Value |
|---|---:|
| Display triangles per asset | 100,000 |
| Cached display triangles | 1,000,000 |
| Triangles submitted per frame | 250,000 |
| Parser vertex ceiling | 20,000,000 |
| Parser index ceiling | 60,000,000 |

These are safety ceilings, not measured performance guarantees. A preview cache limit does not limit the authoritative project asset size. Geometry not admitted to the preview cache remains in the content-addressed project sidecar and can still be used by other services.

## Rendering limitations

The initial version builds egui meshes on the CPU and submits a batched mesh to eframe's renderer. It sorts triangles by centroid depth; it does not have a dedicated depth buffer, robust hidden-surface removal, GPU mesh residency, frustum culling, depth-correct picking, or topology-aware face/edge/vertex selection. Screen-space component picking uses the same approximate painter ordering and can be ambiguous where projected triangles overlap. Triangle sorting is a useful first inspection preview, but intersecting/overlapping geometry can show incorrect visibility.

Per-face appearance is displayed from the triangle-index ranges currently persisted in schema v8. This does not make those ranges persistent topological face identities after source geometry changes.

## Next renderer gates

1. Add a dedicated WGPU render pass with a depth attachment and explicit camera/view/projection uniforms.
2. Move mesh buffers to GPU-owned, content-hash-keyed resources with bounded upload and eviction.
3. Add frustum culling and a deterministic LOD strategy that preserves critical small features where feasible.
4. Add GPU/CPU picking with component identity and a future topology selection contract; do not treat sampled display triangles as authoritative CAD topology.
5. Measure frame time, peak memory, first-mesh latency, and cache behavior on the named low-memory reference machine before publishing performance claims.
6. Add regression scenes for nested assemblies, mirrored/non-uniform component transforms, overlapping surfaces, large triangle counts, and per-face appearance.

The current renderer is an inspection preview only. It does not create or edit B-rep geometry, solve constraints, infer joints, or replace the engineering document as the source of truth.
