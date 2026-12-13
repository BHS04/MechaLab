# Viewport Rendering — Initial Geometry Preview

**Status:** Implemented bounded CPU fallback and the first depth-buffered WGPU viewport pass. GPU asset residency, frustum culling, depth-correct picking, topology selection, and measured performance gates remain open.

## Current implementation

The desktop viewport reads the canonical `MLMESH01` triangle-mesh objects referenced by project geometry assets. Imported meshes can be consumed from the in-memory staging objects immediately; reopened projects lazily load only referenced geometry through `load_project_geometry_mesh`, which verifies the sidecar object against its manifest digest and byte length.

The current viewport:

- Decodes vertex/index counts and validates payload length, index bounds, finite coordinates, and face-appearance ranges.
- Applies the full nested component transform chain (scale, quaternion rotation, translation) to geometry in SI coordinates.
- Uses per-instance uniform appearance when present; otherwise it displays persisted definition-local per-face sRGBA ranges.
- Provides orbit, pan, zoom, standard view presets, and reset controls with a camera-relative XYZ triad. The CPU fallback draws a grid; the initial WGPU pass currently overlays only the XYZ triad.
- Supports approximate CPU screen-space triangle picking; in WGPU mode the picker is explicitly labelled approximate and is not yet depth-correct.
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

## Rendering implementation and limitations

The desktop uses eframe's WGPU renderer when available and retains the bounded CPU preview as a fallback. The WGPU path adds a dedicated offscreen render pass with an `Rgba8UnormSrgb` color target, `Depth32Float` attachment, explicit view-projection uniform, depth comparison/write, and an egui composite callback. Its fixed 1600×900 target is independent of the window's physical pixel size; the viewport panel keeps the same 16:9 aspect ratio.

The WGPU path reuses one bounded frame vertex buffer sized for 250,000 triangles (21,000,000 bytes). The buffer is updated with `queue.write_buffer` each frame. Definition-local face colors are uploaded as unmultiplied sRGBA and converted to linear color in WGSL. The scene vertices are still transformed, shaded, and assembled into a per-frame CPU byte array; GPU-resident content-hash-keyed mesh buffers are not implemented yet. This is a depth-tested hybrid renderer, not yet a fully GPU-resident CAD renderer.

The initial WGPU pass does not yet render the grid, preserve a dedicated wire/edge overlay, or provide a GPU ID/depth pick target. Component picking still uses the approximate CPU screen-space path on click frames and can disagree with depth-tested visibility where geometry overlaps. It does not provide persistent topological face/edge/vertex selection.
Per-face appearance is displayed from the triangle-index ranges currently persisted in schema v8. This does not make those ranges persistent topological face identities after source geometry changes.

## Next renderer gates

1. **GPU mesh residency:** move definition-local mesh vertex/index buffers into a bounded cache keyed by the immutable `mesh_sha256`; share one mesh across repeated component instances, apply per-instance model transforms at draw time, and define deterministic eviction.
2. **Visibility and LOD:** add camera frustum culling and a deterministic LOD strategy that preserves critical small features where feasible. The current display LOD is triangle sampling, not a spatially aware simplifier.
3. **Depth-correct selection:** add a GPU ID/depth pick pass that returns owning component identity. Define a future topology selection contract separately; sampled display triangles must never be treated as authoritative CAD topology.
4. **Viewport overlays:** restore a depth-aware grid and edge/wire overlay without allowing overlays to corrupt scene depth.
5. **Performance gates:** measure frame time, peak host/GPU memory, first-mesh latency, upload bytes, cache hit/eviction behavior, and frame-budget saturation on the named low-memory reference machine before publishing performance claims.
6. **Regression scenes:** cover nested assemblies, repeated/shared definitions, mirrored/non-uniform component transforms, overlapping/intersecting surfaces, large triangle counts, face appearances, and GPU cache invalidation when a mesh SHA changes.

The current renderer is an inspection preview only. It does not create or edit B-rep geometry, solve constraints, infer joints, or replace the engineering document as the source of truth.
