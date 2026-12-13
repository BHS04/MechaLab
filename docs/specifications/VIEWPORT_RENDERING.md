# Viewport Rendering — WGPU Mesh Inspection

**Status:** Implemented bounded CPU fallback, a depth-buffered WGPU pass, shared definition-local GPU mesh residency, per-instance transforms/appearance, deterministic LRU eviction, source-wide local AABB fitting, and projected-AABB culling with visible-only uploads. Depth-correct picking, topology selection, depth-aware overlays, full clip-volume handling where required, and measured performance gates remain open.

## Current implementation

The desktop viewport reads canonical `MLMESH01` triangle-mesh objects referenced by project geometry assets. Imported meshes can be consumed from in-memory staging objects; reopened projects lazily load only referenced geometry through `load_project_geometry_mesh`, which verifies the sidecar object against its manifest digest and byte length.

The viewport currently:

- Validates mesh headers, counts, payload lengths, index bounds, finite source vertices, and face-appearance ranges before making a preview mesh.
- Applies the full nested component transform chain (scale, quaternion rotation, translation) in SI coordinates. The GPU path supplies a model matrix and inverse-transpose normal matrix per component instance.
- Displays persisted definition-local per-face sRGBA ranges and supports component-level appearance overrides as per-instance uniforms.
- Provides orbit, pan, zoom, standard view presets, reset controls, and a camera-relative XYZ triad. The CPU fallback draws the grid; the WGPU pass currently overlays the axes only.
- Uses approximate CPU screen-space triangle picking. In WGPU mode this remains explicitly labelled approximate and is not depth-correct.
- Uses deterministic triangle-sampling LOD, a hard frame triangle budget, and a bounded CPU preview cache. The immutable source geometry is not modified by display sampling.
- Computes a conservative local AABB over every source vertex during decode. On normal WGPU frames, it transforms the eight AABB corners per component to fit the scene; it does not transform every sampled triangle on the CPU just to update camera bounds.
- Rejects GPU instances whose projected AABB does not intersect the orthographic viewport rectangle. The AABB test is conservative; the GPU rasterizer still clips visible geometry. Mesh uploads are deferred until after the visibility test, and the 250,000-triangle frame budget is charged only to visible instances.
- Shares one GPU definition mesh across repeated component instances. Instance-specific model/normal transforms, appearance overrides, and selection highlighting are applied at draw time.

## Resource budgets

The current desktop preview and WGPU defaults are:

| Limit | Value |
|---|---:|
| Display triangles per asset | 100,000 |
| Cached CPU display triangles | 1,000,000 |
| Triangles submitted per frame | 250,000 |
| GPU mesh cache | 256 MiB |
| GPU component instances per frame | 16,384 |
| Offscreen WGPU target | 1600 × 900 |
| Parser vertex ceiling | 20,000,000 |
| Parser index ceiling | 60,000,000 |

These are safety ceilings, not measured performance guarantees. A preview-cache limit does not limit the authoritative project asset size. Geometry not admitted to the CPU or GPU preview caches remains in the content-addressed project sidecar and can still be used by other services.

## WGPU renderer and cache

The desktop uses eframe's WGPU renderer when available and retains the bounded CPU preview as a fallback. The WGPU path uses an offscreen `Rgba8UnormSrgb` color target and `Depth32Float` attachment, explicit view-projection uniforms, depth testing/writes, and an egui composite callback. The viewport panel maintains a 16:9 aspect ratio for the fixed 1600 × 900 render target.

Definition-local mesh data is uploaded in a 40-byte vertex layout containing position, normal, and straight-alpha sRGBA face color. The WGSL shader transforms positions and normals per instance, performs lighting and selection highlighting, and converts sRGB color to linear output. Component-level appearance overrides are not baked into the shared geometry buffer.

GPU cache keys are the tuple:

1. Immutable source `mesh_sha256`.
2. Canonical SHA-256 digest of the face-appearance index ranges and colors.
3. The deterministic display-LOD sampling stride.

This prevents reuse when source geometry, definition face styling, or sampled display detail differs. Repeated component instances sharing the same key reuse the same GPU vertex buffer. The GPU cache has a hard 256 MiB cap and deterministic least-recently-used eviction; resources needed by the current frame are marked active before new uploads can trigger eviction. Per-instance dynamic uniforms are aligned to the active adapter's uniform-buffer offset requirement.

The full-source AABB is independent of display LOD, so omitted triangles do not shrink the camera-fit bounds. On normal WGPU frames, the projected AABB is used to reject off-screen instances before GPU upload. This is orthographic screen-rectangle culling; it is not a general near/far clip-volume system. The exact sampled triangle list is still transformed on click frames for the approximate CPU picker, and the CPU fallback continues to transform and painter-sort its preview triangles.

## Remaining limitations

- The current visibility test uses a projected conservative AABB against the orthographic viewport rectangle. It does not implement a separate near/far clip-volume rejection stage or occlusion culling.
- Component picking is approximate screen-space CPU picking and can disagree with depth-tested visibility where triangles overlap. There is no GPU ID/depth pick target yet.
- Sampled display triangles are not persistent B-rep topology. Face/edge/vertex selection must use a separate topology identity contract and must never treat preview triangle indices as authoritative.
- The WGPU path has not yet restored the grid or added depth-aware wire/edge overlays. The CPU fallback still renders its grid.
- Face appearance is currently rendered from persisted schema-v8 triangle-index ranges. Those ranges are not persistent topological face identities after source geometry changes.
- No frame-time, first-mesh latency, upload-byte, peak host/GPU memory, cache-hit, or eviction benchmark has been published. Current budgets are defensive bounds, not a performance claim.

## Next renderer gates

1. **Visibility and LOD:** extend projected-AABB rejection with explicit clip-volume tests if the camera model grows beyond the current orthographic projection; improve triangle sampling with a spatially aware LOD strategy that preserves critical small features where feasible.
2. **Depth-correct selection:** add a GPU ID/depth pick pass that returns owning component identity. Define persistent topology selection separately; sampled display triangles must never be treated as authoritative CAD topology.
3. **Viewport overlays:** restore a depth-aware grid and add edge/wire overlays without allowing overlays to corrupt scene depth.
4. **Performance gates:** measure frame time, peak host/GPU memory, first-mesh latency, upload bytes, cache hit/eviction behavior, and frame-budget saturation on the named low-memory reference machine before publishing performance claims.
5. **Regression scenes:** cover nested assemblies, repeated/shared definitions, mirrored and non-uniform component transforms, overlapping/intersecting surfaces, off-screen and partially visible AABBs, large triangle counts, face appearances, LOD-specific cache keys, and GPU cache invalidation when the source SHA or face-style digest changes.

The viewport is an inspection renderer only. It does not create or edit B-rep geometry, solve constraints, infer joints, or replace the engineering document as the source of truth.
