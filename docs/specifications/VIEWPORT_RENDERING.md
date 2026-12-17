# Viewport Rendering — WGPU Mesh Inspection

**Status:** Implemented a bounded CPU fallback with configurable Fast/Balanced/Detailed display budgets, a cached BVH component picker, retained CPU frame scratch, depth-buffered WGPU rendering, shared definition-local GPU mesh residency, projected-AABB culling, asynchronous depth-correct GPU component picking, WGPU/CPU silhouette outlines, reference-frame axes, and a depth-aware XY ground grid. Persistent B-rep topology selection, general clip-volume handling, and reference-machine performance results remain open.

## Current implementation

The desktop viewport reads canonical `MLMESH01` triangle-mesh objects referenced by project geometry assets. Imported meshes can be consumed from in-memory staging objects; reopened projects lazily load only referenced geometry through `load_project_geometry_mesh`, which verifies the sidecar object against its manifest digest and byte length.

The viewport currently:

- Validates mesh headers, counts, payload lengths, index bounds, finite source vertices, and face-appearance ranges before making a preview mesh.
- Applies the full nested component transform chain (scale, quaternion rotation, translation) in SI coordinates. The GPU path supplies a model matrix and inverse-transpose normal matrix per component instance.
- Displays persisted definition-local per-face sRGBA ranges and supports component-level appearance overrides as per-instance uniforms.
- Provides orbit, pan, zoom, standard view presets, reset controls, and a camera-relative XYZ triad. Both renderers draw an XY ground grid: the CPU fallback uses an egui preview, while WGPU uses a separate line pass that loads scene color/depth, tests against scene depth, and never writes depth. The XYZ triad remains a lightweight egui overlay.
- Uses an asynchronous one-pixel `R32Uint` GPU ID pass on adapters that support the required render/copy usages. It reuses the scene's depth attachment, so the returned component is the frontmost rendered display-mesh instance at the clicked pixel. Readback occurs only after clicks; request generations discard stale results, and the newest click is queued while the single readback buffer is busy. Adapters without this format support use the CPU depth-interpolated display-mesh picker, which remains approximate.
- Uses deterministic triangle-sampling LOD, a hard frame triangle budget, and a bounded CPU preview cache. CPU preview users can select Fast (10k), Balanced (25k, default), or Detailed (50k) display triangles; only visible components share the selected budget, and unused quota is redistributed to later visible targets. The immutable source geometry is not modified by display sampling.
- Computes a conservative local AABB over every source vertex during decode. On normal WGPU frames, it transforms the eight AABB corners per component to fit the scene; it does not transform every sampled triangle on the CPU just to update camera bounds.
- Rejects GPU instances whose projected AABB does not intersect the orthographic viewport rectangle. The AABB test is conservative; the GPU rasterizer still clips visible geometry. Mesh uploads are deferred until after the visibility test, and the 250,000-triangle frame budget is charged only to visible instances.
- Shares one GPU definition mesh across repeated component instances. Instance-specific model/normal transforms, appearance overrides, and selection highlighting are applied at draw time.
- Composes component world transforms once per frame and reuses the cached affine transforms for camera bounds, CPU projection, GPU matrices, CPU picking, and reference-frame axes. Shared ancestor transforms are resolved once for sibling occurrences; invalid/missing/cyclic parent chains are rejected. Local matrices are constructed directly from quaternion and scale. The forward transform cache does not eagerly invert each component: CPU picking computes an inverse only on click, while GPU normal-matrix generation computes it when preparing GPU instance data.
- Retains CPU render/pick targets, projected triangles, transform-cache storage, and egui face/outline mesh capacities across frames. The optional Perf overlay reports last/P95 CPU frame and CPU pick timings, BVH traversal counts/build cost, source/display triangle counts, and approximate mesh/BVH and scratch payload. These are host-side capacity estimates, not process RSS or GPU-memory measurements.
- Optional mesh outlines are derived from the sampled display triangles. The WGPU outline pass draws line geometry before the face pass with depth writes disabled and an always-pass comparison; the subsequent depth-tested face pass paints over hidden/internal lines. The CPU fallback uses the same painter-order principle with batched screen-space edge quads before face fills. Both are silhouette/open-boundary aids, not authoritative CAD wire topology; translucent faces can reveal rear outlines.
- Optional reference-frame axes draw persisted body-local frames through the cached component transform. The overlay is off by default and capped at 256 frame markers; it does not create or modify joints.

## Resource budgets

The current desktop preview and WGPU defaults are:

| Limit | Value |
|---|---:|
| Display triangles per asset | 100,000 |
| Cached CPU display triangles | 1,000,000 |
| CPU Fast / Balanced / Detailed triangles projected per frame | 10,000 / 25,000 / 50,000 |
| WGPU visible triangles submitted per frame | 250,000 |
| WGPU ground-grid vertex buffer capacity | 1,024 vertices (40 KiB) |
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

The full-source AABB is independent of display LOD, so omitted triangles do not shrink the camera-fit bounds. On normal WGPU frames, the projected AABB is used to reject off-screen instances before GPU upload. This is orthographic screen-rectangle culling; it is not a general near/far clip-volume system. The CPU fallback transforms only the visible, budget-admitted triangle samples. Its default Balanced budget is 25,000 display triangles per frame, with Fast at 10,000 and Detailed at the 50,000 ceiling. Per-frame sampling walks the deterministic spatially grouped BVH triangle order, and CPU picking applies the same order-position stride so it tests exactly the samples submitted to the painter. BVH nodes store their contiguous order interval, allowing a coarse-stride pick to skip a whole subtree when that interval contains no selected sample position, before ray/AABB tests. This improves coverage when source triangle order is clustered by face/import batch and avoids a second LOD tree; the earlier decode-time asset cap still uses bounded source-order sampling. The WGPU path uses the independent 250,000-triangle visible-instance budget.

## Remaining limitations

- The current visibility test uses a projected conservative AABB against the orthographic viewport rectangle. It does not implement a separate near/far clip-volume rejection stage or occlusion culling.
- GPU component picking is depth-correct for the rendered display mesh, not for authoritative CAD topology. On adapters without supported `R32Uint` render/copy usages, the fallback interpolates depth over sampled CPU display triangles and can be less accurate than the GPU path. GPU IDs are transient draw-submission IDs mapped back to component UUIDs; they are not persistent topology identities.
- Sampled display triangles are not persistent B-rep topology. Face/edge/vertex selection must use a separate topology identity contract and must never treat preview triangle indices as authoritative.
- The WGPU grid is currently an XY ground-plane reference only; it does not follow arbitrary workplanes or provide grid snapping, configurable major/minor styling, or construction-plane semantics.
- The outline overlay is a silhouette/open-boundary effect derived from sampled display triangles. The WGPU path draws edge lines before the face pass and relies on the later depth-tested face fill to cover hidden/internal lines; the CPU fallback uses screen-space painter layering. Neither is a full CAD wireframe, triangle edges are not persistent B-rep edge identities, and translucent faces can reveal rear outlines.
- Face appearance is currently rendered from persisted schema-v8 triangle-index ranges. Those ranges are not persistent topological face identities after source geometry changes.
- A manual ignored release benchmark reports CPU BVH build, CPU geometry-build/sort/egui-mesh, BVH-pick timings, and approximate retained mesh/BVH payload on a synthetic 50k-triangle mesh. No reference-machine results have been recorded; actual frame presentation, first-mesh latency, upload bytes, peak process RSS, GPU memory, cache-hit/eviction behavior, and hardware GPU timings still require measurement. Current budgets are defensive bounds, not a performance claim.

## Next renderer gates

1. **Visibility and LOD:** extend projected-AABB rejection with explicit clip-volume tests if the camera model grows beyond the current orthographic projection; improve triangle sampling with a spatially aware LOD strategy that preserves critical small features where feasible. Keep CPU and GPU display budgets independent and keep CPU picking aligned with the exact displayed sampling policy.
2. **Topology selection:** define persistent face/edge/vertex identities and map them to component and kernel topology without treating sampled display triangles or transient GPU draw IDs as authoritative CAD topology.
3. **Viewport overlays:** extend the current outline/reference-frame overlays with configurable workplane grids and construction-plane semantics, without allowing overlays to corrupt scene depth.
4. **Performance gates:** measure frame time, peak host/GPU memory, first-mesh latency, upload bytes, cache hit/eviction behavior, and frame-budget saturation on the named low-memory reference machine before publishing performance claims.
5. **Regression scenes:** cover nested assemblies, repeated/shared definitions, mirrored and non-uniform component transforms, overlapping/intersecting surfaces, off-screen and partially visible AABBs, large triangle counts, face appearances, LOD-specific cache keys, and GPU cache invalidation when the source SHA or face-style digest changes.

The viewport is an inspection renderer only. It does not create or edit B-rep geometry, solve constraints, infer joints, or replace the engineering document as the source of truth.
