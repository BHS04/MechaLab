# Persistent Topological Face References

Status: design contract; no face-attached sketch may be published until the backend resolver and project persistence implementation satisfy this contract.

## Problem

A face index, traversal order, mesh triangle range, or native kernel face handle is not a persistent CAD reference. Boolean operations, feature recomputation, import healing, and kernel serialization can reorder or replace topology. Truck face IDs identify runtime topology entities; they are not a cross-recompute naming guarantee. MechaLab must never silently attach a sketch to "face 3" after an upstream edit.

## Identity layers

A persistent support reference must carry all of the following:

- **Owner feature ID**: the feature whose result owns the support.
- **Geometry asset ID**: the exact immutable result asset currently referenced by that feature.
- **BREP digest**: SHA-256 of the exact serialized BREP bytes. This prevents resolving a reference against a different shape revision.
- **Naming contract ID and version**: identifies the backend-independent signature algorithm and its normalization/tolerance rules.
- **Face signature**: SHA-256 of a canonical, backend-neutral descriptor of the face and its local topology context.

The signature is not a substitute for the BREP digest. It is used to remap a support only when a new feature result is intentionally accepted as a successor.

## Canonical face descriptor

The backend adapter must produce a neutral descriptor, not expose Truck or OCCT objects:

1. Surface class and normalized analytic parameters when available (plane, cylinder, cone, sphere, torus); otherwise a bounded, versioned sampled-surface descriptor.
2. Orientation-independent geometric extent and area.
3. Canonical boundary-loop descriptors, including curve classes, normalized curve parameters, edge lengths, and adjacency counts.
4. A quantized coordinate frame and tolerance profile derived from the feature evaluator contract.
5. Adjacency context sufficient to distinguish geometrically coincident but topologically different faces.

All floating-point inputs must be finite. Canonicalization must normalize sign ambiguities (axis direction, plane normal, quaternion sign), units (metres), loop start positions, loop direction, and ordering. Quantization tolerances must be explicit and included in the naming-contract version. Hashing raw floating-point memory or runtime entity IDs is forbidden.

## Resolution rules

- On the exact same BREP digest, resolve by the stored face signature and require exactly one match.
- On a changed BREP digest, remap only through an explicit feature-successor operation that compares old and new neutral face descriptors.
- A remap is accepted only when exactly one candidate satisfies the contract's geometric and adjacency tolerances.
- Zero candidates means **orphaned support**. More than one means **ambiguous support**. Both block recompute and require user repair; neither may pick the nearest face automatically.
- A changed naming-contract version is not silently compatible. Provide a migration/remapping path or mark the support unresolved.
- Imported geometry with no trustworthy analytic/adjacency descriptor may expose selectable faces for inspection, but cannot claim persistent attachment until the adapter can produce a stable descriptor.

## Sketch attachment contract

A face-attached sketch stores a persistent support reference plus its in-face 2D placement. The face resolver returns a neutral plane/frame only for planar supports. Non-planar faces need a separate surface-parameterized sketch model and are out of scope for the first implementation.

The support frame is resolved in the owning body's local coordinates. Component placement is applied by the viewport/assembly transform layer, never baked into the sketch or geometry asset. A support is valid only while the owner feature is current and the referenced result asset/BREP digest matches the stored identity.

## Failure and history behavior

- Upstream recompute invalidates dependent support resolution before downstream feature scheduling.
- Last valid geometry remains available for display, but stale face attachments cannot drive a new Pocket or Extrude evaluation.
- Undo restores the previous feature result and its matching support identity as one history transaction.
- Project load validates reference structure and digest formats without opening the BREP on the UI thread; actual face resolution occurs in the geometry worker.
- The worker returns neutral descriptors and a resolution status. No kernel-owned topology object crosses the worker boundary.

## Implementation gates

1. Add backend-neutral face descriptor and support-reference domain types with strict validation.
2. Add Truck face enumeration for planar faces and canonical descriptors; prove repeatability across serialize/deserialize and Boolean recompute.
3. Add equivalent OCCT adapter behavior or explicitly mark that backend unsupported.
4. Add project schema migration and undoable support-reference commands.
5. Add planar face selection, support-frame resolution, and attached sketch creation.
6. Add recompute tests for unchanged, uniquely remapped, missing, and ambiguous faces.

Do not implement step 5 with face indices or a nearest-face heuristic. The first release should support planar faces only and fail closed for every unsupported or ambiguous case.

## Truck planar-face query slice

The geometry adapter now exposes a read-only `PlanarFaceQuery` capability. Truck enumerates planar faces from the exact in-memory B-rep snapshot and returns backend-neutral plane frames, boundary-loop counts, boundary-edge counts, and a traversal hint.

The traversal hint is strictly transient: it is valid only against the same shape snapshot and is not a persistent face reference. The current descriptor intentionally does not claim stable topology naming. In particular, coplanar adjacent faces may share the same plane and must remain separate candidates; this query does not merge them or choose one implicitly.

This slice enables accurate planar-face inspection and selection groundwork. Persistent attachment remains blocked until canonical boundary and adjacency descriptors, exact-snapshot BREP digests, and unique remapping are implemented. The OCCT adapter must implement the same neutral contract before cross-backend support can be advertised.


## Backend-neutral boundary signature prototype

The geometry contract now contains a structural signature prototype:

- Each boundary edge records an analytic curve family and ordered, integer-nanometre point samples.
- Each loop is canonicalized against every cyclic start position in both traversal directions. The resulting loop keys are sorted, so loop ordering, start edge, and orientation do not affect equality.
- Adjacent analytic surface families are sorted and included as local topology context.
- Matching returns `NotFound`, `Unique(index)`, or `Ambiguous(count)`. It never selects the first duplicate candidate.

This is deliberately a structural comparison value, not yet the final persistent face hash. Adapter implementations must define the sampling and quantization policy and bind it to a versioned naming contract. The prototype does not yet include full surface parameters, geometric area/extent, a cryptographic digest, or feature-successor remapping. Do not persist it as a production attachment ID or advertise persistent naming as complete.


## Truck signed planar-face query

The Truck adapter now exposes the prototype through the neutral
`FaceTopologySignatureQuery` capability. For each planar face it samples each
oriented boundary curve at nine uniformly spaced parameter values, quantizes
coordinates to integer nanometres, records the edge curve family, and passes
the resulting loops through the canonical loop builder. A regression test
compares signatures before and after Truck shape serialization/deserialization.

Important constraints remain:

- Uniform parameter sampling is a first-pass structural fingerprint, not an
  exact curve identity. It is not invariant under arbitrary reparameterization
  or changes in curve representation.
- Truck's currently used public face API does not provide the stable
  edge-to-adjacent-face mapping required for adjacency signatures. The adapter
  therefore leaves adjacency context empty instead of inventing it.
- The signature query is read-only and does not create persistent sketch
  attachments. Duplicate signatures remain ambiguous.
- The adapter must reject non-finite/out-of-range samples and invalid loops.
  Cross-kernel naming is not supported by this prototype.

Before production use, replace uniform samples with a versioned canonical
curve representation (or a rigorously bounded adaptive signature), add
adjacency and geometric context, and test feature edits that split, merge, or
replace faces.
