# Analytic Geometry Queries

**Status:** Initial read-only cylindrical-feature query and coaxial candidate service implemented in `mecha-application`.  
**Input:** Validated schema-v7 project documents and definition-local analytic geometry descriptors.  
**Output:** Assembly/world-space feature records and explicitly tolerance-bounded geometric candidates.  
**Mutation:** None. The query service never creates, changes, or deletes components, geometry, bodies, frames, or joints.

## 1. Purpose and boundary

The optional native OCCT/XCAF import path extracts analytic cylindrical faces from a source definition. Schema v7 stores those descriptors on the reusable `GeometryAsset`, alongside its tessellated mesh. A placed component references the asset and supplies its own parent-relative transform.

The application query service resolves that relationship:

1. Validate the complete project document and all referenced geometry assets.
2. Compose the full component-parent transform chain for every placed component.
3. Transform each definition-local cylinder into project/world coordinates.
4. Report a feature as skipped when nested scale/rotation produces an ellipse, shear, or oblique cylinder rather than a right circular cylinder.
5. Optionally compare world-space features using caller-supplied coaxial tolerances.

This service is deterministic and model-free. It is suitable for the desktop Assembly Workbench, tests, plugins, and a future optional MCP adapter. No AI runtime is included or required.

## 2. Public application API

The `mecha-application` crate exports:

- `query_project_cylindrical_features(&ProjectDocument)` — returns placed features and skipped-feature diagnostics.
- `find_coaxial_cylindrical_candidates(&CylindricalFeatureQuery, CoaxialCandidateTolerance)` — returns ordered pairs of features whose axes, radial sizes, and axial intervals meet the supplied tolerances.

A placed feature identifies its component UUID/name, geometry asset UUID, source-feature ID, world-space axis origin/direction, world-space radius, and axial extent relative to the reported axis origin/direction.

The component UUID disambiguates repeated occurrences of the same reusable definition. Repeated occurrences can therefore return separate world-space features while sharing one geometry asset and one definition-local feature record.

## 3. Transform semantics

Component transforms are local-to-parent transforms. A local point is scaled on its local axes, rotated by its quaternion, then translated. A nested hierarchy is composed as affine transforms:

```text
L_world(child) = L_world(parent) * L_local(child)
t_world(child) = t_world(parent) + L_world(parent) * t_local(child)
```

The query composes a full 3×3 linear matrix and translation vector. It does not collapse the chain to a quaternion plus three scale values, because a non-uniformly scaled parent followed by a rotated child can introduce shear that cannot be represented by a simple scale/rotation tuple.

For each local cylinder, the query transforms:

- The axis direction and a point on the axis.
- Two orthonormal basis vectors in the plane perpendicular to the axis.
- The axial distance scale and transverse radius scale.

A right circular cylinder is returned only when the transformed transverse basis vectors remain orthogonal and equally scaled, and the transformed axis remains normal to the transverse plane, within the implementation's relative geometric tolerance. The returned radius uses the transverse scale; the axial interval uses the transformed axis scale.

A feature distorted into an elliptical/oblique surface is included in `skipped` with `NonCircularWorldTransform`. The service does not silently approximate an ellipse as a cylinder.

## 4. Coaxial candidate semantics

The caller must provide all four tolerances:

| Tolerance | Meaning |
|---|---|
| `axis_offset_m` | Maximum shortest distance between the two candidate axis lines. |
| `angular_rad` | Maximum parallel/anti-parallel axis angle, in radians. |
| `radius_difference_m` | Maximum absolute difference between the transformed radii. |
| `minimum_axial_overlap_m` | Minimum positive overlap of the projected finite axial intervals. |

Candidates are limited to features belonging to distinct component occurrences. They are ordered by axis offset, angular residual, radius difference, then stable component/feature identity.

A candidate means only that two reported cylindrical surfaces are geometrically coaxial within the given tolerances and have overlapping axial spans. The current descriptors do not state whether a face is internal or external, nor whether it is intended as a bearing, shaft, bore, roller, fastener, or unrelated curved wall. Radius difference alone is not a fit/clearance determination.

**A candidate is not a mate, joint, fit, or engineering approval.** The query does not create a revolute or cylindrical joint, change the assembly graph, reposition components, or assume that a cylindrical surface is a mechanical interface. A user or a separately reviewed engineering rule must decide what the surfaces mean.

## 5. Known limitations

- Only cylindrical analytic surfaces are queried in this first slice.
- Feature IDs such as `face:17` are adapter-local hints and are not guaranteed stable across CAD source revisions.
- No face orientation, internal/external classification, thread, tolerance, surface finish, fit class, or material data is retained by this feature descriptor.
- No conical, planar, spherical, toroidal, slot, or datum-axis query exists yet.
- The native helper currently exports tessellated display geometry, not editable B-rep topology or parametric feature history.
- Per-face colors, visual materials, textures, SHUO occurrence overrides, and source-CAD mates/constraints remain separate import-fidelity work.
- A query result is tied to the supplied project snapshot. Callers that cache it must invalidate the result after a document revision.

See [Project Schema v7](PROJECT_SCHEMA_V7.md), [Geometry Interchange Import Formats](IMPORT_FORMATS.md), and [ADR-0013](../architecture/ADR-0013-step-assembly-structure-and-geometry-correlation.md).
