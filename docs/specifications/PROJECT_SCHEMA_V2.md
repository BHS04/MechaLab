# Native Project Document Schema v2

**Status:** Implemented in the desktop foundation branch.  
**Format identifier:** \`mechalab-project\`  
**Schema version:** \`2\`  
**Status:** Historical schema; migrated in memory through v3 and v4 to current schema v5.
**Manifest:** UTF-8 JSON with a \`.json\` extension.  
**Geometry sidecar:** sibling directory formed by appending \`.assets\` to the manifest filename.

Schema v2 is a deliberate migration from v1. The loader reads v1 and upgrades it in memory without changing project or component UUIDs. The original v1 file is not rewritten until the user saves. Unsupported future versions remain read-only errors.

## 1. Top-level document

The v1 metadata is retained: \`format\`, \`schema_version\`, \`project_id\`, \`name\`, \`created_at_unix_ms\`, and \`components\`. V2 adds \`geometry_assets\`, \`bodies\`, \`reference_frames\`, and \`joints\`. New collections default to empty during v1 migration. Unknown fields are rejected.

The project world remains right-handed and +Z-up. Component translations and frame translations are meters. Rotations are active local-to-parent quaternions in \`[x, y, z, w]\` order. Scale is dimensionless and strictly positive.

## 2. Components and geometry references

A component has a stable UUID, name, kind, transform, and optional \`geometry_asset_id\`. A component without a geometry reference may be a placeholder. A non-null geometry reference must resolve to a registered asset.

The existing kinds remain \`placeholder\`, \`part\`, \`assembly\`, and \`reference\`. The kind alone does not imply editable parametric feature history.

## 3. Geometry asset records

A GeometryAsset records:

- Stable asset UUID and display name.
- Source filename basename and source format (\`step\`, \`stl\`, \`obj\`, \`gltf\`, or \`glb\`).
- Source SHA-256 and source byte length.
- Canonical triangle-mesh SHA-256 and mesh byte length.
- Vertex and triangle-index counts.
- Source length unit (\`unknown\`, \`meter\`, \`millimeter\`, \`centimeter\`, \`inch\`, or \`foot\`).
- Source up axis (\`x\`, \`y\`, or \`z\`).
- Importer name/version and explicit warnings.

The source filename is provenance/display metadata only. No absolute filesystem path is persisted. Original source bytes and normalized mesh bytes are different immutable sidecar objects addressed by their SHA-256 digests.

Every geometry asset must be referenced by at least one component. Every component geometry reference must resolve. V2 rejects malformed hashes, empty objects/meshes, and index counts that are not triangle-aligned.

## 4. Rigid bodies and reference frames

An AssemblyBody has a UUID, name, component UUID, and grounded flag. A component can belong to at most one rigid body. If an assembly contains bodies, exactly one must be grounded.

A ReferenceFrame has a UUID, name, body UUID, and transform. Its transform maps frame-local coordinates into the owning body's local coordinates. Frames are explicit mating datums; a joint does not guess its location from mesh geometry.

## 5. Joints

An AssemblyJoint stores a UUID, name, joint kind, body A/B UUIDs, frame A/B UUIDs, and optional limits.

Supported ideal pair types are \`fixed\`, \`revolute\`, \`prismatic\`, \`cylindrical\`, \`universal\`, and \`spherical\`. End bodies must be distinct and exist. Frame A must belong to body A; frame B must belong to body B. Optional limits must be finite and satisfy minimum ≤ maximum. Revolute limits use radians; prismatic limits use meters.

The schema describes topology and mating datums. It does not claim arbitrary joint frames have been solved to coincidence in 3D. General constraint residuals, axis compatibility, loop closure, solver status, and motion drivers remain separate capabilities.

## 6. Identity namespace

Project, component, geometry asset, body, reference-frame, and joint UUIDs share one global uniqueness namespace. IDs remain stable through migration, save, and reopen. They are independent of filenames, array positions, source CAD identifiers, and CAD-kernel handles.

## 7. V1 migration

The migration is deterministic:

1. Parse a JSON object and require schema version 1.
2. Reject v1 top-level or component members not defined by the v1 contract.
3. Preserve project and component UUIDs, metadata, component order, and transforms.
4. Add a null geometry reference to each v1 component.
5. Add empty asset, body, reference-frame, and joint collections.
6. Set schema version 2 and validate the complete v2 document.

The loader does not rewrite the original v1 file. The next successful save writes v2. A failed migration or validation leaves the source file unchanged. The normative historical v1 contract remains in [PROJECT_SCHEMA_V1.md](PROJECT_SCHEMA_V1.md).

## 8. Validation and persistence

The project validator checks global UUID uniqueness, geometry references and metadata, the one-ground rule, component/body ownership, frame/body ownership, joint/body/frame references, finite limits, and transform validity.

The manifest remains a JSON file. Geometry bytes are stored in a sibling \`.json.assets\` directory at \`sha256/<first-two-hex>/<full-lowercase-sha256>\`. Object paths are derived from validated digests; imported filenames never choose storage paths.

On save, source and mesh objects are digest-verified and published first. The complete JSON manifest is written to a temporary sibling, synchronized, and atomically renamed into place. The parent directory is synchronized where supported. A failed manifest commit may leave harmless orphan objects but cannot create a manifest that references objects not published first. Save As copies still-referenced immutable objects from the source project's sidecar.

On open, all referenced source and mesh objects are checked for presence, byte length, and SHA-256 before the project becomes active. Missing or corrupted objects reject the load.

## 9. Explicit limitations

- The sidecar is not yet a ZIP or single-file \`.mechalab\` package.
- No persistent multi-file import staging journal or crash-recovery log exists.
- There is no cross-process writer lock.
- Unreferenced sidecar objects are not automatically garbage-collected.
- Imported display geometry is a triangle mesh; editable B-rep and parametric feature history are not generated by the initial importers.
- Assembly records persist, but general 3D constraint solving and motion simulation are not implemented.

Implementation lives in \`crates/domain\`, \`crates/project\`, \`crates/application\`, \`crates/import\`, and \`apps/desktop\`.
