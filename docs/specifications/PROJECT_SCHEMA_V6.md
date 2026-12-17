# Native Project Document Schema v6

**Status:** Historical schema; schema v7 is current on the desktop foundation branch.  
**Format identifier:** `mechalab-project`  
**Schema version:** `6` (superseded by [schema v7](PROJECT_SCHEMA_V7.md))  
**Manifest:** UTF-8 JSON with a `.json` extension.  
**Geometry sidecar:** sibling directory formed by appending `.assets` to the manifest filename.

Schema v6 retains all schema-v5 contracts and adds optional per-component display appearance. Appearance belongs to the component instance, not to the shared geometry asset: repeated occurrences can reuse one mesh while independently retaining local display overrides in future editing workflows.

## 1. Document additions

Each `Component` adds:

| Field | Meaning |
|---|---|
| `appearance` | Optional uniform display appearance. Currently stores one normalized sRGBA base color as four finite floating-point channels in the range [0, 1]. |

Example:

```json
{
  "appearance": {
    "base_color_srgba": [0.2, 0.4, 0.8, 1.0]
  }
}
```

A missing or `null` appearance means that the component uses MechaLab's default display appearance. This field is not a physical material, texture, per-face color map, vertex-color buffer, visual-material property set, or layer assignment. It does not change the content-addressed geometry asset or its hash.

The initial native XCAF adapter imports only a uniform definition-level surface/generic color when OCCT exposes one. The value is copied to each new component instance created from that source definition. Repeated component instances retain separate component records and therefore separate appearance fields even when they share one geometry asset. Existing components selected as Keep or placement-only Update retain their local appearance; an explicit geometry replacement adopts the incoming definition appearance as part of the same undoable command.

## 2. Validation

- `appearance` may be absent or `null`.
- When present, `base_color_srgba` must contain exactly four finite values.
- Every channel must be within the closed interval [0, 1].
- Unknown fields remain rejected at the component and appearance object levels.
- Appearance is validated independently of geometry and is not included in geometry SHA-256 calculations.
- Existing source snapshot hashes, source byte lengths, unit provenance, lineage mappings, component UUIDs, geometry references, and assembly relationships retain the schema-v5 contracts.

## 3. Migration

- V1 migrates sequentially through v2, v3, v4, v5 and v6.
- V2 migrates through v3, v4, v5 and v6.
- V3 migrates through v4, v5 and v6.
- V4 migrates through v5 and v6.
- V5 migration inserts `appearance: null` into every component and updates the schema version to 6.
- Schema-v5 components that already contain an `appearance` key are rejected rather than silently accepting data that is not legal in that schema version.
- Every migration is in memory only. Existing project, component, geometry, body, frame, joint and lineage UUIDs are preserved. The original manifest is rewritten only after a successful save.

## 4. Interchange semantics

The current STEP/XCAF helper retrieves a uniform surface color first and falls back to a generic shape color. It writes that value as `surface_color_rgba_srgb` in the protocol manifest. The Rust decoder validates the four channels and the adapter carries the value on `ImportedDefinition`; the application reconciliation service then attaches it to each newly created component instance.

The current representation intentionally does not flatten subshape colors into one misleading color when they differ. Per-face/per-edge colors, colors assigned by layer, SHUO/instance-specific overrides, transparency beyond the uniform alpha channel, textures, and XCAF visual-material attributes remain unsupported and must be reported as not preserved. The import is still tessellated display geometry, not editable B-rep or parametric CAD.

Schema v7 adds validated definition-local cylindrical geometry descriptors on reusable geometry assets. See [Schema v7](PROJECT_SCHEMA_V7.md), [Geometry Interchange Import Formats](IMPORT_FORMATS.md), and [STEP/XCAF Helper Bridge](STEP_XCAF_HELPER_BRIDGE.md).
