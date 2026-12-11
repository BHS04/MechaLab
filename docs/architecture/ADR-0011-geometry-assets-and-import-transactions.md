# ADR-0011 — Immutable Geometry Assets and Manifest-Last Import Transactions

**Status:** Proposed architecture contract; implementation deferred until schema v2/package work is approved.

## Context

Schema v1 is a single strict JSON file with flat component records. It has no asset registry, assembly graph, or external file references. The application transaction layer validates and commits only in-memory ProjectDocument values. Geometry import will create external files and derived representations, so it cannot be made atomic by merely adding an ImportGeometry variant to the current command enum.

## Decision

Adopt the following direction for the next native package generation:

1. Keep project/component/body/asset IDs distinct and stable.
2. Treat imported source files and derived representations as immutable, content-addressed assets.
3. Keep asset metadata and relative references in a versioned package manifest; never persist absolute workstation paths or kernel-native handles.
4. Preserve original source bytes separately from canonical geometry, render meshes, and collision meshes.
5. Parse and normalize geometry asynchronously in an asset service; only a prepared, validated import result may reach the application transaction coordinator.
6. Publish content-addressed asset objects before atomically replacing the manifest. The manifest is the logical commit point.
7. Make undo remove references, not immediately delete shared immutable objects. Garbage collection is deferred and reachability-based.
8. Keep schema v1 unchanged. Introduce a separate package/schema generation and explicit v1 migration with source preservation.

## Consequences

- The current DocumentSession remains correct and intentionally limited to in-memory documents.
- The future transaction coordinator must coordinate asset storage and document-manifest publication, including recovery and writer locking.
- A crash before manifest replacement can leave orphan objects, but cannot leave a committed manifest pointing at files that were not published first.
- A source CAD file, a render mesh, and a collision shape have different roles and validation requirements.
- Geometry backend handles remain transient implementation details.

## Rejected alternatives

- Storing large geometry bytes inline in the JSON project file: poor streaming, memory, and diff behavior.
- Persisting arbitrary absolute file paths: breaks relocation and portability.
- Treating a render mesh as editable B-rep: conflates fundamentally different representations.
- Deleting an asset immediately on undo: unsafe when shared or referenced by a saved snapshot.
- Mutating schema v1 with optional speculative asset fields: violates its strict compatibility contract.
- Claiming the in-memory command session atomically rolls back filesystem writes: it does not.

## Open implementation gates

- Select package directory/ZIP packaging after measuring project sizes and recovery needs.
- Implement manifest schema versioning and v1 migration fixtures.
- Implement a safe content-addressed object store, digest verification, and path confinement.
- Define staged import receipts and a crash-recovery journal.
- Add writer arbitration and snapshot-aware garbage collection.
- Validate one STEP path and one mesh path with recorded import limitations.
