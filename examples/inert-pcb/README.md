# Inert rover PCB metadata + separate mechanical STEP

This example contains two passive two-pin connectors, two assigned nets,
two traces, and a small rectangular board cutout. The sample UUIDs are
placeholders for a project owner to replace with the actual component and
port UUIDs. No schematic, electrical validation, controls, or hardware API
is involved.

## Record metadata offline

From a clean local [MechaSim checkout at the verified pin](
https://github.com/BayazidHabibSiddikee/MechaSim/commit/7813fcfc55e00f5772b70182b3b92f64682eedcc)
on Node 22/24, install its existing lockfile separately with
`npm ci --ignore-scripts --no-audit --no-fund`. Recording does not perform
downloads. Keep the adapter, fixture and output outside that checkout:

```sh
b=/tmp/mechalab-pcb-fixture
node --import tsx "$b/record-pcb.mjs" \
  "$b/fixtures/inert-rover-board.kicad_pcb" \
  "$b/fixtures/inert-rover-bindings.json" > /tmp/recorded-board-metadata.json
node --import tsx --test "$b/pcb-metadata.test.mjs"
```

Only use the output after a successful exit. The runner checks the upstream
commit and that the source tree is clean. It does not authenticate arbitrary
files or a compromised checkout; the normalized JSON records the source
board's SHA-256 for a later explicit geometry association.

A v1 binding file contains explicit `{designator, pin, componentId, portId}`
rows. References and pads are matched case-sensitively against literal
source identifiers, cross-checked against the actual
[MechaSim PCB bridge](
https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/core/ecad/kicadBridge.ts#L1503-L1874).
One designator cannot map to multiple component UUIDs, and no local port
can be bound twice. An unbound pad stays unbound. A consuming design tool
must still check that UUIDs exist in an active project and that each port
belongs to its named component.

The adapter intentionally accepts only a bounded numerical-net KiCad
format subset: 128 KiB board, 64 KiB binding JSON, 24 nested lists, up to
32 footprints, 256 unique pads, and 256 segments/vias. Missing/ambiguous
reference designators or pad labels, duplicate pads (including legal
multi-pad pin representations not covered by this prototype), conflicting
net declarations, missing outline, and edge arcs/circles are rejected.
The pad positions are approximate, rounded MechaSim bridge output relative
to the raw bounds in board millimetres, not a MechaLab world transform.

The recorded `source-edge-cuts-bounds-only` box is based on the endpoints
or vertices of supported straight graphics. It does not establish a
closed outline, cutouts, thickness, a coordinate transform, or a solid.
The recorded nets are what the board assigns to pads, not verified copper
continuity, schematic correspondence, DRC, or manufacturing readiness.

## Export the independent mechanical shape

[KiCad CLI 10](
https://docs.kicad.org/10.0/en/cli/cli.html) can export the board body
directly, preserving geometry separately from the metadata:

```sh
kicad-cli pcb export step --board-only \
  --output /tmp/inert-rover-board.step "$b/fixtures/inert-rover-board.kicad_pcb"
```

The included `inert-rover-board.step` was generated under KiCad 10.0.8 and has
an AP214 header and one textual MANIFOLD_SOLID_BREP with a CLOSED_SHELL.
`inert-rover-step-provenance.json` ties the exact STEP bytes and exact board
bytes to that command. A released app must still import the geometry and
verify visual/physical alignment on a reference machine; neither our bounds
metadata nor our STEP text check substitutes for this. No STEP conversion is
done by the Node recorder.

Verified: all six regression tests passed on the actual pinned MechaSim bridge.
The fixture emitted four explicit UUID bindings, an outer preview envelope of
60 × 35 mm from (10, 15) to (70, 50), a second rectangle in the source outline,
and the two assigned net names VIN_DEMO and GND_DEMO.
