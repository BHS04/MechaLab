# Opt-in MechaSim electrical motor recording

Run this helper from a clean local checkout of
[`BayazidHabibSiddikee/MechaSim@7813fcf`](https://github.com/BayazidHabibSiddikee/MechaSim/commit/7813fcfc55e00f5772b70182b3b92f64682eedcc)
using Node 22 or 24. Install its already locked dependency set separately:
```sh
npm ci --ignore-scripts --no-audit --no-fund
```
This provisioning may need internet access. The recording itself is local and
headless. It does not launch MechaSim's desktop app or MCP server, contact a
service, use physical hardware, or need a browser.

Keep the recorder and output outside the upstream checkout. From its clean root
run:
```sh
node --import tsx /absolute/path/record-mechasim-motor.mjs > /tmp/motor-recording.json
```
Use the output only if the invocation succeeds. The recorder checks the Git
repository root, exact HEAD, and absence of uncommitted tracked or untracked
changes before importing MechaSim's source. Do not use an untrusted checkout,
dependency directory, or recorder. The JSON source declaration is not a
signature or attestation.

The only circuit is MechaSim's pinned [ESP32, MOSFET, and 12 V brushed DC motor
benchmark](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/engine/validationLab.ts#L1334-L1354).
The adapter uses the same headless engine as that benchmark, explicitly sets
electrical mode, takes ten 20 ms steps, and verifies the expected speed within
the benchmark's 2% tolerance. It writes a v1 replay envelope with
`source.tool: "FluidSimEngine.step/electrical-v1"`. This is deliberately not
labeled `run_simulation`: the [pinned MCP run tool](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/mcp/server.ts#L103-L131)
does not forward circuit mode and only returns the final snapshot. The [Rust replay decoder](../../crates/application/src/mechasim_replay.rs)
admits both provenances and distinguishes them on output. Bind the decoded recording to the exact upstream component ID
`val_motor` and the intended stable local component and port IDs.

The output reports terminal voltage, current magnitude, and signed RPM for a
simulated specimen. It provides no physical motor torque or load feedback, no
persistent instrument connection, and no electrical-mechanical lockstep.
MechaSim's own [coverage note](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/engine/validationLab.ts#L229-L232)
also excludes armature-inductance, rotor-inertia, and back-EMF dynamics.

## Verified output

On Node 24.24.0, two runs against the exact pinned checkout produced
byte-identical 13,900-byte recordings. The Rust decoder read `val_motor` as
**11.8 V**, **0.984 A** current magnitude, and **2537.7 rpm** after **200 ms**,
or approximately **265.747 rad/s**. The output is a simulated benchmark, not
physical measurement. A checkout containing an untracked marker emitted no
JSON and an explicit clean-checkout error.
