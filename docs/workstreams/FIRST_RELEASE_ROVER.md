# MechaLab first-release rover

The [project charter](../../PROJECT_CHARTER.md) and [roadmap](../../ROADMAP.md) define completion. The first release is demonstrated by one saved, ordinary unarmed rover taken through geometry, assembly, simulation, electrical linkage, validation, and a verified visual handoff. Individual library tests or a standalone demo are evidence for an increment, not evidence for the entire release.

| Gate | Current scope and next verification |
| --- | --- |
| Desktop and storage | Keep the existing CAD and import suites green. Record a repeatable Ubuntu session and reference machine results; cloud compilation alone is not a reference-device measurement. |
| Driven assembly | The four-bar workbench supports a bounded standalone timeline and analytic derivatives. Saved motion binds explicit persisted joint IDs and previews without changing authored transforms. The saved rover smoke reopens its project and runs the simulation. |
| Force-driven simulation | The SI DC motor model is coupled to a 120 Hz Rapier bench. The saved inert fixture binds verified axles to the side-view approximation; the run outputs displacement, shaft speed, current and torque under explicit assumptions. Do not claim thermal, battery, or hardware validation. |
| Electrical handoff | The verified MIT [MechaSim source revision](https://github.com/BayazidHabibSiddikee/MechaSim/tree/7813fcfc55e00f5772b70182b3b92f64682eedcc) provides a bounded local [one-shot stdio simulation](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/mcp/server.ts#L237-L323), not persistent lockstep. Its [motor benchmark](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/engine/validationLab.ts#L1334-L1354) explicitly selects electrical mode; the stdio batch does not forward a mode. The pinned headless electrical example runs in explicit electrical mode and its checked-in recording was reproduced byte-for-byte. It supplies a final terminal voltage for a one-way bench run, not a bidirectional coupled step. Use explicit motor-port bindings. A separate [local two-way motoring proof](../../examples/mechasim-sil/README.md) couples persistent MechaSim and Rapier engines through a passive surrogate. It does not model winding/back-EMF on that electrical side or regeneration. PCB substrate import and assigned pad-net metadata have separate checks. |
| Validation and handoff | Record which checks ran and which were not evaluated. The lossless mesh decoder is a prerequisite for exporting geometry independently of viewport LOD. Verify a single inert chassis-and-wheels artifact and stable IDs. A standalone AgriRobot-oriented preview parsed the genuine inert GLB, preserving IDs and transforms. It is not mounted in the [confirmed game](https://github.com/BayazidHabibSiddikee/Semi-Autonomous-Weeding-Robot); the integration and interactive browser check remain open. |

The first reference run must identify the build, machine, inputs, saved manifest, asset identities, assumptions, and reproduction commands. Keep the simulation and exports separate from any hardware control or game attachments.

## Try the development slices

- **Kinematics** opens the standalone driven four-bar timeline. **Saved motion** takes four explicitly authored revolute joints and an explicit driver, and previews a supported closed loop without applying the solved transforms to the document.
- **Validation** runs the in-memory report and copies its JSON. A report becomes stale when the project changes. The report is not a certificate and does not turn deferred checks into passes.
- The optional synthetic **Rover Bench** uses a direct-drive rear motor, two side-view wheel discs, gravity, and floor contact. Enable it with `cargo run -p mechalab-desktop --features truck-boolean,rover-bench`. It remains separate from the saved CAD assembly and MechaSim.
- Export a verified saved chassis-and-wheels visual subset with `cargo run -p mecha-application --example export_inert_rover -- PROJECT OUTPUT.glb CHASSIS_ROOT_UUID --chassis-visual PLATE_UUID --wheel WHEEL_UUID`. Use additional `--wheel` or `--chassis-visual` options as needed. The GLB is geometry only, and the example refuses to overwrite an existing file.

### Reproduce the inert fixture

Run these commands from the repository, choosing a new directory. Its source OBJ files, manifest, and sidecars can be inspected independently. The identifiers below are deterministic fixture IDs, not names inferred from geometry.

```sh
cargo run -p mecha-application --example inert_rover_fixture -- /tmp/mecha-rover-demo
cargo run -p mecha-application --features rover-bench --example run_saved_rover -- \
  /tmp/mecha-rover-demo/inert-rover.json \
  4d4c524f-5645-4000-8000-000000000014 \
  4d4c524f-5645-4000-8000-000000000016 \
  4d4c524f-5645-4000-8000-000000000015 \
  4d4c524f-5645-4000-8000-000000000029 \
  4d4c524f-5645-4000-8000-000000000028
cargo run -p mecha-application --example export_inert_rover -- \
  /tmp/mecha-rover-demo/inert-rover.json /tmp/mecha-rover-demo/inert-rover.glb \
  4d4c524f-5645-4000-8000-000000000002 \
  --wheel 4d4c524f-5645-4000-8000-000000000003 \
  --wheel 4d4c524f-5645-4000-8000-000000000004
```

The saved bench binding validates the selected body's two axle pivots, orientation and symmetry. It then substitutes documented box/disc collision shapes, with explicit mass and friction inputs. The trace uses a fixed simulated electrical source; it does not turn the mechanical approximation into a measurement of the actual rover.

### Check the native desktop on Linux

With an X11 or Wayland session and the Linux graphics dependencies from
the [build workflow](../../.github/workflows/ci.yml), use the small
saved fixture above:

```sh
cargo run -p mechalab-desktop --features truck-boolean,rover-bench -- \
  --smoke-open /tmp/mecha-rover-demo/inert-rover.json
```

The bounded, read-only smoke checks the saved display meshes and opens the
native viewport. Success requires an in-memory screenshot after scene-mesh
submission; it leaves the project untouched. GitHub CI runs it under a
virtual display with Mesa software rendering. CI repeats the smoke with
`--smoke-open-wgpu` to require the WGPU mesh pipeline even on a software
adapter. This test mode does not change the usual CPU-preview policy or
establish interactive editing, frame rates, or 4 GB reference-machine results.

### Replay the recorded electrical voltage

The [electrical example](../../examples/mechasim-electrical/README.md) records ten 20 ms steps at the pinned MechaSim revision. The verified final snapshot is 11.8 V, 0.984 A winding-current magnitude, and 2537.7 rpm in the source model. Append these operands to the saved-rover run above to hold that recorded terminal voltage constant for the duration of the mechanical example:

```sh
--replay examples/mechasim-electrical/motor-recording.json 4d4c524f-5645-4000-8000-000000000070 val_motor
```

The port UUID is an explicit demo binding, not an inferred pin map or a registered hardware endpoint. MechaLab calculates its own current and speed; it does not force them to match the upstream measurement, feed wheel motion back to MechaSim, or claim co-simulation.

To report engineering checks on the saved fixture, use `cargo run -p mecha-application --example validate_saved_rover -- /tmp/mecha-rover-demo/inert-rover.json`. To additionally check visual clearance, append two explicit component UUIDs and the required gap in metres. This is a conservative bounding-box test over verified mesh sidecars: a box overlap is only possible interference, not an exact collision result. It does not evaluate electrical limits or certify the simulation.

For saved assemblies, use the [Clearance toolbar or CLI](SAVED_CLEARANCE.md) to select whole modeled groups, set the gap in millimeters, and see which mesh pairs still need review.

Run `bash scripts/smoke-inert-rover.sh` to create a temporary copy of the fixture and verify the complete **local** path behind these steps. The script checks that the replay drives net movement, the validation report addresses the same saved manifest, and the visual export is a self-contained GLB. It does not launch AgriRobot or substitute for checking the final importer.

The optional [saved-rover limit check](SAVED_ROVER_LIMITS.md) compares all
fixed solver steps with explicit voltage, current, and shaft-torque limits.
It reports simulated exceedances separately from the geometry report.

The [inert KiCad fixture](../../examples/inert-pcb/README.md) records exact connector/pin UUID bindings and assigned nets. It retains a separate board-only STEP artifact produced by KiCad. The opt-in `inspect_inert_pcb` example checks the three source/geometry/metadata hashes and exercises native STEP import; trace continuity, PCB placement inside the rover enclosure, and hardware validation are not implied.

To add the native board substrate to a **copy** of the saved fixture and run
one explicitly chosen visual clearance check:

```sh
cargo run -p mecha-application --features pcb-native-step --example mount_inert_pcb -- \
  /tmp/mecha-rover-demo/inert-rover.json examples/inert-pcb/fixtures /tmp/mecha-rover-mounted \
  0 0 0.08 0 0 0 1 4d4c524f-5645-4000-8000-000000000002 0.010
```

This authors a board-definition-local to chassis-local placement of
`[0, 0, 0.08]` metres with an identity quaternion, saves/reopens a new project,
and checks the selected chassis pair. The tested fixture produced an AABB
separation of about 20 mm against a 10 mm request. A zero-height placement
flagged possible interference. Neither result is an exact collision test,
physical mount approval, or an electrical connection. The original project
is unchanged. Other placements require an explicit transform and threshold.
