# MechaLab first-release rover

The [project charter](../../PROJECT_CHARTER.md) and [roadmap](../../ROADMAP.md) define completion. The first release is demonstrated by one saved, ordinary unarmed rover taken through geometry, assembly, simulation, electrical linkage, validation, and a verified visual handoff. Individual library tests or a standalone demo are evidence for an increment, not evidence for the entire release.

| Gate | Current scope and next verification |
| --- | --- |
| Desktop and storage | Keep the existing CAD and import suites green. Record a repeatable Ubuntu session and reference machine results; cloud compilation alone is not a reference-device measurement. |
| Driven assembly | The four-bar workbench supports a bounded standalone timeline and analytic derivatives. Bind input and solved poses to explicit saved IDs; preview without altering authored transforms, then save/reopen and reproduce results. |
| Force-driven simulation | The SI DC motor model is separate from rigid-body motion. Wire it into fixed-step simulation with explicit load/traction assumptions and capture displacement, shaft speed, current and torque in a replayable fixture. Do not claim thermal, battery, or hardware validation. |
| Electrical handoff | The verified MIT [MechaSim source revision](https://github.com/BayazidHabibSiddikee/MechaSim/tree/7813fcfc55e00f5772b70182b3b92f64682eedcc) provides a bounded local [one-shot stdio simulation](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/mcp/server.ts#L237-L323), not persistent lockstep. Its [motor benchmark](https://github.com/BayazidHabibSiddikee/MechaSim/blob/7813fcfc55e00f5772b70182b3b92f64682eedcc/src/engine/validationLab.ts#L1334-L1354) explicitly selects electrical mode; the stdio batch does not forward a mode. Begin with recorded outputs and explicit motor-port bindings, then verify mode and stepping end to end. Verify PCB geometry and netlist inputs separately. |
| Validation and handoff | Record which checks ran and which were not evaluated. The lossless mesh decoder is a prerequisite for exporting geometry independently of viewport LOD. Verify a single inert chassis-and-wheels artifact and stable IDs. The [likely related game repository](https://github.com/BayazidHabibSiddikee/Semi-Autonomous-Weeding-Robot) exposes electrical report exchange; a matching inbound CAD rover importer and product-name equivalence were not verified. Do not claim AgriRobot import until the actual target loads the fixture. |

The first reference run must identify the build, machine, inputs, saved manifest, asset identities, assumptions, and reproduction commands. Keep the simulation and exports separate from any hardware control or game attachments.

## Try the development slices

- **Kinematics** opens the standalone driven four-bar timeline. **Saved motion** takes four explicitly authored revolute joints and an explicit driver, and previews a supported closed loop without applying the solved transforms to the document.
- **Validation** runs the in-memory report and copies its JSON. A report becomes stale when the project changes. The report is not a certificate and does not turn deferred checks into passes.
- The optional synthetic **Rover Bench** uses a direct-drive rear motor, two side-view wheel discs, gravity, and floor contact. Enable it with `cargo run -p mechalab-desktop --features truck-boolean,rover-bench`. It remains separate from the saved CAD assembly and MechaSim.
- Export a verified saved chassis-and-wheels visual subset with `cargo run -p mecha-application --example export_inert_rover -- PROJECT OUTPUT.glb CHASSIS_ROOT_UUID --chassis-visual PLATE_UUID --wheel WHEEL_UUID`. Use additional `--wheel` or `--chassis-visual` options as needed. The GLB is geometry only, and the example refuses to overwrite an existing file.
