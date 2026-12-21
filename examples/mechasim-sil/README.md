# Live local MechaSim / Rapier motoring proof

This closed feedback example runs one continuous pinned MechaSim engine per trace and
one local MechaLab Rapier bench process. It is a fixed, synthetic passive-load proof,
not a hardware interface or a complete electrical motor model. There are no sockets,
device controls, or interactive game controls.

## Run

1. From MechaLab, build the local simulator host:
   `cargo build -p mecha-application --features rover-bench --example rover_sil_host`.
2. Use the clean MechaSim checkout pinned in [the electrical example](../mechasim-electrical/README.md)
   with its locked dependencies and Node 22 or 24. Keep both the runner and output
   outside the MechaSim checkout.
3. From that checkout, using absolute paths, run:

   ```sh
   node --import tsx /absolute/MechaLab/examples/mechasim-sil/live-inert-rover.mjs \
     /absolute/MechaLab/target/debug/examples/rover_sil_host > /tmp/rover-sil.json
   ```

   To use the authored MechaLab fixture rather than the default inert bench, append
   the absolute saved project path followed by the chassis body, rear wheel body,
   front wheel body, rear axle, and front axle UUIDs from
   [the saved rover example](../../docs/workstreams/FIRST_RELEASE_ROVER.md). The host
   reopens and validates those IDs before running.

### Exercise the PCB-mounted project

The [mounted SIL workflow](../../.github/workflows/mechasim-live-sil.yml) creates
a second saved project with the native PCB substrate, runs the same passive
feedback experiment on both saved manifests, and checks the placement report
against their exact hashes. The visual-only board must not change the
simulation trace. This tests one project through both paths without implying
that any board pins are connected to the virtual source, driver, motor, or wheel.

## What is verified

The signed load current from an authored resistor circuit supplies the next axle
torque. The measured axle speed from MechaLab then changes the next passive load
resistance in MechaSim. A frozen-load trace identifies the effect of feedback, and
a reverse-polarity trace verifies sign convention. The host uses a bounded line
protocol and cannot accept arbitrary simulation scenes or issue physical commands.

MechaSim advances at 50 Hz, and Rapier at 120 Hz. The (k)th exchange holds torque
until mechanical tick `floor(12*k/5)` after the initial settle. They realign
every 100 ms. This is a deterministic, staggered explicit exchange with sample
hold, not a fully implicit synchronized solve. Repeatability is checked on the
same local binaries, not promised across architectures.

In the verified one-second [saved-project run](measured-summary.json) the load changed from 3.000 to 3.499 Ω,
terminal voltage from about 4.286 to 4.468 V, and signed current from +1.4286 to
+1.2769 A. The rover moved 0.12371 m. The frozen-load run retained 1.4286 A and
moved 0.12863 m. Reverse wiring reversed current and motion, **not the direction
of energy transfer**: every load sample had positive (V I).

The passive resistor surrogate does **not** model winding transients, actual
back-EMF, regenerative braking, or a bidirectionally absorbing DC bus. A model
claiming those effects needs a stateful electrical motor branch and explicit
signed-energy conservation tests.
