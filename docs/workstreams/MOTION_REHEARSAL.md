# Motion Rehearsal: one-arm prototype

Open **Motion Rehearsal** in the MechaLab desktop toolbar. No project, ROS,
network connection, AI model, or physical robot is needed. The preset is a
four-pose wave for a CupCake-style shoulder, not an import of CupCake's
mechanical design.

1. Edit the shoulder angle and time to each key pose. Zero means the arm
   hangs down, and the preview limits commanded poses to ±65°.
2. Adjust the illustrative arm mass and servo torque cap, then select
   **Play wave**. The teal arm shows simulated motion; the amber guide shows
   the current request. The plot compares them over the same time axis.
3. Use **Pause** or drag the timeline to inspect a frame. Editing a pose or
   load clears the old result. **Restore preset** restores the defaults.
4. Check the peak, moving RMS and final angle error, peak applied torque, and counts of
   time steps limited by torque, speed, or a joint stop.

The model is a 120 mm planar rigid arm with uniform mass, gravity and
simple joint damping. A fixed-step conventional controller follows eased
key poses at 240 Hz. Its torque and rate caps are illustrative settings, not
measurements from an SG90 or another CupCake servo. This workbench does not
bind a saved CAD joint, check collision with the body or wires, model the
power supply, train a policy, or send commands to hardware.

Headless baseline and regression tests:

```sh
cargo run -p mecha-application --example motion_wave
cargo test -p mecha-application --lib motion_rehearsal
```

Default wave: about 2.85 s, ~9.4° peak tracking error, ~0.04° final
error, and no stop hits in the placeholder model. The tests also exercise an
overloaded arm and out-of-limit poses. The next engineering gate is binding
to an explicitly selected saved CAD shoulder with measured limits and a
workspace clearance check before using it as a motion-training environment.

## CupCake Reverse-T CAD profile

Select **CupCake CAD** in the same desktop tool. The dynamics now use the center
of mass and inertia per unit mass of the real CAD paddle about its mirrored
shoulder X axis. Enter the measured moving mass when you have it; until then the
mass (7 g by default in this mode), servo torque and speed are still assumptions.
The controller gains and gravity estimate are fixed at the illustrative 7 g
reference, while the simulated plant uses the entered mass. This exposes
tracking errors from load changes instead of silently retuning the controller.
The panel also shows the 7 g reference with the same poses and torque cap.
These are not settings for a physical servo. The moving RMS excludes the
0.35 s settling tail; a small final error does not imply good motion tracking.
Lighter plants use bounded internal integration substeps while retaining the
240 Hz output grid; clipping counts refer to output ticks with any clipping. The view is schematic, not
a CAD viewer or a live contact solver. Placeholder mode remains available.

The profile uses the [CupCake Reverse-T design source](https://github.com/BayazidHabibSiddikee/CupCake/blob/42d131e3a05d25b23fd12513682059561c4d0f73/cupcake_robot_cad.py),
not the different walking-body generator or a file claimed by the CupCake_VM
README. The audit reconstructs the solids from that pinned script. It measures
both arm sweeps against the fixed body and the neutral Reverse-T base at one
degree increments from −65° to +65°, reports the smallest sampled distances,
and derives conservative continuous bounds from invariant X separation for the
body and maximum radial extent relative to the top of the base. This is for
nominal rigid CAD only. The ±65° range is a simulation range, not a verified
servo stop. It does not evaluate an actively rotated base, wiring, horns,
fasteners, printing and assembly variation, or deformed parts; never use the
result as permission to move a physical robot.

For recalculation, use a Python interpreter with FreeCAD and Part on its module
path, with the pinned generator from the link above. Pass a separate output
path for comparison; a changed source fingerprint will be rejected.

```sh
python3 examples/cupcake-cad/audit_shoulder.py /path/to/cupcake_robot_cad.py /tmp/cupcake-shoulder.json
cargo run -p mecha-application --example motion_wave -- --cupcake-cad
cargo run -p mecha-application --example motion_wave -- --cupcake-cad --mass-kg 0.035
cargo test -p mecha-application --lib motion_rehearsal
```

The desktop bundles the small generated profile, so selecting it requires no
FreeCAD installation, ROS, or network. It does not automatically bind arbitrary
saved CAD joints; revised geometry needs a fresh audit and reviewed profile.
