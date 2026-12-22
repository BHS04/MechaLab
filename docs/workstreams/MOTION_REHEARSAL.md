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
4. Check the peak and final angle error, peak applied torque, and counts of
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
