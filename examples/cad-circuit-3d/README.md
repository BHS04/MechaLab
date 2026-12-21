# Saved CAD and a DC circuit in three-dimensional physics

This fixture is a simulation-only companion to the saved MechaLab rover. MechaLab's
native fixture generator creates the CAD manifest and content-addressed OBJ
sources. This example checks those inputs against the saved identities, takes the
two revolute axle frames from the assembly, and writes a ROS-style URDF with the
original OBJ visuals plus simpler collision shapes. MuJoCo loads **that URDF**;
the runner adds a free 6-DoF chassis, a floor, gravity, contact friction, and one
simulated torque actuator. It does not overwrite the supplied saved project.

```sh
cargo run -p mecha-application --example inert_rover_fixture -- /tmp/rover-cad
python3 -m venv /tmp/mecha-3d-venv
/tmp/mecha-3d-venv/bin/pip install -r examples/cad-circuit-3d/requirements.txt
/tmp/mecha-3d-venv/bin/python examples/cad-circuit-3d/validate.py \
  /tmp/rover-cad/inert-rover.json examples/cad-circuit-3d/circuit.json /tmp/rover-3d-results
```

The circuit is explicitly **synthetic**: an ideal signed source, a series resistance
representing driver loss, and an R-L winding with speed-dependent back-EMF. At each
240 Hz step, measured rear-axle speed changes winding current, and signed current
determines the next joint torque. The integration holds speed and then torque
constant over the respective step. It is not a KiCad netlist importer, not a PWM
or H-bridge model, and does not validate regeneration or a physical circuit.

The report checks polarity, free settling and floor contacts, forward-drive
repeatability in one process, a zero-friction control, lateral displacement under
a side force, and whether back-EMF changes winding current. It preserves saved
body, wheel component and axle IDs and hashes both the saved manifest and circuit
file. The URDF and OBJ files can be inspected separately from the MuJoCo world
definition. The default MuJoCo command runs without ROS.

### ROS 2 Jazzy interoperability check

In a sourced ROS 2 Jazzy environment with `robot_state_publisher` installed,
run the following on the generated output. Use an isolated ROS domain; the
test publishes recorded joint positions and verifies the resulting transforms.

```sh
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=73 \
  python3 examples/cad-circuit-3d/ros2_check.py /tmp/rover-3d-results
```

This is a state replay through ROS 2, not an interactive ROS controller, a
Gazebo physics run, or a hardware connection.

**Important:** the two visual wheel bounds overlap the chassis bounds. This is
possible adjacent-part interference, not a certified collision. The experiment
uses box/cylinder proxies with assumed mass and inertia, and leaves adjacent
chassis-wheel contact filtered; it does not make that concern disappear. An
actual design needs its STEP assembly and axle frames, verified mass/inertia and
contact data, the circuit/netlist and driver/motor parameters, and a separate
interference review before any hardware conclusion.
