# Native 3D Physics workbench

The default MechaLab desktop build includes the simulation engine **inside the
Rust application**. Open **3D Physics** from the top bar. It starts with a
built-in rover: select **Run**, change the signed test supply voltage, and drag
the scene to orbit. A side force and ground-friction control help separate
three-dimensional motion from longitudinal drive. Pause, single-step, and
reset are available without changing the CAD project.

To use a saved assembly, save changes first and open **Bind the open CAD assembly**, select the
chassis, rear and front wheel bodies and their two revolute joints, then choose
**Bind saved geometry**. The first binding supports aligned chassis, centered
front-and-rear wheel positions, and matched transverse axle
frames; it rejects other joint arrangements. A CAD edit invalidates the bound
snapshot until it is bound again. The application verifies the three saved
mesh sidecars and derives a centered chassis box and two matching wheel
cylinders from their bounds. These proxies and the supplied mass values
are not exact mesh contact or material properties. The current draw shows
collision proxies, not a replacement for the main CAD viewport.

The native solver advances at 240 Hz. Each tick integrates a bounded series DC
circuit at measured shaft speed, sends the resulting torque to the rear
joint as equal-and-opposite torques, and advances free 3D rigid bodies under
gravity with contacts and friction. The front wheel is passive. The preview
reports contacts, signed current, back-EMF and shaft torque. Real motor,
battery, controller, mesh collision and multiphysics fidelity are not implied.

## Verify the shipped path

```sh
cargo run -p mecha-application --example inert_rover_fixture -- /tmp/mechalab-3d-fixture
cargo run -p mecha-application --features physics-3d --example native_3d_rover -- \
  /tmp/mechalab-3d-fixture/inert-rover.json
cargo run -p mechalab-desktop
```

CI checks saved-CAD binding, reverse drive, movement loss without traction,
unpowered lateral motion, non-finite input rejection and repeatability.
The desktop tests exercise the same workbench engine. The earlier
[MuJoCo and ROS 2 checks](../../examples/cad-circuit-3d/README.md) are optional
interoperability evidence, **not application dependencies**. The normal
application neither launches them nor connects to devices.

Adjacent chassis/wheel contact is filtered: the demo's overlapping visual
bounds do not disappear when the simulation runs. Treat interference,
physical calibration, arbitrary assemblies and real electrical imports as
open work, and do not extrapolate this fixture's performance to a workstation
or to another CAD package.
