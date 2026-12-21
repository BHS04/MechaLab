# Native assembly physics

**Assembly Physics** in the default MechaLab desktop opens a non-rover demo
with a fixed bracket, a hinge and a limited slide. Select **Run** to settle it
under gravity, choose the slide and **Nudge +X** to exercise its travel limit,
or enable the test circuit on a hinge. The motor uses the same signed DC
simulation as the rover; it is not a hardware interface or circuit importer.

For your own saved work, open a compatible CAD project and choose **Load saved
CAD assembly**. MechaLab verifies the saved mesh sidecars and builds an
oriented box from each solid's local bounds. Body poses, joint frames, units,
and joint limits come from the project. You can run, pause, single-step, reset,
inspect joint coordinates and contacts, and orbit the proxy view. The solver
does not alter the source CAD document, and a document edit stops its snapshot
until you reload.

The first scope is open-tree models with up to 24 rigid bodies, 48 joint records,
and a verified 12 MiB aggregate mesh budget. It supports fixed, revolute and
prismatic joints with compatible frames and optional revolute/prismatic limits.
A grounded body may be a meshless anchor; each moving body needs a 3D mesh.
Each moving body's mass is currently an explicit shared assumption from the
workbench. Unsupported joints, closed loops and incompatible frames are rejected
instead of silently being ignored. Adjacent jointed contacts are filtered;
this is not exact mesh collision, interference certification, or general FEA.

```sh
cargo run -p mecha-application --features physics-3d --example native_assembly_check
cargo run -p mecha-application --features physics-3d --example native_assembly_check -- \
  /tmp/mechalab-3d-fixture/inert-rover.json
```

The first command checks a fixed/hinge/slider mechanism and its authored
limits. The second exercises the saved inert CAD fixture through the generic
loader and expects floor contact. For the driven rover itself, use
[3D Physics](NATIVE_3D_PHYSICS.md). Neither workbench needs ROS, Python, or
MuJoCo at runtime. The CI preview is built on Ubuntu 24.04 x86-64;
its archive records the executable’s glibc symbol requirement. Minimal X11
installations also need the normal graphics stack and libxkbcommon-x11-0.
