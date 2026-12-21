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

The open-tree path supports up to 24 rigid bodies, 48 joint records,
and a verified 12 MiB aggregate mesh budget. It supports fixed, revolute and
prismatic joints with compatible frames and optional revolute/prismatic limits.
A grounded body may be a meshless anchor; each moving body needs a 3D mesh.
Each moving body's mass is currently an explicit shared assumption from the
workbench. Unsupported joints, unsupported loops and incompatible frames are rejected
instead of silently being ignored. Adjacent jointed contacts are filtered;
this is not exact mesh collision, interference certification, or general FEA.

### Export a run

Choose **Export run CSV** after stepping or running. Export pauses playback
and saves to a new file without replacing an existing one. It records tick zero
and each successful solver tick (240 Hz of simulated time, not wall-clock time).
The sheet includes numbered joint coordinates in radians or metres, active
contact pairs, commanded voltage, simulated motor readings, and four-bar
residuals when available. Joint numbers match the workbench. Blank values mean
the measurement does not apply. Save before resetting or loading another scene.

### Planar four-bar

In **Assembly Physics**, choose **Load four-bar demo**, then **Run**. The demo
starts with a simulated 2 V crank drive; for a saved assembly select the drive
joint and voltage yourself. The workbench shows both the worst pin separation
and the worst distance of a hinge anchor from the original plane.

Closed-loop support covers only one isolated four-link ring with exactly one
grounded body, four unlimited revolute joints, coincident mating origins, and
parallel axes through a single pivot plane. Pivots must be at least 20 mm apart.
The solver pauses at excessive drift (1 mm anchor or plane error), axis tilt,
or a possible toggle/branch change. It does not jump to another assembly branch.
Nonplanar or compound loops, joint limits in loops, and general loop-closure
mechanisms remain unsupported.

The included sample is `examples/four-bar/planar-four-bar.json`; keep its
`.assets` folder alongside it. Open that project first, then **Load saved CAD
assembly**. For the documented reference run, set the moving-body assumption
to 0.5 kg, select **Drive pivot**, and use +2 V or −2 V for 0.5 seconds from
reset. CI compares moving pins and rocker angle against the independent
analytical solve at each measured crank angle and checks same-machine replay.
Allowances for this fixture are 1 mm pin error, 0.008 rad rocker error, and
0.7 mm each for hinge gap and out-of-plane motion. These are fixture-specific,
not general accuracy claims.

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


To author, reopen, and qualify a fresh copy of the sample (the destination must
not already exist):

```sh
cargo run -p mecha-application --features physics-3d --example four_bar_fixture -- /tmp/planar-four-bar
./mechalab --check-native-four-bar /tmp/planar-four-bar/planar-four-bar.json
```
