# Native assembly physics

**Assembly Physics** in the default MechaLab desktop opens a non-rover demo
with a fixed bracket, a hinge and a limited slide. Select **Run** to settle it
under gravity, choose the slide and **Nudge +X** to exercise its travel limit,
or enable the test circuit on a hinge. The motor uses the same signed DC
simulation as the rover; it is not a hardware interface or circuit importer.

For your own saved work, open a compatible CAD project and choose **Load saved
CAD assembly**. MechaLab verifies the saved mesh sidecars and defaults to an
oriented box from each solid's local bounds. Body poses, joint frames, units,
and joint limits come from the project. You can run, pause, single-step, reset,
inspect joint coordinates and contacts, and orbit the proxy view. The solver
does not alter the source CAD document, and a document edit stops its snapshot
until you reload.

The open-tree path supports up to 24 rigid bodies, 48 joint records,
and a verified 12 MiB aggregate mesh budget. It supports fixed, revolute and
prismatic joints with compatible frames and optional revolute/prismatic limits.
A grounded body may be a meshless anchor; each moving body needs a 3D mesh.
The mass on load is an explicit default assumption. Under
**Individual body masses (simulation only)**, pause and enter a separate mass
for each moving body (0.025–250 kg); grounded bodies remain fixed.
**Apply masses and reset** starts a fresh run with those assumptions and
disconnects the test circuit. Discard leaves the current run intact. Reset
preserves applied masses for the current snapshot; loading a new assembly or
reloading a changed CAD project uses the default. This never writes masses
into the saved CAD, estimates material density, or changes authored grounding. Unsupported joints, unsupported loops and incompatible frames are rejected
instead of silently being ignored. Adjacent jointed contacts are filtered;
this is not exact mesh collision, interference certification, or general FEA.

### Optional convex hull collision

For a saved assembly with 4–4096 complete mesh vertices per meshed body, pause
and choose **Convex hulls**. The solver builds a convex solid from
all saved vertices (not the sampled display mesh). This avoids some false
contacts caused by empty corners of a bounding box and provides hull-based
inertia under the assumed mass. Grounded meshless anchors remain fixed and
noncolliding. A hull still fills concave gaps, holes and cavities; it is not
triangle-mesh contact, a clearance certificate, or material identification.
Invalid, oversized or degenerate hulls reject the entire switch, preserving
the previous paused run. **Boxes** restores the compatibility
mode. Reset/switch starts a new run and disconnects the test drive; export
your trace first.

### Concave grounded geometry

Choose **Fixed mesh contacts** while paused on a saved assembly. It uses all
verified triangles of every meshed grounded body (4–4096 vertices, at most
8192 triangles per mesh), preserving openings and concavities represented in
those surfaces. Moving bodies still use convex hulls; dynamic concave
geometry is not supported. Meshless anchors remain noncolliding. Invalid
indices, degenerate faces or missing/excessive mesh data reject the whole
switch without replacing the previous run. Triangle surfaces are not a solid
volume or tolerance certificate: initial overlaps, thin surfaces and contact
at triangle seams can still require careful review. Tests demonstrate a
rotated U-shaped bracket whose gap remains open while the solid bar stops a
falling probe. The collision solver continues to filter directly jointed
neighbors.

### Moving compound contacts

**Moving compounds** uses grounded triangle meshes and builds a separate convex
hull for each closed, vertex-connected indexed island in each moving body.
This preserves space between separately indexed bars of an assembly, such as
a U bracket moving along a post. It is not automatic concave decomposition:
holes within a single connected island remain filled. Up to 16 islands per
body, 4096 vertices and 8192 triangles are supported. Open surfaces, unused
vertices, degenerate geometry, excessive islands and overlapping island
bounds are rejected rather than silently falling back. Touching island
bounds are allowed. Compound mass/inertia are approximated from the hull
volumes and user-entered total mass, not measured material properties.
Switching pauses and resets; export previous traces first.

### Experimental approximate concave decomposition

**Approximate decomposition** uses bundled VHACD at resolution 32 to split
a connected closed and consistently wound moving mesh into up to 16 convex
pieces; already convex meshes can use their full hull directly. Up to four
moving bodies, 1024 vertices and 2048 triangles per moving body are supported.
Meshes with invalid winding, invalid pieces or summed hull volume outside
75–125% of source volume are rejected. If voxel decomposition is needed,
thin extents below the voxel resolution are rejected.
The generated shapes may be inaccurate locally even if volume agrees, and
overlap may affect inertia. The documented test concerns a relatively wide
U bracket opening; this is not exact arbitrary concave geometry or a mechanical
fit certificate. Building the solver may take several seconds. Fixed bodies
retain triangle contacts and the original CAD stays unchanged.

### Orthogonal cell contacts

**Orthogonal cells** is a separate deterministic mode for closed, consistently
wound moving meshes with all faces axis-aligned in their local CAD frame.
It checks full rectangular surface coverage and reconstructs the occupied
volume from the actual vertex coordinate planes, rather than from a coarse
voxel resolution. All three axes and the enclosed volume are cross-checked.
Adjacent cells are combined into non-overlapping boxes. This preserves
through-slots without needing approximate decomposition. The mode accepts
up to eight moving bodies, 17 coordinate planes per axis, 512 cells and
128 boxes and 2048 triangles per moving body, within the existing complete mesh size limits. Unsupported
or inconsistent meshes are rejected without falling back. The fixed geometry
continues to use triangle contacts. A valid axis-aligned 100 × 100 × 10 mm
plate test preserved 4, 8 and 16 mm through-slots for a 2 mm gauge and
detected the solid control. The test is not a physical clearance certificate,
and oblique or curved surfaces still need another mode. Rotating an instance
in the assembly does not change eligibility; rotating its vertices inside the
saved local mesh does. For a repeatable imported OBJ verification, generate
three fresh projects (the destination must not exist):

```sh
cargo run -p mecha-application --features physics-3d --example rotated_slot_fixture -- /tmp/rotated-slot
```

The fixture imports a plate with an off-centre 8 mm opening, places it at
30° yaw and translates it, and slides it down over a grounded 2 mm probe.
A second project places the probe under solid material. Both save/reload
the original CAD and the orthogonal setup and compare 480 ticks exactly.
A third project bakes the same yaw into the mesh and verifies explicit
rejection rather than silent hull fallback; explicitly selecting hulls
still works. This is a simulation regression for the local/world pose
boundary, not a dimensional inspection or tolerance certificate.

### Background geometry preparation

Loading a saved CAD assembly, changing the collision mode, or loading a
saved settings file prepares the verified snapshot and new physics world on
a background worker. CAD editing stays available while the simulation
window displays its build status. At most one worker is active; discarding
its result or closing the panel prevents installation but lets its bounded
calculation finish. A changed project, document revision or path also discards
the result. Only a successful build for the current document replaces the
paused previous scene and trace. Failed builds keep the previous scene.

### Fast simulation reset

Reset and applying individual body mass assumptions reuse immutable validated
collision geometry from the current loaded snapshot. A new solver recreates
authored body poses, joints, friction, floor and masses, with no old motion,
contacts, drive state or solver history. Geometry or collision-mode changes
still rebuild collision shapes. A failed reset leaves the prior paused scene
and trace unchanged. Reuse never writes to the CAD file.

### Joint position control

In **Assembly Physics**, load the demo mechanism or a verified saved open-chain
assembly, pause, and expand **Joint position control**. Enable a hinge or
slide, enter its target in degrees or millimetres, and set its stiffness,
damping, and effort limit. Apply the draft atomically, then run or step.
Up to eight position motors operate together using Rapier's force-based
joint motor constraints; the bodies still move through the solver and
contacts, not by directly setting CAD poses.

Target ranges are limited to the authored joint limits. Unlimited rotary
joints use a wrapped target and shortest angular path. Limited hinge
travel wider than 180° is not supported by this first position-control
mode; unlimited slides are bounded to ±2 m. The closed-loop four-bar
and synthetic DC circuit remain separate, mutually exclusive control modes.
Invalid/over-limit/nonfinite inputs do not replace the prior applied
commands. Reset and loading settings disconnect position motors. The UI
shows applied target and current position error. CSV records the solver's
last motor impulse (N·s or N·m·s), not measured hardware torque, electrical
current, or even an average force over a tick. The configured force/torque
ceiling and broad scene limits remain in effect; no physical actuator
calibration, hardware control or general trajectory tracking is claimed.
The native demo regression drives a hinge toward 0.5 rad and a slide
toward 0.1 m at the same time; after 480 ticks it measured about 0.518 rad
and 0.100 m. The saved rotated-slot fixture additionally requests a
vertical slide target corresponding to 20 mm plate height, with a
30 N effort ceiling and explicit stiffness/damping assumptions. In the
tested run the opening reached 15.9 mm while the solid control stopped at
48.4 mm. This is a contact/position-controller regression, not a
precision or fit certificate.

### Joint-motion timeline

Pause **Assembly Physics**, enable the desired joint position motors and
set their draft target values. In **Joint-motion timeline**, capture the
initial pose at 0 s, change targets in Joint position control, and capture
subsequent poses at increasing times. No motor must be applied merely to
capture a draft pose. The timeline retains the same enabled joints,
stiffness, damping and effort limits at every keyframe; change those
assumptions by creating a new sequence. Copy an earlier pose back into the
draft or remove the last keyframe to revise the sequence.

**Play timeline from reset** starts at the authored CAD pose using the
currently applied mass, floor, friction and collision assumptions. It
replaces the prior trace, so export it first. Targets are linearly
interpolated at exact 240 Hz native ticks; unlimited rotary joints use the
shortest angular path. Actual motion remains constrained by solver
contacts, effort limits and joint limits. This is not collision-free
trajectory planning or a guaranteed speed/acceleration profile.
Pause/resume or step the sequence; at the final tick it pauses and keeps
the final target applied. Stop cancels playback and retains the current
targets. Manual nudges and target editing are disabled during playback.
A replay from reset on the same machine uses the same tick sequence.

A saved assembly can store a separate, versioned timeline JSON (maximum
64 keyframes, 30 simulated seconds, 256 KiB), bound to the exact saved
manifest fingerprint and ordered joint names. Loading checks every
target, duration and motor parameter; unrelated CAD, out-of-limit targets,
closed loops and inconsistent keyframes are rejected without replacing the
previous sequence. Saving never overwrites an existing file or edits CAD.
Demos can play in memory; normally resetting/loading a scene clears the
in-memory timeline. Keep matching assembly settings for reproducible mass
and collision assumptions. The exported CSV already records the applied
position targets and solver samples. The rotated-slot fixture now includes
position-timeline.json in each of its gap and solid projects; the saved and
reloaded timeline reproduced all 480 physics ticks exactly, with the
opening reaching 15.95 mm height and the obstructed plate stopping at
48.05 mm in the tested run.

### Virtual IMU (ideal accelerometer and gyro)

Open **Virtual IMU** in Assembly Physics, pause, select one body and attach
the sensor. The mount inputs are a body-local offset **from the solver's
centre of mass**, not from the CAD origin, plus sensor-to-body roll, pitch
and yaw. Mount values are simulation assumptions. The sensor follows that
body through its transformations; a draft mount does not change the
currently attached sensor until Attach / replace is pressed.

The accelerometer reports ideal specific force in sensor axes:
the difference of consecutive mounted-point velocities divided by
the 240 Hz step, minus world gravity, rotated into the current sensor
frame. The mounted-point velocity is COM velocity plus the cross product
of angular velocity and the rotating COM-to-sensor offset. The gyro reports
the instantaneous angular velocity in sensor axes. A supported upright
sensor reads approximately +9.81 m/s² on Z, whereas an ideal unsupported
falling body reads near zero. The first or non-consecutive acceleration
sample is explicitly unknown. This is a finite-step ideal model, not
Bosch BNO055 fused linear acceleration, a calibrated physical reading,
filtered contact shock, noise, bias, latency, or magnetometer data.

Export IMU CSV separately from the ground-truth physics trace. It contains
solver tick/time, saved manifest fingerprint, body UUID/index, applied mass,
floor/friction and collision model, mount offset and rotation and the six
sensor-axis measurements. Unknown acceleration cells are blank.
Resetting or replaying the same loaded scene retains the mount and creates
a fresh sensor history, with no first-sample acceleration. Different CAD
or collision-mode loading disconnects the sensor. Export before replacing,
detaching, resetting or reloading it. The sensor does not actuate or
communicate with a physical device; ROS publishing, sensor calibration and
training are separate future work.

### Save and reuse simulation settings

For a saved CAD assembly, **Save applied settings…** writes a separate,
versioned JSON file with the applied floor, friction and named-body UUID/mass
assumptions. Version 1 uses boxes; version 2 records convex hulls; version 3 records
grounded triangle meshes with moving hulls; version 4 records moving island
compounds; version 5 records approximate decomposition; version 6 records orthogonal cells. It saves the actual
running setup, not pending edits, and refuses to replace an existing file. The CAD manifest and mesh sidecars stay untouched.

Open the original CAD project and choose **Load settings…**. MechaLab reloads
and verifies its saved mesh sidecars, checks the exact CAD manifest fingerprint
and all body IDs, and starts a fresh, paused run using the stored assumptions.
It rejects unrelated or changed CAD, unknown schema versions and invalid
values rather than guessing which parts to modify. This is intentionally a
setup file, not a snapshot of live simulator state or a recording: select the
test circuit again and export a CSV if you need the trajectory. Demo-only
scenes do not save settings.

### Export a run

Choose **Export run CSV** after stepping or running. Export pauses playback
and saves to a new file without replacing an existing one. It records tick zero
and each successful solver tick (240 Hz of simulated time, not wall-clock time).
The sheet includes numbered joint coordinates in radians or metres, active
contact pairs, commanded voltage, simulated motor readings, and four-bar
residuals when available. Joint numbers match the workbench. Blank values mean
the measurement does not apply. The existing columns are followed by the
applied floor, friction and per-body mass assumptions (numbered to match the
mass table; blank mass denotes fixed). Each row also includes the source
fingerprint and body UUIDs (blank for demos), world-space body-origin position
in metres, orientation quaternion XYZW, world-space centre-of-mass linear
velocity in m/s, and angular velocity in rad/s. The origin and centre of mass
can differ. These are physics-solver samples, not derivatives of animation
frames or actual sensor data. The collision_model column identifies
box_proxies, convex_hulls, fixed_meshes_moving_hulls,
fixed_meshes_moving_island_hulls, fixed_meshes_moving_vhacd32 or
fixed_meshes_moving_orthogonal_cells. The existing columns retain their positions.
New per-movable-joint position motor columns follow collision_model: applied
target, stiffness, damping, maximum effort and absolute last solver impulse.
Their units are indicated in the header, and disconnected motors have blank
columns. Save before resetting or loading another scene.
The 30-second episode cap bounds the trace even for the maximum 24 bodies.

### Moving CAD wireframe preview

After **Load saved CAD assembly**, the preview draws the verified saved mesh
triangles at the solver's current body poses, without editing the project.
Each body retains at most 512 evenly selected triangles; dense meshes are
explicitly labeled as sampled and may omit visible details. Bodies without
mesh data still use their proxy or origin marker. **Overlay collision boxes**
shows the box proxies in orange on top of the wireframe, or the mesh bounds
only (not collision shapes) in hull or fixed mesh mode. The sampled wireframe
is visualization only; contacts use the selected solver geometry rather than
display triangles. This does not certify precise clearance.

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

Generate the saved sample with the `four_bar_fixture` command below; keep its
`.assets` folder alongside the project manifest. Open that project first, then
**Load saved CAD assembly**. For the documented reference run, set the moving-body assumption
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


To author, reopen, check independent mass overrides and a repeatable settings-file round trip without touching the saved CAD,
and qualify a fresh copy of the sample (the destination must
not already exist):

```sh
cargo run -p mecha-application --features physics-3d --example four_bar_fixture -- /tmp/planar-four-bar
./mechalab --check-native-four-bar /tmp/planar-four-bar/planar-four-bar.json
```

### Local Linux preview packaging

You can prepare the same native desktop feature set without spending CI
minutes. In a clean Linux x86-64 checkout with Rust, the desktop build
dependencies, and a software Vulkan driver and Xvfb available:

```sh
bash scripts/package-linux-preview.sh /tmp/mechalab-preview
```

The script builds with two jobs by default (adjust using
`MECHALAB_BUILD_JOBS`), uses one Cargo lockfile, includes the original
saved four-bar and rotated-slot examples, and collects dependency notices.
It extracts a candidate archive, verifies its file hashes, runs both
bundled physics checks with an empty environment and no external program
path, checks actual WGPU rendering, and verifies the hashes again. It
requires an executable glibc symbol baseline no newer than 2.39 for the
qualified Linux preview. The final archive name and qualification marker are
only written on success; an existing output directory is never overwritten.

On a build host without Xvfb or an appropriate Ubuntu-compatible libc,
`--headless-local` produces a separately named **local diagnostic** archive.
It still tests the extracted executable and saved example but explicitly
does not qualify the graphics runtime or Ubuntu baseline. Neither option
publishes a release. This is pre-release qualification, not an installer
or a reference-machine performance test.


### Optional package settings and ROS integration

Open **Settings** in the desktop toolbar to see ROS 2 Jazzy Base, RViz,
ROS Desktop, ROS development tools, the full ROS Desktop + development
bundle, and KiCad. Status checks are local, read-only APT queries on a
background worker. The native workbenches do not depend on any optional
package.

Installation controls are enabled only for Ubuntu 24.04 Noble, x86-64 or
ARM64, with cached APT candidates for the selected missing packages.
The user reviews the exact fixed package list, then explicitly opens a
system terminal running interactive `sudo apt-get install`. There is no
automatic upgrade, repository addition, password collection, shell
execution, or `-y` confirmation bypass. A missing official ROS repository
must be configured using the linked Jazzy guide in Settings. Other Linux
distributions and source-built ROS installations remain manual; the APT
status indicator does not verify an active ROS environment. Refresh after
the terminal finishes to verify installed package versions.

The standalone local packaging script now includes the native simulation
stream and body mesh exporter binaries, ROS bridge scripts and RViz config
under `ros2/`, with a separate packaged quick-start guide. The extracted
archive is checked for 100 native joint/body samples without importing ROS,
and for visual export. This is not yet a live feed from the desktop
workbench and does not enable robot control. Live ROS publication and
RViz rendering have their own real-host qualification.

### Virtual absolute joint encoders

Pause Assembly Physics and open **Virtual joint encoders**. Select up to
eight distinct revolute or prismatic joints and configure each sensor:
rotary resolution is 2–1,048,576 counts per turn; linear resolution is
0.001–100 mm/count. A reading rounds to the nearest count. Rotary counts
wrap to zero at a complete revolution (radians in [0, 2π)); prismatic
counts are signed with metres as the exported position unit. These are
ideal absolute position sensors, not incremental multiturn encoders or
velocity estimates.

Each attached encoder is sampled on the same successful 240 Hz solver
tick, alongside the existing IMU and assembly telemetry. The separate
long-format CSV records source fingerprint, joint index, endpoint IDs,
collision mode, floor/friction, masses, resolution, count and quantized
position. Changing the attachment set starts a new trace; export first.
Same-scene reset and timeline playback retain mounts and restart the
trace. New CAD or collision-mode builds disconnect them. No real device
commands, sensor noise or calibration are modeled.

### Synchronized training transitions (local CSV)

Attach the virtual IMU and one or more encoders, then reset or replay a
position timeline from tick zero. Run at least two ticks. Use **Export
training transitions CSV** to create one table at the native 240 Hz rate.
Every row contains observations at tick t, the actual command used for
the interval to tick t+1 (position targets and their gains/effort limits,
or the synthetic DC drive joint and voltage), and the observations after
that step. Blank action channels are disconnected. Metadata identifies the
exact saved assembly, collision mode, applied body masses, mounting, and
sensor resolution; built-in demos have a blank source fingerprint.

The initial acceleration is unknown, so the first transition is omitted.
Both sensor traces must span the entire run and have consistent ordered
ticks, mounting, and identities. Reset or replay if a sensor was attached
mid-run. Any unrecorded simulated nudge or solver/sensor error blocks
export. The current dataset includes no ground-truth body pose, contact
labels, torque/current measurements, or solver impulses in observations.
Use the separate run CSV for ground truth if needed. No rewards, terminal
labels, policy training, or device control are performed by this export.
Split datasets by complete episodes rather than random adjacent rows to
avoid temporal leakage in later evaluation.

### Headless saved training episode

In Assembly Physics, save the applied simulation settings and a joint
position timeline for an exact saved project. Attach the virtual IMU and
encoders, then use **Save episode sensor setup…**. All three settings
files are versioned and bound to the same saved CAD fingerprint.

Run the desktop executable in headless mode, without X11, Wayland, ROS
or MuJoCo:

```sh
mechalab --training-episode assembly.json settings.json position-timeline.json episode-sensors.json episode-001.csv
```

It loads the original CAD, validates the saved settings, timeline and
sensor schema before simulating, starts from the authored pose, samples
actual motor commands at fixed 240 Hz ticks, and emits the same
observation/action/next-observation dataset used in the desktop.
An episode is bounded to 30 simulated seconds. Timeline playback is
deterministic for identical inputs on the same build and platform. A
failed solver or sensor read aborts before writing the dataset.
Output files are created exclusively; existing files are not overwritten.
The original project and input files are not changed. Separate runs can
be scripted with distinct filenames and different authored timelines.

The sensor configuration is a small JSON file, e.g. (replace the
fingerprint with the exact saved source; indices are one-based in the
assembly/joint ordering):

```json
{
  "version": 1,
  "source_sha256": "<saved CAD SHA-256>",
  "imu": {
    "body_index": 3,
    "offset_from_com_body_m": [0, 0, 0],
    "sensor_to_body_xyzw": [0, 0, 0, 1]
  },
  "encoders": [
    {"kind": "linear", "joint_index": 2, "metres_per_count": 0.0001}
  ]
}
```

For a rotary joint, use `"kind": "rotary"` and `"counts_per_turn": 4096`
instead. Export the config from the GUI to avoid guessing the body and
joint ordering. This is fixed-timeline data generation, not a live policy
interface, domain randomization, or hardware control.

### Sequential homogeneous training batches

Create a version 1 plan with one saved CAD project, one sensor setup, and
up to 32 cases. Each case supplies its own saved settings and position
timeline for that same source, plus a unique ID, engineer-defined
command/condition family and whole-episode split. Paths resolve relative
to the plan file; absolute paths are also supported.

```json
{
  "version": 1,
  "project": "assembly.json",
  "sensors": "episode-sensors.json",
  "episodes": [
    {"id":"forward","family":"forward","split":"train","settings":"settings.json","timeline":"forward.json"},
    {"id":"reversal","family":"reversal","split":"test","settings":"settings.json","timeline":"reversal.json"}
  ]
}
```

```sh
mechalab --training-batch plan.json new-dataset-directory
```

Runs are sequential and bounded; only one physics world and dataset are
generated at a time. The complete `manifest.json` contains the project
fingerprint, sensor configuration, joint names, kind, unit, endpoint
body identity and authored local frames, per-case normalized input
hashes, output hash, expected and actual transitions, split and outcome.
Use only complete manifests and unique outputs. An identical input within
the same split is an alias rather than another independent example; an
identical output within the same split is also deduplicated. A family or
identical input/output fingerprint crossing splits is rejected. Failed
runs leave no complete manifest; partial CSVs are not a training set.
Existing directories/files are never overwritten.

Per-case project and sensor overrides are intentionally unsupported:
matching numbered CSV headers are not a channel contract (a hinge can
use radians where another design uses metres). Separate designs require
an explicit engineer-authored shared role/axis/unit mapping before any
pooling; this tool does not implement such mapping. Assign related cases
to the same family and hold out genuinely different command/condition
families. The exporter cannot infer all semantic similarities. Labels
and measured observations are not interchangeable; actions are applied
commands/limits, not measured torque. This is batch data generation,
not model training or proof of a learned control policy.

### CPU-only next-position prediction baseline

For a completed homogeneous batch with a linear encoder and an active
position drive on that joint, train a small 13-feature ridge regression
model entirely in the native executable:

```sh
mechalab --training-baseline new-dataset-directory 2 baseline-report.json
```

The joint index is one-based. The report contains train-only feature
means/scales/ranges and model coefficients, plus whole-episode train,
validation and test errors. The target is the next **measured** linear
encoder displacement, not torque or a control action. Model features
use current measured position, previous measured delta, current command
and its change, motor gains/effort limit and the current six IMU
channels. The first row of every episode is omitted because it lacks
previous observed position. Reported position error is in metres.
The data loader verifies the completed manifest, file hashes,
homogeneous sensor units/layout, contiguous measurements and split
identities. Duplicate aliases are not training samples.

Report raw ridge, carry-last-position and constant-velocity (previous
measured delta) RMSE independently, for moving and stationary samples.
The guarded predictor uses constant velocity if any current feature
is outside the train-only range expanded by 5% plus 1e-8. This is a
simple numerical extrapolation guard, not a safety controller. The
report gives fallback counts and both raw and guarded errors. Model
training is deterministic, uses no GPU or extra ML runtime and never
sends device commands. Evaluation is teacher-forced one-step prediction,
not multistep forecasting or autonomous policy learning.

Reproduce the benchmark using the saved gap fixture (the destination
must be new):

```sh
python3 scripts/check-training-baseline.py ./mechalab /tmp/rotated-slot/gap /tmp/training-baseline
```

An initial four-train/two-test run failed badly on an unusual timing
pattern: moving raw RMSE 2.105 mm versus carry-last 0.472 mm. Those
families became validation, not final test. After adding the train-range
guard, on two new held-out families (889 moving samples), moving RMSE
was 0.0351 mm vs carry-last 0.4178 mm and constant velocity 0.0729 mm.
On the earlier validation families, guarded error was 0.1206 mm vs
raw 2.105 mm and constant velocity 0.0816 mm; the guard is not a
universal improvement. This is one simulated linear fixture with ideal
sensors. New CAD layouts, blocked motion, noise, sensor faults and
longer-horizon predictions need separate qualification.

### Direct 25 ms and 100 ms position forecasts

Train independent models at six or 24 native 240 Hz ticks:

```sh
mechalab --training-forecast new-dataset-directory 2 6 forecast-25ms.json
mechalab --training-forecast new-dataset-directory 2 24 forecast-100ms.json
```

This uses the same verified manifest reader and the same 13 origin
features as the one-tick baseline. Future encoder positions are used
only as endpoint labels within each episode. No future IMU values,
encoder deltas or commands enter the features; the model does not
know later command changes. It is a direct forecast from the current
observation, not an autoregressive rollout. The last incomplete windows
are omitted and windows never cross episode boundaries. Each horizon
fits its own train-only parameter set. The constant-velocity baseline
and out-of-range fallback use the last measured per-tick delta times
the requested horizon; carry-last uses zero displacement. Both are
frozen at the same origin. Reports include sample counts, moving and
stationary RMSE, fallback coverage and independent family metrics.
The one-tick command remains supported.

Reproduce on the same saved gap fixture using a new output directory:

```sh
python3 scripts/check-training-forecast.py ./mechalab /tmp/rotated-slot/gap /tmp/training-forecast
```

The four original training families remain train-only, all previous
evaluation families are validation, and three new schedules are held
out before fitting. The script checks deterministic report bytes and
sample counts but does not require the model to beat a baseline.
A unit test perturbs future observations and confirms identical origin
features and frozen velocity with different future displacement labels.
This is a CPU-only experiment on one simulated mechanism, not hardware
accuracy, autonomous movement or a controller.

On the fixed 11-family fixture (four train, four validation, three new
test), moving-window RMSE in millimetres was:

| Horizon | Split | Moving windows | Raw ridge | Guarded | Constant velocity | Carry last | Guard fallbacks |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 25 ms | validation | 1,832 | 4.709 | 0.355 | 0.750 | 2.532 | 204 |
| 25 ms | test | 1,367 | 0.089 | 0.089 | 0.666 | 2.044 | 0 |
| 100 ms | validation | 1,784 | 13.180 | 2.975 | 5.651 | 8.988 | 202 |
| 100 ms | test | 1,324 | 1.815 | 1.815 | 4.784 | 7.034 | 0 |

All three held-out schedule families beat constant velocity on moving
windows at both horizons. These windows overlap and are not independent
physical trials; the three families are changes to the authored command
timeline on the **same** CAD, sensor mount and load. The 0.10 mm encoder
quantization is unchanged, and sub-count aggregate error does not
establish sensor resolution. Raw extrapolation errors remain large on
the earlier validation schedules. Do not use the guard as a safety
guarantee or regard it as verified outside the studied conditions.

### Rotary encoder endpoint forecasts

For a saved homogeneous batch with an active revolute position drive and
an absolute rotary encoder, use a separate angular report:

```sh
mechalab --training-rotary-forecast batch-directory 1 6 rotary-25ms.json
```

The supported horizons are 1, 6 and 24 ticks. The input contract checks
rotary mode, radians, configured counts per turn, and agreement of the
encoded counts with the reported angle. The angle is represented by sine
and cosine rather than a discontinuous scalar; prior encoder difference
and target error use the shortest signed angular arc. The remaining
features are current gains, effort limit and IMU channels. The direct
label and evaluation errors are circular angular endpoint differences,
not cumulative rotation. A zero endpoint difference can conceal an
entire revolution; the absolute sensor cannot distinguish it. The
constant-velocity comparison extrapolates the previous shortest arc, also
without claiming actual speed across ambiguous half-turns. Reports use
radians and independent per-family errors, with the same train-only range
fallback as the linear model. Linear and rotary reports are separate;
neither is a trained control policy or a physical robot interface.

To reproduce on a new saved, two-body benchtop hinge (no hardware),
generate the fixture and run the fixed benchmark:

```sh
cargo run -p mecha-application --features physics-3d --example rotary_training_fixture -- /tmp/rotary-fixture
python3 scripts/check-training-rotary.py ./mechalab /tmp/rotary-fixture /tmp/rotary-training
```

The benchmark uses four train, one validation and three new held-out
motion schedules, and requires native held-out traces crossing the
encoder zero in both directions. It checks repeated report bytes and
sample counts; it reports actual performance without forcing success
against either simple baseline. The underlying sensor remains ideal and
single-turn. This does not implement wheel odometry or multiturn
measurement, nor establish accuracy on physical joints.

The native run produced five negative and two positive held-out zero
crossings. Moving-window angular RMSE in degrees (converted from the
radian reports), at 4,096 counts per turn:

| Horizon | Test moving windows | Guarded model | Constant velocity | Carry last |
| --- | ---: | ---: | ---: | ---: |
| 1 tick (4.17 ms) | 1,251 | 0.030° | 0.063° | 0.333° |
| 6 ticks (25 ms) | 1,252 | 0.109° | 0.325° | 1.974° |
| 24 ticks (100 ms) | 1,216 | 1.852° | 2.677° | 7.734° |

No held-out moving-window fallback was needed. Every test family beat
constant velocity at each horizon; validation moving RMSE was 0.029°,
0.110° and 1.899°, respectively. These are overlapping windows on one
simulation, not independent physical trials. A 4,096-count sensor
has approximately 0.088° quantization regardless of aggregate forecast
error. The original linear fixture metrics and coefficients were
identical after the rotary addition. Wrong-axis inputs and an inconsistent
rotary count (even with a corrected CSV hash) were rejected.

### Coupled rotary movement forecasts

A two-joint rotary dataset can now be used to estimate a target joint's
endpoint with the other joint's **origin** encoder history and applied
position-drive action. Train each direction separately:

```sh
mechalab --training-coupled-forecast batch-directory 1 2 6 proximal-25ms.json
mechalab --training-coupled-forecast batch-directory 2 1 6 distal-25ms.json
```

Both selected joints must have active revolute drives and compatible
rotary encoders in every complete episode; their aligned rows are checked
against the same source, sensor metadata, hashes and tick sequence.
The 20-feature readout adds the other joint's seven angular features
(sine/cosine, measured previous displacement, target error, gains and
effort limit) to the original 13 features. The shared IMU is included only
once. It does not use a future reading or action from either joint.
Regularization, train-only normalization, fallback and held-out metrics
are the same as the independent model. The diagnostic
`returned_to_origin_windows` counts endpoint-stationary windows in
which at least one intermediate measured encoder step changed; it does
not claim that unobserved motion or multiple turns can be recovered.

Reproduce using the saved, offset, three-body serial arm (rather than
two disconnected hinges):

```sh
cargo run -p mecha-application --features physics-3d --example rotary_training_fixture -- /tmp/coupled-fixture --coupled
python3 scripts/check-training-coupled.py ./mechalab /tmp/coupled-fixture /tmp/coupled-training
```

Ten complete episodes, six train, one validation, three held out, use
the same CAD and two 4,096-count absolute encoders with a distal-body IMU.
The matched held-out contrast holds every proximal command fixed and
changes only the distal commands. Its measured proximal response diverges
by **2.373°**, establishing a mechanical cross-effect above the
0.088° count increment. Comparison on identical held-out moving windows
(degrees, guarded RMSE):

| Target | Horizon | Windows | Independent | Coupled | Constant velocity |
| --- | --- | ---: | ---: | ---: | ---: |
| Proximal | 25 ms | 1,416 | 0.1113° | 0.1042° | 0.3385° |
| Proximal | 100 ms | 1,363 | 1.7266° | 1.7337° | 2.9812° |
| Distal | 25 ms | 1,416 | 0.1007° | 0.1032° | 0.3254° |
| Distal | 100 ms | 1,363 | 1.6667° | 1.6761° | 2.5844° |

Every coupled report used 34 moving-window fallbacks and was byte-identical
on repeat. All four coupled forecasts beat the constant-velocity
baseline, but only the proximal 25 ms forecast beats the independent
learned model. The data demonstrate coupling and a fair comparison, **not**
a universal cross-joint improvement or a learned control policy. Preserve
the independent option; future work should study changed loads, nonlinear
features and longer histories with separate episode families. The current
single-load ideal simulation is neither physical validation nor proof of
safety. The original linear and rotary fitted coefficients and prior
metrics remained identical after this change.

### Fixed-geometry link mass generalization

To measure how the existing CPU forecasters handle varied simulated
masses, without refitting any model on test data:

```sh
cargo run -p mecha-application --features physics-3d --example rotary_training_fixture -- /tmp/load-fixture --coupled
python3 scripts/check-training-loads.py ./mechalab /tmp/load-fixture /tmp/load-training
```

This qualification uses the same three-body serial arm, sensor mount,
drive gains, collision configuration and floor settings in all 16 cases.
Only the distal body's configured mass changes by UUID (0.75×, 1.00×
or 1.25× nominal). Four train and one validation motion families each
use the light and heavy mass; two distinct held-out motion families each
use all three masses. The midpoint mass is never in training or
validation. All variants of each schedule remain in the same split;
changed settings or data hashes do not make the same movement schedule
independent. The harness verifies the measured IMU mass metadata
against each case, and confirms a measurable mass-only effect with
identical applied commands before scoring.

Independent and coupled models use identical observed windows, the
same originally implemented guard and no mass input feature.
`comparison.json` pools errors by mass using sample-weighted squared
errors, records family results and reports the return-to-origin diagnostic
and fallback counts. Each model's complete report is also preserved.
The midpoint is interpolation within the trained mass range, not an
out-of-range or unknown offset payload. This changes mass and inertia
with the same geometry and center of mass; no physical validation,
hardware actuation or payload-placement qualification is implied.

The 16 native runs completed on a regenerated fixture with nominal
0.100 kg distal mass (0.075/0.100/0.125 kg). Identical-command held-out
contrasts changed the proximal angle by up to 1.143° and distal angle
by up to 0.703°, both above the 0.088° encoder count increment.
The following held-out moving-window RMSE values are in degrees:

| Joint | Horizon | Mass | Independent guarded | Coupled guarded | Constant velocity |
| --- | --- | --- | ---: | ---: | ---: |
| Proximal | 25 ms | 0.075 kg | 0.210 | 0.187 | 0.359 |
| Proximal | 25 ms | 0.100 kg (unseen) | 0.159 | 0.151 | 0.358 |
| Proximal | 25 ms | 0.125 kg | 0.166 | 0.155 | 0.369 |
| Distal | 25 ms | 0.075 kg | 0.185 | 0.179 | 0.365 |
| Distal | 25 ms | 0.100 kg (unseen) | 0.159 | 0.157 | 0.369 |
| Distal | 25 ms | 0.125 kg | 0.146 | 0.139 | 0.369 |
| Proximal | 100 ms | 0.075 kg | 2.599 | 2.611 | 3.567 |
| Proximal | 100 ms | 0.100 kg (unseen) | 2.427 | 2.441 | 3.626 |
| Proximal | 100 ms | 0.125 kg | 2.324 | 2.331 | 3.643 |
| Distal | 100 ms | 0.075 kg | 2.443 | 2.455 | 3.298 |
| Distal | 100 ms | 0.100 kg (unseen) | 2.375 | 2.392 | 3.351 |
| Distal | 100 ms | 0.125 kg | 2.315 | 2.334 | 3.408 |

All guarded forecasts beat constant velocity for these groups;
coupling is beneficial at 25 ms for both joints across all three masses,
but slightly worse than independent prediction at 100 ms. The coupled
25 ms forecasts fell back to constant velocity in 30/2549 proximal
and 32/2833 distal moving windows; these are correlated windows from
six held-out episodes, not independent physical trials. The experiment
does not establish superiority of one model across arbitrary motions
and loads. It does establish a reusable, reproducible benchmark for
qualifying future forecasting changes.

### Reuse a saved forecast without training

The native trainer now includes a versioned frozen-model record in each
new report. The separate model file contains only the fitted coefficients,
feature scales/ranges and compatibility/provenance record, not the
training batch or its labels. Existing reports from earlier versions must
be regenerated once to obtain this record. Example (coupled rotary model):

```sh
mechalab --training-coupled-forecast batch-directory 1 2 6 report.json
mechalab --training-freeze report.json model.json
mechalab --training-origin-trace batch-directory/test-weave-middle.csv observations.csv
mechalab --training-predict model.json observations.csv predictions.csv
```

The origin-trace export is a convenience for existing simulated episodes.
It removes every `next_*` column; an independently produced trace with
the same origin schema and sensor metadata also works. The predictor
refuses future-label columns, stale CAD identity, changed encoder/mount
metadata, gaps or wrong 240 Hz timing, incompatible coordinate or units,
and malformed model feature/scaling contracts. The first origin provides
the previous observation, so it emits no prediction; subsequent origins
emit predictions even when the horizon extends beyond the supplied
trace. No training directory, optimizer or future observations are used
by the prediction command. Re-exporting a report or a trace never
overwrites an existing output.

The model is a versioned envelope with a SHA-256 checksum over the exact
JSON payload. The checksum catches accidental corruption, not a hostile
signer; the payload is not authenticated. The training manifest hash is
provenance, not a requirement that the new trace be from that batch.
The frozen model binds feature and guard versions, time step, horizon,
target/companion indices, coordinate and unit, source hash, and all
recorded sensor metadata except mass. The sensor configuration hash is
recorded as provenance; compatibility actually checks the named sensor
metadata in the input, not a caller-supplied assertion of the hash.
This intentionally still permits changed configured link masses.
The model and replay remain simulation-only and are not a safety check.

The output CSV includes origin/endpoint ticks, unit, measured origin,
raw and guarded displacement, guarded endpoint and fallback reason.
Angular displacements are shortest signed endpoint arcs and endpoints
wrap into [0, 2π); they are not cumulative rotations. Values use nine
decimal places for reproducible prediction annotations. The report
includes the SHA-256 digest of exactly the in-memory, scored-origin
prediction rows for each episode; unscored trailing origins in replay
are emitted normally. Score predictions separately by joining withheld
truth. Both training and inference use the same causal feature builder
and model/guard functions. A saved model is a readout for visualization
or offline analysis, **not a motor command or learned control policy**.

Qualification for a coupled model, one independent rotary model, and
linear models:

```sh
python3 scripts/check-training-frozen.py ./mechalab /tmp/load-training/dataset /tmp/frozen-coupled 1 6 --mode coupled --companion 2
python3 scripts/check-training-frozen.py ./mechalab /tmp/load-training/dataset /tmp/frozen-rotary 2 24 --mode rotary
python3 scripts/check-training-frozen.py ./mechalab /tmp/linear-training/dataset /tmp/frozen-linear 2 6 --mode linear
```

The harness creates a separate replay directory with just model and
origin trace as predictor inputs. It checks every held-out in-memory
prediction digest, repeated prediction bytes, identical predictions on
truncated prefixes with no future labels, and separately recomputes
moving-window RMSE and fallback counts from withheld truth. Negative
cases exercise changed CAD/mount, clock or tick gaps, missing history,
future labels, corrupt model bytes, incorrect feature order even after
recomputing the checksum, inconsistent report coefficients and existing
output files.

Measured result: four saved records (coupled 25 ms, independent rotary
100 ms, linear 25 ms and linear one-tick) generated 8,604 origin-only
predictions across 18 model/episode replays. All evaluated prefixes
matched their original in-memory row digests, repeat and truncated
outputs were byte-identical, and withheld-label moving RMSE differed by
at most 4.22e-11 rad or 3.20e-11 m after CSV rounding. The records were
approximately 3–4 KiB each. All 129 default desktop tests passed (one
ignored). These checks establish coefficient reuse and causal prediction
parity, not additional model accuracy or physical validation.

### Desktop movement prediction review

Open **Assembly Physics → Movement prediction (saved model)**. Load the
small model JSON from the frozen-model command. Load the exact saved CAD
used for training, match its IMU mount and encoder definitions, replay a
position timeline from reset, then pause and select **Evaluate recorded
trace**.

The panel shows guarded predicted displacement against measured
endpoint displacement, with angular values in degrees and linear values
in millimeters. Each prediction is indexed by its endpoint tick; use the
slider to inspect the origin, raw prediction, guarded value, measured
value, signed endpoint error and whether constant-velocity fallback was
used. Moving-window RMSE and fallback counts describe this recording.
Trailing predictions whose endpoint has not yet been recorded are
displayed but not scored. A trace shorter than the forecast horizon can
also produce unscored predictions.

The desktop and CLI use the same loaded model and origin-only predictor.
The panel strips future labels before inference and only then joins
measured endpoints for retrospective comparison. It does not change
the simulation state, target commands, CAD, or sensor configuration.
A new simulation step, reset, sensor change, nudge, or stale CAD
invalidates the preview; evaluation requires the current saved CAD and
a paused valid recorded trace. The model remains loaded across reset so
another compatible recording can be evaluated. No model fitting occurs
on the UI path.

The headless desktop test ran 120 ticks of a native simulated mechanism
with a synthetic saved identity and sensors, loaded a test model, and
displayed 118 predictions (113 scored, five unmeasured). It checked
agreement with the CLI CSV, solver-frame and trace immutability, chart
creation and invalidation on steps, stale document, changed sensor and
reset. This is a retrospective preview, not live inference or a motor
controller. The real saved coupled and linear fixtures also passed
the frozen CLI regression. No display server was available for a native
desktop screenshot.

### Restore a saved sensor setup in the desktop

The **Load sensor setup & reset recording…** control in Assembly Physics
accepts the same `sensors.json` used by `--training-batch` and
`--training-episode`. Pause the current saved assembly, export the
previous recording if needed, and select the configuration. An IMU
and all configured rotary/linear encoders are validated against the
exact saved CAD revision, joint kinds, resolution, mount limits and
duplicate rules before either recorder is installed.

The restart is transactional: the fresh authored-pose solver and
both recorders are prepared first. A malformed configuration, wrong
source, running simulation, pending geometry build or unapplied body
mass draft leaves the existing world, traces and prediction review
intact. On success the run starts at tick zero with the applied
physics settings retained, drive commands disconnected, and the
existing captured timeline retained but stopped. The prior prediction
review is invalidated. Play the timeline explicitly to start motion.
The exact JSON quaternion is used for the sensor; Euler angles in the
editor are only an editable display representation. This avoids
round-trip orientation changes, including equivalent negative
quaternions and near-singular Euler representations.

The desktop test restored a nontrivial IMU mount and two encoders
(8,192 counts/turn and 0.07 mm/count), rejected invalid source, duplicate
encoder and invalid quaternion files without changing an existing
120-tick trace or prediction review, and rejected a stale or running
scene. The valid restore preserved the authored timeline, cleared the
old recording, and generated byte-identical synchronized data to a
headless 120-tick replay using the same configuration. The core test
also checks Euler display rotation equivalence at ±90° pitch.

### Train and save movement models from the desktop

Open **Movement Training** from the toolbar, select a completed MechaLab
batch folder containing `manifest.json`, choose an encoder joint and
4.17/25/100 ms horizon, and optionally select another rotary encoder as
coupled context. The initial manifest inspection lists declared encoder
joints and distinct train/validation/test case counts; it is not a claim
that the CSVs have been validated. Training then verifies the exact
selected manifest hash, complete entries, dataset digests, sensor/joint
contracts, independent splits and causal features through the same
native forecaster as the CLI.

**Train & evaluate on CPU** starts one bounded background worker. The
panel reports episode validation, fitting, evaluation and report phases.
Cancel cooperatively discards the result after the current phase without
writing files; closing the panel alone leaves the worker running.
A cancelled, invalid or failed job retains the previous completed model.
The CAD editor remains available while the worker runs. Use the
explicit save buttons to create a new JSON report and/or frozen model;
existing files are never overwritten. Load the frozen model in Assembly
Physics → Movement prediction to evaluate a compatible recorded trace.
No shell command, GPU, ROS or external model service is required for
fitting. Creating a new training dataset still uses the existing
batch-generation workflow.

The split-derived report shows moving-window guarded/raw RMSE,
constant-velocity and carry-last comparators, fallback counts and
per-family metrics. The desktop preview instead reports recorded-trace
error, not automatically held-out accuracy. Nothing uses learned output
as a motor command.

Headless end-to-end qualification on the saved two-joint load fixture
uses the six-tick coupled model with genuinely held-out motion families:

```sh
cargo run -p mecha-application --features physics-3d --example rotary_training_fixture -- /tmp/desktop-train-fixture --coupled
python3 scripts/check-training-loads.py ./mechalab /tmp/desktop-train-fixture /tmp/desktop-train-batch
MECHALAB_DESKTOP_TRAINING_FIXTURE=/tmp/desktop-train-fixture \
MECHALAB_DESKTOP_TRAINING_BATCH_ROOT=/tmp/desktop-train-batch \
cargo test -p mechalab-desktop --bin mechalab desktop_train_save_reload_and_review_held_out_saved_cad -- --ignored --nocapture
```

The acceptance test selects the existing 16-episode batch in the
desktop workbench, renders the headless UI, runs the CPU worker,
saves both files, rejects overwrite, cancellation and a manifest
changed after selection, and confirms that the saved report and
model match the CLI byte for byte. It then reloads the actual saved
CAD, unseen 100 g mass, sensor configuration, original held-out
`test-weave` timeline and the desktop-trained frozen model in Assembly
Physics. Its 480-tick recorded trace matches the held-out CSV exactly;
473 windows are scored, 471 are moving, six moving-window fallbacks
occur, and the proximal moving RMSE is 0.163000° (equal to the report's
per-episode value). This is the particular held-out simulated episode,
not new physical validation or proof of all load/schedule conditions.
The ordinary desktop suite passed 132 tests, and the explicit generated
fixture test passed separately. The independent linear/rotary and
coupled report regression outputs remain byte-identical. No native
display server was available for a GUI screenshot.

### Design and generate a dataset from the desktop

In **Movement Training → 1. Design & generate training dataset**,
choose one saved CAD project and one saved sensor setup. Add up to
32 motion cases; each uses its own saved physics settings and position
timeline, case ID, motion family and train/validation/held-out test split.
**Duplicate variant** copies the settings, timeline, family and split
while allocating a new case ID. Change its settings to study a different
nominal mass or friction, retaining the family and split. Plans can be
saved to a new JSON file or loaded from an existing headless plan, with
relative input paths resolved against the plan's directory.

Choose an output parent and a **new** folder name, then **Generate dataset
on CPU**. The native batch worker preflights the CAD, sensor identities,
settings, timelines, IDs, families and split isolation before creating an
output directory. An identical normalized authored timeline cannot be
reused across splits even if different settings or a renamed family
would make the input hash different. This protects the interpretation
of held-out motion; it cannot infer that two merely similar schedules
are semantically the same family, so label related variants together.

Cases run sequentially on one background worker. The training worker
and generation worker cannot be started concurrently from the desktop.
Cancel cooperatively after the current episode; any partial output
remains visible in the selected folder, but without a completed
`manifest.json` it is not eligible for training. Existing output
directories and saved plan files are never overwritten. Prior completed
datasets remain available if the next job fails or is cancelled.
Select **Use completed batch for training** to populate the second
section, then explicitly train and save a model. The entire
dataset-generation/training workflow uses the same native CLI
implementations, without running shell commands, using external
services or connecting physical motors. The source CAD, settings,
timeline and sensor files are not modified.

Headless qualification uses the existing fixed-geometry, two-joint
16-case load benchmark:

```sh
cargo run -p mecha-application --features physics-3d --example rotary_training_fixture -- /tmp/batch-ui-fixture --coupled
python3 scripts/check-training-loads.py ./mechalab /tmp/batch-ui-fixture /tmp/batch-ui-reference
MECHALAB_DESKTOP_TRAINING_BATCH_ROOT=/tmp/batch-ui-reference \
cargo test -p mechalab-desktop --bin mechalab desktop_designer_generates_real_training_batch -- --ignored --nocapture
```

The test loads and re-saves a plan using the designer, renders the
headless UI, generates all 16 native episodes, checks that every CSV is
byte-identical to the reference and all source, sensor, normalized
settings/timeline, input and dataset hashes match. It rejects overwrite
and repackaged same-timeline cross-split leakage, checks cancellation
has no completed manifest, and then trains a frozen coupled model from
the generated dataset using the desktop training workflow. Fitted
coefficients, held-out metrics and per-family metrics are identical to
the prior benchmark. The manifest's absolute path provenance differs
from the original relative plan, as expected. These checks qualify
desktop workflow and simulated data reproducibility, not new physical
accuracy. The ordinary desktop suite passed 133 tests and this explicit
fixture test passed separately. A native display screenshot remains
unverified on the headless host.

### Tempo variation presets

For any motion case in the desktop batch designer, set **Playback
tempo** (50–200% in whole percentages) or choose **Add 75% + 125%
tempos** to add slower and faster variants. The preset preserves the
original saved timeline/settings path, family and split, allocates
distinct case IDs, and avoids adding duplicate preset rows. The
32-case limit still applies. Tempo is a property of the plan case,
not a mutation to the saved timeline or CAD, and works with the same
headless batch runner. The plan's optional `tempo_percent` defaults to
100 when absent and is omitted when saving an unchanged case.

Each authored keyframe's tick is scaled by 100/tempo and rounded once
to the nearest integer solver tick (half-up). A 480-tick rehearsal
therefore becomes 640 ticks at 75% or 384 ticks at 125%. The first tick
remains zero, targets and gain/effort limits remain exactly the same,
and the physics and sensor sampling rate remains 240 Hz. Preflight
rejects a retime that collapses keyframes, is shorter than two ticks
or exceeds the native 30-second limit; it never silently drops a
keyframe or changes a motor parameter to force a retime to work.
This changes the requested command timing, not a guarantee of physical
tracking speed or safety.

The manifest retains both the original authored timeline hash and
effective retimed timeline hash for non-default variants. Input
identity/deduplication uses the effective timeline, not the name or
tempo label. Both authored and effective hashes are checked across
splits, so changing tempo, settings or a family name cannot make the
same authored motion into an independent held-out family. A separately
saved pre-scaled timeline that exactly matches the effective trajectory
is also rejected across splits. Related but nonidentical manually
authored schedules should still share a family label. The existing
100% manifests, data and training behavior remain unchanged.

The headless saved-CAD qualification creates two original schedules
(one train family, one held-out family) and 75%/125% variations from the
existing load benchmark. The six generated episodes have 479, 639 and
383 transitions per family, preserve final motor targets and change
the proximal measured response at matched command phases (max absolute
difference of 1.055–1.494° across the four variants, above the encoder
count increment). The original two datasets are byte-identical to the
reference, and a coupled CPU model fits the resulting split-safe
batch. Both renamed tempo variants and separately saved scaled aliases
are rejected across train/test. This checks workflow and real solver
response under changed command timing, not physical validation or
model performance superiority.

Reproduce with the generated load benchmark and:

```sh
MECHALAB_DESKTOP_TRAINING_BATCH_ROOT=/tmp/load-training \
cargo test -p mechalab-desktop --bin mechalab desktop_tempo_variants_generate_and_guard_real_saved_motion -- --ignored --nocapture
```

### Fixed-geometry body mass presets

In the Movement Training batch designer, load saved CAD and select
**Read moving bodies for mass variants**. Choose a moving component by
name and persistent UUID in a case row, set **Mass scale** to 50–200% of
that body's saved physics settings, or use **Add 75% + 125% masses**.
The presets retain the original family, split, settings, timeline and
tempo; each case may combine one mass variant with one tempo variant.
Original masses are the default, and the 32-case limit still applies.

The optional plan field is
`"mass_variant": {"body_id": "<persistent UUID>", "percent": 125}`.
The headless runner verifies the original settings against the saved
CAD before scaling the selected dynamic body's mass. The selected
body's geometry and pose, all other masses, floor, friction and
collision settings are unchanged. Grounded or missing UUIDs, stale CAD
and resulting masses outside 0.025–250 kg fail before creating a batch.
This is a fixed-geometry mass study, not an added payload with different
centre of mass or geometry. Results are simulated, not calibrated
physical robot dynamics.

The manifest records the mass variant and authored settings hash; the
effective settings hash is used for input identity and deduplication.
A renamed mass variant of the same authored timeline is rejected across
splits, and an explicitly saved equivalent mass settings file is
deduplicated. Old plans without variants retain their previous behavior.

The saved two-joint CAD benchmark generates 75 g, 100 g and 125 g mass
cases across two separate motion families (one train, one held-out),
with 479 transitions per episode. The four lighter/heavier datasets
and held-out default dataset exactly match independently authored
settings reference CSVs. Proximal response differs by 0.791° and 0.879°
between the lighter and heavier cases, respectively; a coupled CPU
model fits the generated batch, and original source inputs stay
byte-identical. The desktop worker also verifies save/reload, split
rejection and deduplication. This qualifies the workflow and solver
response to a changed mass assumption, not physical accuracy.

Reproduce with the generated load benchmark:

```sh
MECHALAB_DESKTOP_TRAINING_BATCH_ROOT=/tmp/load-training \
cargo test -p mechalab-desktop --bin mechalab desktop_mass_variants_generate_saved_cad_datasets -- --ignored --nocapture
```

### Motion tracking review

The Assembly Physics workbench now includes a **Motion tracking review**
next to the joint position controls. It accumulates one sample for each
connected position motor after each successful solver tick, excluding
the initial pose and disconnected ticks. For each driven joint it shows
RMS tracking error, worst absolute error and its time, latest signed
error and its time, and counts of samples near the configured effort
cap or an authored joint limit. Rotary error uses the shortest signed
target-minus-actual angle; linear error uses target minus displacement.
Display uses degrees and millimetres, respectively.

The effort indicator compares Rapier's reported last motor impulse to
95% of the configured **final solver-substep** cap, not the full
240 Hz tick. The native open-chain solver uses four small steps, one
CCD interval, and no per-body extra solver iterations. The frame exposes
the cap from its configured integration settings. A low-effort motor
can therefore report near-cap even though its last impulse is much
smaller than the effort limit multiplied by the entire tick. This is
not a measured torque/force or a record of saturation throughout the
tick. Limit proximity means within 1 degree or 1 mm of the authored
boundary or beyond it; it does not identify which contact or constraint
caused tracking error. Missing/invalid samples are excluded and counted
when observable. The review identifies stale CAD and nudged runs.

The review is read-only and bounded by joint count; it requires no
virtual sensors, additional solver steps or hardware. Fresh scene
loads, resets and timeline replays replace the statistics together
with the recording. Exported run and training CSV formats are
unchanged; the run CSV already includes the underlying positions,
targets, impulse and effort parameters. A native-display screenshot
still needs a graphical desktop check.

Qualification: a low-effort demo hinge produced 24.871 degrees RMS
tracking error and reported near-cap on all 120 driven ticks. After
disconnecting it, the next 120 ticks did not increment its review;
the independently driven slide reported 240 ticks and 24.099 mm RMS.
A saved two-joint CAD timeline produced 480 samples per joint, with
RMS errors 3.010 and 2.362 degrees and peaks 5.026 and 2.959 degrees.
Both had zero near-cap samples. Independently recomputed errors and
cap counts from exported run telemetry agreed; reviewing the run did
not alter its solver state, and replay reproduced the statistics and
CSV exactly. These are simulated tracking results, not hardware
qualification.

```sh
MECHALAB_DESKTOP_TRAINING_FIXTURE=/tmp/coupled-cad \
MECHALAB_DESKTOP_TRAINING_BATCH_ROOT=/tmp/load-training \
cargo test -p mechalab-desktop --bin mechalab motion_tracking_saved_cad_timeline_replays_exact_review -- --ignored --nocapture
```

### Compare tracking runs

The Assembly Physics **Compare tracking runs** panel keeps one
in-memory reference from a paused, clean run of saved CAD. Pin the
current recording, change applied mass/contact assumptions or motor
parameters, and replay the same position targets from reset. The
reference survives scene reset/rebuild and is replaced or cleared only
on request. It is not saved into the CAD file or a package.

Comparisons require the exact saved CAD fingerprint, joint kinds,
duration in ticks, driven sample counts, and the same commanded
position sequence (including disconnected ticks). A rolling SHA-256
digest of tick numbers, enabled motor masks and actual applied targets
checks the sequence without retaining additional per-tick arrays. A
separate digest of motor stiffness, damping and effort limits identifies
whether tuning changed. Same-duration but different motions, incomplete
recordings, mixed DC drive recordings, omitted samples, stale geometry,
nudges, active runs and solver errors cannot produce a comparison.
No automatic tuning or hardware actions are performed.

For each driven joint, show reference → current RMS and peak errors,
signed RMS difference, near-effort-cap counts and near-limit counts
where applicable. Show changed applied body masses, floor, friction,
collision model and whether motor parameters match. Lower RMS alone
does not establish that a design is better or isolate the reason for
the change. Run/training CSV formats and physics stepping are unchanged.

Qualification on the existing saved two-revolute-joint CAD fixture:
the same 480-tick held-out timeline with distal mass changed from
75 g to 125 g gave proximal RMS 2.956° → 3.069° (peak 4.663° → 5.388°),
and distal RMS 2.368° → 2.357° (peak 2.883° → 3.037°). Independent
run-CSV scores agree, the view does not advance the simulation, and an
identical-mass replay gives exactly zero delta. A shorter replay and
a different same-duration timeline are refused; changed CAD and
missing ticks are separately rejected. These results qualify
repeatable comparison, not physical model accuracy.

```sh
MECHALAB_DESKTOP_TRAINING_FIXTURE=/tmp/coupled-cad \
MECHALAB_DESKTOP_TRAINING_BATCH_ROOT=/tmp/load-training \
cargo test -p mechalab-desktop --bin mechalab motion_comparison_same_cad_mass_change_and_mismatch_guards -- --ignored --nocapture
```

### Saving solver profiles

**Save applied settings…** preserves the selected solver and applied
mass, friction, floor and collision assumptions for the exact saved CAD
fingerprint. **Load applied settings…** validates the source and builds
the chosen engine before replacing the previous run. Loading starts at
the authored zero pose with no live drive commands or recorded history.
Invalid or incompatible files leave the existing simulation and trace
intact. Existing settings versions 1–6 remain unchanged and explicitly
select the original rigid-body solver.

The articulated settings file is a separate versioned JSON envelope:
`solver_settings_version: 1`, a versioned `solver_profile` engine ID,
and nested version-1 box `assumptions`. Floor settings must agree with
the chosen engine; unsupported versions, unknown engines, extra fields,
missing masses and mismatching CAD fingerprints are rejected. The older
flat settings reader intentionally rejects this envelope. Legacy headless training and URDF settings inputs still require their
original settings format; the articulated training entry point is separate; do not strip the envelope to replay a different
solver unintentionally.

### Articulated joint-motion timeline replay

Select **Articulated motors** or **Articulated floor + motors**, set the
draft joint targets, capture the initial pose and later keyframes, and
choose **Play timeline from reset**. The selected solver is retained.
Pause and step through the recipe at 240 Hz; passive profiles refuse
motor playback. Timelines retain the original version-1 command format
and exact CAD binding, so the same recipe may be deliberately compared
across solver profiles. The recipe is not a recording of achieved poses.

The new headless replay path takes the explicit solver settings envelope:

```sh
mechalab --solver-timeline assembly.json solver-settings.json position-timeline.json articulated-run.csv
```

This exports the same run CSV as the desktop replay, with an SHA-256
of the normalized effective solver settings and canonical timeline.
Tick zero reports the initial command (before integration). Each
subsequent row reports the command applied **over the interval ending
at that tick** and the resulting measured motion. A row beyond stopped
or completed playback is marked `timeline_sample_applied=false`.
The file reports configured effort caps, not measured motor effort.
An incompatible file, disabled motor profile, failed step, or existing
output path is rejected, without emitting a successful episode.
Articulated sensors and training transitions use the separate
version-2 schemas described below. The original CPU learner still
requires version-1 datasets.

Reproduce the saved-CAD desktop/headless qualification (without external
physics or a graphical display) using the generated friction fixture:

```sh
cargo build --locked -p mecha-application --features physics-3d --example rotary_training_fixture
scripts/check_native_articulated_friction.sh target/debug/examples --desktop-tests
```

The tests require exact 361-row equality across desktop and two headless
replays for each motor profile, validate changing targets at every
post-step row, and distinguish solver-setting hashes for the same
timeline. Passive and legacy envelopes are rejected by this new CLI.

### Synchronized articulated IMU and encoders

All four articulated profiles now support ideal IMU and joint encoder
recording from their actual simulated body velocities and joint
coordinates. Attach sensors while paused, or load a saved CAD-bound
sensor configuration to reset the chosen solver and both recorders
together. Reset and timeline replay retain the mounts. Attachments made
mid-run begin at that tick, with the first accelerometer value unknown.
The original solver's CSV layout and sensor configuration format stay
unchanged.

Articulated run and sensor CSVs identify recording schema 2, the exact
engine, a SHA-256 of normalized effective solver settings, and a
per-tick simulation sample SHA-256. The latter is a deterministic chain
of the exported run rows, seeded by the settings hash; two runs with
different recorded command/state history cannot be joined simply
because their CAD, timestamp and settings match. The hash does not
certify unrounded internal solver state, or protect edited files from a
party that recomputes all hashes. Mount identities, units and resolution
are also recorded. Join sensor rows to matching run row hashes and
ticks, not by row number alone. A bound sensor that observes a gap or
inconsistent tick/settings stops; the failed sensor export is refused.

For a complete motor timeline, record all three streams without the GUI:

~~~sh
mechalab --solver-sensor-replay assembly.json solver-settings.json position-timeline.json episode-sensors.json NEW_DIRECTORY
~~~

The output contains run.csv, imu.csv and encoders.csv, with compatible
row identities; the directory must not exist. The headless runner
only creates the directory once the entire simulation and both sensors
succeed. It rejects passive/legacy settings for this motor replay,
and exports raw recordings rather than ML transitions. The separate
articulated training entry point validates and converts complete motor
replays. Legacy training refuses any articulated sensor stream. Sensor noise, bias, fusion and hardware
remain out of scope.

In the saved friction qualification, the first integrated tick has a
solver startup transient (2.4525 m/s² specific force on Z), so the
accelerometer is checked against the measured velocity difference,
not forced to zero. Ticks 2–10 of free fall read near zero; settled
floor support reads +9.81 m/s². This is simulated sensor data, not
calibration of a physical IMU.

### Articulated ML transition datasets (schema version 2)

Once a motor timeline has finished with the IMU and encoders attached
from tick zero, choose **Export training transitions CSV…**. For
headless generation:

~~~sh
mechalab --solver-training-episode assembly.json solver-settings.json position-timeline.json episode-sensors.json OUTPUT.csv
~~~

This is a distinct dataset format. It requires the complete saved
recipe, exact CAD and effective solver settings, and identical per-tick
sample identities across all three streams. It independently recomputes
the run digest chain, checks every configured command against the
timeline and validates joint count/position quantization against the
recorded motion. It rejects changed or mixed profiles, altered rows,
incomplete/stopped/extended replays and unknown or missing observations.
Tick-zero acceleration is deliberately unknown; observations begin at
tick 1. For t→t+1, the action is copied from row t+1, not row t.
Articulated action columns carry SI target, gain and configured effort
cap, with coordinate units in metadata. No ground-truth pose,
contact impulses, or imaginary measured motor effort are training
features. Observation/next-sample hashes are provenance, not inputs
for a learner.

The existing CPU trainer, model format, batch design and prediction
review remain schema-version-1 only and do not silently load version-2
data. Training and held-out evaluation for the new engine are a
subsequent qualification step. No physical motor control is involved.

### One-step articulated CPU movement model

Use a saved CAD assembly, one motor-capable solver settings file, an
IMU + encoder setup, and a small plan of separately authored motion
families. Every case uses the same exact solver/settings and sensors.
Each timeline must drive the selected encoder joint for at least 34
ticks. Plan filenames are relative basenames beside the plan.

~~~json
{
  "version": 1,
  "episodes": [
    {"id":"forward","family":"forward","split":"train","timeline":"forward.json"},
    {"id":"slow-return","family":"slow-return","split":"validation","timeline":"slow-return.json"},
    {"id":"reversal","family":"reversal","split":"test","timeline":"reversal.json"}
  ]
}
~~~

~~~sh
mechalab --train-articulated assembly.json solver-settings.json episode-sensors.json plan.json 2 NEW_MODEL_DIRECTORY
~~~

The runner verifies all split assignments first, generates each complete
version-2 dataset using the real articulated solver, and fits the
existing (13-feature, standardized ridge) CPU learner to train families
only. It deliberately rejects exact duplicate timelines and keeps the
same ordered target/gain recipe, including tempo changes and repeated
identical poses, within one split regardless of family names. Use
several genuinely distinct authored families in each split. The
regularization and five-percent training-envelope fallback are fixed
before testing. Test predictions are compared against last position
and constant velocity on identical rows; the report includes per-family
and moving/all-row error and fallback counts. Sensor or solver settings
are never silently mixed.

The input allowlist contains measured encoder position/history, current
IMU, the commanded target error, target change (linear) or circular
position features (rotary), and configured motor parameters only. The
immediate next encoder observation supplies the supervised displacement,
never an input feature. All hashes are provenance. The output contains
a separate \`mechalab_articulated_forecast_v2\` model.json and report.json;
the original frozen-model loader intentionally rejects it. The model
supports offline one-step inference and read-only recorded-motion review,
not multi-step forecasting, autonomous control, or physical validation.

Saved friction fixture qualification: 4 training, 2 validation and 2
held-out test families (540 simulation ticks per family). On the 880
moving held-out samples, guarded one-step displacement RMSE was
0.02243 mm, versus 0.09196 mm constant velocity and 2.75098 mm
carry-last-position. Across all 1,076 held-out samples the guarded RMSE
was 0.02030 mm; six samples used the fallback. Worst moving test family
was 0.02300 mm. This first benchmark is for a linear encoder on a
simulated articulated floor/motor slider, not a general robot movement
accuracy guarantee. Rotary qualification is reported below; transfer to different physical
settings still needs separate qualification.

### Reloading articulated forecasts

A version-2 model.json can be opened in the Assembly Physics
**Movement prediction (saved model)** panel. Select the same saved CAD
and articulated motor profile, apply matching settings, attach the
matching IMU/encoders, replay a complete timeline and pause. Choose
**Evaluate recorded trace** for a read-only plot of predicted versus
measured displacement and fallback status. The panel does not modify
the simulated world or actuate joints. Original models and articulated
models are never interchanged; a different solver, CAD revision,
effective settings, sensor identity/units or feature layout is
rejected. Coefficient dimensions, intercept unit, finite bounds and
trained feature ranges are validated on load.

The equivalent offline inference path explicitly removes labels:

~~~sh
mechalab --articulated-origin-trace articulated-transitions-v2.csv origins.csv
mechalab --predict-articulated model.json origins.csv predictions.csv
~~~

The origin trace excludes all next-observation fields, next timestamp
and the next-sample digest. The predictor rejects input that still has
future columns. Only the same origin features as training are used.
The first origin supplies history, forecasts begin at tick 2 and
estimate one 240 Hz interval. Rotary endpoints are wrapped to one turn
and angular displacements are shortest arcs. The recorded-motion
review joins actual future labels only after computing forecasts.
This is neither live control nor evidence of calibrated real-world
accuracy. Model contracts validate compatibility and coefficient
structure, not authenticity of arbitrary untrusted JSON.

Rotary qualification uses a generated CAD hinge with a 65,536-count
encoder and no floor, 4 train / 2 validation / 2 test motion families.
The two held-out families supplied 954 moving one-step observations.
Guarded RMSE was 0.00009681 rad (0.00555°), versus 0.00023682 rad
(0.01357°) constant velocity. The 64 fallback samples are included
in the score. The reload test reproduces the original held-out metric
and observes crossing the wrapped zero-angle boundary. These are
fixture-specific simulation results, not hardware accuracy.

### Desktop articulated training workflow

Open the **Movement Training** window and expand **Articulated training
(V2)**:

1. Choose a saved CAD assembly, its articulated motor solver settings,
   and saved episode sensor setup. Select **Check setup** to verify the
   source, engine and sensor identities, then choose an encoder joint.
2. Add saved timeline files, assign related motions the same family and
   split, or open an existing training plan. You can save a new reusable
   plan alongside its timelines; cases from different folders can also
   be trained directly without saving a plan.
3. Choose **Train & evaluate on CPU**. The worker reloads and validates
   the reviewed inputs, checks every case and split before simulation,
   generates complete synchronized episodes, fits the model on train
   families only and scores each split.

The window remains responsive. Closing it keeps the worker running;
cancellation checks every 16 simulation ticks and between validation,
fitting and scoring phases. There is only one movement-training or
dataset-generation worker at a time. Cancelling or rejecting an input
preserves the last completed result and does not save a partial model
or report. Use **Save V2 model…** or **Save evaluation report…** to
write a new file. Models can be opened in the Assembly Physics movement
prediction panel. Existing files are never overwritten.

The model and report produced by the desktop using an existing plan
are byte-identical to the CLI on the same saved CAD qualification.
No package build or ROS installation is required; the original V1
batch/training workflow remains separate. Desktop tests exercise the
egui panel and the actual background worker without requiring a
display; native visual-host verification remains a separate release
gate.

### Articulated tempo and physical-context variants

In the V2 training panel, edit each case's tempo (50–200%) or add
75% and 125% variants. The original motion and tempo copies retain
their family and split. Authored and effective timeline digests are
reported separately. Timing changes cannot turn a related motion into
independent held-out data, and collapsed/out-of-range keyframes or
duplicate effective recipes are rejected.

Under **Physical context (fixed geometry)**, optionally scale one
moving body's original mass by 50–200% and, for a floor motor profile,
override floor friction between 0 and 2. These are simulation
assumptions, not CAD edits or geometry changes. The model is fitted
to the selected exact effective settings. Save those settings alongside
the model and evaluation report and load them for compatible inference.
The base CAD, settings and sensors are left untouched.

For a reproducible multi-context comparison, use the same plan and
provide a study file. Replace the illustrative mass body UUID with
the selected moving CAD body's actual UUID.

~~~json
{
  "version": 1,
  "contexts": [
    {"id":"nominal","variant":{}},
    {"id":"heavier","variant":{"mass_body_uuid":"00000000-0000-0000-0000-000000000001","mass_percent":125}},
    {"id":"smooth","variant":{"friction":0.2}}
  ]
}
~~~

~~~sh
mechalab --articulated-context-study assembly.json solver-settings.json episode-sensors.json plan.json study.json 2 NEW_DIRECTORY
~~~

Each of 2–8 distinct physical contexts fits **its own** model on the
same training families and evaluates on the same independent held-out
families. At most 96 episode simulations per study. The output contains
one directory per context with model.json, report.json and exact
settings.json, plus study.json summarizing the comparable errors.
The study does not overwrite files or publish a partially completed
simulation study. Duplicate effective contexts, grounded mass edits,
no-floor friction overrides, incompatible settings and cross-split
tempo leakage are rejected.

This is a set of context-specific models, not an unseen-mass or
cross-friction generalization claim. The existing strict saved model
settings gate is intentionally retained; a context-conditioned model
trained across different physical settings is a separate future
qualification.

Saved friction-fixture qualification used six episodes (two train
families, one validation family, two test families, and a 125% tempo
copy of a train family), repeated at three physical contexts. Moving
held-out guarded RMSE versus constant velocity was:

| Context (independent model) | Moving samples | Guarded RMSE | Constant velocity RMSE |
| --- | ---: | ---: | ---: |
| Nominal, friction 0.4 | 479 | 0.04764 mm | 0.08587 mm |
| Carriage mass 125%, friction 0.4 | 479 | 0.04155 mm | 0.05610 mm |
| Nominal mass, friction 0.2 | 480 | 0.02260 mm | 0.12031 mm |

The 125% mass desktop fit matched the corresponding study model and
report exactly, including saved effective settings. The nominal model
rejected both changed-context replays; the matching models accepted
them. These are separate trained models on a simulated fixture, not
proof of transfer between contexts.

### Shared-context CPU forecast qualification (experimental)

A separate offline command compares one shared ridge forecast with a
context-blind pooled control and independent exact-setting controls.
Supply the same saved CAD, articulated floor-motor settings, sensor setup,
and family-split plan as above, plus a small grid specification:

~~~json
{
  "version": 1,
  "mass_body_uuid": "<moving CAD body UUID>",
  "heavy_percent": 125,
  "lower_friction": 0.2
}
~~~

~~~sh
mechalab --articulated-shared-study assembly.json solver-settings.json episode-sensors.json plan.json grid.json 2 NEW_REPORT.json
~~~

The grid is the Cartesian product of nominal/heavier mass and nominal/lower
friction. It requires a real moving body, a mass scale of 101–200%, a strictly
lower nonnegative friction coefficient, and at most 96 simulations. The
effective mass (kg) and floor friction enter the 15-feature context-aware
model; the 13-feature control sees identical training observations and
commands without context features. The selected mass is read from the
resolved solver snapshot, not a UI draft, hash, or future measurement.
Only the selected mass metadata may differ across matching sensor mounts.
One globally frozen, deduplicated motion-family plan is replayed in all
four cells; retiming variants cannot cross splits. All other base settings
and the saved CAD identity stay fixed.

Two separate fits distinguish the following:
* **Known settings, unseen motion:** train on training families across all
  four cells, evaluate validation and test families within each cell, and
  compare to a separate model fitted within that cell.
* **Unseen combination, unseen motion:** exclude the complete heavy/smooth
  cell from both training and scaling, then evaluate only its globally
  held-out test families. The fourth cell lies inside marginal ranges, so
  the existing feature-envelope fallback is not a joint-coverage guarantee.

Reports include per-cell and per-family moving, stationary and all-sample
RMSE, equal-family moving RMSE, baseline errors, fallback counts, effective
settings and dataset/recipe hashes. The regression and its feature scaling
use only training families; no fitting or selection on holdout labels.
The JSON report contains coefficients for reproducibility but is a separate
experimental format, **not** a V2 inference artifact. The current V2 model
loader continues to enforce its exact settings. No arbitrary physics
transfer, closed-loop control, hardware qualification, or deployment is
claimed.

Saved-CAD qualification: 24 fresh episodes using the same six motion
recipes as the three-cell study. The 0.20 kg carriage was changed to
0.25 kg, and floor friction from 0.4 to 0.2. Guarded one-tick moving
RMSE (mm) on matched held-out rows:

| Setting | Moving samples | Pooled + context | Pooled blind | Exact model | Constant velocity |
| --- | ---: | ---: | ---: | ---: | ---: |
| Nominal | 479 | 0.01975 | 0.01975 | 0.04764 | 0.08587 |
| Heavy | 479 | 0.01559 | 0.01559 | 0.04155 | 0.05610 |
| Smooth | 480 | 0.02306 | 0.02305 | 0.02260 | 0.12031 |
| Heavy + smooth (seen setting) | 480 | 0.03397 | 0.03397 | 0.04541 | 0.08644 |
| Heavy + smooth (excluded setting) | 480 | 0.03415 | 0.03415 | — | 0.08644 |

For the excluded combination, the context-aware model fell back on
43 of 636 evaluated origins; its stationary RMSE was 0.00176 mm across
156 stationary origins. The blind control's almost identical performance
means pooling itself, not the two extra physical inputs, explains the
gain in this benchmark. No claim that the model learned general mass or
friction dependence is warranted. A synthetic negative test changes the
excluded cell and all nontraining observations/labels and proves that
the excluded-cell fit, scaling, and bounds do not change. Separate
tests reject altered sensor resolution or inconsistent mass metadata.

#### Frozen shared model review

Export the all-four-context fit from an existing shared-study report (the
experimental excluded-cell fit and the context-blind ablation are not
exported by this command):

~~~sh
mechalab --export-shared-model shared-study.json shared-model.json
mechalab --articulated-origin-trace episode.csv origins.csv
mechalab --predict-shared shared-model.json origins.csv prediction.csv
~~~

Use **Assembly Physics → Movement prediction (saved model) → Export shared
study model** to select the study report, save a new model JSON, and load
it immediately without a terminal. Alternatively, **Load forecast model**
opens any previously exported shared-model JSON. Replay a complete saved
articulated floor-motor recording with matching sensors, pause, and select
**Evaluate recorded trace**. The panel identifies the matched context and
shows the guarded and measured displacement, errors, and fallback count.
It does not change simulation state or drive motors.

The format is `mechalab_articulated_shared_forecast_v1`, distinct from V1/V2
exact-setting models and the research report. It contains the all-four-cell
fit with a 15-feature allowlist and four normalized solver-settings bindings.
Each binding is re-parsed with the strict solver-settings parser, rehashed,
and matched to the exact source and common mass/friction grid. All other
body masses, order, and sensor mounts are fixed. Every trace row must match
one listed binding, the matching collision/floor/friction and all exported
body mass fields, and the exact sensor contract. Mass and friction features
come from the matched binding, not free-form input fields. An unlisted pair
inside the marginal range is rejected, rather than treated as qualified.
The original V2 loader still rejects the shared model.

Prediction is origin-only. The review removes next-observation and future
sample identifiers before computing, then joins measured labels for scoring.
The CLI rejects labeled files and does not overwrite output. The admissible
contexts are the four fitted settings only; this is read-only simulated
movement review, not a generalized physics model, safety certificate, or
hardware control interface.

The saved friction-fixture reload check exports and opens a frozen model,
then independently regenerates two held-out motions in each cell. Its
2,544 scored origins (1,918 moving) reproduce the four study moving RMSEs
and fallback counts to the recorded precision. It also rejects a fresh
110%-mass/0.3-friction recording inside both marginal ranges, tampered
mass/friction or encoder metadata, duplicate/mismatched settings bindings,
malformed coefficients, and labeled input to origin-only inference.
The desktop review chart is exercised headlessly; native onscreen rendering
and physical hardware are not qualified by this test.

#### Run a shared study without a terminal

In **Movement Training → Articulated training (V2)**, choose the saved CAD,
articulated floor-motor settings and episode sensor setup, then **Check setup**.
Add motion timelines (or open an existing plan), select the encoder joint
and assign disjoint train, validation and test families. Open **Shared
four-context training study** beneath the plan. Choose a moving body, a
heavier mass percentage and a lower friction coefficient. The four cells
use the checked base settings, not the individual model's context overrides.
Open or save the grid independently if it is needed for reuse in the CLI.

The UI displays the episode count and a conservative upper bound on
simulated ticks and seconds (not wall-clock time). The maximum is 24
authored cases × four contexts = 96 episodes / 691,200 simulated ticks.
**Run shared study on CPU** uses the same in-memory worker as the CLI
and the same global family preflight. The checked CAD, sensor configuration,
solver settings and motion recipes are frozen for the worker. The setup
identity is checked at launch. Nothing is saved automatically; the
single-context worker and other training jobs remain mutually exclusive.
Progress separates validation, simulation episode counts, pooled fits,
per-context scoring, and report preparation. Cancellation checks occur
inside each replay, between episodes/cells and fitting/scoring phases;
closing the panel alone does not cancel. A cancelled or failed study
does not replace the previous complete result.

The results show metrics for the all-four-context fit, context-blind
control, exact-setting controls and constant velocity. The excluded-cell
research result is labeled separately and is never exported as an
eligible model. **Save shared forecast model** creates the same guarded
four-context artifact as the CLI exporter, while **Save shared study report**
writes the reusable evaluation record. Both require a new file. Use the
saved model in the Assembly Physics prediction panel.

#### Reuse a trained context in Assembly Physics

Load the shared forecast model, open **Movement prediction (saved model)**,
and select one of its four trained physical contexts. The list displays
the exact selected body mass and floor friction. **Save context settings**
writes an ordinary exact-source solver-settings file for headless or
desktop use; no model coefficients or live simulation state are written.

To apply a trained setting directly, load the current saved CAD and pause
or stop timeline playback. Apply or discard any unapplied mass or motor
drafts. **Apply context & keep sensors** preserves the current complete
sensor configuration if it matches; **Apply context with sensor file**
selects the original full-precision saved episode sensor configuration.
The model contains rounded metadata for checking the mount, not sufficient
precision to recreate its quaternion or encoder configuration independently.

A background worker re-reads the exact saved CAD, reapplies the model's
canonical normalized settings and verifies its digest, constructs the
fresh solver and both tick-zero sensor recordings, and checks their
metadata against the selected model contract. The complete scene is
committed only after validation; an invalid sensor file, different CAD,
stale build or discarded build preserves the prior scene and recording.
The captured timeline, if present, is retained only if valid for the
prepared CAD. The successful switch resets the simulation to tick zero,
clears the previous prediction review, and leaves motors disconnected;
press **Play timeline from reset** explicitly to generate a fresh trace.
The CAD document and model file are never modified. Export any current
recording before a successful reset.

Saved-CAD replay qualification switched from the original solver to the
nominal cell with the original sensor file, then switched to the other
three trained cells while retaining the matching sensors and captured
timeline. A nonzero IMU offset and nontrivial quaternion survived each
switch exactly as represented in the saved sensor configuration. Each
160-tick replay produced 159 byte-identical transitions compared with an
independent direct simulator replay (636 total), and the desktop forecast
review scored 158 origins per cell (632 total). An incompatible encoder
resolution, discarded worker result, and unapplied mass draft all left
the original recording intact. The settings exports reproduced the model
bindings, refused overwrite, and the saved CAD bytes did not change.
The workbench was exercised headlessly, not on a physical device.

#### Offline IMU measurement-robustness study

The frozen articulated (exact-context V2 or four-context shared) forecast
can be tested against repeatable synthetic sensor measurement errors
without changing the physics solver, ideal IMU or encoder recordings, or
trained coefficients. Export a completed schema-2 training episode with
its original matching CAD, solver settings, and sensor contract. Create
a JSON profile, for example:

```json
{
  "version": 1,
  "seed": 42,
  "accel_bias_m_s2": [0.1, -0.05, 0.02],
  "accel_uniform_half_width_m_s2": [0.03, 0.03, 0.03],
  "gyro_bias_rad_s": [0.002, -0.003, 0.001],
  "gyro_uniform_half_width_rad_s": [0.01, 0.01, 0.01]
}
```

```sh
mechalab --articulated-imu-robustness MODEL.json DATASET.csv PROFILE.json NEW_REPORT.json
```

Each sensor-frame axis receives a constant bias plus independently
keyed bounded uniform error (not a Gaussian distribution). The seed,
absolute origin tick and channel determine the value using SplitMix64
integer mixing and a 53-bit uniform mapping. The profile is explicit
about units and uniform half-widths. Bias magnitude plus half-width
must not exceed 100 m/s² or 20 rad/s per axis; negative half-widths,
nonfinite values, unknown fields and incompatible versions are refused.
These are input validation bounds, not measured real-sensor limits.
Zero error preserves the input bits. Use different seeds for independent
episode trials; identical seeds use the same error sequence.

The command checks the frozen model and the original labeled episode
using their existing model/trace contracts. It strips all future columns,
perturbs only the six causal IMU features in memory and calculates clean
and noisy predictions before loading the labels for scoring. Encoders,
motor commands, physical-context inputs and reference labels remain
unchanged. The report includes both raw and guarded errors for all,
moving and stationary samples, unchanged carry-last/constant-velocity
baselines, fallback changes, realized per-axis mean/RMS error, and model,
dataset and perturbed-feature SHA-256 fingerprints. The file is a
separately versioned robustness report, not a new authoritative training
dataset. It refuses overwrites. Neither the model nor the CSV is edited.

This first slice is an offline sensitivity analysis, not live sensor
noise, simulation-domain augmentation, a calibrated IMU emulator,
hardware validation or control. Models trained on ideal constant gyro
channels can fall back very frequently after even small synthetic
errors; report those failures rather than masking them. Future work can
use independent training-only seeded measurement augmentations and
held-out noise tests before introducing live virtual sensor errors.

Qualification on the compact saved-CAD friction fixture used three
separate authored motion families (one per split), four physical
contexts, and 158 held-out scored origins per context. The same seed
reproduced the report exactly; a changed seed changed the perturbed
feature digest. Zero noise reproduced every original prediction bit
and guard decision. The example bias/noise profile increased fallback
counts from 480/632 to 632/632. The unguarded moving RMSE across cells
was 0.016–0.024 mm clean and 0.016–0.024 mm under the example noise,
but the guard fell back to the encoder-only constant-velocity baseline
on all noisy moving origins (0.058–0.118 mm per cell). Thus reasonable
raw error alone did not establish robust deployed inference; training
augmentation and guard qualification are necessary. These are synthetic
test-fixture results, not physical-robot measurements. Repeated runs
left the original dataset bytes untouched.

#### Training-only IMU augmentation research

Use the same saved CAD, solver settings, episode sensors, authored
motion family plan, and four-cell mass/friction grid as the shared
context study. Run a separate experiment with the profile below:

```json
{
  "version": 1,
  "seed": 42,
  "train_copies": 8,
  "evaluation_copies": 3,
  "accel_bias_half_width_m_s2": [0.1, 0.1, 0.1],
  "accel_noise_half_width_m_s2": [0.03, 0.03, 0.03],
  "gyro_bias_half_width_rad_s": [0.003, 0.003, 0.003],
  "gyro_noise_half_width_rad_s": [0.01, 0.01, 0.01]
}
```

```sh
mechalab --articulated-imu-augmentation PROJECT.json SETTINGS.json SENSORS.json PLAN.json GRID.json AUGMENTATION.json JOINT_INDEX NEW_REPORT.json
```

Both fits use the identical genuine training family rows from the same
four CAD-derived physical contexts. The clean fit uses each once; the
augmented fit includes the clean rows and the requested number of
in-memory copies of **training** origins only. Each copy has a fixed
per-episode bias drawn from the symmetric bias range plus bounded
per-tick, per-axis uniform error. No motor inputs, physical-context
features, ideal encoder observations or encoder labels change. Copies
are not new physical simulations or independent authored motion
families. The same fixed ridge and training-feature guard are used for
both fits; no hyperparameters or envelope widths are chosen from
validation or test.

Seeds are derived from the master seed, exact context name, split,
episode ID, and copy index using domain-separated SHA-256; collisions
among all trials are rejected. The independently authored validation
and test families are never used for fitting or scaling, and each gets
its own independently keyed noise trials. The report compares raw and
guarded RMSE, fallback and encoder-only baselines on clean and noisy
observations for both fits, with per-trial seed/profile/digest and
separate validation/test results. It also retains the two experimental
coefficient sets and the exact CAD/settings/sensor/recipe/dataset
identities. Copy counts are 1–8; the conservative limit is one million
expanded origins across all four cells, checked before replay. No
additional dependencies, output CSV edits, or GPU training are required.

This deliberately distinct research report cannot be opened or exported
as an existing shared or exact-context deployed model. A noisy
measurement-aware model artifact and inference policy require their own
qualification. The profile models bounded independent measurement
errors, not a characterized real IMU; encoder noise, latency, sensor
dropout, drift and live simulation noise remain separate work.

Saved-CAD qualification used two training motion families, one validation
family and two held-out test families, each replayed in four contexts.
The clean fit used 1,904 scored training origins; the augmented fit used
17,136 rows (eight noisy copies plus clean). On 5,712 independently
seeded noisy test origins the clean fit fell back 5,712 times; the
augmented fit fell back zero times. Guarded moving RMSE under noise was
0.016–0.023 mm per context for the augmented fit versus
0.057–0.111 mm for the clean fit's constant-velocity fallback.
Clean moving RMSE remained approximately 0.016–0.023 mm for both models.
The fixed seed and identical synthetic inputs reproduced report and
model values exactly in unit qualification; changing held-out labels
and features did not alter either fitted coefficient set. This is a
positive controlled simulation result, not proof of transfer to real
sensors, arbitrary noise ranges or hardware control.

#### Reuse the noise-trained forecast

Export the augmented fit (not the clean control) from a completed
IMU augmentation study:

```sh
mechalab --export-imu-model STUDY.json NEW_MODEL.json
mechalab --articulated-origin-trace DATASET.csv NEW_ORIGINS.csv
mechalab --predict-imu-model NEW_MODEL.json NEW_ORIGINS.csv PROFILE.json NEW_PREDICTIONS.csv
```

The model is a distinct `mechalab_articulated_imu_augmented_forecast_v1`
artifact, with the source study digest and training augmentation limits.
It embeds the exact validated four-context settings and sensor contract,
plus the augmented fit's coefficients and input envelope. The original
clean shared model and V2 loaders still reject this outer format.
The exporter validates the augmented training row count against the
number of copies, complete context roster, canonical settings digests,
sensor metadata, feature names and finite coefficient ranges. An
arbitrary settings combination, different CAD revision or changed
encoder/IMU contract cannot be used merely because values are
within marginal ranges.

In Assembly Physics → **Movement prediction (saved model)**, choose
**Export noise-trained model…** or **Load forecast model…**. You can
apply one of the four exact trained settings with the existing sensor
checks, then replay explicitly. **Evaluate recorded trace** initially
uses the ideal recorded IMU. **Load synthetic IMU profile…** accepts
the same explicit fixed-bias/white-error JSON as the earlier robustness
benchmark. The per-axis bias magnitude and uniform half-width must
fall within the model's declared training augmentation ranges. The
panel shows the seed and profile digest, and **Use ideal IMU** clears
the synthetic profile. A wrong profile leaves the prior selection and
review intact. Changing the noise selection invalidates prior scores;
re-evaluate the paused recording. The original simulation, sensor
recording, timeline and model never change. Predictions never command
motors.

CLI inference requires label-free origins and an explicitly supplied
profile (zero errors for ideal readings). Its prediction CSV prefixes
every row with synthetic-IMU mode, model digest and profile digest;
it is not a V2 training dataset or real sensor stream. Guard checks
remain unchanged, and all accepted profiles still use the actual
train-fitted marginal envelope with previous encoder delta fallback.
The desktop scores the original ideal encoder endpoints only after
the label-free prediction path completes. This establishes reusable
offline simulated inference, not live sensor realism or physical
robot control.

Saved-CAD reload qualification exported the augmented control from the
four-context study and independently replayed both held-out motion
families in each context. All 24 recorded noisy trials (5,712 scored
origins) reproduced the study's per-trial moving RMSE to 1e-12 m and
the exact fallback counts. Desktop review and CLI raw/guarded
predictions agreed at the CSV's nine-decimal precision. Unrecognized
settings, altered encoder resolution, altered context digests,
out-of-range noise, labeled CLI inputs and overwrites were refused.
The original model bytes and CAD were unchanged. Desktop view
qualification was headless; physical display and actual sensor
measurements are still unverified.

#### Measured virtual IMU during simulation

Assembly Physics → **Virtual IMU** now distinguishes the original ideal
sensor and an optional measured stream. With an articulated solver,
attach the IMU at reset (tick zero), choose **Load IMU error profile…**
and select the version-1 fixed-bias and bounded-uniform JSON used by
the offline robustness test. The actual simulator calls the same
deterministic sensor-frame error function on each new ideal sample.
It does not modify the solver, drives, mount, encoders or ideal CSV.
Unknown first/gapped acceleration stays unknown; no invented initial
force. Gyroscope errors can be measured at tick zero. The displayed
measured force and gyro are explicitly synthetic, not hardware values.

The profile is fixed for the entire measured recording. Use
**Disable measurement errors** or replace it only at reset; export
before resetting or replacing. Replaying the current authored timeline
or restarting the current scene retains the profile and starts fresh
tick-zero recordings. A new solver, CAD, sensor setup or trained
context requires explicitly loading an error profile again. The
measured stream is bounded to 7,201 samples (30 seconds at 240 Hz,
including tick zero); incomplete measured streams are not exported.
The ideal recording continues independently. Choose **Export ideal
IMU CSV…** for the original schema and **Export measured IMU CSV…**
for the new distinct measurement schema. The measured axes, fixed
profile parameters, seed, canonical profile digest, body/mount,
effective settings and simulation-sample hashes accompany each row.
The existing ideal dataset builder rejects the measured CSV.

For reproducibility without a GUI:

```sh
mechalab --solver-imu-measurement-replay PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json PROFILE.json NEW_DIRECTORY
```

This generates `run.csv`, `imu.csv` (ideal), `encoders.csv`,
`imu-measured.csv` (synthetic measured values), and
`imu-profile.json` (canonical profile bytes). All five are created
only after successful complete replay; a failed export removes the
partial new directory. Existing directories are refused. The ideal
stream retains its nine-decimal precision and exact previous format.
Measured values are generated from the unrounded ideal sensor result
and serialized to twelve decimals; comparing with the offline
perturbation of the nine-decimal CSV allows for serialization error.
No measured data are substituted into existing training recordings
or forecast inputs yet. This is controlled synthetic measurement
simulation, not calibrated sensor hardware, latency, dropout, drift
or noise applied to actuators.

Saved-CAD qualification ran the same 360-tick changing-target timeline
under both articulated motor profiles. Desktop recorded 361 samples
per solver (722 synchronized measured samples overall); independent
headless measured replays repeated every byte of all five outputs.
Ideal run, IMU and encoder files matched the original no-noise replay
byte for byte. Each measured tick retained the exact body, source,
effective settings and rolling solver-sample hash; the six channels
agreed with the existing offline error transform to within 1e-9 SI
after accounting for ideal CSV rounding. Tick-zero accelerometer
fields stayed blank. Invalid profiles and existing output directories
were refused, and the ideal V2 dataset builder rejected the measured
stream. This test exercised the desktop simulation code headlessly.

#### Predict from the recorded measured IMU stream

Use a complete articulated replay with the noise-trained model and a
configured measured stream. In **Movement prediction (saved model)**,
press **Evaluate measured recording** when playback is finished and
paused. This is distinct from **Evaluate recorded trace**, which uses
ideal IMU or its separately selected synthetic preview profile. The
measured review reads the actual six recorded synthetic measurements
directly. Any preview profile selected for the other button is ignored;
noise is never injected a second time. The model and simulation are
read-only, and the encoder endpoints are still the ideal reference.

Headless usage (the origins are derived from the corresponding validated
ideal V2 dataset, not from the measured CSV alone):

```sh
mechalab --predict-measured-imu MODEL.json ORIGINS.csv IMU-MEASURED.csv NEW_PREDICTIONS.csv
```

The original strict shared-model parser verifies the label-free origin
trace, exact CAD revision, trained settings, action channels, and
sensor metadata first. The measured join requires the exact measurement
schema 1 header and complete 0-through-terminal sequence, matching tick,
time, source, settings, mounted body, quaternion, offset, and rolling
simulation-sample identity on each origin. Canonical profile digest and
parameters must agree and remain fixed; the actual profile must fit the
training augmentation ranges. The six measurements are checked against
the known deterministic synthetic error applied to the corresponding
ideal origin (within serialization precision); the recorded values,
not the recomputed check values, replace only the six IMU features.
Encoder and motor features remain the original causal values. Reset
acceleration must be unknown; terminal sensor values are not used to
predict any origin. On labeled retrospective review the terminal hash
is matched to the ideal reference after prediction. This validates
consistency of simulation outputs, not authenticity against adversarial
editing of both source files or physical-sensor calibration.

The separate prediction CSV identifies recorded-measured mode, frozen
model digest, canonical measurement-profile digest and measured-trace
digest on every row. The existing ideal prediction and experimental
preview paths remain unchanged. Missing or duplicated ticks,
incompatible settings, altered profile or measurements, and mislabeled
input are rejected before output. No training corpus is silently
rewritten and no hardware commands are generated.

Saved-CAD qualification independently recorded a full measured replay
for each of two held-out motion families in all four trained physical
contexts (one independent profile per replay). The 1,904 measured
forecasts matched the earlier single-application preview predictions
within 1e-8 m, including the same fallback decisions; desktop and CLI
agreed at the prediction CSV's nine-decimal precision. Modified measured
values, tick numbers, body identity, profile digest and sample hashes,
truncation, labeled CLI input and a mismatched retrospective terminal
hash were refused. Original measured files were not modified. The
actual desktop workbench was tested headlessly; no physical sensor
or hardware-control validation is claimed.

#### Virtual encoder count errors and delivery timing

Assembly Physics → **Virtual joint encoders** now offers a separate
synthetic measurement overlay on the articulated solvers. Attach the
desired ideal encoders at reset, then choose **Load encoder error
profile…** with this example:

```json
{
  "version": 1,
  "seed": 23,
  "sample_period_ticks": 4,
  "delay_ticks": 3,
  "bias_counts": -2,
  "noise_half_width_counts": 3
}
```

This samples each mounted encoder once every four 240 Hz solver ticks
(60 Hz), applies a fixed count offset and bounded pseudorandom integer
count error, then delivers the captured packet three solver ticks
(12.5 ms) later. Error draws are deterministically keyed by master
seed, acquisition tick and joint index. Rotary counts wrap modulo the
configured counts per turn; linear counts remain signed. No extra
error is applied while a sample is held. The current first slice
uses the same profile settings for all mounted encoders, with
independently keyed count errors per joint. The configured ideal
encoder resolution remains unchanged.

Before the first packet arrives, fields have status `unavailable`
with blank acquisition coordinates, not invented zeros. Each packet
has a `fresh` row when it arrives and `held` rows until the next
delivery. Every row records the current observation tick, acquisition
tick/time, age, measured count and position, acquisition solver-sample
hash and current solver-sample hash. Pending packets are not delivered
early or flushed beyond the final physics tick. The queue is bounded
by the configured delay; period 1–240 ticks, delay 0–240 ticks, and
total absolute bias plus noise half-width ≤10,000 counts are checked.
These are input bounds, not a claimed physical encoder specification.

The profile remains fixed from reset and is retained when restarting
the current scene or replaying its timeline. Changing solver, CAD or
sensor configuration, or replacing an encoder mount, requires
explicitly configuring the overlay again. **Export measured encoder
CSV…** writes measurement schema 1 separately from **Export ideal
encoder CSV…**. The original encoder stream, IMU, solver, drives,
training data and forecasts do not change. Per-channel measured rows
are recorded at all solver ticks so availability and timing can be
checked; the 30-second limit includes 7,201 solver ticks. A failed or
incomplete overlay is not exported. The ideal dataset builder rejects
measured encoder CSVs.

Headless replay:

```sh
mechalab --solver-encoder-measurement-replay PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json PROFILE.json NEW_DIRECTORY
```

The output contains the unchanged `run.csv`, `imu.csv`,
`encoders.csv`, plus `encoders-measured.csv` and the canonical
`encoder-profile.json`. Output is created only after a complete
successful replay; existing directories are refused. This is a
synthetic acquisition/transport simulation, not a hardware calibration
or real-time control loop. The estimator does not yet consume held
or delayed encoder observations; age-aware inference and packet
loss are separate work.

Saved-CAD qualification used two linear encoder channels on the
360-tick changing-target timeline under both articulated motor solver
profiles. At 60 Hz acquisition with 12.5 ms delivery delay, both desktop
runs recorded 361 solver ticks (722 channel rows per solver, 1,444
total). Every unavailable/fresh/held state, source tick, age, capture
and delivery hash, count and signed position matched independent
expectations. Two headless replays per solver reproduced all five
files byte-for-byte, while ideal run, IMU and encoder CSVs remained
identical to the no-error run. Unit tests verified rotary count wrap,
signed linear values, repeatable bounded count errors and rejection of
invalid profile ranges. This was headless desktop simulation, not a
measured hardware timing study.

#### Synchronized measured-sensor episode (schema 3)

Configure both measured IMU and measured encoder profiles at tick zero,
then play the complete articulated motor timeline. In Assembly Physics,
**Export age-aware measured transitions CSV…** exports the separate
schema-3 transition table. The command-line equivalent also writes a
complete, independently reproducible recording bundle:

```sh
mechalab --solver-measured-episode PROJECT.json SETTINGS.json TIMELINE.json SENSORS.json IMU_PROFILE.json ENCODER_PROFILE.json NEW_DIRECTORY
```

Both overlays run during the same solver replay. The nine output files
are the unchanged ideal `run.csv`, `imu.csv`, `encoders.csv`,
both measured CSVs, both canonical profile JSONs, the original V2
`ideal-transitions.csv`, and `measured-transitions.csv` (schema 3).
Existing directories are refused, a failed export removes the new
partial directory, and no authoritative ideal file is overwritten.

The builder first validates the complete ideal replay, including its
rolling solver-sample hash, current saved CAD/settings and authored
motor commands. It then checks every measured IMU and encoder row
against the exact ideal stream, canonical profile, body or joint
identity, resolution and solver-sample hash. Acquisition and delivery
ticks, freshness/availability, held count and position, and the
historical acquisition hash must match the configured period/delay
and deterministic count error. Synthetic IMU values must agree
within serialization precision. Neither stream is resampled or
perturbed a second time. A corrupted or mismatched measurement
refuses the bundle.

Each row at tick t (1 through the penultimate simulation tick) contains
six measured IMU values and, for each mounted encoder, status,
availability, freshness, acquisition tick, age, measured count and
position, plus the prior *distinct delivered acquisition* count,
position and tick. Velocity is estimated only after two deliveries
as their displacement divided by acquisition interval; held values
retain the same estimate rather than supplying a misleading zero
velocity. Rotary displacement uses the shortest arc and may alias
if motion exceeds half a turn between acquisitions. An explicit
velocity-valid flag and blanks distinguish unavailable history from
zero movement. Unavailable encoder rows are retained, not filled in
from the future. The reset IMU acceleration is unknown, so tick zero
is used only for causal encoder history, not emitted as a training row.

Only the authored upcoming action at t+1 and explicit
`label_ideal_encoder_XX_count/position` targets at t+1 are exported;
the ideal **current** encoder position and ideal IMU are not features,
nor are future measured observations. Labels are absolute ideal
quantized encoder endpoints; a rotary learner must use circular
error. Whole-trace digests, source and profile metadata are
provenance only, not predictors, and `label_*` columns must never be
fed into inference. The version-2 learners do not accept this schema.
A future explicit age-aware learner may use measured position,
availability, age, distinct-acquisition velocity and causal action
features with a declared fallback for missing data. This step prepares
a validated corpus; it does not claim a trained new model or
physical sensor performance.

Saved-CAD qualification replayed the same 360-tick authored timeline
in both articulated motor profiles with simultaneous IMU measurement
errors and 60 Hz/12.5 ms encoder acquisitions. Each produced 359
schema-3 transitions (357 with an available encoder), for 718 total.
Initially unavailable encoder values and missing velocity stayed
blank. Previous acquisition ticks remained four ticks apart, and
held-state velocity matched the causal distinct-acquisition estimate.
The two repeated nine-file headless bundles matched the desktop
ideal/measurement/dataset bytes. Altered encoder acquisition ticks,
ages, counts, status, capture hash or IMU values were refused;
existing output directories were refused. The ideal V2 files and
physics remained unchanged. This is headless replay qualification.

#### Small age-aware CPU model (first experiment)

Train a separate schema-3 movement estimator from genuine measured
sensor replays with one exact saved CAD/settings/sensor contract:

```sh
mechalab --train-age-aware PROJECT.json SETTINGS.json SENSORS.json PLAN.json IMU_PROFILE.json ENCODER_PROFILE.json JOINT_INDEX NEW_REPORT.json
```

The existing authored-family preflight runs before simulation, rejecting
related or exact duplicate motion recipes across train, validation and
test. Every motion is freshly simulated with both sensor overlays.
The seed for each measured IMU and encoder stream is derived from its
master seed, distinct sensor domain, motion ID and split; repeated
seeds within a sensor stream are refused. The configured timing and
noise amplitudes remain identical across this study. No held-out
normalization, fitting or hyperparameter tuning is allowed.

A tiny 17-feature CPU ridge model learns the residual from an
age-compensated constant-velocity projection. It uses the last
delivered measured position (sine/cosine for rotary), commanded
position error relative to that delayed reading, distinct-acquisition
velocity, age, freshness/velocity-valid flags, upcoming authored
stiffness, damping and effort limit, six measured IMU axes, and the
projection through acquisition age plus one solver tick. The target is
the ideal absolute endpoint at t+1 expressed as displacement from the
last noisy acquisition. The learner never uses ideal current position,
provenance hashes or future measured observations. It abstains when
the target encoder has no delivered measurement; when a distinct
velocity is unavailable, projection is zero (carry last). The
training-only marginal envelope uses the same fixed guard and falls
back to the age-compensated projection, not an ideal motion reading.

Reports include total origins, unavailable abstentions, scored,
fresh, held and no-velocity errors, raw and guarded RMSE, and
carry-last/age-compensated-velocity baselines. Rotary errors are
shortest arcs. No autonomous controller is produced. The research
report contains only the small fitted coefficient set and exact
contract/evaluation metadata; a separately verified model export and
desktop inference path remain future work. There is no GPU, network
provider or language model dependency.

Saved-CAD qualification used three independent training motion
families, one validation family and two held-out test families,
with 60 Hz encoder acquisition, 12.5 ms delay and independently
keyed IMU/encoder errors. The 17-weight residual estimator achieved
1.041 mm guarded RMSE on 474 scored test origins versus 1.992 mm
for age-compensated constant velocity and 9.657 mm for carry last.
Four unavailable origins abstained. Fresh/held RMSE was respectively
0.653/1.143 mm, with zero range fallbacks. The eight test origins
without distinct velocity history were worse than carry last
(0.059 vs 0.036 mm); that limitation should remain visible, not
silently tune the policy on the test set. Two independent runs
reproduced report and coefficients exactly. Unit qualification
changed held-out labels and features without changing the fit.
No hardware or arbitrary timing/noise settings are qualified.
