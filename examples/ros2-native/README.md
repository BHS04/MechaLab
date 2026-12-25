# Live joint telemetry from bundled 3D physics

MechaLab already runs rigid bodies, joints, gravity, and contact with its built-in Rapier 3D engine. This example streams revolute/prismatic joint positions as that solver advances, rather than replaying a MuJoCo recording. Physics runs at 240 Hz; you receive a 20 Hz sample stream for five seconds. No ROS or MuJoCo is required to generate the stream.

```sh
set -o pipefail
cargo run -p mecha-application --features physics-3d --example native_sim_stream -- --fast \
  | python3 examples/ros2-native/bridge.py --check
```

For a compatible saved assembly, add its `.json` path to the Rust command and retain its `.json.assets` sidecar. The stream identifies the saved manifest. Moving bodies use verified mesh-derived collision boxes and a 1 kg preview mass; the solver applies gravity and floor contact but does not execute a saved electrical circuit. Geometry, masses, and contacts are not hardware measurements.

## Optional ROS 2 Jazzy subscriber test

In both terminals, source your local ROS 2 Jazzy installation and use a dedicated, local-only domain. In terminal 1:

```sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=73
ros2 topic echo /mechalab_sim/joint_states
```

In terminal 2:

```sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=73
set -o pipefail
cargo run -p mecha-application --features physics-3d --example native_sim_stream -- \
  | python3 examples/ros2-native/bridge.py
```

The bridge publishes `sensor_msgs/msg/JointState` and a matching `rosgraph_msgs/msg/Clock` to `/mechalab_sim/joint_states` and `/mechalab_sim/clock`. Consumers that use simulation time can remap their clock to that topic. Fixed joints are not sent; angles are radians and prismatic positions meters. Names match the saved movable joints exactly. There are no command subscribers, hardware interfaces, or actuators. No URDF is inferred; for visualization, a separately verified URDF must match the joint names and frames. The existing [MuJoCo and URDF fixture](../cad-circuit-3d/README.md) remains a separate interoperability comparison.

Run parser and environment-guard tests without ROS:
```sh
python3 -m unittest discover -s examples/ros2-native -p 'test_*.py'
```

## Automated subscriber verification

With the same isolated ROS environment, build the example and run the
subscriber check. It starts separate native-solver and bridge processes,
then compares the actual DDS messages against a deterministic reference run:

```sh
cargo build -p mecha-application --features physics-3d --example native_sim_stream
ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 examples/ros2-native/check_subscriber.py target/debug/examples/native_sim_stream
```

Add `--project path/to/saved-assembly.json` for a compatible saved model.
The test waits for both subscriptions before it starts the solver. It requires
the final 5-second time stamp and at least 95 of the 100 matching clock/joint
samples. It checks joint names, positions, timestamps, and clean exit,
not pause/reset, command control, or deployment outside localhost. Add `--tf` to also check body frames.

## Live simulated body frames

Run the same native example with `--body-poses` and the bridge with
`--publish-tf` to publish `tf2_msgs/msg/TFMessage` on `/mechalab_sim/tf`.
The namespaced tree has a fixed root (`mechalab_world`) and a direct child
for each native rigid body, including any grounded datum. All body poses,
joints, and the clock use the same simulation timestamp. Saved body frame
names use the saved body UUID, not the editable label; the stream header maps
each frame to its name and ID. Translation is in meters and orientation is
a unit XYZW quaternion. ROS consumers must remap their TF topic to the
namespaced one; do not mix this tree with a second publisher's transforms
for the same frame names.

Run a real on-host ROS subscriber check for the inert rover:

```sh
cargo run -p mecha-application --example inert_rover_fixture -- /tmp/mechalab-live-rover
cargo build -p mecha-application --features physics-3d --example native_sim_stream
ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 examples/ros2-native/check_subscriber.py target/debug/examples/native_sim_stream \
  --tf --assert-rover --project /tmp/mechalab-live-rover/inert-rover.json
```

The check compares the transmitted poses with Rapier and resolves both
wheels relative to the chassis using a TF2 buffer. That verifies the
transform tree, not RViz rendering, URDF visuals, or a hardware connection.

## Render the saved CAD in RViz on the same machine

Export the original body-local display meshes, not the coarse simulation
collision boxes. The export uses the saved manifest revision and checksums
each local OBJ. It does not edit the project. Use a fresh output directory:

```sh
cargo run -p mecha-application --example native_body_meshes -- \
  /tmp/mechalab-live-rover/inert-rover.json /tmp/mechalab-live-visuals
```

With ROS 2 Jazzy and RViz installed, start RViz first in the same dedicated
localhost ROS domain:

```sh
ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  rviz2 -d examples/ros2-native/saved_body_view.rviz --ros-args \
  -r /tf:=/mechalab_sim/tf -r /clock:=/mechalab_sim/clock -p use_sim_time:=true
```

In another terminal with the same domain and discovery settings, stream the saved assembly:

```sh
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set -o pipefail
target/debug/examples/native_sim_stream --body-poses /tmp/mechalab-live-rover/inert-rover.json \
  | python3 examples/ros2-native/bridge.py --publish-tf --visuals /tmp/mechalab-live-visuals
```

The visual exporter supports a saved mesh directly attached to each rigid
body. A grounded datum without a mesh is omitted; nested visual subassemblies
are not expanded. RViz reads the verified export from local file URIs, so it
must run on the same machine and keep that export available. The marker
publisher does not send OBJ bytes over DDS or require URDF. Use one simulation
publisher per isolated domain, and do not edit the export while viewing it.

To verify the marker stream independently, add `--visuals /tmp/mechalab-live-visuals`
to the automated `--tf --assert-rover --project` subscriber check above. It
matches each marker path and body frame at the same timestamps as the native
state. There are no hardware interfaces or command topics.

## Revision-bound URDF JointState mode (kinematics only)

The CLI URDF exporter embeds the exact saved manifest's SHA-256 in an XML
comment. Use its **unmodified** output with the same project revision. The
optional UUID stream uses `joint_<UUID without hyphens>` rather than editable
labels. The bridge checks the digest, exact movable joint set and SI units
before publishing any samples. Native A-to-B radians/meters are passed through
unchanged: a reversed URDF edge already has a reversed axis. Fixed joints
need no JointState entry. The desktop's ordinary static export is not a
revision-bound CLI export. The digest detects stale project revisions; it
is not a signature of the XML.

Build the examples (not a distribution package) and run a local smoke test:

```sh
cargo build -p mecha-application --features physics-3d \
  --example rotary_training_fixture --example export_kinematic_urdf --example native_sim_stream
bash scripts/check_urdf_motion.sh target/debug/examples
```

The smoke test creates a generic saved assembly with a reversed hinge and
reversed horizontal slider. It exercises both with bounded simulated position
targets and compares 100 post-step **measured** joint coordinates and body
poses at matching timestamps with independently calculated URDF FK. The
fixture-specific residual limits are 1 mm and 0.03 rad, allowing numerical
constraint compliance; they are not general accuracy specifications. It
also rejects deliberately flipped axes. The optional exercise drives up to
eight joints using ideal simulated motors, not electrical or hardware
ratings. It is not a trajectory command interface.

For a compatible, grounded saved joint tree, export to a new path:

```sh
target/debug/examples/export_kinematic_urdf PROJECT.json /tmp/mecha_tree.urdf 1 2 3 .1
target/debug/examples/native_sim_stream --fast --urdf-joints --body-poses PROJECT.json \
  | python3 examples/ros2-native/bridge.py --check --urdf /tmp/mecha_tree.urdf
```

The example effort and velocity numbers are explicit illustrative metadata,
not inferred ratings. The native stream does not excite the saved project
unless `--exercise` is requested.

For a local ROS 2 Jazzy preview, use a separate dedicated ROS domain and run
robot_state_publisher as the sole publisher of the URDF tree:

```sh
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run robot_state_publisher robot_state_publisher /tmp/mecha_tree.urdf --ros-args \
  -r joint_states:=/mechalab_sim/joint_states \
  -r /clock:=/mechalab_sim/clock \
  -r /tf:=/mechalab_sim/urdf_tf -r /tf_static:=/mechalab_sim/urdf_tf_static \
  -p use_sim_time:=true
```

In another terminal with the same isolated environment (no remote peers):

```sh
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set -o pipefail
target/debug/examples/native_sim_stream --urdf-joints --body-poses --exercise PROJECT.json \
  | python3 examples/ros2-native/bridge.py --wait-for-subscriber --urdf /tmp/mecha_tree.urdf
```

Use the exercise flag only for a reviewed simulation fixture. Remap a
time-aware observer's absolute clock and TF topics to the same names.
Wait for subscriptions before starting the paced stream. Check that its
simulation clock advances and compare timestamp-matched TF with native
poses; the local FK smoke test is **not** a DDS/robot_state_publisher
runtime qualification. URDF mode disallows native TF and mesh-marker
publication to prevent competing frame trees. Moving-base, disconnected and
closed-loop exports remain unsupported. The native solver and default
display-label stream remain usable without ROS.

## Visual URDF bundle (saved CAD display geometry)

In the desktop URDF panel select **Review visual bundle**, then choose a
parent directory for **Save new visual folder**. Save the CAD first. For the
same feature from the CLI:

```sh
cargo build -p mecha-application --features physics-3d --example export_visual_urdf
target/debug/examples/export_visual_urdf PROJECT.json /tmp/mecha-visual 1 2 3 .1
python3 scripts/verify_visual_urdf.py PROJECT.json /tmp/mecha-visual
```

The exported folder has a completion manifest (`visual-urdf.json`), a
`share/mechalab_visual_<saved-manifest-sha256>/model.urdf` and its `meshes/`
directory. Each distinct saved canonical mesh is exported once as a complete
body-local OBJ, with per-occurrence uniform display color, unit mesh scale
and an identity visual origin. Intermediate joint-frame links have no mesh.
A meshless grounded datum is omitted from visuals; moving bodies missing
direct geometry and body components with nested occurrences are explicitly
rejected. No face textures, collision geometry, inertial properties, motor
ratings or control configuration are inferred. Export bounds the total mesh
and instance triangles (no silent downsampling). A new folder is required,
and a changed saved revision invalidates review. A folder without its
completion manifest is incomplete.

The URDF uses revision-specific `package://` references and the folder
contains the minimal ament resource marker under `share/ament_index/`.
This is a **data-only export prefix**, not a Linux distribution package,
ROS installation, or colcon build. Move the entire folder together; no
absolute source paths are embedded. With an existing ROS 2 Jazzy
installation, prepend the exported folder's **absolute** path to
`AMENT_PREFIX_PATH` in each process that resolves meshes. For example:

```sh
export AMENT_PREFIX_PATH="/tmp/mecha-visual${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
find /tmp/mecha-visual/share -name model.urdf
```

Use that model with the isolated revision-bound URDF stream above; set
RViz's RobotModel description source to the robot_state_publisher description,
fixed frame to `mecha_world`, and remap clock/TF as in that section. The local
smoke test checks the resource layout after moving the entire folder, exact
canonical vertex/index equivalence, shared mesh instances and colors, and
the same 100 measured hinge/slider timestamps. It rejects corrupt and stale
files and overwrite attempts. It does not itself launch RViz or verify
resource_retriever in a ROS runtime.

```sh
cargo build -p mecha-application --features physics-3d \
  --example rotary_training_fixture --example export_visual_urdf --example native_sim_stream
bash scripts/check_visual_urdf.sh target/debug/examples
```

## Optional box simulation physics export

For a saved assembly with a **box-proxy** simulation settings file, the
desktop URDF panel also offers **Review box physics from settings**.
It requires the exact CAD revision and the existing per-body mass table.
It never fabricates mass from appearance or geometry density. The CLI is:

```sh
cargo build -p mecha-application --features physics-3d --example export_box_physics_urdf
target/debug/examples/export_box_physics_urdf PROJECT.json SETTINGS.json /tmp/mecha-physics 1 2 3 .1
python3 scripts/verify_box_physics_urdf.py PROJECT.json SETTINGS.json /tmp/mecha-physics
```

Each direct body mesh keeps its original **visual** triangles. The collision
element is the same local axis-aligned box used by the native box mode: the
full dimensions and offset come from the verified mesh extrema. Moving
bodies get their explicitly saved simulation mass and center-of-mass
inertia tensor. The exporter inspects actual Rapier collider-derived mass
properties on a temporary clone and checks them against the uniform box
formula before writing. The grounded body retains its collision geometry
if present but has no dynamic inertia; intermediate frames have neither.
The manifest includes the settings snapshot and the exported box and
inertia records. Wrong revision, unsupported contact mode, missing mesh,
unsupported joint tree, and invalid mass table are rejected.

These are **simulated uniform-box assumptions**, not a physical CAD
material or mass measurement. Native convex hull/mesh/decomposition modes,
floor, friction, gravity, controller logic, and external engine contact
behavior are not translated. The output does not promise that another
simulator reproduces the native trajectory. Use the original native
settings for repeatable simulation. No commands or hardware interface
are exported. The default visual-only export is unchanged.

```sh
cargo build -p mecha-application --features physics-3d \
  --example rotary_training_fixture --example export_box_physics_urdf
bash scripts/check_box_physics_urdf.sh target/debug/examples
```

The smoke fixture compares the canonical mesh extrema, offset COM and
inertia independently, then repeats with unequal masses. It checks that
inertia changes proportionally without changing geometry, and rejects
stale settings, non-box mode, and overwrite. Live ROS/RViz and external
dynamics-engine testing remain distinct qualification steps.

### Replay using the exact saved physics settings

A box-physics URDF now includes a second revision binding for its normalized
saved simulation settings. Re-export older box-physics URDFs with this
version before using the bridge. Visual-only URDFs and the legacy default
stream retain their existing behavior.

Use the **same** settings file for export and native measured replay:

```sh
target/debug/examples/export_box_physics_urdf PROJECT.json SETTINGS.json /tmp/mecha-physics 1 2 3 .1
# Use the actual model.urdf path printed by the exporter.
target/debug/examples/native_sim_stream --fast --body-poses --urdf-joints --exercise \
  --settings SETTINGS.json PROJECT.json > /tmp/mecha-physics.ndjson
python3 examples/ros2-native/bridge.py --check --urdf /path/to/model.urdf < /tmp/mecha-physics.ndjson
```

Without `--fast`, the stream is paced for the existing isolated ROS
publisher. `--settings` applies the saved body masses by UUID, collision mode,
floor and friction to the actual native world; it does not just label the
trace. The settings digest is computed from the normalized applied settings
in saved CAD body order, so a reformatted file or reordered mass rows do not
change its binding. The native header carries those normalized JSON bytes
and digest. The physics URDF annotates the same digest, and the completion
manifest contains both forms. The bridge checks the header digest, source
revision, exact settings match and body-mass table before yielding any
samples. Settings-less streams, changed mass/floor/friction/collision mode,
stale CAD, and old unbound physics exports fail closed in physics URDF mode.
This detects accidental mismatches, not maliciously forged traces or XML;
it does not establish external-engine trajectory equivalence.

```sh
cargo build -p mecha-application --features physics-3d \
 --example rotary_training_fixture --example export_box_physics_urdf --example native_sim_stream
bash scripts/check_settings_bound_stream.sh target/debug/examples
```

The local test exercises 100 measured pose samples, checks byte-identical
replay after settings row reordering, verifies changed mass actually changes
the simulated trace, and rejects mismatched settings. It needs neither ROS
nor hardware. Use the bounded test exercise only on a reviewed simulated
fixture. Native physics remains the source of measured positions.


### Safer recorded URDF replay and external engine import

The URDF bridge now rejects malformed body/carrier trees, invalid joint
origins and limits, unknown/mismatched measured body UUIDs, and incorrect
physics root mass bindings. Names and revision markers alone cannot prove
that the exported axes and frames produce the measured motion. Use a
complete recorded trace with explicit comparison tolerances to check that
before it reaches a ROS graph:

```sh
python3 examples/ros2-native/bridge.py --check --urdf /path/to/model.urdf \
  --pose-tolerances .001 .03 < /tmp/mecha-physics.ndjson
# Existing isolated ROS 2 environment and robot_state_publisher started first:
python3 examples/ros2-native/bridge.py --replay --wait-for-subscriber \
  --urdf /path/to/model.urdf --pose-tolerances .001 .03 < /tmp/mecha-physics.ndjson
```

Replay buffers the bounded 100-sample trace, requires body poses, validates
every sample and compares the rigid URDF FK against measured native poses
**before importing ROS or publishing anything**. A successful replay then
paces samples against monotonic time (20 Hz), even if the input was produced
with `--fast`. Tolerances are explicitly chosen for the engineering review:
the example values above are 1 mm and 0.03 rad, not universal tolerances.
Larger real constraint compliance may legitimately fail a rigid URDF model;
do not suppress a failed check by silently increasing the tolerance.
The original live-stream mode remains available and validates records as
they arrive; it cannot prevalidate future samples.

Optional external-engine qualification uses the already pinned
[MuJoCo 3.3.7 example dependency](../cad-circuit-3d/requirements.txt).
In an environment with that dependency installed, run:

```sh
bash scripts/check_mujoco_urdf.sh target/debug/examples
```

The check uses a temporary in-memory derivative of the exported physics URDF
with visual loading disabled and static fusion disabled. It preserves the
original exported URDF, body frames, local collision boxes, moving-body
mass/COM and inertia. MuJoCo may assign inertia to grounded static geometry;
the root remains fixed and no dynamic mass is added to the joint carriers.
It assigns each measured coordinate by UUID to MuJoCo's native qpos address
and runs `mj_forward` (no integration). The mixed hinge/slider fixture
passes with 0.1/0.1 kg and 0.105/0.125 kg moving bodies. Both flipped axes and
a 0.125/0.7 kg high-compliance case fail the same reviewed tolerance.
This demonstrates actual MuJoCo import, collision/inertia representation
and measured-coordinate FK, not external controller, trajectory, contact,
visual rendering, live DDS or RViz equivalence. ROS and MuJoCo remain
optional; neither is required for the native CAD/physics application.

### Extended MuJoCo qualification (visuals and real dynamics)

The earlier pose replay checks supplied measured joint positions to MuJoCo.
The extended audit separates that test from independently integrated motion:

```sh
# Requires the pinned optional MuJoCo 3.3.7 environment.
bash scripts/check_mujoco_qualification.sh target/debug/examples
```

The audit checks the actual imported joint axis, continuous/limited mode,
travel range, box center/size, mass and full inertia tensor. The imported
body poses must agree with independent rigid URDF forward kinematics to
1e-9 m and 1e-9 in rotation-matrix entries before comparing with the
native solver's compliant body poses.

It also imports the **visuals** from the checksum-verified relocated
physics bundle, passing only the verified OBJ bytes in memory. It checks
the reconstructed body-local triangle surfaces (at 0.1 micrometer
quantization), per-instance colors, reused mesh assets, collision masks
and unchanged moving-body inertia. A corrupted OBJ is rejected before
external import. This tests geometry, not rendered pixels or ROS package
resolution.

Finally two engines independently integrate a passive, gravity-driven
benchtop pendulum at 240 Hz, with no motors, floor or contact pairs. The
analytic reference uses the verified mass/COM and pivot inertia, with RK4
step refinement from 2400 to 4800 Hz; angular errors are wrapped to the
shortest difference. Unlike the FK replay, qpos is not supplied to MuJoCo.

**Current qualification result: FAIL for five-second native trajectory
accuracy at the deliberately explicit 0.05 rad limit.** The measured
results for this synthetic scene were:

| Comparison | First 0.5 s max error | Full 5 s max error |
| --- | ---: | ---: |
| Native Rapier vs refined analytic | 0.03490 rad | 1.76062 rad |
| MuJoCo vs refined analytic | 0.03254 rad | 0.03255 rad |
| Native vs MuJoCo | 0.02960 rad | 1.73579 rad |

Reference refinement differed by less than 1.2e-10 rad. The rigid body
pose reconstruction of the native samples still agrees with imported FK;
this failure is a time-integration/constraint-accuracy problem, not a
URDF position mapping problem. An isolated trial raising native solver
iterations from 4 to 16 reduced the native five-second error to
0.60130 rad, but still failed the same limit. That experimental change
was reverted rather than silently changing existing simulation/replay
behavior. The qualification command exits nonzero when the long-horizon
test fails; do not lower the bar or claim dynamics equivalence based on
successful imports alone. The fixture limits are benchmark-specific,
not general certification tolerances. Contact/control equivalence and
live ROS/RViz remain separate checks.

### Opt-in passive articulated native solver

The default native impulse-joint solver remains unchanged (including
motor, contact, four-bar, training and existing replay workflows). For
the passive, exactly aligned, grounded **open-tree** case, an opt-in
reduced-coordinate profile uses Rapier's actual dynamic multibody joints
instead of independent rigid bodies with impulse joint constraints. It
does not set measured positions, add artificial mass, or invoke MuJoCo,
Python or ROS to advance the native world.

```sh
target/debug/examples/native_sim_stream --fast --urdf-joints --body-poses \
  --passive-articulated --settings SETTINGS.json PROJECT.json > /tmp/articulated.ndjson
python3 examples/ros2-native/bridge.py --check --pose-tolerances .001 .03 \
  --urdf /path/to/model.urdf < /tmp/articulated.ndjson
# Optional actual external-engine comparison:
bash scripts/check_native_articulated.sh target/debug/examples
```

The profile requires original saved box-proxy settings without a floor,
exactly one grounded root, connected acyclic links, coincident authored
zero-pose frames, zero initial velocity, and no motor/impulse commands.
The tree is traversed from the grounded root; reversed authored edges
flip their joint limits and frames for the internal solver, while the
measured body poses and A-to-B joint coordinate retain the original
saved identities and sign. A contact invalidates the passive run rather
than silently certifying it. Rebuild from the original saved snapshot
for another run. Closed loops, floating bases, contact-driven mechanisms,
motors and non-box collision modes remain on the original solver until
separately qualified. There is no desktop mode switch yet.

This stream is distinctly identified as
`rapier3d-f64-articulated-passive-v1`. It carries the exact same normalized
mass/geometry settings binding; the engine identity distinguishes the
solver profiles rather than silently reproducing an old trace under a
different engine. The bridge only accepts the new engine with a matching
physics URDF, required body UUID poses, saved box settings with no floor,
and zero reported contacts. Use complete `--check` or prevalidated
`--replay` instead of trusting an incomplete live run.

**Qualified passive pendulum:** identical 240 Hz sampling and 0.05 rad
gate as the earlier failed legacy test. Maximum five-second error versus
the refined analytic reference fell from 1.76062 rad to 0.008135 rad
(about 0.47 degrees); inter-engine error against independently integrated
MuJoCo was 0.02441 rad. Measured FK residual to the exported URDF was at
floating-point precision. A reversed gravity-driven slider reached the
authored +50 mm upper limit, with a sampled peak of 50.011 mm; a tilted
reversed hinge/slider tree exercised both coordinates and retained its
body frames. Both also passed actual MuJoCo import and measured FK replay;
their independent external dynamics/contact equivalence is not claimed.
Each fixture is replayed twice and checked byte-for-byte. The old
`check_mujoco_qualification.sh` command still reports the legacy five-second
failure rather than masking it. This is a scoped native dynamics improvement,
not a complete new general solver or a live ROS validation.

### Opt-in articulated position motors (no contacts)

A separate reduced-coordinate profile now supports ideal, bounded position
drives in the validated grounded open tree. It is distinct from both the
passive articulated profile and the original impulse-joint motor path.

```sh
target/debug/examples/native_sim_stream --fast --body-poses --urdf-joints \
  --articulated-motors --exercise --settings SETTINGS.json PROJECT.json > /tmp/articulated-motion.ndjson
python3 examples/ros2-native/bridge.py --check --pose-tolerances .001 .03 \
  --urdf /path/to/model.urdf < /tmp/articulated-motion.ndjson
# With the optional pinned MuJoCo 3.3.7 environment:
bash scripts/check_native_articulated_motors.sh target/debug/examples
```

The API is `enable_articulated_motor_tree` followed by
`configure_articulated_position_drives`. It verifies the whole command
table, then writes each ideal position target to the saved joint's
multibody handle, converting targets on reversed rooted edges each time.
The native solver reports authored A-to-B radians/meters, not internal
root traversal coordinates. This is a small single-turn rehearsal: the
internal position target is absolute from the authored zero, while native
rotary display coordinates wrap. Multirevolution tracking or shortest-path
wrap-aware control is not qualified. The command cap is in N·m or N; configured
stiffness and damping use the existing SI units. This profile removes
Rapier's implicit generalized-coordinate viscous damping so the explicit
motor damping is the only modeled drive damping; disabling the drive
coasts in the ideal unloaded fixture. The original passive profile's
behavior and original impulse-joint motor telemetry are unchanged.

The native stream identifies the engine as
`rapier3d-f64-articulated-motors-v1`. Each sample includes the ideal motor
commands separate from measured coordinates. The header explicitly says
`motor_effort_measurement: "unavailable"`: pinned Rapier 0.26.1 does not
write back the internal multibody motor constraint impulse, so the
configured cap **is not a measured effort or saturation indicator**.
Existing `Frame.position_drives` remains absent in this profile; the
separate `articulated_position_commands` API exposes commands only.
The bridge requires matching saved box settings, body poses, no floor,
no reported contacts, and well-formed command metadata.

Run the independent cap test with:

```sh
cargo test -p mecha-simulation --features physics-3d --lib articulated_motor_caps -- --nocapture
```

The source-level cap test uses a 0.20 kg horizontal slider with 0.08 N
and a vertical-axis hinge with known uniform-box pivot inertia and
0.002 N·m torque. Each runs both command directions and both authored
endpoint orders. The saturated 250 ms slider reached 12.552 mm and
0.099583 m/s (continuous ideal 12.5 mm / 0.100 m/s). The hinge reached
0.064728 rad and 0.513528 rad/s (continuous ideal approximately
0.06446 rad / 0.51568 rad/s). The test checks per-tick measured
acceleration against the analytic cap with explicit integration
tolerance, reversal, disabling, coasting and re-enabling. It allows
a one-step velocity observation tolerance at command transitions,
since the rigid-body velocity readout can lag the final generalized
velocity by a solver substep. This is qualification for these
contact-free fixtures, not a measurement of physical motor effort.

A saved reversed hinge/slider assembly also passes two byte-identical
five-second runs per mass variant, including the heavier 0.125/0.7 kg
case that previously exceeded rigid URDF pose tolerances in legacy
impulse mode. Native measured FK agrees with actual MuJoCo import;
maximum tracking error was 0.02512 rad and 1.935 mm for the base fixture,
0.02201 rad and 1.935 mm for the heavier fixture. Those are command
tracking errors, distinct from articulated pose agreement. The test
does not independently integrate driven MuJoCo motion or establish
external motor equivalence. Contacts, floating/loop mechanisms,
electrical DC coupling, physical control, effort measurement and desktop
integration are not enabled in this profile.

### Opt-in articulated floor contact

The contact-free passive and position motor profiles remain unchanged.
A third, separately identified **passive floor-only** profile permits
the actual Rapier Z=0 floor collider with saved box-proxy settings.
It still requires a fresh, exactly aligned, singly grounded open tree,
no impulses, no motors, and no active non-floor contact. Authored
direct-neighbor contact filtering is unchanged: unexpected
non-neighbor contacts stop the run rather than being hidden.

```sh
target/debug/examples/native_sim_stream --fast --body-poses --urdf-joints \
  --articulated-floor --settings FLOOR_ON_SETTINGS.json PROJECT.json > /tmp/floor.ndjson
python3 examples/ros2-native/bridge.py --check --pose-tolerances .001 .03 \
  --urdf /path/to/model.urdf < /tmp/floor.ndjson
# Native per-tick qualification and optional pinned MuJoCo FK comparison:
cargo test -p mecha-simulation --features physics-3d --lib articulated_floor -- --nocapture
bash scripts/check_native_articulated_floor.sh target/debug/examples
```

Use `enable_articulated_floor_tree` on a fresh native world with floor
enabled. `articulated_floor_observations` reports each moving body's
lowest transformed collision-box height relative to Z=0, COM vertical
velocity, active floor pair flag and raw solver-reported normal impulse
magnitude in N·s. An active contact can be speculative (positive gap);
it is not a claim of impact or positive normal load. The stream
(`rapier3d-f64-articulated-floor-v1`) carries the latest tick impulse
plus the sum over all 12 completed ticks in each 50 ms interval.
These are solver impulse observations, **not calibrated measured force
or torque**. The exact saved floor settings and body UUIDs are bound to
the physics URDF; the bridge rejects incorrect floor profile, missing or
duplicate observations, inconsistent pair counts or invalid impulses.
The ROS bridge still publishes joint motion, not a contact-force topic.

The per-tick independent qualification used a 200 g vertical slider
with its box bottom initially 20 mm above the plane, no drive, no
vertical stop, and a floor-off reference. The ideal impact time is
63.855 ms. The first active pair at 62.5 ms was predictive; the actual
slowdown occurred at 66.67 ms, with approach speed approximately
0.603 m/s. The two-second trace's minimum gap was -0.888 mm and settled
vertical velocity magnitude below 0.00057 m/s. The sum of solver
normal impulse for the last settled second was 1.962 N·s, agreeing
with the independent weight-plus-momentum balance to the test's
0.005 N·s tolerance. This verifies a particular settled loaded contact,
not arbitrary impact impulse calibration. The saved-CAD version ran
twice byte-identically at 240 Hz with 20 Hz output; five-second settled
gap was about -1.026 mm and the last-second summed impulse was also
1.962 N·s. The same floor-off scene passed through the plane before
hitting its distant authored joint limit. The imported MuJoCo model
agreed with measured native URDF FK; the exported URDF still does not
encode the floor or external contact model.

Friction calibration, driven contact, impact/restitution equivalence,
large/high-speed collision robustness, self-contact beyond the guarded
floor-only domain, and desktop/ROS runtime integration remain separate
qualification tasks. This is a new guarded native mode, not a claim
that all collision behavior matches MuJoCo.

### Opt-in driven floor contact and friction qualification

The floor-only and contact-free motor profiles remain separate and
unchanged. A fourth articulated profile combines ideal position drives
with the guarded floor-only box contact model. The API is
`enable_articulated_floor_motor_tree` followed by
`configure_articulated_position_drives`. It retains the same authored
joint map (including reversed endpoints) and force-cap contract. No
electrical coupling, actual hardware controls or non-floor contact
is enabled. Motor effort measurement remains unavailable.

The selected-joint CLI rehearsal leaves every other joint undriven and
uses a one-second settle followed by a +0.4 m position step on a
specific saved prismatic joint (1.5 N cap, 100 N/m stiffness,
0.01 N·s/m damping). It requires an authored travel range including
zero and +0.4 m. It is an explicit test motion, not a general timeline
or a command for physical equipment.

```sh
target/debug/examples/native_sim_stream --fast --body-poses --urdf-joints \
  --articulated-floor-motors --exercise --drive-joint joint_UUID_WITHOUT_HYPHENS \
  --settings FLOOR_ON_SETTINGS.json PROJECT.json > /tmp/friction.ndjson
python3 examples/ros2-native/bridge.py --check --pose-tolerances .001 .03 \
  --urdf /path/to/model.urdf < /tmp/friction.ndjson
cargo test -p mecha-simulation --features physics-3d --lib articulated_driven_floor -- --nocapture
bash scripts/check_native_articulated_friction.sh target/debug/examples
```

The stream identifies `rapier3d-f64-articulated-floor-motors-v1` and
binds the selected drive UUID, exact saved floor settings, commands,
and measured body poses. Floor observations additionally carry
horizontal COM velocity and **sum of magnitudes of pointwise solver
tangential impulses** (latest tick and interval sum). This aggregate
is not the net tangent impulse vector in a general multi-contact
scene and is not a measured physical friction force. The original
floor-only stream is unchanged. The bridge rejects unselected motor
commands, premature commands during the settle interval, wrong floor
settings, missing/invalid body observations and invalid impulse sums.
It publishes joint state, not friction readings, to ROS.

The independent test is a 0.05 kg vertical stage and 0.20 kg horizontal
carriage, both freely supported by the carriage on the floor.
The vertical joint is undriven, so horizontal-drive testing cannot
hide the load in a height-locked joint. The direct joint/contact
filters are preserved. Under total 0.25 kg gravity load the expected
normal impulse for 0.25 s was 0.613125 N·s, and the actual solver
reported that value in all three trials:

| Friction | Configured drive cap | 0.25 s travel | Speed | Tangential impulse magnitude sum |
| --- | ---: | ---: | ---: | ---: |
| 0 | 1.5 N | 235.352 mm | 1.86719 m/s | 0 N·s |
| 0.4 | 1.5 N | 81.488 mm | 0.64633 m/s | 0.24525 N·s |
| 0.4 | 0.5 N | 0 mm | 0 m/s | 0.125 N·s |

The zero-friction result is consistent with the analytic capped
acceleration; the sliding impulse is 0.4 × normal impulse, and the
independent loss of carriage momentum is 0.24417 N·s. The lower drive
cap remains below the static-friction bound; the carriage stays at
rest. These are simulated equal-coefficient fixture checks, not
hardware friction calibration or motor impulse measurement.

The saved reversed-joint CAD version reproduced the unloaded and
sliding trajectories twice byte-for-byte, with the same first 0.25 s
travel, velocity and contact impulse. Both also passed actual MuJoCo
import and measured pose FK. The zero-friction step overshoots the
target (final approximately 0.472 m, within the authored 0.5 m limit);
this is explicitly not a tuned target-tracking demonstration.
Independent external contact integration, arbitrary friction/impact
models, other collision pairs and desktop integration are separate
qualification tasks.

### Desktop Assembly Physics workbench

Open a saved CAD assembly in **Assembly Physics**, using box proxies.
The solver section provides explicit choices for the original rigid-body
solver (default), articulated passive, articulated motors, articulated
floor, and articulated floor + motors. Switch while paused and after
applying/discarding mass edits. The background build validates the fresh
saved zero-pose tree before replacing the old simulation. If the candidate
fails or the CAD revision changes, the prior run remains intact. Selecting
an articulated profile applies its required floor setting automatically.

Motor profiles use the existing joint-position draft controls, with
authored A-to-B units and the configured cap; passive profiles disable
motors. Floor modes display per-moving-body gap, vertical COM velocity,
active pair status and latest-tick normal/tangent impulse magnitudes.
A reset preserves the selected profile and applied mass/friction
assumptions, restores authored positions, and disconnects drives.
Loading new CAD or an existing settings file selects the original solver.

Export **run CSV** before switching or resetting. Articulated CSVs
include their exact engine identity, exact saved CAD hash, existing
applied mass/friction and body-pose columns, separate position-command
columns in SI, and floor observations when applicable. Legacy motor
impulse columns remain empty for articulated commands and the metadata
explicitly says effort measurement is unavailable. The floor impulses
are latest-tick solver observations, not the CLI's interval aggregates
or calibrated force measurements.

The original solver's settings and trace layout are unchanged.
Legacy training conversion explicitly rejects an articulated-labelled
trace, and the old sensor, tracking comparison, timeline, DC circuit,
nudge and settings-save workflows are unavailable in articulated
profiles pending profile-aware qualification. This avoids publishing
unlabeled motion or treating an unavailable effort as zero. Export
the labelled run for review instead. The desktop remains simulation-only.
The headless desktop regression with a generated saved reversed-stage
friction fixture checks mode replacement, actual driven motion,
deterministic reset/replay, CSV command/contact provenance, and rejection
of an incompatible tree. Graphical desktop rendering on a host with
an actual display and broader solver interoperability remain separate.
