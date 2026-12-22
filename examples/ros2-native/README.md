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
