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
not TF, pause/reset, command control, or deployment outside localhost.
