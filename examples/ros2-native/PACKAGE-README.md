# Optional ROS 2 support in the MechaLab Linux preview

The native CAD and physics app does not require ROS, Python or MuJoCo.
Use **Settings → Optional packages** to check APT status and review an
installation. On Ubuntu 24.04 Noble, the small ROS Base option installs
communication libraries and command-line tools. Add RViz for visualization,
or choose the ROS Desktop + development bundle for the full development
environment. The official ROS repository must already be configured;
follow [the Jazzy setup instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
and refresh the local APT cache. The app never adds repositories, runs
automatic upgrades or receives your sudo password. Other distributions
need their own ROS installation method.

From the extracted package root, verify the optional stream without ROS:

```sh
set -o pipefail
./ros2/native_sim_stream --fast --body-poses examples/four-bar/planar-four-bar.json \
  | python3 ros2/bridge.py --check --publish-tf
```

After installing ROS Jazzy, in both terminals:

```sh
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

In terminal one, `ros2 topic echo /mechalab_sim/joint_states`.
In terminal two, from the extracted package root:

```sh
set -o pipefail
./ros2/native_sim_stream --body-poses examples/four-bar/planar-four-bar.json \
  | python3 ros2/bridge.py --publish-tf
```

This is a separate bounded five-second saved-assembly simulation using
the native solver with box contacts and 1 kg moving masses. It is not
a feed of the open desktop's live workbench state. It publishes joint
positions, body TF and simulation time, with no command subscribers or
connection to physical robots.

For the optional RViz view, generate the local visual meshes in a new
directory, start RViz in the same isolated ROS domain, and use the bridge
with visuals:

```sh
./ros2/native_body_meshes examples/four-bar/planar-four-bar.json /tmp/mechalab-visuals
rviz2 -d ros2/saved_body_view.rviz --ros-args -r /tf:=/mechalab_sim/tf \
  -r /clock:=/mechalab_sim/clock -p use_sim_time:=true
```

In another terminal with the same ROS environment:

```sh
./ros2/native_sim_stream --body-poses examples/four-bar/planar-four-bar.json \
  | python3 ros2/bridge.py --publish-tf --visuals /tmp/mechalab-visuals
```

The saved example and visualization exporter are qualified locally; the
packaged live ROS publisher and graphical RViz session still require a real
ROS/desktop host test. Keep the visual assets local and unchanged during
viewing; do not use this demo for hardware control.
