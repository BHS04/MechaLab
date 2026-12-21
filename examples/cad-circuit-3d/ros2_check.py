#!/usr/bin/env python3
"""Drive robot_state_publisher with joint states from the offline CAD proof."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def matching_tf(transform, offset, joint_angle):
    t = transform.translation
    q = transform.rotation
    translation_ok = math.dist((t.x, t.y, t.z), offset) < 1e-7
    # Both URDF axes are +Y; q and -q represent the same transform.
    dot = q.y * math.sin(joint_angle / 2) + q.w * math.cos(joint_angle / 2)
    quaternion_ok = math.isclose(abs(dot), 1.0, abs_tol=1e-7)
    return translation_ok and quaternion_ok


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("evidence", type=Path)
    args = cli.parse_args()
    require(os.environ.get("ROS_DISTRO") == "jazzy", "source the ROS 2 Jazzy environment first")
    require(os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
            and 1 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 232,
            "use an isolated local ROS domain, not the default hardware environment")
    urdf = (args.evidence / "rover.urdf").read_text()
    root = ET.fromstring(urdf)
    report = json.loads((args.evidence / "report.json").read_text())
    require(report["schema"] == "mechalab.cad-circuit-3d.v1", "unexpected physics report")
    angles = report["cases"]["forward"]["trace"][-1]["joint_angle_rad"]
    require(set(angles) == {"front_axle", "rear_axle"}
            and all(math.isfinite(a) and abs(a) > .02 for a in angles.values()),
            "the offline simulation did not provide both moving joint positions")
    expected = {}
    for name, angle in angles.items():
        joint = root.find(f"./joint[@name='{name}']")
        require(joint is not None and joint.find("parent").get("link") == "chassis"
                and joint.find("axis").get("xyz") == "0 1 0", "unexpected saved URDF joint")
        expected[joint.find("child").get("link")] = (tuple(map(float, joint.find("origin").get("xyz").split())), angle)

    with TemporaryDirectory() as directory:
        params = Path(directory) / "ros-params.yaml"
        # JSON is YAML-compatible; quoted strings preserve the exact URDF XML.
        params.write_text('/mechalab_urdf_check/robot_state_publisher:\n  ros__parameters:\n'
                          f'    robot_description: {json.dumps(urdf)}\n')
        bin_path = Path(get_package_prefix("robot_state_publisher")) / "lib/robot_state_publisher/robot_state_publisher"
        process = subprocess.Popen([str(bin_path), "--ros-args", "-r", "__ns:=/mechalab_urdf_check",
                                    "-r", "/tf:=/mechalab_urdf_check/tf", "--params-file", str(params)])
        node = None
        try:
            rclpy.init(args=[])
            node = Node("observer", namespace="/mechalab_urdf_check")
            publisher = node.create_publisher(JointState, "joint_states", 10)
            observed = set()

            def receive(message):
                for item in message.transforms:
                    name = item.child_frame_id
                    if item.header.frame_id == "chassis" and name in expected:
                        if matching_tf(item.transform, *expected[name]):
                            observed.add(name)

            subscription = node.create_subscription(TFMessage, "tf", receive, qos_profile_sensor_data)
            deadline = time.monotonic() + 25
            while observed != set(expected) and time.monotonic() < deadline:
                require(process.poll() is None, "robot_state_publisher exited")
                if publisher.get_subscription_count():
                    msg = JointState()
                    msg.header.stamp = node.get_clock().now().to_msg()
                    msg.name = list(angles)
                    msg.position = [angles[name] for name in msg.name]
                    publisher.publish(msg)
                rclpy.spin_once(node, timeout_sec=.1)
            require(observed == set(expected), f"timed out waiting for ROS transforms: {sorted(observed)}")
            node.destroy_subscription(subscription)
            print("ROS 2 Jazzy matched both CAD axle positions and MuJoCo-derived wheel orientations.")
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    main()
