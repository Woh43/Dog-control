"""Refuse to start a replay on an occupied DDS domain."""

import os
import time

import rclpy

if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not 80 <= int(os.environ["ROS_DOMAIN_ID"]) <= 120:
    raise SystemExit("missing simulation isolation")
rclpy.init()
node = rclpy.create_node("dog_tuning_preflight")
try:
    time.sleep(1.0)
    if (
        any(n != node.get_name() and not n.startswith("_ros2cli_daemon_") for n in node.get_node_names())
        or node.count_subscribers("/joy")
        or node.count_publishers("/joy")
        or node.count_subscribers("/phone_joy")
        or node.count_publishers("/clock")
    ):
        raise SystemExit("occupied ROS domain")
finally:
    node.destroy_node()
    rclpy.shutdown()
