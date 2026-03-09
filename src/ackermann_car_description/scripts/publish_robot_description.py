#!/usr/bin/env python3
"""Publish robot_description to /robot_description topic (for RViz RobotModel and ros_gz_sim create)."""
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
import xacro


def main():
    if len(sys.argv) < 2:
        print("Usage: publish_robot_description.py <path_to_xacro>", file=sys.stderr)
        sys.exit(1)
    xacro_path = sys.argv[1]
    robot_description = xacro.process_file(xacro_path).toxml()

    rclpy.init()
    node = Node("robot_description_publisher")
    # TRANSIENT_LOCAL so RViz and joint_state_publisher_gui (which use it by default) receive the description
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
    )
    pub = node.create_publisher(String, "/robot_description", qos)
    msg = String()
    msg.data = robot_description
    time.sleep(0.3)
    pub.publish(msg)
    # Keep node alive so TRANSIENT_LOCAL keeps serving the last message to subscribers
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
