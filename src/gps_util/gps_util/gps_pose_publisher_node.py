#!/usr/bin/env python3
"""
gps_pose_publisher_node.py — Publish robot pose in map frame from GPS.

Subscribes to /fix (sensor_msgs/NavSatFix), converts lat/lon/alt to local ENU
using a configurable origin (matching Gazebo spherical_coordinates), and
publishes geometry_msgs/PoseStamped on /gps_pose for visualization or fusion.

Parameters
----------
  fix_topic, pose_topic, frame_id
  latitude_deg, longitude_deg, elevation  — origin for ENU conversion
"""

from __future__ import annotations

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped
from gps_util.llh_to_enu import llh_to_enu
from gps_util.origin import get_origin


class GpsPosePublisherNode(Node):
    def __init__(self) -> None:
        super().__init__("gps_pose_publisher")

        self.declare_parameter("fix_topic", "/fix")
        self.declare_parameter("pose_topic", "/gps_pose")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("latitude_deg", 51.4777)
        self.declare_parameter("longitude_deg", -0.0756)
        self.declare_parameter("elevation", 15.0)
        self.declare_parameter("use_sim_time", True)

        fix_topic = self.get_parameter("fix_topic").get_parameter_value().string_value
        pose_topic = self.get_parameter("pose_topic").get_parameter_value().string_value
        self._frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        lat0 = self.get_parameter("latitude_deg").get_parameter_value().double_value
        lon0 = self.get_parameter("longitude_deg").get_parameter_value().double_value
        h0 = self.get_parameter("elevation").get_parameter_value().double_value
        self._origin = (lat0, lon0, h0)

        self._pose_pub = self.create_publisher(PoseStamped, pose_topic, 10)
        self.create_subscription(NavSatFix, fix_topic, self._on_fix, 10)
        self.get_logger().info(
            f"Publishing GPS pose on {pose_topic} (origin: {lat0}, {lon0}, h={h0})"
        )

    def _on_fix(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            return
        lat = msg.latitude
        lon = msg.longitude
        alt = msg.altitude if math.isfinite(msg.altitude) else self._origin[2]
        lat0, lon0, h0 = self._origin
        e, n, u = llh_to_enu(lat, lon, alt, lat0, lon0, h0)
        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = self._frame_id
        pose.pose.position.x = e
        pose.pose.position.y = n
        pose.pose.position.z = u
        pose.pose.orientation.w = 1.0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        self._pose_pub.publish(pose)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = GpsPosePublisherNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
