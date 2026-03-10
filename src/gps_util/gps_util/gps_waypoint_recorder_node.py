#!/usr/bin/env python3
"""
gps_waypoint_recorder_node.py — Record waypoints in GPS (lat/lon) to a YAML file.

Subscribes to /fix. On receiving a trigger (service or topic), appends the
current GPS position to a list and optionally saves to file. Use for
recording real-world tracks or geofence boundaries in GPS coordinates.

Parameters
----------
  fix_topic, output_file, record_interval_sec (0 = only on trigger)
  latitude_deg, longitude_deg, elevation — origin (for optional ENU in output)
"""

from __future__ import annotations

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
import yaml
from gps_util.origin import get_origin


class GpsWaypointRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__("gps_waypoint_recorder")

        self.declare_parameter("fix_topic", "/fix")
        self.declare_parameter("output_file", "")
        self.declare_parameter("record_interval_sec", 0.0)
        self.declare_parameter("latitude_deg", 51.4777)
        self.declare_parameter("longitude_deg", -0.0756)
        self.declare_parameter("elevation", 15.0)
        self.declare_parameter("use_sim_time", True)

        fix_topic = self.get_parameter("fix_topic").get_parameter_value().string_value
        self._output_file = self.get_parameter("output_file").get_parameter_value().string_value
        interval = self.get_parameter("record_interval_sec").get_parameter_value().double_value
        lat0 = self.get_parameter("latitude_deg").get_parameter_value().double_value
        lon0 = self.get_parameter("longitude_deg").get_parameter_value().double_value
        h0 = self.get_parameter("elevation").get_parameter_value().double_value
        self._origin = (lat0, lon0, h0)

        self._waypoints: list[dict] = []
        self._last_fix: NavSatFix | None = None

        self.create_subscription(NavSatFix, fix_topic, self._on_fix, 10)
        self._trigger_srv = self.create_service(
            Trigger, "record_waypoint", self._on_trigger
        )
        self._record_pub = self.create_publisher(Bool, "recording_active", 10)

        self._timer: rclpy.timer.Timer | None = None
        if interval > 0:
            self._timer = self.create_timer(interval, self._on_timer)
            self.get_logger().info(f"Recording waypoint every {interval} s")
        self.get_logger().info(
            "GPS waypoint recorder ready. Call /record_waypoint to add current position."
        )

    def _on_fix(self, msg: NavSatFix) -> None:
        if msg.status.status >= 0:
            self._last_fix = msg

    def _record_current(self) -> bool:
        if self._last_fix is None:
            self.get_logger().warn("No valid fix yet — cannot record waypoint.")
            return False
        lat = self._last_fix.latitude
        lon = self._last_fix.longitude
        alt = (
            self._last_fix.altitude
            if math.isfinite(self._last_fix.altitude)
            else self._origin[2]
        )
        self._waypoints.append({
            "latitude": lat,
            "longitude": lon,
            "altitude": alt,
        })
        self.get_logger().info(
            f"Recorded waypoint {len(self._waypoints)}: ({lat:.6f}, {lon:.6f}, {alt:.1f})"
        )
        return True

    def _on_trigger(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._record_current():
            response.success = True
            response.message = f"Recorded waypoint {len(self._waypoints)}."
            if self._output_file:
                self._save_waypoints()
        else:
            response.success = False
            response.message = "No valid GPS fix."
        return response

    def _on_timer(self) -> None:
        self._record_current()
        if self._output_file:
            self._save_waypoints()

    def _save_waypoints(self) -> None:
        if not self._output_file:
            return
        data = {
            "waypoints_gps": self._waypoints,
            "origin": {
                "latitude_deg": self._origin[0],
                "longitude_deg": self._origin[1],
                "elevation_m": self._origin[2],
            },
        }
        with open(self._output_file, "w") as f:
            yaml.dump(data, f, default_flow_style=False, sort_keys=False)
        self.get_logger().info(f"Saved {len(self._waypoints)} waypoints to {self._output_file}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = GpsWaypointRecorderNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
