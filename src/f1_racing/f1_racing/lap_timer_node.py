#!/usr/bin/env python3
"""
lap_timer_node.py — Lap timing and speed telemetry.

Detects when the car crosses the start/finish line (the first waypoint of
/racing_line) and logs lap times.  Also prints a live speed dashboard to
the terminal.

Subscribes
----------
  /odom               — current position and speed
  /racing_line        — to know the start/finish location
  /racing/current_speed

Publishes
---------
  /racing/lap_time    (std_msgs/Float32) — most recent lap time in seconds
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32

from f1_racing.racing_line import path_from_nav_msg


class LapTimerNode(Node):

    _CROSS_RADIUS = 0.5   # metres — detect crossing within this radius of S/F line

    def __init__(self) -> None:
        super().__init__("lap_timer")

        self.declare_parameter("use_sim_time", True)

        transient_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        self.create_subscription(Path, "/racing_line", self._on_racing_line, transient_qos)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(Float32, "/racing/current_speed", self._on_speed, 10)

        self._lap_time_pub = self.create_publisher(Float32, "/racing/lap_time", 10)

        self._sf_x:   float | None = None   # start/finish X
        self._sf_y:   float | None = None   # start/finish Y
        self._in_zone: bool = False          # currently inside the S/F zone
        self._lap_start: rclpy.time.Time | None = None
        self._lap_count: int = 0

        self._max_speed_this_lap: float = 0.0
        self._current_speed:      float = 0.0

        self.get_logger().info("LapTimer ready — waiting for /racing_line …")

    def _on_racing_line(self, msg: Path) -> None:
        if not msg.poses:
            return
        first = msg.poses[0].pose.position
        self._sf_x = first.x
        self._sf_y = first.y
        self.get_logger().info(
            f"Start/finish line set to ({self._sf_x:.2f}, {self._sf_y:.2f})."
        )

    def _on_speed(self, msg: Float32) -> None:
        self._current_speed = msg.data
        if self._lap_start is not None:
            self._max_speed_this_lap = max(self._max_speed_this_lap, msg.data)

    def _on_odom(self, msg: Odometry) -> None:
        if self._sf_x is None:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        dist = math.sqrt((x - self._sf_x) ** 2 + (y - self._sf_y) ** 2)

        in_zone = dist < self._CROSS_RADIUS

        if in_zone and not self._in_zone:
            # Entered the S/F zone — either start or finish of a lap
            now = self.get_clock().now()
            if self._lap_start is not None:
                lap_time = (now - self._lap_start).nanoseconds / 1e9
                self._lap_count += 1
                self.get_logger().info(
                    f"[LAP {self._lap_count:3d}]  "
                    f"time: {lap_time:6.3f} s  |  "
                    f"peak: {self._max_speed_this_lap:.2f} m/s"
                )
                t_msg = Float32()
                t_msg.data = float(lap_time)
                self._lap_time_pub.publish(t_msg)
                self._max_speed_this_lap = 0.0
            else:
                self.get_logger().info("Lap timer started — crossing start/finish line.")
            self._lap_start = now

        self._in_zone = in_zone


def main(args=None):
    rclpy.init(args=args)
    node = LapTimerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
