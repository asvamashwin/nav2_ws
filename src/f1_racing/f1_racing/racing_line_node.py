#!/usr/bin/env python3
"""
racing_line_node.py — Loads a track definition and publishes the optimised racing line.

Inputs
------
  ~track_file (param) — YAML file with a list of [x, y] centreline waypoints.
  ~half_width (param) — Track half-width in metres (used by the optimiser).
  ~optimise   (param) — Run minimum-curvature optimisation (true) or just smooth (false).

Outputs
-------
  /racing_line  (nav_msgs/Path, TRANSIENT_LOCAL) — optimised racing path for the controller.
  /centre_line  (nav_msgs/Path, TRANSIENT_LOCAL) — original centreline for comparison in RViz.
  /racing/markers (visualization_msgs/MarkerArray) — track corridor and racing line markers.

The node publishes once on startup, then keeps the message latched so the
racing_controller_node can subscribe at any time and immediately receive it.
"""

from __future__ import annotations

import os
import yaml
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from f1_racing.racing_line import optimise_racing_line, resample_path, smooth_path


class RacingLineNode(Node):
    """Loads a track YAML, optimises the racing line, and publishes it latched."""

    _RACING_LINE_TOPIC = "/racing_line"
    _CENTRE_LINE_TOPIC = "/centre_line"
    _MARKERS_TOPIC     = "/racing/markers"

    def __init__(self) -> None:
        super().__init__("racing_line_node")

        self.declare_parameter("track_file",       "")
        self.declare_parameter("map_frame",        "map")
        self.declare_parameter("half_width",        1.5)    # metres
        self.declare_parameter("optimise",          True)
        self.declare_parameter("resample_points",   200)    # uniform arc-length
        self.declare_parameter("optimise_iterations", 150)
        self.declare_parameter("optimise_step_size",  0.015)

        transient_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        self._racing_pub = self.create_publisher(Path,        self._RACING_LINE_TOPIC, transient_qos)
        self._centre_pub = self.create_publisher(Path,        self._CENTRE_LINE_TOPIC, transient_qos)
        self._marker_pub = self.create_publisher(MarkerArray, self._MARKERS_TOPIC,     10)

        # Build and publish once — the TRANSIENT_LOCAL QoS ensures late
        # subscribers (e.g. the controller) still receive the message.
        self._publish_racing_line()

    # ── Internal helpers ──────────────────────────────────────────────────────

    def _load_waypoints(self, track_file: str) -> np.ndarray:
        """Load [x, y] waypoints from a YAML file."""
        if not track_file or not os.path.isfile(track_file):
            self.get_logger().warn(
                f"track_file '{track_file}' not found — using built-in oval demo track."
            )
            return self._demo_oval()

        with open(track_file, "r") as f:
            data = yaml.safe_load(f)

        if isinstance(data, list):
            waypoints = data
        elif isinstance(data, dict) and "waypoints" in data:
            waypoints = data["waypoints"]
        else:
            raise ValueError("track_file must be a list of [x, y] or a dict with 'waypoints' key.")

        return np.array([[wp[0], wp[1]] for wp in waypoints], dtype=float)

    @staticmethod
    def _demo_oval(n: int = 60) -> np.ndarray:
        """A simple oval track for demonstration / testing without a real map."""
        t = np.linspace(0, 2 * np.pi, n, endpoint=False)
        x = 6.0 * np.cos(t)
        y = 3.0 * np.sin(t)
        return np.column_stack([x, y])

    def _publish_racing_line(self) -> None:
        track_file      = self.get_parameter("track_file").value
        map_frame       = self.get_parameter("map_frame").value
        half_width      = self.get_parameter("half_width").value
        do_optimise     = self.get_parameter("optimise").value
        n_resample      = self.get_parameter("resample_points").value
        opt_iterations  = self.get_parameter("optimise_iterations").value
        opt_step        = self.get_parameter("optimise_step_size").value

        raw = self._load_waypoints(track_file)
        self.get_logger().info(
            f"Loaded {len(raw)} centreline waypoints from '{track_file or 'demo oval'}'."
        )

        # Resample to uniform arc-length so the optimiser works evenly
        centre = resample_path(raw, n_resample)

        if do_optimise:
            self.get_logger().info(
                f"Optimising racing line ({opt_iterations} iterations) …"
            )
            racing = optimise_racing_line(
                centre,
                half_width=half_width,
                iterations=opt_iterations,
                step_size=opt_step,
            )
            self.get_logger().info("Racing line optimisation complete.")
        else:
            racing = smooth_path(centre, iterations=10, smooth_weight=0.2)

        # Publish
        now = self.get_clock().now().to_msg()
        self._racing_pub.publish(self._to_path_msg(racing, map_frame, now))
        self._centre_pub.publish(self._to_path_msg(centre, map_frame, now))
        self._publish_corridor_markers(centre, racing, half_width, map_frame)

        self.get_logger().info(
            f"Published /racing_line ({len(racing)} pts) and /centre_line."
        )

    @staticmethod
    def _to_path_msg(pts: np.ndarray, frame: str, stamp) -> Path:
        path = Path()
        path.header.frame_id = frame
        path.header.stamp    = stamp
        for pt in pts:
            ps = PoseStamped()
            ps.header.frame_id    = frame
            ps.header.stamp       = stamp
            ps.pose.position.x    = float(pt[0])
            ps.pose.position.y    = float(pt[1])
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

    def _publish_corridor_markers(
        self,
        centre: np.ndarray,
        racing: np.ndarray,
        half_width: float,
        frame: str,
    ) -> None:
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        def _line_strip(pts: np.ndarray, ns: str, mid: int, color: ColorRGBA) -> Marker:
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp    = now
            m.ns     = ns
            m.id     = mid
            m.type   = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.05
            m.color   = color
            for pt in pts:
                p = Point()
                p.x = float(pt[0])
                p.y = float(pt[1])
                p.z = 0.02
                m.points.append(p)
            # Close the loop
            p = Point()
            p.x = float(pts[0][0])
            p.y = float(pts[0][1])
            p.z = 0.02
            m.points.append(p)
            return m

        # Centre line (white)
        ma.markers.append(_line_strip(
            centre, "lines", 0, ColorRGBA(r=0.8, g=0.8, b=0.8, a=0.6)
        ))
        # Racing line (yellow)
        ma.markers.append(_line_strip(
            racing, "lines", 1, ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.9)
        ))

        self._marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = RacingLineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
