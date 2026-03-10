#!/usr/bin/env python3
"""
racing_controller_node.py — F1-style racing controller.

Architecture
------------
  /racing_line  (nav_msgs/Path)   ← pre-computed racing line from racing_line_node
  /odom         (nav_msgs/Odometry) ← current pose (x, y, yaw)
  /vehicle/speed (optional)         ← fused speed from wheel encoder + IMU
        ↓
  [ velocity profiler ]  — on path receipt, compute the full speed profile
  [ adaptive pure pursuit ] — each control tick, select lookahead point and compute steering
  [ velocity feedforward ]  — command target speed from the profile
        ↓
  /cmd_vel      (geometry_msgs/Twist)

Controller algorithm
--------------------
1.  On receiving /racing_line:
      - Extract (x, y) waypoints
      - Run velocity_profiler.compute_velocity_profile()
      - Store profile; flag ready

2.  On each odom callback (control loop):
      a. Find the closest waypoint to current position.
      b. Compute adaptive lookahead:
             L = lookahead_base + lookahead_speed_gain * v_current
             L = clamp(L, min_lookahead, max_lookahead)
      c. Walk forward along the path until the accumulated arc-length ≥ L.
         This gives the "carrot" point the car chases.
      d. Pure Pursuit steering law (bicycle model):
             curvature = 2 * sin(α) / L
             where α = angle from car heading to the carrot point
             steering_angle = arctan(wheelbase * curvature)
             angular_z      = v * curvature
      e. Target velocity = profile[closest_idx] * throttle_gain
         (throttle_gain < 1 adds a safety margin during development)
      f. Publish Twist(linear.x = v_target, angular.z = angular_z)

3.  Publishes telemetry markers for RViz visualisation:
      - Current carrot point (green sphere)
      - Velocity bar at each path waypoint (colour-coded speed)
"""

from __future__ import annotations

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

from f1_racing.velocity_profiler import compute_velocity_profile, arc_lengths
from f1_racing.racing_line import path_from_nav_msg


class RacingController(Node):
    """Adaptive-lookahead Pure Pursuit controller with velocity profiling."""

    # ── ROS topic names ───────────────────────────────────────────────────────
    _RACING_LINE_TOPIC = "/racing_line"
    _ODOM_TOPIC        = "/odom"
    _CMD_VEL_TOPIC     = "/cmd_vel"
    _SPEED_TOPIC       = "/racing/current_speed"
    _MARKERS_TOPIC     = "/racing/markers"
    _VEHICLE_SPEED_TOPIC = "/vehicle/speed"

    def __init__(self) -> None:
        super().__init__("racing_controller")

        # ── Declare all parameters (single source of truth) ───────────────────
        self.declare_parameter("wheelbase",             0.28)   # m
        self.declare_parameter("v_max",                 3.0)    # m/s
        self.declare_parameter("a_lat_max",             4.9)    # m/s² (0.5 g)
        self.declare_parameter("a_accel",               1.5)    # m/s²
        self.declare_parameter("a_brake",               3.0)    # m/s²
        self.declare_parameter("lookahead_base",        0.40)   # m
        self.declare_parameter("lookahead_speed_gain",  0.50)   # s (L = base + gain*v)
        self.declare_parameter("min_lookahead",         0.30)   # m
        self.declare_parameter("max_lookahead",         2.00)   # m
        self.declare_parameter("throttle_gain",         0.85)   # 0-1 safety margin
        self.declare_parameter("goal_tolerance",        0.40)   # m, path-end dead-band
        self.declare_parameter("control_frequency",    20.0)   # Hz
        self.declare_parameter("use_vehicle_velocity_estimator", True)
        self.declare_parameter("velocity_estimate_topic", "/vehicle/speed")

        self._load_params()

        # ── State ─────────────────────────────────────────────────────────────
        self._path_pts:   np.ndarray | None = None   # (N, 2) world coords
        self._velocities: np.ndarray | None = None   # (N,)  speed profile
        self._arc_s:      np.ndarray | None = None   # (N,)  cumulative arc length
        self._path_frame: str = "map"
        self._closest_idx: int = 0
        self._laps_completed: int = 0

        self._current_x:   float = 0.0
        self._current_y:   float = 0.0
        self._current_yaw: float = 0.0
        self._current_v:   float = 0.0

        # ── Subscribers ───────────────────────────────────────────────────────
        transient_local_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            Path, self._RACING_LINE_TOPIC, self._on_racing_line,
            transient_local_qos,
        )
        self.create_subscription(
            Odometry, self._ODOM_TOPIC, self._on_odom, 10,
        )
        self._use_vehicle_velocity = self.get_parameter("use_vehicle_velocity_estimator").value
        self._vehicle_speed_topic = self.get_parameter("velocity_estimate_topic").get_parameter_value().string_value
        if self._use_vehicle_velocity:
            self.create_subscription(
                Float32, self._vehicle_speed_topic, self._on_vehicle_speed, 10,
            )

        # ── Publishers ────────────────────────────────────────────────────────
        self._cmd_pub    = self.create_publisher(Twist,       self._CMD_VEL_TOPIC, 10)
        self._speed_pub  = self.create_publisher(Float32,     self._SPEED_TOPIC,   10)
        self._marker_pub = self.create_publisher(MarkerArray, self._MARKERS_TOPIC, 10)

        # ── Control timer ─────────────────────────────────────────────────────
        period = 1.0 / self.get_parameter("control_frequency").value
        self.create_timer(period, self._control_tick)

        self.get_logger().info(
            "RacingController ready — waiting for /racing_line …"
        )

    # ── Parameter loading (called once; re-callable after param change) ──────

    def _load_params(self) -> None:
        self._wheelbase          = self.get_parameter("wheelbase").value
        self._v_max              = self.get_parameter("v_max").value
        self._a_lat_max          = self.get_parameter("a_lat_max").value
        self._a_accel            = self.get_parameter("a_accel").value
        self._a_brake            = self.get_parameter("a_brake").value
        self._lookahead_base     = self.get_parameter("lookahead_base").value
        self._lookahead_speed_gain = self.get_parameter("lookahead_speed_gain").value
        self._min_lookahead      = self.get_parameter("min_lookahead").value
        self._max_lookahead      = self.get_parameter("max_lookahead").value
        self._throttle_gain      = self.get_parameter("throttle_gain").value
        self._goal_tolerance     = self.get_parameter("goal_tolerance").value

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _on_racing_line(self, msg: Path) -> None:
        if len(msg.poses) < 3:
            self.get_logger().warn("Racing line has fewer than 3 poses — ignoring.")
            return

        self._path_frame = msg.header.frame_id
        pts = path_from_nav_msg(msg)

        self.get_logger().info(
            f"Racing line received: {len(pts)} waypoints. "
            "Computing velocity profile …"
        )

        self._path_pts   = pts
        self._velocities = compute_velocity_profile(
            pts,
            v_max     = self._v_max,
            a_lat_max = self._a_lat_max,
            a_accel   = self._a_accel,
            a_brake   = self._a_brake,
            v_start   = 0.0,
            v_end     = 0.0,
        )
        self._arc_s      = arc_lengths(pts)
        self._closest_idx = 0

        v_peak = float(np.max(self._velocities))
        v_mean = float(np.mean(self._velocities))
        self.get_logger().info(
            f"Velocity profile ready — peak: {v_peak:.2f} m/s, "
            f"mean: {v_mean:.2f} m/s"
        )
        self._publish_speed_markers()

    def _on_vehicle_speed(self, msg: Float32) -> None:
        """Use fused speed from wheel encoder + IMU when use_vehicle_velocity_estimator is true."""
        self._current_v = msg.data

    def _on_odom(self, msg: Odometry) -> None:
        self._current_x = msg.pose.pose.position.x
        self._current_y = msg.pose.pose.position.y
        if not self._use_vehicle_velocity:
            self._current_v = math.sqrt(
                msg.twist.twist.linear.x ** 2 + msg.twist.twist.linear.y ** 2
            )

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._current_yaw = math.atan2(siny_cosp, cosy_cosp)

    # ── Control tick ──────────────────────────────────────────────────────────

    def _control_tick(self) -> None:
        if self._path_pts is None:
            return  # waiting for path

        n = len(self._path_pts)
        pos = np.array([self._current_x, self._current_y])

        # 1. Find closest waypoint (search from last known index)
        search_window = min(n, max(20, int(n * 0.1)))
        indices = np.arange(
            self._closest_idx,
            self._closest_idx + search_window
        ) % n
        dists = np.linalg.norm(self._path_pts[indices] - pos, axis=1)
        self._closest_idx = int(indices[np.argmin(dists)])

        # Check if path is complete (near the last waypoint)
        dist_to_end = np.linalg.norm(self._path_pts[-1] - pos)
        if dist_to_end < self._goal_tolerance and self._closest_idx > n // 2:
            self._publish_stop()
            self.get_logger().info("Path complete — stopping.")
            self._path_pts = None
            return

        # 2. Adaptive lookahead distance
        lookahead = (
            self._lookahead_base + self._lookahead_speed_gain * self._current_v
        )
        lookahead = float(np.clip(lookahead, self._min_lookahead, self._max_lookahead))

        # 3. Walk forward until arc-length ≥ lookahead
        carrot_idx = self._closest_idx
        s_start = self._arc_s[self._closest_idx]
        while carrot_idx < n - 1:
            if self._arc_s[carrot_idx] - s_start >= lookahead:
                break
            carrot_idx += 1

        carrot = self._path_pts[carrot_idx]

        # 4. Pure Pursuit steering (bicycle model)
        dx = carrot[0] - self._current_x
        dy = carrot[1] - self._current_y
        dist_to_carrot = math.sqrt(dx * dx + dy * dy)

        if dist_to_carrot < 1e-4:
            angular_z = 0.0
        else:
            # α: angle from car's heading to the carrot point
            alpha = math.atan2(dy, dx) - self._current_yaw
            # Normalise to [-π, π]
            alpha = math.atan2(math.sin(alpha), math.cos(alpha))
            # Curvature from Pure Pursuit: κ = 2 sin(α) / L
            curvature = 2.0 * math.sin(alpha) / dist_to_carrot
            # Clamp to physical turning limit: κ_max = 1 / min_turning_radius
            # min_turning_radius = wheelbase / tan(max_steer ≈ 0.52 rad)
            kappa_max = math.tan(0.52) / self._wheelbase
            curvature = float(np.clip(curvature, -kappa_max, kappa_max))
            angular_z = self._current_v * curvature

        # 5. Target velocity from profile with throttle-gain safety margin
        v_target = float(self._velocities[self._closest_idx]) * self._throttle_gain

        # 6. Publish cmd_vel
        cmd = Twist()
        cmd.linear.x  = v_target
        cmd.angular.z = angular_z
        self._cmd_pub.publish(cmd)

        # 7. Publish current speed for lap timer / telemetry
        speed_msg = Float32()
        speed_msg.data = float(self._current_v)
        self._speed_pub.publish(speed_msg)

        # 8. Publish carrot marker (every 5 ticks to reduce bandwidth)
        self._publish_carrot_marker(carrot)

    # ── Visualisation helpers ─────────────────────────────────────────────────

    def _publish_stop(self) -> None:
        self._cmd_pub.publish(Twist())

    def _publish_carrot_marker(self, carrot: np.ndarray) -> None:
        m = Marker()
        m.header.frame_id = self._path_frame
        m.header.stamp    = self.get_clock().now().to_msg()
        m.ns    = "carrot"
        m.id    = 0
        m.type  = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = float(carrot[0])
        m.pose.position.y = float(carrot[1])
        m.pose.position.z = 0.2
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.2
        m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)

        ma = MarkerArray()
        ma.markers.append(m)
        self._marker_pub.publish(ma)

    def _publish_speed_markers(self) -> None:
        """Colour-coded speed bars at each waypoint for RViz."""
        if self._path_pts is None or self._velocities is None:
            return

        v_max_profile = float(np.max(self._velocities)) + 1e-6
        ma = MarkerArray()

        for i, (pt, v) in enumerate(zip(self._path_pts, self._velocities)):
            ratio = v / v_max_profile          # 0 (slow, blue) → 1 (fast, red)
            m = Marker()
            m.header.frame_id = self._path_frame
            m.header.stamp    = self.get_clock().now().to_msg()
            m.ns    = "speed_profile"
            m.id    = i
            m.type  = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(pt[0])
            m.pose.position.y = float(pt[1])
            m.pose.position.z = float(v) * 0.05   # height = speed (scaled)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.07
            m.scale.z = max(0.02, float(v) * 0.05)
            m.color = ColorRGBA(
                r=float(ratio),
                g=float(1.0 - abs(2 * ratio - 1)),
                b=float(1.0 - ratio),
                a=0.8,
            )
            ma.markers.append(m)

        self._marker_pub.publish(ma)
        self.get_logger().info(
            f"Published speed-profile markers for {len(self._path_pts)} waypoints."
        )


def main(args=None):
    rclpy.init(args=args)
    node = RacingController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
