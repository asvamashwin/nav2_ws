#!/usr/bin/env python3
"""
velocity_estimator_node.py — Speed and velocity from wheels + 6-axis IMU.

Uses:
  - /joint_states: rear wheel angular velocity (rad/s) → linear speed = wheel_radius * omega.
  - Optionally /imu: linear acceleration (body frame) fused with wheel speed to reduce lag
    and improve response (complementary filter; wheel primary to avoid drift).

Encoder constants (for future tick-based input):
  - 12 ticks per motor shaft revolution
  - 8 motor shaft revolutions per rear wheel revolution → 96 ticks per wheel rev.
  - Linear speed = (ticks_per_second / 96) * (2 * pi * wheel_radius)
  - Rear wheel RPM = (ticks_per_second / 96) * 60

Publishes: /vehicle/speed (Float32), /vehicle/velocity_estimate (TwistStamped),
           /vehicle/rear_wheel_rpm (Float32).
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float32


# Encoder math: 1 wheel rev = 8 shaft revs = 8 * 12 = 96 ticks
TICKS_PER_WHEEL_REV = 12 * 8  # 96


class VelocityEstimatorNode(Node):
    def __init__(self) -> None:
        super().__init__("velocity_estimator")

        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("encoder_ticks_per_shaft_rev", 12)
        self.declare_parameter("shaft_revs_per_wheel_rev", 8)
        self.declare_parameter("rear_left_wheel_joint", "rear_left_wheel_joint")
        self.declare_parameter("rear_right_wheel_joint", "rear_right_wheel_joint")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("speed_topic", "/vehicle/speed")
        self.declare_parameter("velocity_topic", "/vehicle/velocity_estimate")
        self.declare_parameter("rpm_topic", "/vehicle/rear_wheel_rpm")
        self.declare_parameter("use_imu_fusion", True)
        self.declare_parameter("imu_blend", 0.10)
        self.declare_parameter("imu_forward_axis", 1)
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("use_sim_time", True)

        self._wheel_radius = self.get_parameter("wheel_radius").get_parameter_value().double_value
        self._rear_left_name = self.get_parameter("rear_left_wheel_joint").get_parameter_value().string_value
        self._rear_right_name = self.get_parameter("rear_right_wheel_joint").get_parameter_value().string_value
        self._use_imu_fusion = self.get_parameter("use_imu_fusion").get_parameter_value().bool_value
        self._imu_blend = self.get_parameter("imu_blend").get_parameter_value().double_value
        self._imu_forward = self.get_parameter("imu_forward_axis").get_parameter_value().integer_value
        publish_rate = self.get_parameter("publish_rate").get_parameter_value().double_value

        self._speed_pub = self.create_publisher(Float32, self.get_parameter("speed_topic").get_parameter_value().string_value, 10)
        self._vel_pub = self.create_publisher(
            TwistStamped,
            self.get_parameter("velocity_topic").get_parameter_value().string_value,
            10,
        )
        self._rpm_pub = self.create_publisher(Float32, self.get_parameter("rpm_topic").get_parameter_value().string_value, 10)

        self.create_subscription(
            JointState,
            self.get_parameter("joint_states_topic").get_parameter_value().string_value,
            self._on_joint_states,
            10,
        )
        self.create_subscription(
            Imu,
            self.get_parameter("imu_topic").get_parameter_value().string_value,
            self._on_imu,
            10,
        )

        self._wheel_speed: float | None = None  # m/s from wheels
        self._wheel_rpm: float | None = None   # rear wheel RPM (average)
        self._imu_integrated_speed: float = 0.0
        self._imu_seeded: bool = False  # seed from wheel once to avoid initial jump
        self._last_imu_time: rclpy.time.Time | None = None
        self._last_odom_time: rclpy.time.Time | None = None

        self._timer = self.create_timer(1.0 / publish_rate, self._publish_estimate)
        self.get_logger().info(
            "Velocity estimator: wheel (joint_states) + IMU fusion. "
            "Encoder: 12 ticks/shaft rev, 8 shaft rev/wheel rev → 96 ticks/wheel rev."
        )

    def _on_joint_states(self, msg: JointState) -> None:
        if not msg.name or not msg.velocity:
            return
        try:
            left_idx = msg.name.index(self._rear_left_name)
            right_idx = msg.name.index(self._rear_right_name)
        except ValueError:
            return
        if left_idx >= len(msg.velocity) or right_idx >= len(msg.velocity):
            return
        omega_left = msg.velocity[left_idx]
        omega_right = msg.velocity[right_idx]
        # Average both rear wheels (rad/s); linear speed = radius * |omega|
        omega_avg = (omega_left + omega_right) * 0.5
        self._wheel_speed = self._wheel_radius * abs(omega_avg)
        # Rear wheel RPM = rad/s * 60 / (2*pi)
        self._wheel_rpm = abs(omega_avg) * 60.0 / (2.0 * math.pi)
        self._last_odom_time = self.get_clock().now()
        if self._use_imu_fusion and not self._imu_seeded:
            self._imu_integrated_speed = self._wheel_speed
            self._imu_seeded = True

    def _on_imu(self, msg: Imu) -> None:
        if not self._use_imu_fusion:
            return
        # 6-axis IMU: linear acceleration (body frame), angular velocity
        # Forward acceleration (ROS REP-145: x forward)
        ax = msg.linear_acceleration.x * self._imu_forward
        now = self.get_clock().now()
        if self._last_imu_time is not None:
            dt = (now - self._last_imu_time).nanoseconds / 1e9
            if dt > 0 and dt < 0.5:
                self._imu_integrated_speed += ax * dt
                # Pull toward wheel speed to remove drift (complementary)
                if self._wheel_speed is not None:
                    self._imu_integrated_speed = (
                        (1.0 - self._imu_blend) * self._imu_integrated_speed
                        + self._imu_blend * self._wheel_speed
                    )
                # Clamp to reasonable range
                self._imu_integrated_speed = max(-5.0, min(5.0, self._imu_integrated_speed))
        self._last_imu_time = now

    def _get_fused_speed(self) -> float:
        if self._wheel_speed is None:
            if self._use_imu_fusion:
                return self._imu_integrated_speed
            return 0.0
        if not self._use_imu_fusion:
            return self._wheel_speed
        return (1.0 - self._imu_blend) * self._wheel_speed + self._imu_blend * self._imu_integrated_speed

    def _publish_estimate(self) -> None:
        speed = self._get_fused_speed()
        stamp = self.get_clock().now().to_msg()

        speed_msg = Float32()
        speed_msg.data = float(speed)
        self._speed_pub.publish(speed_msg)

        vel = TwistStamped()
        vel.header.stamp = stamp
        vel.header.frame_id = "base_footprint"
        vel.twist.linear.x = float(speed)
        vel.twist.linear.y = 0.0
        vel.twist.linear.z = 0.0
        vel.twist.angular.x = 0.0
        vel.twist.angular.y = 0.0
        vel.twist.angular.z = 0.0
        self._vel_pub.publish(vel)

        if self._wheel_rpm is not None:
            rpm_msg = Float32()
            rpm_msg.data = float(self._wheel_rpm)
            self._rpm_pub.publish(rpm_msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VelocityEstimatorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
