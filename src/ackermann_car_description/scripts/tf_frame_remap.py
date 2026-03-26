#!/usr/bin/env python3
"""
tf_frame_remap.py — Relay TF frames from Gazebo-namespaced to standard ROS names.

Ignition Gazebo Fortress prepends the model name to all frame IDs published by
its OdometryPublisher plugin (e.g. ``ackermann_car/odom`` instead of ``odom``).
This node subscribes to ``/tf`` and republishes any transforms whose frame_id
or child_frame_id carry the model prefix, stripping it so downstream consumers
(Nav2, SLAM Toolbox, RViz, etc.) see the standard ``odom`` and ``base_footprint``
frames they expect.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class TfFrameRemap(Node):
    def __init__(self) -> None:
        super().__init__("tf_frame_remap")

        self.declare_parameter("model_name", "ackermann_car")

        model = self.get_parameter("model_name").get_parameter_value().string_value
        self._prefix = f"{model}/"

        self._pub = self.create_publisher(TFMessage, "/tf", 10)
        self.create_subscription(TFMessage, "/tf", self._on_tf, 10)

        self.get_logger().info(
            f"Relaying TF frames: stripping '{self._prefix}' prefix"
        )

    def _on_tf(self, msg: TFMessage) -> None:
        remapped = TFMessage()
        for t in msg.transforms:
            if not (t.header.frame_id.startswith(self._prefix)
                    or t.child_frame_id.startswith(self._prefix)):
                continue

            from copy import deepcopy
            rt = deepcopy(t)
            if rt.header.frame_id.startswith(self._prefix):
                rt.header.frame_id = rt.header.frame_id[len(self._prefix):]
            if rt.child_frame_id.startswith(self._prefix):
                rt.child_frame_id = rt.child_frame_id[len(self._prefix):]
            remapped.transforms.append(rt)

        if remapped.transforms:
            self._pub.publish(remapped)


def main(args=None):
    rclpy.init(args=args)
    node = TfFrameRemap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
