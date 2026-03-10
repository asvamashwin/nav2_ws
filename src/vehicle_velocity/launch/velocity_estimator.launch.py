#!/usr/bin/env python3
"""Launch the velocity estimator (wheel + IMU fusion)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("vehicle_velocity")
    config = os.path.join(pkg, "config", "velocity_estimator.yaml")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use simulation time"
    )

    node = Node(
        package="vehicle_velocity",
        executable="velocity_estimator_node.py",
        name="velocity_estimator",
        output="screen",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    return LaunchDescription([use_sim_time_arg, node])
