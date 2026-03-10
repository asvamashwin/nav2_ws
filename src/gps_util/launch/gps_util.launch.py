#!/usr/bin/env python3
"""Launch GPS pose publisher (and optional waypoint recorder)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("gps_util")
    config = os.path.join(pkg, "config", "gps_origin.yaml")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use simulation time"
    )
    record_arg = DeclareLaunchArgument(
        "record", default_value="false", description="Run waypoint recorder node"
    )

    gps_pose_node = Node(
        package="gps_util",
        executable="gps_pose_publisher_node.py",
        name="gps_pose_publisher",
        output="screen",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    gps_recorder_node = Node(
        package="gps_util",
        executable="gps_waypoint_recorder_node.py",
        name="gps_waypoint_recorder",
        output="screen",
        parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("record")),
    )

    return LaunchDescription([
        use_sim_time_arg,
        record_arg,
        gps_pose_node,
        gps_recorder_node,
    ])
