#!/usr/bin/env python3
"""
SLAM mapping launch for the Ackermann car.

Workflow
--------
1. Run this launch file to start Gazebo + SLAM Toolbox.
2. Drive the car with a teleop node (e.g. teleop_twist_keyboard) to build the map.
3. Save the map:
       ros2 run nav2_map_server map_saver_cli -f ~/nav2_ws/maps/outdoor_map
4. Use nav2.launch.py for subsequent autonomous navigation runs.

Topics assumed
--------------
  /scan          – RPLidar A2 laser scan (GZ→ROS bridge)
  /odom          – ground-truth odometry (GZ→ROS bridge)
  /tf            – odom → base_footprint TF (GZ→ROS bridge)
  /clock         – sim clock (GZ→ROS bridge)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_pkg      = get_package_share_directory("nav2_ackermann")
    car_pkg       = get_package_share_directory("ackermann_car_description")
    slam_params   = os.path.join(nav2_pkg, "config", "slam_params.yaml")
    rviz_config   = os.path.join(nav2_pkg, "rviz",   "nav2.rviz")

    # ── Launch arguments ────────────────────────────────────────────────────
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Open RViz2 alongside Gazebo and SLAM (true/false)",
    )

    # ── Gazebo simulation (no RViz – we launch our own below) ───────────────
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(car_pkg, "launch", "gazebo_sim.launch.py")
        ),
        launch_arguments=[("use_rviz", "false")],
    )

    # ── SLAM Toolbox – online async mode ────────────────────────────────────
    # Delayed so the /scan and /tf topics are alive before SLAM starts.
    slam_node = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[slam_params, {"use_sim_time": True}],
            )
        ],
    )

    # ── RViz2 (delayed until SLAM produces /map) ─────────────────────────────
    rviz_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("use_rviz")),
            )
        ],
    )

    return LaunchDescription([
        use_rviz_arg,
        gazebo_launch,
        slam_node,
        rviz_node,
    ])
