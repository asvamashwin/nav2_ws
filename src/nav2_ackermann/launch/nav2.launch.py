#!/usr/bin/env python3
"""
Autonomous navigation launch for the Ackermann car (Nav2 + AMCL).

Prerequisites
-------------
  A map must already be saved from a prior SLAM session:
      ros2 run nav2_map_server map_saver_cli -f ~/nav2_ws/maps/outdoor_map

Usage
-----
  ros2 launch nav2_ackermann nav2.launch.py \
      map:=/home/<user>/nav2_ws/maps/outdoor_map.yaml

  Then set a 2-D goal in RViz2 with the "Nav2 Goal" tool or the
  "2D Goal Pose" button.

Architecture
------------
  Gazebo sim  →  /scan, /odom, /tf, /clock  →  Nav2 stack
  Nav2 stack  →  /cmd_vel  →  Gazebo AckermannSteering plugin

Lifecycle groups
----------------
  localization : map_server, amcl
  navigation   : controller_server, smoother_server, planner_server,
                 behavior_server, bt_navigator, waypoint_follower,
                 velocity_smoother
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_pkg    = get_package_share_directory("nav2_ackermann")
    car_pkg     = get_package_share_directory("ackermann_car_description")
    nav2_params = os.path.join(nav2_pkg, "config", "nav2_params.yaml")
    rviz_config = os.path.join(nav2_pkg, "rviz",  "nav2.rviz")

    # ── Launch arguments ────────────────────────────────────────────────────
    map_arg = DeclareLaunchArgument(
        "map",
        default_value="",
        description="Full path to the map YAML file produced by map_saver_cli",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Open RViz2 with Nav2 panels (true/false)",
    )

    # ── Gazebo simulation (no built-in RViz) ────────────────────────────────
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(car_pkg, "launch", "gazebo_sim.launch.py")
        ),
        launch_arguments=[("use_rviz", "false")],
    )

    # ── Shared node parameters (sim time + map YAML) ─────────────────────────
    common_params = [nav2_params, {"use_sim_time": True}]

    # ── Localisation stack (map_server + amcl + lifecycle manager) ──────────
    # Delayed until sensor bridges are alive (gazebo_sim delays to ~8 s).
    localisation_group = TimerAction(
        period=10.0,
        actions=[
            GroupAction([
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name="map_server",
                    output="screen",
                    parameters=[
                        nav2_params,
                        {"use_sim_time": True, "yaml_filename": LaunchConfiguration("map")},
                    ],
                ),
                Node(
                    package="nav2_amcl",
                    executable="amcl",
                    name="amcl",
                    output="screen",
                    parameters=common_params,
                ),
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_localization",
                    output="screen",
                    parameters=[
                        {"use_sim_time": True,
                         "autostart":    True,
                         "node_names":   ["map_server", "amcl"]},
                    ],
                ),
            ])
        ],
    )

    # ── Navigation stack (all Nav2 nodes + lifecycle manager) ────────────────
    # Delayed slightly beyond localisation so map/AMCL are up first.
    navigation_group = TimerAction(
        period=12.0,
        actions=[
            GroupAction([
                Node(
                    package="nav2_controller",
                    executable="controller_server",
                    name="controller_server",
                    output="screen",
                    parameters=common_params,
                    remappings=[("cmd_vel", "/cmd_vel")],
                ),
                Node(
                    package="nav2_smoother",
                    executable="smoother_server",
                    name="smoother_server",
                    output="screen",
                    parameters=common_params,
                ),
                Node(
                    package="nav2_planner",
                    executable="planner_server",
                    name="planner_server",
                    output="screen",
                    parameters=common_params,
                ),
                Node(
                    package="nav2_behaviors",
                    executable="behavior_server",
                    name="behavior_server",
                    output="screen",
                    parameters=common_params,
                ),
                Node(
                    package="nav2_bt_navigator",
                    executable="bt_navigator",
                    name="bt_navigator",
                    output="screen",
                    parameters=common_params,
                ),
                Node(
                    package="nav2_waypoint_follower",
                    executable="waypoint_follower",
                    name="waypoint_follower",
                    output="screen",
                    parameters=common_params,
                ),
                Node(
                    package="nav2_velocity_smoother",
                    executable="velocity_smoother",
                    name="velocity_smoother",
                    output="screen",
                    parameters=common_params,
                    remappings=[
                        ("cmd_vel",        "/cmd_vel_nav"),
                        ("cmd_vel_smoothed", "/cmd_vel"),
                    ],
                ),
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_navigation",
                    output="screen",
                    parameters=[
                        {"use_sim_time": True,
                         "autostart":    True,
                         "node_names": [
                             "controller_server",
                             "smoother_server",
                             "planner_server",
                             "behavior_server",
                             "bt_navigator",
                             "waypoint_follower",
                             "velocity_smoother",
                         ]},
                    ],
                ),
            ])
        ],
    )

    # ── RViz2 with Nav2 panels ───────────────────────────────────────────────
    rviz_node = TimerAction(
        period=13.0,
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
        map_arg,
        use_rviz_arg,
        gazebo_launch,
        localisation_group,
        navigation_group,
        rviz_node,
    ])
