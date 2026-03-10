#!/usr/bin/env python3
"""
racing.launch.py — F1-style autonomous racing launch.

Starts:
  1. Gazebo simulation (outdoor_world, Ackermann car)
  2. velocity_estimator  — speed from wheel (joint_states) + 6-axis IMU fusion
  3. racing_line_node   — optimises and publishes the racing line
  4. racing_controller  — adaptive pure-pursuit (uses /vehicle/speed when enabled)
  5. lap_timer          — lap detection and telemetry
  6. RViz2              — with the Nav2 RViz config (shows racing line, speed bars, carrot)

Usage
-----
  # With the built-in oval demo track:
  ros2 launch f1_racing racing.launch.py

  # With a custom track YAML:
  ros2 launch f1_racing racing.launch.py \
      track_file:=/path/to/your/track.yaml

  # Disable RViz:
  ros2 launch f1_racing racing.launch.py use_rviz:=false

  # Skip racing line optimisation (faster startup):
  ros2 launch f1_racing racing.launch.py optimise:=false

Track YAML format
-----------------
  waypoints:
    - [x0, y0]
    - [x1, y1]
    ...
  Or simply a flat list: [[x0,y0], [x1,y1], ...]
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
    f1_pkg   = get_package_share_directory("f1_racing")
    nav2_pkg = get_package_share_directory("nav2_ackermann")
    car_pkg  = get_package_share_directory("ackermann_car_description")
    vel_pkg  = get_package_share_directory("vehicle_velocity")

    racing_params = os.path.join(f1_pkg,   "config", "racing_params.yaml")
    rviz_config   = os.path.join(nav2_pkg, "rviz",   "nav2.rviz")

    # ── Launch arguments ────────────────────────────────────────────────────
    track_file_arg = DeclareLaunchArgument(
        "track_file",
        default_value="",
        description=(
            "Full path to a YAML track-waypoints file. "
            "Leave empty to use the built-in oval demo."
        ),
    )
    optimise_arg = DeclareLaunchArgument(
        "optimise",
        default_value="true",
        description="Run minimum-curvature racing line optimisation (true/false).",
    )
    throttle_gain_arg = DeclareLaunchArgument(
        "throttle_gain",
        default_value="0.85",
        description="Speed multiplier: 1.0 = full F1 mode, <1.0 = safety margin.",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Open RViz2 with racing visualisation (true/false).",
    )

    # ── Gazebo simulation (no built-in RViz) ────────────────────────────────
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(car_pkg, "launch", "gazebo_sim.launch.py")
        ),
        launch_arguments=[("use_rviz", "false")],
    )

    velocity_estimator_params = os.path.join(vel_pkg, "config", "velocity_estimator.yaml")
    velocity_estimator_node = TimerAction(
        period=9.0,
        actions=[
            Node(
                package="vehicle_velocity",
                executable="velocity_estimator_node.py",
                name="velocity_estimator",
                output="screen",
                parameters=[
                    velocity_estimator_params,
                    {"use_sim_time": True},
                ],
            )
        ],
    )

    # ── Racing line node (t=10s: sensors must be alive before publishing) ───
    racing_line_node = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="f1_racing",
                executable="racing_line_node.py",
                name="racing_line_node",
                output="screen",
                parameters=[
                    racing_params,
                    {
                        "use_sim_time": True,
                        "track_file":   LaunchConfiguration("track_file"),
                        "optimise":     LaunchConfiguration("optimise"),
                    },
                ],
            )
        ],
    )

    # ── Racing controller (t=11s: after racing line is published) ────────────
    racing_controller_node = TimerAction(
        period=11.0,
        actions=[
            Node(
                package="f1_racing",
                executable="racing_controller_node.py",
                name="racing_controller",
                output="screen",
                parameters=[
                    racing_params,
                    {
                        "use_sim_time":  True,
                        "throttle_gain": LaunchConfiguration("throttle_gain"),
                    },
                ],
            )
        ],
    )

    # ── Lap timer (t=11s: alongside the controller) ──────────────────────────
    lap_timer_node = TimerAction(
        period=11.0,
        actions=[
            Node(
                package="f1_racing",
                executable="lap_timer_node.py",
                name="lap_timer",
                output="screen",
                parameters=[racing_params, {"use_sim_time": True}],
            )
        ],
    )

    # ── RViz2 (t=12s: after everything is publishing) ───────────────────────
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
        track_file_arg,
        optimise_arg,
        throttle_gain_arg,
        use_rviz_arg,
        gazebo_launch,
        velocity_estimator_node,
        racing_line_node,
        racing_controller_node,
        lap_timer_node,
        rviz_node,
    ])
