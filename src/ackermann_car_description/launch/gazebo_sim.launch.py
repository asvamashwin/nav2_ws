#!/usr/bin/env python3
"""Launch Ignition Fortress, spawn Ackermann car, robot_state_publisher, ros_gz_bridge, RViz."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory("ackermann_car_description")
    xacro_path = os.path.join(pkg_share, "urdf", "ackermann_car.urdf.xacro")
    gz_bridge_config = os.path.join(pkg_share, "config", "gz_bridge.yaml")
    world_sdf = os.path.join(pkg_share, "config", "outdoor_world.sdf")
    rviz_config = os.path.join(pkg_share, "rviz", "display.rviz")

    robot_description_raw = xacro.process_file(xacro_path).toxml()

    use_rviz = LaunchConfiguration("use_rviz")

    # ── Ignition Fortress ──────────────────────────────────────────────────
    try:
        ros_gz_share = get_package_share_directory("ros_gz_sim")
        gz_launch = os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")
        use_gz_launch_file = os.path.isfile(gz_launch)
    except Exception:
        use_gz_launch_file = False

    if use_gz_launch_file:
        gazebo_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments=[("gz_args", [world_sdf, " -r"])],
        )
    else:
        gazebo_action = ExecuteProcess(
            cmd=["ign", "gazebo", world_sdf, "-r"],
            output="screen",
            shell=False,
        )

    # ── Clock bridge (starts immediately so use_sim_time nodes work) ───────
    clock_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
    )

    # ── TF frame remap (strip Gazebo model-name prefix from frame IDs) ────
    tf_remap_node = Node(
        package="ackermann_car_description",
        executable="tf_frame_remap.py",
        name="tf_frame_remap",
        output="screen",
        parameters=[{"model_name": "ackermann_car", "use_sim_time": True}],
    )

    # ── robot_state_publisher ──────────────────────────────────────────────
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description_raw, "use_sim_time": True}],
    )

    # ── Spawn model (t=4s: Gazebo needs time to load) ─────────────────────
    spawn_node = TimerAction(
        period=4.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "run", "ros_gz_sim", "create",
                    "-topic", "/robot_description",
                    "-name", "ackermann_car",
                    "-z", "0.001",
                ],
                output="screen",
                shell=False,
            ),
        ],
    )

    # ── Sensor bridge (t=7s: model must be spawned first) ──────────────────
    sensor_bridge_node = TimerAction(
        period=7.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="sensor_bridge",
                output="screen",
                parameters=[{"config_file": gz_bridge_config, "use_sim_time": True}],
            ),
        ],
    )

    # ── RViz (t=8s: after clock + sensor bridges are up) ───────────────────
    rviz_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(use_rviz),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Launch RViz2 alongside Gazebo (true/false)",
        ),
        gazebo_action,
        clock_bridge_node,
        tf_remap_node,
        robot_state_publisher_node,
        spawn_node,
        sensor_bridge_node,
        rviz_node,
    ])
