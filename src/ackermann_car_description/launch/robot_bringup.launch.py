#!/usr/bin/env python3
"""Launch robot_state_publisher, joint_state_publisher (or GUI), and RViz (no Gazebo)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory("ackermann_car_description")
    xacro_path = os.path.join(pkg_share, "urdf", "ackermann_car.urdf.xacro")
    rviz_config = os.path.join(pkg_share, "rviz", "display.rviz")

    use_gui = LaunchConfiguration("use_gui")
    use_rviz = LaunchConfiguration("use_rviz")

    robot_description_raw = xacro.process_file(xacro_path).toxml()

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description_raw}],
    )

    joint_state_publisher_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        condition=LaunchConfigurationEquals("use_gui", "false"),
    )

    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        condition=LaunchConfigurationEquals("use_gui", "true"),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        condition=LaunchConfigurationEquals("use_rviz", "true"),
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_gui", default_value="true",
                              description="Use joint_state_publisher_gui (true) or headless joint_state_publisher (false)"),
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="Launch RViz2"),
        robot_state_publisher_node,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,
    ])
