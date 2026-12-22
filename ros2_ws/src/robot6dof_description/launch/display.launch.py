"""Show the arm in RViz with sliders for every joint.

    ros2 launch robot6dof_description display.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("robot6dof_description")
    with open(os.path.join(share, "urdf", "robot6dof.urdf"), encoding="utf-8") as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "display.rviz")]),
    ])
