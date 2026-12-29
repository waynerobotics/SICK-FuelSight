"""Shows the X650 URDF in Foxglove, on its own (no sim or drone).

  ros2 launch fuelsight_drone display.launch.py

Foxglove: open ws://localhost:8765, add a 3D panel, display frame drone/base_link.
Don't run it next to fuelsight_dog's display.launch.py: both publish /robot_description.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

JOINT_STATES = [("joint_states", "/fuelsight/drone/joint_states")]


def generate_launch_description():
    path = os.path.join(get_package_share_directory("fuelsight_drone"), "urdf", "x650_description.urdf")
    with open(path, encoding="utf-8") as f:
        urdf = f.read()
    return LaunchDescription([
        DeclareLaunchArgument("foxglove_address", default_value="127.0.0.1",
                              description="0.0.0.0 accepts other machines; clients can publish topics."),
        DeclareLaunchArgument("foxglove_port", default_value="8765", description="foxglove_bridge port."),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="x650_state_publisher",
            output="screen",
            parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}],
            remappings=JOINT_STATES,
        ),
        # Holds the propeller joints at zero, so their frames exist.
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="x650_preview_joints",
            remappings=JOINT_STATES,
        ),
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[{
                "address": LaunchConfiguration("foxglove_address"),
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
            }],
        ),
    ])
