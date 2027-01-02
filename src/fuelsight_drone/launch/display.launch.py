"""Shows the X650 URDF in Foxglove, on its own (no sim or drone).

  ros2 launch fuelsight_drone display.launch.py

Foxglove: open ws://localhost:8765, add a 3D panel, display frame drone/base_link.
Don't run it next to fuelsight_dog's display.launch.py: both publish /robot_description.
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Files
    # xacro: the URDF includes the picoScan150 macro from fuelsight_picoscan.
    urdf_file = os.path.join(get_package_share_directory("fuelsight_drone"), "urdf", "x650.urdf.xacro")
    robot_description = xacro.process_file(urdf_file).toxml()

    # Arguments
    foxglove_address_arg = DeclareLaunchArgument(
        "foxglove_address",
        default_value="127.0.0.1",
        description="0.0.0.0 accepts other machines; clients can publish topics.",
    )
    foxglove_port_arg = DeclareLaunchArgument(
        "foxglove_port", default_value="8765", description="foxglove_bridge port.")

    # Nodes
    joint_states_remapping = ("joint_states", "/fuelsight/drone/joint_states")
    state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="x650_state_publisher",
        output="screen",
        parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
        remappings=[joint_states_remapping],
    )
    # Holds the propeller joints at zero, so their frames exist.
    preview_joints_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="x650_preview_joints",
        remappings=[joint_states_remapping],
    )
    foxglove_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[{
            "address": LaunchConfiguration("foxglove_address"),
            "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
        }],
    )

    return LaunchDescription([
        foxglove_address_arg,
        foxglove_port_arg,
        state_publisher_node,
        preview_joints_node,
        foxglove_node,
    ])
