"""FuelSight bringup: drivers (real only), mapping and rviz. Never starts Isaac Sim.

  ros2 launch fuelsight_bringup bringup.launch.py mode:=sim  [rviz:=true] [mapping:=true]
  ros2 launch fuelsight_bringup bringup.launch.py mode:=real hostname:=<sensor IP> udp_receiver_ip:=<PC IP>

mode:=sim  : no drivers; use_sim_time. Start the scene first, in the sim terminal:
             pixi run -e sim sim-live tools/live/drone.py
mode:=real : starts the picoScan150 driver (fuelsight_picoscan). UNTESTED: the drone pose (drone/odom ->
             drone/base_link, PX4/MAVROS) and the mount TF (X650 URDF) aren't launched yet.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Files
    picoscan_launch_file = os.path.join(
        get_package_share_directory("fuelsight_picoscan"), "launch", "picoscan.launch.py")
    mapping_launch_file = os.path.join(
        get_package_share_directory("fuelsight_mapping"), "launch", "mapping.launch.py")
    rviz_config = os.path.join(get_package_share_directory("fuelsight_bringup"), "rviz", "fuelsight.rviz")

    # Arguments
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="sim",
        choices=["sim", "real"],
        description="sim: against Isaac Sim's topics; real: start the drivers.",
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true", description="Start rviz2.")
    mapping_arg = DeclareLaunchArgument("mapping", default_value="true", description="Start fuelsight_mapping.")
    hostname_arg = DeclareLaunchArgument(
        "hostname", default_value="192.168.0.1", description="mode:=real: picoScan150 IP.")
    udp_receiver_ip_arg = DeclareLaunchArgument(
        "udp_receiver_ip", default_value="", description="mode:=real: this PC's IP.")

    # Values that follow from mode
    is_sim = EqualsSubstitution(LaunchConfiguration("mode"), "sim")
    is_real = EqualsSubstitution(LaunchConfiguration("mode"), "real")
    use_sim_time = IfElseSubstitution(is_sim, "true", "false")

    # Included launch files
    picoscan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(picoscan_launch_file),
        launch_arguments={
            "hostname": LaunchConfiguration("hostname"),
            "udp_receiver_ip": LaunchConfiguration("udp_receiver_ip"),
        }.items(),
        condition=IfCondition(is_real),
    )
    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mapping_launch_file),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration("mapping")),
    )

    # Nodes
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([
        mode_arg,
        rviz_arg,
        mapping_arg,
        hostname_arg,
        udp_receiver_ip_arg,
        picoscan_launch,
        mapping_launch,
        rviz_node,
    ])
