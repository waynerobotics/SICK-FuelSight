"""Real picoScan150 through sick_scan_xd, with FuelSight's frame and topics (config/picoscan150.launch).

  ros2 launch fuelsight_picoscan picoscan.launch.py hostname:=192.168.0.1 udp_receiver_ip:=<this PC's IP>

Publishes /fuelsight/drone/points (PointCloud2, full frame) and /fuelsight/drone/scan (LaserScan), frame
picoscan150, the same as the sim's default (full scans). No TF: base_link -> picoscan150 comes from the URDF.
UNTESTED on the real sensor.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Files
    driver_config = os.path.join(
        get_package_share_directory("fuelsight_picoscan"), "config", "picoscan150.launch")

    # Arguments
    hostname_arg = DeclareLaunchArgument(
        "hostname",
        default_value="192.168.0.1",
        description="picoScan150 IP address (sensor default 192.168.0.1).",
    )
    udp_receiver_ip_arg = DeclareLaunchArgument(
        "udp_receiver_ip",
        default_value="",
        description="IP address of this PC on the sensor's network (scan data is sent here).",
    )
    performance_profile_arg = DeclareLaunchArgument(
        "performanceprofilenumber",
        default_value="-1",
        description="Performance profile number to set at startup; -1 keeps the sensor's setting.",
    )

    # Nodes
    # sick_generic_caller takes its config file and overrides as plain name:=value arguments, not ROS parameters.
    picoscan_node = Node(
        package="sick_scan_xd",
        executable="sick_generic_caller",
        name="picoscan150",
        output="screen",
        arguments=[
            driver_config,
            ["hostname:=", LaunchConfiguration("hostname")],
            ["udp_receiver_ip:=", LaunchConfiguration("udp_receiver_ip")],
            ["performanceprofilenumber:=", LaunchConfiguration("performanceprofilenumber")],
        ],
    )

    return LaunchDescription([
        hostname_arg,
        udp_receiver_ip_arg,
        performance_profile_arg,
        picoscan_node,
    ])
