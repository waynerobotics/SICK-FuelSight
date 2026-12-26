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

# sick_generic_caller reads the config file and takes overrides as name:=value arguments.
OVERRIDES = {
    "hostname": ("192.168.0.1", "picoScan150 IP address (sensor default 192.168.0.1)."),
    "udp_receiver_ip": ("", "IP address of this PC on the sensor's network (scan data is sent here)."),
    "performanceprofilenumber": ("-1", "Performance profile number to set at startup; -1 keeps the sensor's setting."),
}


def generate_launch_description():
    config = os.path.join(get_package_share_directory("fuelsight_picoscan"), "config", "picoscan150.launch")
    args = [DeclareLaunchArgument(name, default_value=default, description=text)
            for name, (default, text) in OVERRIDES.items()]
    node = Node(
        package="sick_scan_xd",
        executable="sick_generic_caller",
        name="picoscan150",
        output="screen",
        arguments=[config] + [[f"{name}:=", LaunchConfiguration(name)] for name in OVERRIDES],
    )
    return LaunchDescription(args + [node])
