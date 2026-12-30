"""3D map from the picoScan150's PointCloud2, using TF (octomap_server; skeleton).

  ros2 launch fuelsight_mapping mapping.launch.py [points:=/fuelsight/drone/points] [use_sim_time:=true]

Needs TF from the cloud's frame (picoscan150) to the map frame (drone/odom). Uses PointCloud2, not
LaserScan: in sim, Isaac's LaserScan angles are wrong (docs/picoScan/README.md). Ladder-fuel metrics come later.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Files
    octomap_config = os.path.join(get_package_share_directory("fuelsight_mapping"), "config", "octomap.yaml")

    # Arguments
    points_arg = DeclareLaunchArgument(
        "points", default_value="/fuelsight/drone/points", description="PointCloud2 input.")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="false", description="true against Isaac Sim (/clock).")

    # Nodes
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    octomap_node = Node(
        package="octomap_server",
        executable="octomap_server_node",
        name="octomap_server",
        output="screen",
        parameters=[octomap_config, {"use_sim_time": use_sim_time}],
        remappings=[("cloud_in", LaunchConfiguration("points"))],
    )

    return LaunchDescription([
        points_arg,
        use_sim_time_arg,
        octomap_node,
    ])
