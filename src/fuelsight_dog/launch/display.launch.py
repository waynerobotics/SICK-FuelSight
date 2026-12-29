"""Shows the Go2 in Foxglove (or rviz): /robot_description and per-link TF under dog/.

  ros2 launch fuelsight_dog display.launch.py                       # model only, standing pose
  ros2 launch fuelsight_dog display.launch.py use_sim_time:=true    # with the Go2 sim scene, legs follow the sim
  ros2 launch fuelsight_dog display.launch.py preview:=false        # with a real Go2's joint states

Foxglove: open ws://localhost:8765, add a 3D panel, display frame dog/base_link (or world with the sim).
Leg angles come from /fuelsight/go2/joint_states. dog/odom -> dog/base_link comes from the sim, not from here.
Don't run it next to fuelsight_drone's display.launch.py: both publish /robot_description.
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PREFIX = "dog/"
JOINT_STATES = "/fuelsight/go2/joint_states"
STAND = {"hip": 0.0, "thigh": 0.8, "calf": -1.5}  # preview pose only [rad]


def go2_urdf():
    """Unitree's URDF with FuelSight's frame names.

    - Links get the dog/ prefix in the URDF itself, so viewers need no TF-prefix setting.
    - dog/base_link (the frame the sim's odometry uses) is added as the root, at Unitree's `base`.
    - Mesh visuals lose their <material>: the .dae files have their own colours, and a URDF material can
      override them with a single one.
    """
    path = os.path.join(get_package_share_directory("fuelsight_dog"), "urdf", "go2_description.urdf")
    robot = ET.parse(path).getroot()
    for link in robot.findall("link"):
        link.set("name", PREFIX + link.get("name"))
        for visual in link.findall("visual"):
            if visual.find("geometry/mesh") is not None:
                for material in visual.findall("material"):
                    visual.remove(material)
    for end in robot.findall("joint/parent") + robot.findall("joint/child"):
        end.set("link", PREFIX + end.get("link"))
    ET.SubElement(robot, "link", name=f"{PREFIX}base_link")
    joint = ET.SubElement(robot, "joint", name="base_link_joint", type="fixed")
    ET.SubElement(joint, "parent", link=f"{PREFIX}base_link")
    ET.SubElement(joint, "child", link=f"{PREFIX}base")
    return ET.tostring(robot, encoding="unicode")


def generate_launch_description():
    sim_time = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    stand = {f"zeros.{leg}_{part}_joint": angle for leg in ("FL", "FR", "RL", "RR") for part, angle in STAND.items()}
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", description="true against Isaac Sim (/clock)."),
        DeclareLaunchArgument("preview", default_value=NotSubstitution(LaunchConfiguration("use_sim_time")),
                              description="Publish a fixed standing pose. Off with use_sim_time; set false for a robot."),
        DeclareLaunchArgument("foxglove", default_value="true", description="Start foxglove_bridge."),
        DeclareLaunchArgument("foxglove_address", default_value="127.0.0.1",
                              description="0.0.0.0 accepts other machines; clients can publish topics (cmd_vel)."),
        DeclareLaunchArgument("foxglove_port", default_value="8765", description="foxglove_bridge port."),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="go2_state_publisher",
            output="screen",
            parameters=[{"robot_description": ParameterValue(go2_urdf(), value_type=str)}, sim_time],
            remappings=[("joint_states", JOINT_STATES)],
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="go2_preview_joints",
            parameters=[stand, sim_time],
            remappings=[("joint_states", JOINT_STATES)],
            condition=IfCondition(LaunchConfiguration("preview")),
        ),
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[{
                "address": LaunchConfiguration("foxglove_address"),
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
            }, sim_time],
            condition=IfCondition(LaunchConfiguration("foxglove")),
        ),
    ])
