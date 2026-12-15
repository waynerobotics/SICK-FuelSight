#!/usr/bin/env bash
# Sourced by pixi when the `sim` environment activates (Linux).
#
# Isaac Sim 5.1 ships its own ROS 2 Jazzy libraries (Python 3.11 build). No system
# or RoboStack ROS is sourced in this environment; Kit must find the bundled
# libraries on LD_LIBRARY_PATH before it starts, per NVIDIA's ROS 2 install docs.

export ROS_DISTRO="${FUELSIGHT_SIM_ROS_DISTRO:-jazzy}"
fuelsight_ros_lib="${CONDA_PREFIX:-}/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/${ROS_DISTRO}/lib"
if [[ -d "${fuelsight_ros_lib}" ]]; then
    case ":${LD_LIBRARY_PATH:-}:" in
        *":${fuelsight_ros_lib}:"*) ;;
        *) export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+${LD_LIBRARY_PATH}:}${fuelsight_ros_lib}" ;;
    esac
fi
unset fuelsight_ros_lib
