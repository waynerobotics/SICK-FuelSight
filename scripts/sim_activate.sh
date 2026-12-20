#!/usr/bin/env bash
# Sourced by pixi when the `sim` environment activates.
#
# Isaac Sim 6.2 ships its own ROS 2 Jazzy libraries (isaacsim.ros2.core/jazzy/lib) and
# configures them itself when ROS_DISTRO is unset: it then puts its internal libraries on
# the path at startup. If ROS_DISTRO is set, the bridge instead expects the caller to have
# sourced a matching ROS install, which this environment never does. So clear any ROS
# variables inherited from a shell that sourced ROS (e.g. /opt/ros/jazzy in .bashrc).
#
# The distro itself is pinned with the Kit setting in FUELSIGHT_KIT_ROS (pixi.toml), so
# the choice does not depend on the host's Ubuntu release.
# ROS_DOMAIN_ID and RMW_IMPLEMENTATION are kept: they must match the ROS terminal.

unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
      CMAKE_PREFIX_PATH ROS_PACKAGE_PATH

# Drop a sourced ROS install's lib/ and site-packages from the search paths.
fuelsight_strip_ros() {
    local IFS=':' out='' part
    for part in $1; do
        case "${part}" in
            /opt/ros/*|*/install/*/lib*|*/install/lib*) ;;
            *) out="${out:+${out}:}${part}" ;;
        esac
    done
    printf '%s' "${out}"
}
export LD_LIBRARY_PATH="$(fuelsight_strip_ros "${LD_LIBRARY_PATH:-}")"
export PYTHONPATH="$(fuelsight_strip_ros "${PYTHONPATH:-}")"
[[ -z "${LD_LIBRARY_PATH}" ]] && unset LD_LIBRARY_PATH
[[ -z "${PYTHONPATH}" ]] && unset PYTHONPATH
unset -f fuelsight_strip_ros
