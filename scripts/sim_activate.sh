#!/usr/bin/env bash
# Sourced by pixi when the `sim` environment activates.
#
# Isaac Sim 6.2 ships its own ROS 2 Jazzy libraries (isaacsim.ros2.core/jazzy/lib) and
# configures them itself when ROS_DISTRO is unset (but their transitive deps still need
# LD_LIBRARY_PATH; see the end of this file). If ROS_DISTRO is set, the bridge instead expects the caller to have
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

# The bundled Jazzy libraries must still be on LD_LIBRARY_PATH (NVIDIA's documented setup).
# "Auto-config" only dlopens the top-level libs by absolute path; their own dependencies
# (e.g. librmw_implementation.so -> libament_index_cpp.so) have no RUNPATH and are resolved
# through LD_LIBRARY_PATH. Without this, ros2.core's startup check fails, the extension
# disables itself and `import rclpy` fails. It must be set before the process starts.
# Appended, so the env's own libs (e.g. libssl/libcrypto) keep priority.
FUELSIGHT_ROS_LIB="${CONDA_PREFIX}/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/jazzy/lib"
if [[ -d "${FUELSIGHT_ROS_LIB}" ]]; then
    case ":${LD_LIBRARY_PATH:-}:" in
        *":${FUELSIGHT_ROS_LIB}:"*) ;;
        *) export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+${LD_LIBRARY_PATH}:}${FUELSIGHT_ROS_LIB}" ;;
    esac
fi
unset FUELSIGHT_ROS_LIB
