#!/usr/bin/env bash
# Sourced by pixi when the default (ROS 2 Jazzy) environment activates.

fuelsight_root="${PIXI_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"

# Overlay this workspace once it has been built.
if [[ -f "${fuelsight_root}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${fuelsight_root}/install/setup.bash"
fi

export FUELSIGHT_WORKSPACE="${fuelsight_root}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${fuelsight_root}/log/ros}"
mkdir -p "${ROS_LOG_DIR}"
unset fuelsight_root
