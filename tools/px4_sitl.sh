#!/usr/bin/env bash
# Run PX4 v1.14.3 SITL for a Pegasus vehicle that was started with --no-px4-autolaunch
# (`pixi run -e px4 px4-sitl`). This is what Pegasus's own launcher runs, started by hand.
#
# PX4 connects to Pegasus on TCP 4560 and serves MAVROS/QGroundControl on UDP 14540/14550.
# Isaac Sim on another host (Windows with WSL2 in NAT mode): set PX4_SIM_HOST_ADDR to that
# host's IP. With WSL2 mirrored networking the default (localhost) works.
set -euo pipefail

: "${PX4_DIR:?run through pixi: pixi run -e px4 px4-sitl}"
px4_bin="${PX4_DIR}/build/px4_sitl_default/bin/px4"
[[ -x "${px4_bin}" ]] || { echo "PX4 is not built; run: pixi run -e px4 px4-build" >&2; exit 1; }

# Same airframe Pegasus uses for PX4 >= 1.14 (ROMFS/.../airframes/10015_gazebo-classic_iris).
export PX4_SIM_MODEL="${PX4_SIM_MODEL:-gazebo-classic_iris}"

# PX4 writes parameters, logs and dataman into its working directory.
work_dir="${PIXI_PROJECT_ROOT}/log/px4_sitl"
mkdir -p "${work_dir}"
cd "${work_dir}"
echo "PX4 SITL: model ${PX4_SIM_MODEL}, simulator host ${PX4_SIM_HOST_ADDR:-localhost}:4560, working dir ${work_dir}"
exec "${px4_bin}" "${PX4_DIR}/ROMFS/px4fmu_common" -s "${PX4_DIR}/ROMFS/px4fmu_common/init.d-posix/rcS" -i 0 -d
