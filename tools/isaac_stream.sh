#!/usr/bin/env bash
# Headless Isaac Sim 6.2 with WebRTC livestream (`pixi run -e sim isaac-stream`).
#
# Connect with NVIDIA's "Isaac Sim WebRTC Streaming Client" to FUELSIGHT_STREAM_IP.
# Ports: 49100/tcp (signalling) and 47998/udp (media) must be reachable from the client.
#
# Keep it open and run tests inside it with `pixi run -e sim sim-live tools/live/<script>.py`:
# tools/live_server.py enables NVIDIA's Python Server on 127.0.0.1:8226 (token-protected).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

ip="${FUELSIGHT_STREAM_IP:-}"
if [[ -z "${ip}" ]]; then
    ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
    ip="${ip:-127.0.0.1}"
    echo "[isaac-stream] FUELSIGHT_STREAM_IP not set; advertising ${ip}" >&2
fi

# kit_launch.py = the `isaacsim` CLI plus a workaround for a Kit import bug (see that file).
exec python "${here}/kit_launch.py" isaacsim.exp.full.streaming --no-window \
    ${FUELSIGHT_KIT_ROS:-} \
    --exec "${here}/live_server.py" \
    "--/exts/omni.kit.livestream.app/primaryStream/publicIp=${ip}" \
    --/exts/omni.kit.livestream.app/primaryStream/signalPort=49100 \
    --/exts/omni.kit.livestream.app/primaryStream/streamPort=47998 \
    "$@"
