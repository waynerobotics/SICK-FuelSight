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

# Kit's own log files (~/.nvidia-omniverse/logs) record the Python Server's token line, and
# other accounts on the same machine may be able to read them. Keep them private: files Kit creates
# from now on are 0600 (umask), and the existing ones lose group/other access. live_server.py also
# makes a new token on every start, so a token in an old log no longer works.
umask 077
kit_logs="${HOME}/.nvidia-omniverse/logs"
mkdir -p "${kit_logs}"
chmod -R go-rwx "${kit_logs}"

# kit_launch.py = the `isaacsim` CLI plus a workaround for a Kit import bug (see that file).
# The Python Server logs the sim-live token at startup, so all of Kit's output goes through
# redact_token.py, which prints *** instead (it reads the token from its 0600 file, not argv).
# PYTHONUNBUFFERED and stdbuf keep the output line by line now that it goes into a pipe.
# pipefail (set above) makes the script exit with Kit's status, not the filter's.
# shellcheck disable=SC2086  # FUELSIGHT_KIT_ROS may hold several arguments
PYTHONUNBUFFERED=1 stdbuf -oL -eL python "${here}/kit_launch.py" isaacsim.exp.full.streaming --no-window \
    ${FUELSIGHT_KIT_ROS:-} \
    --exec "${here}/live_server.py" \
    "--/exts/omni.kit.livestream.app/primaryStream/publicIp=${ip}" \
    --/exts/omni.kit.livestream.app/primaryStream/signalPort=49100 \
    --/exts/omni.kit.livestream.app/primaryStream/streamPort=47998 \
    "$@" 2>&1 | python -u "${here}/redact_token.py"
