#!/usr/bin/env bash
# Headless Isaac Sim 6.2 with WebRTC livestream (`pixi run -e sim isaac-stream`).
#
# Connect with NVIDIA's "Isaac Sim WebRTC Streaming Client" to the address the stream advertises:
#   FUELSIGHT_STREAM_IP if set, else this machine's Tailscale address, else its only IPv4 address.
# With several addresses and no Tailscale, it stops and asks for FUELSIGHT_STREAM_IP: guessing the
# wrong one gives a stream that no client can reach.
# Ports: 49100/tcp (signalling) and 47998/udp (media) must be reachable from the client.
#
# Keep it open and run tests inside it with `pixi run -e sim sim-live tools/live/<script>.py`:
# tools/live_server.py enables NVIDIA's Python Server on 127.0.0.1:8226 (token-protected).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# The address is never printed: terminal output often ends up pasted into issues (see CONTRIBUTING.md).
tailscale_ip() {
    local addr
    if command -v tailscale >/dev/null 2>&1; then
        addr="$(tailscale ip -4 2>/dev/null | head -n 1)"
        if [[ -n "${addr}" ]]; then
            echo "${addr}"
            return 0
        fi
    fi
    # Without the CLI: Tailscale addresses are in 100.64.0.0/10 (a public range: private-ok).
    for addr in $(hostname -I 2>/dev/null); do
        if [[ "${addr}" =~ ^100\.(6[4-9]|[7-9][0-9]|1[01][0-9]|12[0-7])\. ]]; then
            echo "${addr}"
            return 0
        fi
    done
    return 1
}

ipv4_addresses() {
    local addr
    for addr in $(hostname -I 2>/dev/null); do
        if [[ "${addr}" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ && "${addr}" != 127.* ]]; then
            echo "${addr}"
        fi
    done
}

ip="${FUELSIGHT_STREAM_IP:-}"
if [[ -n "${ip}" ]]; then
    echo "[isaac-stream] advertising FUELSIGHT_STREAM_IP" >&2
elif ip="$(tailscale_ip)"; then
    echo "[isaac-stream] advertising this machine's Tailscale address (set FUELSIGHT_STREAM_IP to override)" >&2
else
    mapfile -t addresses < <(ipv4_addresses)
    if [[ "${#addresses[@]}" -eq 1 ]]; then
        ip="${addresses[0]}"
        echo "[isaac-stream] advertising this machine's only IPv4 address (set FUELSIGHT_STREAM_IP to override)" >&2
    else
        echo "[isaac-stream] this machine has ${#addresses[@]} IPv4 addresses and no Tailscale address." >&2
        echo "[isaac-stream] Set the one clients connect to: FUELSIGHT_STREAM_IP=<address> pixi run -e sim isaac-stream" >&2
        exit 1
    fi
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
