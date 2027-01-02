"""Run a script inside the already-open Isaac Sim (`pixi run -e sim sim-live <script> [args...]`).

Start Isaac Sim once with `pixi run -e sim isaac-stream` (WebRTC). It enables NVIDIA's Python
Server (isaacsim.code_editor.python_server) on 127.0.0.1:8226 with a token from a private file.
This client sends a script's source to it; the script runs in Isaac's main loop, so the result
shows up in the stream right away, with no app startup per test.

Scripts (see tools/live/) run in one shared namespace (context "fuelsight") that persists
across calls, may use top-level `await`, and get `argv` (the extra arguments) injected. They
must not own the app loop: no SimulationApp, no `while ...: app.update()`. Register callbacks
instead and keep the handle in a global (FUELSIGHT_SCENE) so the next script can close it.
Modules under tools/ are reloaded by the scripts, so edits apply without restarting Isaac.

Examples:
  pixi run -e sim sim-live tools/live/go2.py --payload-mass 2.0
  pixi run -e sim sim-live tools/live/stop.py
  pixi run -e sim sim-live --code "import omni.usd; print(omni.usd.get_context().get_stage_url())"
  pixi run -e sim sim-live --status

Exit code: 0 when the script ran without an exception, 1 otherwise, 2 when Isaac is unreachable.
"""

import argparse
import json
import socket
import sys
from pathlib import Path

from fuelsight_sim.live import CONTEXT, DEFAULT_PORT, read_token

TOOLS = Path(__file__).resolve().parent
# One line, so tracebacks keep the script's own line numbers (offset by one). invalidate_caches()
# clears Kit's import stat cache (omni.ext._impl.stat_cache), which is otherwise only refreshed when
# an extension starts: without it importlib.reload() sees the old mtime/size and reuses stale bytecode.
PREAMBLE = (f"import sys as _s, importlib as _il; _s.path.insert(0, {str(TOOLS)!r}) if {str(TOOLS)!r} "
            "not in _s.path else None; _il.invalidate_caches()\n")


def send(envelope, port, timeout):
    with socket.create_connection(("127.0.0.1", port), timeout=10.0) as sock:
        sock.sendall(json.dumps(envelope).encode())
        sock.shutdown(socket.SHUT_WR)  # the server executes once it sees EOF
        sock.settimeout(timeout or None)
        chunks = []
        while chunk := sock.recv(65536):
            chunks.append(chunk)
    return json.loads(b"".join(chunks).decode())


def main():
    # allow_abbrev=False: unknown options (e.g. --payload-mass) pass through to the script as argv.
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                     allow_abbrev=False)
    what = parser.add_mutually_exclusive_group(required=True)
    what.add_argument("script", nargs="?", help="Python file to run inside Isaac Sim (e.g. tools/live/go2.py).")
    what.add_argument("--code", help="Python source to run instead of a file.")
    what.add_argument("--status", action="store_true", help="Show the server's status and exit.")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="Python Server port.")
    parser.add_argument("--timeout", type=float, default=600.0,
                        help="Seconds to wait for the script to finish (0 = forever). Asset loading is slow.")
    args, argv = parser.parse_known_args()

    try:
        token = read_token()
    except FileNotFoundError as exc:
        print(f"[sim-live] {exc}", file=sys.stderr)
        return 2

    if args.status:
        envelope = {"introspect": "status"}
    else:
        if args.script:
            path = Path(args.script).resolve()
            code, name = path.read_text(), str(path)
        else:
            code, name = args.code, "<code>"
        envelope = {"code": PREAMBLE + code, "context": CONTEXT, "args": {"argv": argv, "script": name},
                    "timeout": args.timeout}
    envelope["auth_token"] = token

    try:
        reply = send(envelope, args.port, args.timeout + 30 if args.timeout else 0)
    except (ConnectionRefusedError, socket.timeout, OSError) as exc:
        print(f"[sim-live] cannot reach Isaac Sim on 127.0.0.1:{args.port} ({exc}). "
              "Is `pixi run -e sim isaac-stream` running and showing 'sim-live server'?", file=sys.stderr)
        return 2

    if reply.get("output"):
        print(reply["output"].rstrip())
    if reply.get("result") is not None:
        print(reply["result"] if args.status else repr(reply["result"]))
    if reply.get("status") != "ok":
        for line in reply.get("traceback") or [f"{reply.get('ename')}: {reply.get('evalue')}"]:
            print(line.rstrip(), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
