"""Kit startup script for `isaac-stream`: enable NVIDIA's Python Server for `sim-live`.

Run by Kit (`--exec`) inside the streaming app. The server (isaacsim.code_editor.python_server)
executes Python sent over TCP inside the running Isaac Sim. It listens on 127.0.0.1 only and
requires a token, because the lab PC has several user accounts and anyone who can reach the
port can run code as this user. The token lives in a 0600 file (fuelsight_sim.live.token_path())
and is never put on a command line, where `ps` would show it to other users. A new token is made on
every start, because Kit's log files record it (isaac_stream.sh keeps those logs private too).
"""

import os
import sys

import carb
import omni.kit.app

_TOOLS = os.path.dirname(os.path.abspath(globals().get("__file__") or os.path.join("tools", "live_server.py")))
if _TOOLS not in sys.path:
    sys.path.insert(0, _TOOLS)

from fuelsight_sim.live import EXTENSION, SETTINGS, create_token  # noqa: E402

settings = carb.settings.get_settings()
settings.set_string(f"{SETTINGS}/host", "127.0.0.1")
settings.set_bool(f"{SETTINGS}/require_auth", True)
settings.set_string(f"{SETTINGS}/auth_token", create_token())  # new for every start

manager = omni.kit.app.get_app().get_extension_manager()
manager.set_extension_enabled_immediate(EXTENSION, True)
port = settings.get_as_int(f"{SETTINGS}/port")
if manager.is_extension_enabled(EXTENSION):
    print(f"[isaac-stream] sim-live server on 127.0.0.1:{port}; run scripts with "
          "`pixi run -e sim sim-live tools/live/<script>.py`", flush=True)
else:
    carb.log_error(f"[isaac-stream] could not enable {EXTENSION}; sim-live will not connect")
