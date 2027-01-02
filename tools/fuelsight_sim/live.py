"""Shared bits of the sim-live link (stdlib only: used by Kit and by the client)."""

import os
import secrets
from pathlib import Path

EXTENSION = "isaacsim.code_editor.python_server"
SETTINGS = f"/exts/{EXTENSION}"
DEFAULT_PORT = 8226  # the extension's default
CONTEXT = "fuelsight"  # server-side namespace shared by all sim-live scripts


def token_path():
    state = os.environ.get("XDG_STATE_HOME") or os.path.join(os.path.expanduser("~"), ".local", "state")
    return Path(state) / "fuelsight" / "isaac_live_token"


def create_token():
    """Write a new token for this Isaac Sim run and return it.

    A new one on every start: Kit's own log files record the Python Server's token line, so a token
    must stop working when the app that logged it exits. The file is written to a new 0600 file and
    then moved into place, so it is never readable by others, even if an old file had wider permissions.
    """
    path = token_path()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    os.chmod(path.parent, 0o700)  # mkdir's mode only applies when it creates the folder
    token = secrets.token_urlsafe(32)
    tmp = path.with_name(path.name + ".new")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(token + "\n")
    os.replace(tmp, path)
    return token


def read_token():
    path = token_path()
    if not path.is_file():
        raise FileNotFoundError(f"{path} missing; start Isaac Sim with `pixi run -e sim isaac-stream` first")
    return path.read_text().strip()
