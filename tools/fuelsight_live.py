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


def load_or_create_token():
    path = token_path()
    if path.is_file():
        token = path.read_text().strip()
        if token:
            return token
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    token = secrets.token_urlsafe(32)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(token + "\n")
    return token


def read_token():
    path = token_path()
    if not path.is_file():
        raise FileNotFoundError(f"{path} missing; start Isaac Sim with `pixi run -e sim isaac-stream` first")
    return path.read_text().strip()
