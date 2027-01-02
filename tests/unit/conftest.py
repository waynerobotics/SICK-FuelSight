"""Unit tests: plain Python, no Isaac Sim and no GPU (`pixi run test-unit`, also in CI).

tools/ goes on sys.path, the way `python tools/<script>.py` and sim-live see it.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))
