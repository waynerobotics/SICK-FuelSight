"""Show NVIDIA's Isaac Sim EULA prompt once for this environment (`pixi run -e sim isaac-configure`).

Acceptance is deliberately left to a person at an interactive terminal: this script
never sets OMNI_KIT_ACCEPT_EULA or writes NVIDIA's acceptance marker itself.
"""

import importlib.util
import sys
from pathlib import Path


def accepted(pkg: Path) -> bool:
    marker = pkg / "kit" / "EULA_ACCEPTED"
    return marker.is_file() and marker.read_text(encoding="utf-8").strip().lower().startswith(("y", "1"))


def main():
    spec = importlib.util.find_spec("isaacsim")
    if spec is None or not spec.submodule_search_locations:
        sys.exit("Isaac Sim is not installed in this environment; run `pixi install -e sim` first.")
    pkg = Path(list(spec.submodule_search_locations)[0])
    if accepted(pkg):
        print(f"NVIDIA EULA already accepted for {pkg}")
        return
    if not sys.stdin.isatty():
        sys.exit("Run this in an interactive terminal: NVIDIA's EULA prompt needs a person to answer it.")
    try:
        import isaacsim  # noqa: F401  (Isaac Sim shows its own EULA prompt on first import)
    except SystemExit:
        pass
    if not accepted(pkg):
        sys.exit("NVIDIA EULA was not accepted; Isaac Sim will not start.")
    print(f"NVIDIA EULA accepted for {pkg}")


if __name__ == "__main__":
    main()
