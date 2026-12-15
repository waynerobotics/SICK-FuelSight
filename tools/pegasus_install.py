"""Install Pegasus Simulator v5.1.0 into the `sim` environment (`pixi run -e sim pegasus-install`).

Pegasus can't be a plain pixi dependency: its setup.py needs ISAACSIM_PATH and adds
the `isaacsim.replicator.agent.core` extension to Isaac's isaacsim.exp.base.kit. So it
is cloned into third_party/ and pip-installed in editable mode after Isaac Sim.
Safe to re-run: it does nothing when the right version is already installed.
"""

import importlib.metadata
import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path

PEGASUS_REF = "v5.1.0"
PEGASUS_VERSION = "5.1.0"
ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT / "third_party" / "PegasusSimulator"
EXT = REPO / "extensions" / "pegasus.simulator"
PX4_DIR = ROOT / "third_party" / "PX4-Autopilot"


def run(cmd, **kw):
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run(cmd, check=True, **kw)


def main():
    if not REPO.is_dir():
        REPO.parent.mkdir(parents=True, exist_ok=True)
        run(["git", "clone", "--depth", "1", "--branch", PEGASUS_REF,
             "https://github.com/PegasusSimulator/PegasusSimulator.git", str(REPO)])

    # Point Pegasus's default PX4 path at this repo's pinned PX4 build (used by its GUI;
    # tools/sim_drone.py passes the path explicitly).
    config = EXT / "config" / "configs.yaml"
    text = config.read_text(encoding="utf-8")
    new = re.sub(r"^px4_dir:.*$", f"px4_dir: {PX4_DIR.as_posix()}", text, flags=re.M)
    if new != text:
        config.write_text(new, encoding="utf-8")
        print(f"Set px4_dir in {config.relative_to(ROOT)}")

    try:
        if importlib.metadata.version("pegasus-simulator") == PEGASUS_VERSION:
            print(f"pegasus-simulator {PEGASUS_VERSION} already installed")
            return
    except importlib.metadata.PackageNotFoundError:
        pass

    spec = importlib.util.find_spec("isaacsim")  # locate without importing (import starts Kit)
    if spec is None or not spec.submodule_search_locations:
        sys.exit("Isaac Sim is not installed in this environment; run `pixi install -e sim` first.")
    isaacsim_path = Path(list(spec.submodule_search_locations)[0])
    kit = isaacsim_path / "apps" / "isaacsim.exp.base.kit"
    if not kit.is_file():
        sys.exit(f"Expected {kit}; is this Isaac Sim 5.1 from pip?")

    env = dict(os.environ, ISAACSIM_PATH=str(isaacsim_path))
    # --no-deps: its requirements (numpy, pymavlink, scipy, pyyaml) are locked in pixi.toml.
    run([sys.executable, "-m", "pip", "install", "--no-deps", "--no-build-isolation", "-e", str(EXT)], env=env)
    print(f"Installed pegasus-simulator {PEGASUS_VERSION} from {EXT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
