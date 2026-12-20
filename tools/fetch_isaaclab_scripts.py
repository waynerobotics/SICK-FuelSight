"""Fetch Isaac Lab v3.0.0's scripts/ into third_party/IsaacLab (`pixi run -e sim lab-scripts`).

The isaaclab 3.0.0 wheel already provides `isaaclab train` / `isaaclab play` (used by
go2-train and go2-play); this checkout is for the other scripts (tutorials, tools,
benchmarks) as reference. Only scripts/ is checked out, so the checkout's source/
can't shadow the installed packages.
"""

import subprocess
from pathlib import Path

ISAACLAB_REF = "v3.0.0"
DEST = Path(__file__).resolve().parents[1] / "third_party" / "IsaacLab"


def run(cmd):
    print("+", " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)


def main():
    if (DEST / "scripts" / "reinforcement_learning" / "train.py").is_file():
        print(f"Isaac Lab {ISAACLAB_REF} scripts already in {DEST}")
        return
    DEST.parent.mkdir(parents=True, exist_ok=True)
    run(["git", "clone", "--depth", "1", "--branch", ISAACLAB_REF, "--filter=blob:none", "--sparse",
         "https://github.com/isaac-sim/IsaacLab.git", str(DEST)])
    run(["git", "-C", str(DEST), "sparse-checkout", "set", "scripts"])


if __name__ == "__main__":
    main()
