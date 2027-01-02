"""Every launch file in src/ loads: `ros2 launch <pkg> <file> --show-args` (needs `pixi run build`)."""

import shutil
import subprocess

import pytest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

LAUNCH_FILES = sorted(ROOT.glob("src/*/launch/*.launch.py"))


@pytest.mark.parametrize("path", LAUNCH_FILES, ids=lambda p: f"{p.parent.parent.name}/{p.name}")
def test_launch_file_loads(path):
    if shutil.which("ros2") is None:
        pytest.skip("needs the ROS env (pixi run test-unit)")
    package = path.parent.parent.name
    found = subprocess.run(["ros2", "pkg", "prefix", package], capture_output=True, text=True, timeout=60)
    if found.returncode != 0:
        pytest.skip(f"{package} isn't on the ament path; run `pixi run build` first")
    result = subprocess.run(["ros2", "launch", package, path.name, "--show-args"],
                            capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr[-2000:]
    assert "Arguments" in result.stdout


def test_every_package_has_a_launch_file():
    packages = {p.parent.name for p in ROOT.glob("src/*/package.xml")}
    with_launch = {p.parent.parent.name for p in LAUNCH_FILES}
    assert packages <= with_launch, packages - with_launch
