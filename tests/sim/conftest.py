"""Isaac Sim tests (`pixi run -e sim sim-test`, on a machine with an RTX GPU; not in CI).

One headless Isaac Sim app for the whole session: starting Kit takes ~30 s, so every test shares it
and builds its own stage. The tests read the lidar the way ROS users do, through the ROS 2 bridge, but
in-process (the bridge's rclpy), so no second terminal is needed.

Everything is skipped when there's no NVIDIA driver or NVIDIA's EULA hasn't been accepted
(`pixi run -e sim isaac-configure`, done by a person).
"""

import importlib.util
import os
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

_session = {"app": None, "exit": 0}


def eula_accepted():
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").lower() in ("y", "yes", "1"):
        return True
    spec = importlib.util.find_spec("isaacsim")  # locate without importing (import starts Kit)
    if spec is None or not spec.submodule_search_locations:
        return False
    marker = Path(list(spec.submodule_search_locations)[0]) / "kit" / "EULA_ACCEPTED"
    return marker.is_file() and marker.read_text(encoding="utf-8").strip().lower().startswith(("y", "1"))


@pytest.fixture(scope="session")
def sim_app():
    """The headless Isaac Sim app, started once."""
    if shutil.which("nvidia-smi") is None:
        pytest.skip("no NVIDIA driver: Isaac Sim needs an RTX GPU")
    if not eula_accepted():
        pytest.skip("NVIDIA's EULA isn't accepted: run `pixi run -e sim isaac-configure` (a person does this)")
    from isaacsim import SimulationApp

    from fuelsight_sim.kit import kit_ros_args

    app = SimulationApp({"headless": True, "extra_args": kit_ros_args()})
    _session["app"] = app
    yield app


@pytest.fixture(scope="session")
def rclpy(sim_app):
    """Isaac Sim's bundled rclpy, with the ROS 2 bridge extensions enabled."""
    from fuelsight_sim.kit import enable_ros

    return enable_ros()


@pytest.fixture
def ros(rclpy):
    """A RosNode for one test (spun on every app update), closed afterwards."""
    from fuelsight_sim.kit import RosNode

    node = RosNode(rclpy, "fuelsight_sim_test")
    yield node
    node.close()


def pytest_sessionfinish(session, exitstatus):
    _session["exit"] = int(exitstatus)


def pytest_unconfigure(config):
    # Kit's shutdown can hang or replace the exit code (as in sim_check.py), so leave directly once
    # pytest has printed its summary.
    if _session["app"] is not None:
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(_session["exit"])
