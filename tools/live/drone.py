# Kinematic drone carrying SICK's picoScan150, driven by /fuelsight/drone/setpoint, inside the open Isaac Sim.
#
#   pixi run -e sim sim-live tools/live/drone.py [--mount vertical|horizontal] [--max-speed M_S] ...
#
# Same topics as `sim-drone` (fuelsight_sim/drone.py), without flight dynamics. Re-running replaces
# the previous scene; tools/live/stop.py closes it. Runs inside Isaac via sim-live: `argv` is injected.
import argparse
import importlib

import fuelsight_sim

importlib.reload(fuelsight_sim).reload_all()  # pick up edits without restarting Isaac (dependency order)
from fuelsight_sim import drone  # noqa: E402
from fuelsight_sim.scene import replace_scene  # noqa: E402

# Parse first, so a typo doesn't tear down the running scene.
_parser = drone.add_drone_args(argparse.ArgumentParser(prog="drone", exit_on_error=False))
_opts = _parser.parse_args(argv)

# Top-level await: sim-live runs this in Kit's event loop.
FUELSIGHT_SCENE = await replace_scene(globals(), drone.DroneScene(_opts))  # noqa: F704
