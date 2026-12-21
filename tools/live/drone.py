# Kinematic drone carrying SICK's picoScan150, driven by /fuelsight/drone/setpoint, inside the open Isaac Sim.
#
#   pixi run -e sim sim-live tools/live/drone.py [--mount vertical|horizontal] [--max-speed M_S] ...
#
# Same topics as `sim-drone` (fuelsight_drone.py), without flight dynamics. Re-running replaces
# the previous scene; tools/live/stop.py closes it. Runs inside Isaac via sim-live: `argv` is injected.
import argparse
import importlib

import fuelsight_drone
import fuelsight_kit
import fuelsight_lidar

importlib.reload(fuelsight_kit)  # pick up edits without restarting Isaac
importlib.reload(fuelsight_lidar)
importlib.reload(fuelsight_drone)  # after fuelsight_lidar: it imports from it

# Parse first, so a typo doesn't tear down the running scene.
_parser = fuelsight_drone.add_drone_args(argparse.ArgumentParser(prog="drone", exit_on_error=False))
_opts = _parser.parse_args(argv)

_previous = globals().pop("FUELSIGHT_SCENE", None)
if _previous is not None:
    _previous.close()
    print(f"[sim-live] closed previous scene {type(_previous).__name__}")

_scene = fuelsight_drone.DroneScene(_opts)
try:
    await _scene.build()  # noqa: F704  (top-level await: sim-live runs this in Kit's event loop)
except BaseException:
    _scene.close()
    raise
FUELSIGHT_SCENE = _scene
