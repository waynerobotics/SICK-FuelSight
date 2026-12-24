# Go2 on the bundled flat-terrain policy, driven by /fuelsight/go2/cmd_vel, inside the open Isaac Sim.
#
#   pixi run -e sim sim-live tools/live/go2.py [--payload-mass KG] [--max-lin M_S] ...
#
# Same scene and topics as `sim-go2` (fuelsight_go2.py). Re-running replaces the previous
# scene; tools/live/stop.py closes it. Runs inside Isaac via sim-live: `argv` is injected.
import argparse
import importlib

import fuelsight_go2
import fuelsight_kit

importlib.reload(fuelsight_kit)  # pick up edits without restarting Isaac
importlib.reload(fuelsight_go2)

# Parse first, so a typo doesn't tear down the running scene.
_parser = fuelsight_go2.add_go2_args(argparse.ArgumentParser(prog="go2", exit_on_error=False))
_opts = _parser.parse_args(argv)

_previous = globals().pop("FUELSIGHT_SCENE", None)
if _previous is not None:
    _previous.close()
    print(f"[sim-live] closed previous scene {type(_previous).__name__}")

_scene = fuelsight_go2.Go2Scene(_opts)
try:
    await _scene.build()  # noqa: F704  (top-level await: sim-live runs this in Kit's event loop)
except BaseException:
    _scene.close()
    raise
FUELSIGHT_SCENE = _scene
