# Go2 on the bundled flat-terrain policy, driven by /fuelsight/go2/cmd_vel, inside the open Isaac Sim.
#
#   pixi run -e sim sim-live tools/live/go2.py [--payload-mass KG] [--max-lin M_S] ...
#
# Same scene and topics as `sim-go2` (fuelsight_sim/go2.py). Re-running replaces the previous
# scene; tools/live/stop.py closes it. Runs inside Isaac via sim-live: `argv` is injected.
import argparse
import importlib

import fuelsight_sim

importlib.reload(fuelsight_sim).reload_all()  # pick up edits without restarting Isaac (dependency order)
from fuelsight_sim import go2  # noqa: E402
from fuelsight_sim.scene import replace_scene  # noqa: E402

# Parse first, so a typo doesn't tear down the running scene.
_parser = go2.add_go2_args(argparse.ArgumentParser(prog="go2", exit_on_error=False))
_opts = _parser.parse_args(argv)

# Top-level await: sim-live runs this in Kit's event loop.
FUELSIGHT_SCENE = await replace_scene(globals(), go2.Go2Scene(_opts))  # noqa: F704
