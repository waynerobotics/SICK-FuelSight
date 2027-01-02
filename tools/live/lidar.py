# SICK picoScan150 Pro-1 (PICS150-01000) alone on a bench among known targets, inside the open Isaac Sim.
#
#   pixi run -e sim sim-live tools/live/lidar.py [--lidar-profile P] [--datasheet] [--height M]
#   pixi run lidar-check [--profile P]          # default env: compare the output with the data sheet
#
# See fuelsight_sim/lidar_bench.py for the targets and topics. Re-running replaces the previous scene;
# tools/live/stop.py closes it. Runs inside Isaac via sim-live: `argv` is injected.
import argparse
import importlib

import fuelsight_sim

importlib.reload(fuelsight_sim).reload_all()  # pick up edits without restarting Isaac (dependency order)
from fuelsight_sim import lidar_bench  # noqa: E402
from fuelsight_sim.scene import replace_scene  # noqa: E402

# Parse first, so a typo doesn't tear down the running scene.
_parser = lidar_bench.add_bench_args(argparse.ArgumentParser(prog="lidar", exit_on_error=False))
_opts = _parser.parse_args(argv)

# Top-level await: sim-live runs this in Kit's event loop.
FUELSIGHT_SCENE = await replace_scene(globals(), lidar_bench.LidarBenchScene(_opts))  # noqa: F704
