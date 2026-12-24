# SICK picoScan150 Pro-1 (PICS150-01000) alone on a bench among known targets, inside the open Isaac Sim.
#
#   pixi run -e sim sim-live tools/live/lidar.py --full-scan [--lidar-profile P] [--datasheet] [--height M]
#   pixi run lidar-check [--profile P]          # default env: compare the output with the data sheet
#
# See fuelsight_lidar_bench.py for the targets and topics. Re-running replaces the previous scene;
# tools/live/stop.py closes it. Runs inside Isaac via sim-live: `argv` is injected.
import argparse
import importlib

import fuelsight_kit
import fuelsight_lidar

importlib.reload(fuelsight_kit)  # pick up edits without restarting Isaac
importlib.reload(fuelsight_lidar)
# Import after reloading fuelsight_lidar: a first import would otherwise bind the stale module's names.
import fuelsight_lidar_bench  # noqa: E402

importlib.reload(fuelsight_lidar_bench)

# Parse first, so a typo doesn't tear down the running scene.
_parser = fuelsight_lidar_bench.add_bench_args(argparse.ArgumentParser(prog="lidar", exit_on_error=False))
_opts = _parser.parse_args(argv)

_previous = globals().pop("FUELSIGHT_SCENE", None)
if _previous is not None:
    _previous.close()
    print(f"[sim-live] closed previous scene {type(_previous).__name__}")

_scene = fuelsight_lidar_bench.LidarBenchScene(_opts)
try:
    await _scene.build()  # noqa: F704  (top-level await: sim-live runs this in Kit's event loop)
except BaseException:
    _scene.close()
    raise
FUELSIGHT_SCENE = _scene
