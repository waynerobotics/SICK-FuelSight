"""FuelSight's Isaac Sim code, shared by the commands in tools/ and the sim-live scripts in tools/live/.

Modules (import them as `from fuelsight_sim.lidar import add_picoscan`; tools/ is on sys.path):
  lidar        SICK picoScan150 helper (`add_picoscan`) and the PICS150-01000 Pro-1 data sheet numbers
  drone        kinematic drone scene and the X650 numbers (`X650_SPEC`, lidar mount)
  go2          Unitree Go2 scene on NVIDIA's bundled policy
  lidar_bench  picoScan150 bench among known targets (checked by tools/lidar_check.py)
  scene        what every scene shares: a new stage with physics, closing, replacing the sim-live scene
  kit          Kit and ROS 2 bridge helpers (`enable_ros`, `RosNode`)
  live         the sim-live link (port, token file)

Every module's top-level imports are stdlib only, so the ROS-side checks (default env, no Isaac) can
import the constants too. Anything from Isaac Sim or ROS is imported inside the function that needs it.
The package name differs from every ROS package in src/, so a sourced workspace can't shadow it.
"""

import importlib
import sys

# Dependency order: a module comes after every module it imports names from.
MODULES = ("live", "kit", "lidar", "scene", "drone", "go2", "lidar_bench")


def reload_all():
    """Re-import every module in dependency order, so edits apply without restarting Isaac Sim.

    sim-live scripts call this first. Reloading in dependency order matters: `from .lidar import X`
    binds X when the importing module runs, so lidar must be reloaded before the modules using it.
    """
    for name in MODULES:
        full_name = f"{__name__}.{name}"
        if full_name in sys.modules:
            importlib.reload(sys.modules[full_name])
        else:
            importlib.import_module(full_name)
