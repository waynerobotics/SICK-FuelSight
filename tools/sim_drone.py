"""Pegasus quadrotor flown by PX4 SITL in Isaac Sim 5.1 (`pixi run -e sim sim-drone`).

Based on Pegasus v5.1.0's examples/1_px4_single_vehicle.py. The vehicle is Pegasus's
stock Iris with the gazebo-classic_iris PX4 airframe: a stand-in until an X650 model
(mass, inertia, arm length, motor constants) is built.

Linux: PX4 is autolaunched from third_party/PX4-Autopilot (build it first with
`pixi run -e px4 px4-build`).
Windows: PX4 can't run natively, so start it in WSL2 with `pixi run -e px4 px4-sitl`;
Pegasus waits for it on TCP 4560.

Then connect ROS: `pixi run mavros-sitl` (MAVLink on UDP 14540).
"""

import argparse
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PX4_DIR = ROOT / "third_party" / "PX4-Autopilot"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--headless", action="store_true", help="Run without the Isaac Sim window.")
parser.add_argument("--no-px4-autolaunch", action="store_true",
                    help="Don't start PX4; wait for one started separately (always the case on Windows).")
parser.add_argument("--environment", default="Default Environment",
                    help="Pegasus environment name (see pegasus.simulator.params.SIMULATION_ENVIRONMENTS).")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless})

import carb  # noqa: E402
import omni.timeline  # noqa: E402
from isaacsim.core.api.world import World  # noqa: E402
from pegasus.simulator.logic.backends.px4_mavlink_backend import (  # noqa: E402
    PX4MavlinkBackend,
    PX4MavlinkBackendConfig,
)
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402


def main():
    autolaunch = not args.no_px4_autolaunch and os.name != "nt"
    if autolaunch and not (PX4_DIR / "build" / "px4_sitl_default" / "bin" / "px4").is_file():
        raise SystemExit(f"PX4 SITL is not built in {PX4_DIR}; run `pixi run -e px4 px4-build` first.")

    timeline = omni.timeline.get_timeline_interface()
    pg = PegasusInterface()
    pg._world = World(**pg._world_settings)
    world = pg.world
    pg.load_environment(SIMULATION_ENVIRONMENTS[args.environment])

    config = MultirotorConfig()
    config.backends = [PX4MavlinkBackend(PX4MavlinkBackendConfig({
        "vehicle_id": 0,
        "px4_autolaunch": autolaunch,
        "px4_dir": str(PX4_DIR),
        "px4_vehicle_model": pg.px4_default_airframe,  # gazebo-classic_iris for PX4 >= 1.14
    }))]
    Multirotor("/World/quadrotor", ROBOTS["Iris"], 0, [0.0, 0.0, 0.07],
               Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=config)

    world.reset()
    if not autolaunch:
        carb.log_warn("Waiting for PX4 SITL on TCP 4560: start `pixi run -e px4 px4-sitl` (WSL2 on Windows).")
    timeline.play()
    while simulation_app.is_running():
        world.step(render=True)
    timeline.stop()
    simulation_app.close()


if __name__ == "__main__":
    main()
