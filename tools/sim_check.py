"""Headless self-test of the FuelSight sim stack (run with `pixi run -e sim sim-check`).

Checks, in order, and prints one PASS/FAIL/WARN/SKIP table at the end:
  1. Host: Python 3.11, NVIDIA GPU and driver, NVIDIA EULA accepted.
  2. Isaac Sim 5.1 starts headless.
  3. ROS 2 bridge: bundled Jazzy libraries load and the in-process rclpy works.
  4. SICK picoScan150 RTX lidar (SICK's model, from NVIDIA's asset server) returns
     points, and its LaserScan arrives over ROS 2.
  5. Unitree Go2 asset (the one Isaac Lab trains on) loads as an articulation.
  6. torch sees CUDA; Isaac Lab and RSL-RL are installed; Pegasus imports.

With --ros-seconds N it keeps publishing /clock and the scan for N seconds so that
`pixi run ros-check` in the ROS environment (same machine, or WSL2 on Windows) can
confirm the cross-environment DDS link.

Exit code: 0 when nothing FAILed, 1 otherwise.
"""

import argparse
import importlib.metadata
import importlib.util
import os
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path

RESULTS = []  # (status, check, detail)
SCAN_TOPIC = "/fuelsight/check/scan"
POINTS_TOPIC = "/fuelsight/check/points"
GO2_ASSET = "/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"  # Isaac Lab 2.3's UNITREE_GO2_CFG
MIN_DRIVER = (580, 0)  # Isaac Sim 5.1 was tested on 580.65.06 (Linux) / 580.88 (Windows)


def record(status, check, detail=""):
    RESULTS.append((status, check, detail))
    print(f"[sim-check] {status:<4} {check}: {detail}", flush=True)


def report_and_exit():
    width = max(len(c) for _, c, _ in RESULTS) if RESULTS else 10
    print("\n" + "=" * 78)
    print("FuelSight sim-check")
    print("=" * 78)
    for status, check, detail in RESULTS:
        print(f"{status:<4}  {check:<{width}}  {detail}")
    failed = [c for s, c, _ in RESULTS if s == "FAIL"]
    print("=" * 78)
    print(f"{'FAILED: ' + ', '.join(failed) if failed else 'All checks passed (warnings above, if any).'}")
    sys.stdout.flush()
    # os._exit: Kit's shutdown can hang or override the exit code.
    os._exit(1 if failed else 0)


def isaacsim_package_dir():
    spec = importlib.util.find_spec("isaacsim")  # locate without importing (import starts Kit)
    if spec is None or not spec.submodule_search_locations:
        return None
    return Path(list(spec.submodule_search_locations)[0])


def check_host():
    if sys.version_info[:2] == (3, 11):
        record("PASS", "python", platform.python_version())
    else:
        record("FAIL", "python", f"{platform.python_version()}; Isaac Sim 5.1 needs 3.11 (use `pixi run -e sim ...`)")

    smi = shutil.which("nvidia-smi")
    if not smi:
        record("FAIL", "gpu", "nvidia-smi not found: no NVIDIA driver. Isaac Sim needs an RTX GPU")
    else:
        out = subprocess.run([smi, "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"],
                             capture_output=True, text=True)
        line = out.stdout.strip().splitlines()[0] if out.returncode == 0 and out.stdout.strip() else ""
        if not line:
            record("FAIL", "gpu", f"nvidia-smi failed: {out.stderr.strip()[:120]}")
        else:
            name, driver, mem = [p.strip() for p in line.split(",")]
            try:
                drv = tuple(int(x) for x in driver.split(".")[:2])
            except ValueError:
                drv = (0, 0)
            status = "PASS" if drv >= MIN_DRIVER else "WARN"
            hint = "" if status == "PASS" else f" (older than the tested 580 driver)"
            if "RTX" not in name.upper():
                status, hint = "WARN", hint + " (no 'RTX' in name; RT cores are required)"
            record(status, "gpu", f"{name}, driver {driver}, {mem}{hint}")

    pkg = isaacsim_package_dir()
    if pkg is None:
        record("FAIL", "isaacsim installed", "not found; run `pixi install -e sim`")
        report_and_exit()
    record("PASS", "isaacsim installed", f"{importlib.metadata.version('isaacsim')} at {pkg}")

    accepted = os.environ.get("OMNI_KIT_ACCEPT_EULA", "").lower() in ("y", "yes", "1")
    marker = pkg / "kit" / "EULA_ACCEPTED"
    if not accepted and marker.is_file():
        accepted = marker.read_text(encoding="utf-8").strip().lower().startswith(("y", "1"))
    if not accepted:
        record("FAIL", "nvidia eula", "not accepted; run `pixi run -e sim isaac-configure` once, interactively")
        report_and_exit()
    record("PASS", "nvidia eula", "accepted")

    distro = os.environ.get("ROS_DISTRO", "")
    lib = pkg / "exts" / "isaacsim.ros2.bridge" / distro / "lib"
    search = os.environ.get("PATH" if os.name == "nt" else "LD_LIBRARY_PATH", "")
    if distro and lib.is_dir() and str(lib) in search.split(os.pathsep):
        record("PASS", "ros env", f"ROS_DISTRO={distro}, RMW={os.environ.get('RMW_IMPLEMENTATION')}, "
                                  f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0 (unset)')}")
    else:
        record("FAIL", "ros env", f"bundled {distro or '?'} libs not on the library path; "
                                  "run through `pixi run -e sim` so scripts/sim_activate.* runs")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ros-seconds", type=float, default=0.0,
                        help="Keep publishing for this long after the checks (for `pixi run ros-check`).")
    parser.add_argument("--lidar-config", default="picoScan150", help="RTX lidar config name.")
    parser.add_argument("--lidar-variant", default=None,
                        help="picoScan150 scan profile, Profile_1 .. Profile_11 (default: the asset's default).")
    parser.add_argument("--frames", type=int, default=120, help="Frames to render for the sensor checks.")
    args = parser.parse_args()

    check_host()

    # ---------------------------------------------------------------- Kit
    t0 = time.time()
    try:
        from isaacsim import SimulationApp
        simulation_app = SimulationApp({"headless": True})
    except BaseException as exc:  # SystemExit included: Kit exits on fatal startup errors
        record("FAIL", "isaac sim start", f"{type(exc).__name__}: {exc}")
        report_and_exit()
    record("PASS", "isaac sim start", f"headless Kit up in {time.time() - t0:.0f}s")

    import numpy as np
    import omni.graph.core as og
    import omni.kit.commands
    import omni.replicator.core as rep
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import FixedCuboid, GroundPlane
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, Usd, UsdPhysics

    # ---------------------------------------------------------- ROS bridge
    rclpy = node = None
    scans = {"n": 0, "ranges": 0}
    try:
        enable_extension("isaacsim.ros2.bridge")
        for _ in range(10):
            simulation_app.update()
        import rclpy as _rclpy  # the bridge puts Isaac's bundled Jazzy rclpy on sys.path
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan

        rclpy = _rclpy
        rclpy.init()
        node = rclpy.create_node("fuelsight_sim_check")

        def on_scan(msg):
            scans["n"] += 1
            scans["ranges"] = sum(1 for r in msg.ranges if msg.range_min <= r <= msg.range_max)

        node.create_subscription(LaserScan, SCAN_TOPIC, on_scan, qos_profile_sensor_data)
        record("PASS", "ros2 bridge", f"isaacsim.ros2.bridge enabled, rclpy from {Path(rclpy.__file__).parent}")
    except Exception as exc:
        record("FAIL", "ros2 bridge", f"{type(exc).__name__}: {exc}")

    # --------------------------------------------------------------- scene
    world = World(stage_units_in_meters=1.0)
    GroundPlane(prim_path="/World/GroundPlane", z_position=0.0)
    # Walls and a post around the lidar so every scan has returns.
    for i, (pos, scale) in enumerate([((4, 0, 0.5), (0.2, 8, 1)), ((-4, 0, 0.5), (0.2, 8, 1)),
                                      ((0, 4, 0.5), (8, 0.2, 1)), ((0, -4, 0.5), (8, 0.2, 1)),
                                      ((1.5, 1.5, 0.5), (0.1, 0.1, 1))]):
        FixedCuboid(prim_path=f"/World/Target_{i}", name=f"target_{i}",
                    position=np.array(pos, dtype=float), scale=np.array(scale, dtype=float))

    assets_root = get_assets_root_path()
    if assets_root:
        record("PASS", "asset server", assets_root)
    else:
        record("FAIL", "asset server", "unreachable; the SICK lidar and Go2 USDs are streamed from NVIDIA's server")

    # ---------------------------------------------------- SICK picoScan150
    annotator = None
    if assets_root:
        try:
            _, sensor = omni.kit.commands.execute(
                "IsaacSensorCreateRtxLidar", path="/World/picoScan150", parent=None,
                config=args.lidar_config, variant=args.lidar_variant,
                translation=Gf.Vec3d(0.0, 0.0, 0.5), orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0))
            if sensor is None or sensor.GetTypeName() != "OmniLidar":
                raise RuntimeError(f"expected an OmniLidar prim, got {sensor and sensor.GetTypeName()}")
            render_product = rep.create.render_product(
                sensor.GetPath(), [1, 1], render_vars=["GenericModelOutput", "RtxSensorMetadata"])
            annotator = rep.AnnotatorRegistry.get_annotator("IsaacCreateRTXLidarScanBuffer")
            annotator.attach([render_product.path])
            # Same OmniGraph wiring as isaacsim.ros2.bridge's own RTX lidar tests, plus /clock.
            og.Controller.edit(
                {"graph_path": "/World/FuelSightCheckGraph", "evaluator_name": "execution"},
                {
                    og.Controller.Keys.CREATE_NODES: [
                        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                        ("ScanPublish", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
                        ("PointsPublish", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
                        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("ClockPublish", "isaacsim.ros2.bridge.ROS2PublishClock"),
                    ],
                    og.Controller.Keys.SET_VALUES: [
                        ("ScanPublish.inputs:renderProductPath", render_product.path),
                        ("ScanPublish.inputs:topicName", SCAN_TOPIC),
                        ("ScanPublish.inputs:type", "laser_scan"),
                        ("ScanPublish.inputs:frameId", "picoscan150"),
                        ("PointsPublish.inputs:renderProductPath", render_product.path),
                        ("PointsPublish.inputs:topicName", POINTS_TOPIC),
                        ("PointsPublish.inputs:type", "point_cloud"),
                        ("PointsPublish.inputs:frameId", "picoscan150"),
                        ("ClockPublish.inputs:topicName", "/clock"),
                    ],
                    og.Controller.Keys.CONNECT: [
                        ("OnPlaybackTick.outputs:tick", "ScanPublish.inputs:execIn"),
                        ("OnPlaybackTick.outputs:tick", "PointsPublish.inputs:execIn"),
                        ("OnPlaybackTick.outputs:tick", "ClockPublish.inputs:execIn"),
                        ("ReadSimTime.outputs:simulationTime", "ClockPublish.inputs:timeStamp"),
                    ],
                },
            )
            record("PASS", "picoscan150 created", f"config={args.lidar_config} variant={args.lidar_variant or 'default'}")
        except Exception as exc:
            record("FAIL", "picoscan150 created", f"{type(exc).__name__}: {exc}")
    else:
        record("SKIP", "picoscan150 created", "no asset server")

    # ---------------------------------------------------------------- Go2
    go2_path = "/World/Go2"
    if assets_root:
        try:
            add_reference_to_stage(usd_path=assets_root + GO2_ASSET, prim_path=go2_path)
            omni.kit.commands.execute("TransformPrimSRT", path=go2_path,
                                      new_translation=Gf.Vec3d(0.0, -2.0, 0.45))
        except Exception as exc:
            record("FAIL", "go2 asset", f"{type(exc).__name__}: {exc}")
    else:
        record("SKIP", "go2 asset", "no asset server")

    # ------------------------------------------------------------ simulate
    world.reset()
    points = 0
    for _ in range(args.frames):
        world.step(render=True)
        if node is not None:
            rclpy.spin_once(node, timeout_sec=0.0)
        if annotator is not None:
            data = annotator.get_data()
            if data and "data" in data and getattr(data["data"], "size", 0) > 0:
                points = max(points, len(data["data"]))

    if annotator is not None:
        if points:
            record("PASS", "picoscan150 returns", f"{points} points in one scan buffer")
        else:
            record("FAIL", "picoscan150 returns", f"no points after {args.frames} frames")

    if node is not None and annotator is not None:
        if scans["n"]:
            record("PASS", "ros2 laser_scan", f"{scans['n']} LaserScan msgs on {SCAN_TOPIC}, {scans['ranges']} valid ranges")
        else:
            record("FAIL", "ros2 laser_scan", f"nothing received on {SCAN_TOPIC} in-process")

    if assets_root and not any(c == "go2 asset" for _, c, _ in RESULTS):
        prim = world.stage.GetPrimAtPath(go2_path)
        roots = [p.GetPath() for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.ArticulationRootAPI)] if prim else []
        if prim and prim.IsValid() and roots:
            record("PASS", "go2 asset", f"articulation root {roots[0]}")
        else:
            record("FAIL", "go2 asset", f"{GO2_ASSET} loaded without an articulation root" if prim else "prim missing")

    # ---------------------------------------------------- training / drone
    try:
        import torch
        if torch.cuda.is_available():
            record("PASS", "torch cuda", f"torch {torch.__version__}, {torch.cuda.get_device_name(0)}")
        else:
            record("FAIL", "torch cuda", f"torch {torch.__version__} cannot see a CUDA device")
    except Exception as exc:
        record("FAIL", "torch cuda", f"{type(exc).__name__}: {exc}")

    try:
        record("PASS", "isaac lab", f"isaaclab {importlib.metadata.version('isaaclab')}, "
                                    f"rsl-rl-lib {importlib.metadata.version('rsl-rl-lib')}")
    except importlib.metadata.PackageNotFoundError as exc:
        record("FAIL", "isaac lab", f"missing package {exc}")
    if not (Path(__file__).resolve().parents[1] / "third_party/IsaacLab/scripts").is_dir():
        record("WARN", "isaac lab scripts", "not fetched yet; `pixi run -e sim lab-scripts` (go2-train does it)")

    try:
        from pegasus.simulator.params import ROBOTS
        record("PASS", "pegasus", f"pegasus-simulator {importlib.metadata.version('pegasus-simulator')}, "
                                  f"vehicles: {', '.join(ROBOTS)}")
    except ImportError:
        record("WARN", "pegasus", "not installed; `pixi run -e sim pegasus-install` (sim-drone does it)")
    except Exception as exc:
        record("FAIL", "pegasus", f"{type(exc).__name__}: {exc}")

    # ------------------------------------------------- cross-env ROS window
    if args.ros_seconds > 0 and annotator is not None:
        print(f"[sim-check] publishing {SCAN_TOPIC}, {POINTS_TOPIC} and /clock for {args.ros_seconds:.0f}s; "
              "run `pixi run ros-check` in the ROS environment now", flush=True)
        end = time.time() + args.ros_seconds
        while time.time() < end and simulation_app.is_running():
            world.step(render=True)
        record("PASS", "ros publish window", f"published for {args.ros_seconds:.0f}s (see ros-check for receipt)")

    if node is not None:
        node.destroy_node()
        rclpy.shutdown()
    report_and_exit()


if __name__ == "__main__":
    main()
