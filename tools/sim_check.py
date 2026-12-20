"""Headless self-test of the FuelSight sim stack (run with `pixi run -e sim sim-check`).

Checks, in order, and prints one PASS/FAIL/WARN/SKIP table at the end:
  1. Host: Python 3.12, NVIDIA RTX GPU and driver, NVIDIA EULA accepted, ROS env clean.
  2. Isaac Sim 6.2 starts headless.
  3. ROS 2 bridge auto-configures its bundled Jazzy libraries; the in-process rclpy works.
  4. SICK picoScan150 RTX lidar (SICK's model from NVIDIA's asset server, experimental RTX
     API) returns points, and its LaserScan arrives over ROS 2. Frame id: picoscan150.
  5. Unitree Go2 asset loads as an articulation, and NVIDIA's bundled Go2 policy loads
     and steps.
  6. torch sees CUDA; Isaac Lab 3.0 + RSL-RL installed; the isaaclab_contrib Multirotor
     (used by sim-drone) and its reference robot config import.

With --ros-seconds N it keeps publishing /clock, the scan and the point cloud for N
seconds so that `pixi run ros-check` in the ROS environment (another terminal, same
ROS_DOMAIN_ID) can confirm the cross-environment DDS link.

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

from fuelsight_kit import kit_ros_args

RESULTS = []  # (status, check, detail)
SCAN_TOPIC = "/fuelsight/check/scan"
POINTS_TOPIC = "/fuelsight/check/points"
LIDAR_FRAME = "picoscan150"
# The picoScan150 family ships as variants of SICK's picoScan100 asset.
LIDAR_CONFIG = "picoScan100"
LIDAR_PRODUCTS = ("picoScan150Pro", "picoScan150Prime", "picoScan150Core", "picoScan120")
GO2_ASSET = "/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"  # Isaac Lab's UNITREE_GO2_CFG
MIN_DRIVER = (580, 0)  # Isaac Sim 6.x minimum; the lab PC's 595.112.07 is fine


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
    if sys.version_info[:2] == (3, 12):
        record("PASS", "python", platform.python_version())
    else:
        record("FAIL", "python", f"{platform.python_version()}; Isaac Sim 6.2 needs 3.12 (use `pixi run -e sim ...`)")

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
            hint = "" if status == "PASS" else " (older than Isaac Sim 6's 580 minimum)"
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

    # The bridge only uses its bundled libraries when ROS_DISTRO is unset (sim_activate.sh).
    lib = pkg / "exts" / "isaacsim.ros2.core" / "jazzy" / "lib"
    domain = os.environ.get("ROS_DOMAIN_ID", "0 (unset)")
    if os.environ.get("ROS_DISTRO"):
        record("FAIL", "ros env", f"ROS_DISTRO={os.environ['ROS_DISTRO']} is set, so the bridge expects a sourced "
                                  "ROS install; run through `pixi run -e sim` (sim_activate.sh unsets it)")
    elif not lib.is_dir():
        record("FAIL", "ros env", f"bundled Jazzy libraries missing at {lib}")
    else:
        record("PASS", "ros env", f"ROS_DISTRO unset (bridge auto-config), RMW={os.environ.get('RMW_IMPLEMENTATION')}, "
                                  f"ROS_DOMAIN_ID={domain}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ros-seconds", type=float, default=0.0,
                        help="Keep publishing for this long after the checks (for `pixi run ros-check`).")
    parser.add_argument("--lidar-product", default="picoScan150Pro", choices=LIDAR_PRODUCTS,
                        help="SICK asset 'Product' variant (default: picoScan150Pro).")
    parser.add_argument("--lidar-profile", default="Profile01_15Hz_0p5deg",
                        help="SICK asset 'Profile' variant, e.g. Profile01_15Hz_0p5deg .. Profile11_15Hz_1p0deg "
                             "(Core supports only Profile02/05/11).")
    parser.add_argument("--frames", type=int, default=150, help="App updates to run for the sensor checks.")
    args = parser.parse_args()

    check_host()

    # ---------------------------------------------------------------- Kit
    t0 = time.time()
    try:
        from isaacsim import SimulationApp
        simulation_app = SimulationApp({"headless": True, "extra_args": kit_ros_args()})
    except BaseException as exc:  # SystemExit included: Kit exits on fatal startup errors
        record("FAIL", "isaac sim start", f"{type(exc).__name__}: {exc}")
        report_and_exit()
    record("PASS", "isaac sim start", f"headless Kit up in {time.time() - t0:.0f}s")

    import carb
    import isaacsim.core.experimental.utils.app as app_utils
    from fuelsight_kit import enable_ros
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import Cube, GroundPlane
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Usd, UsdPhysics

    # ---------------------------------------------------------- ROS bridge
    rclpy = node = None
    scans = {"n": 0, "ranges": 0}
    try:
        _rclpy = enable_ros()  # isaacsim.ros2.core + .nodes, bundled Jazzy rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan

        rclpy = _rclpy
        rclpy.init()
        node = rclpy.create_node("fuelsight_sim_check")

        def on_scan(msg):
            scans["n"] += 1
            scans["ranges"] = sum(1 for r in msg.ranges if msg.range_min <= r <= msg.range_max)

        node.create_subscription(LaserScan, SCAN_TOPIC, on_scan, qos_profile_sensor_data)
        fallback = carb.settings.get_settings().get_as_bool("/exts/isaacsim.ros2.bridge/internal_lib_fallback")
        record("PASS" if fallback else "WARN", "ros2 bridge",
               f"ROS_DISTRO={os.environ.get('ROS_DISTRO')}, internal libs={fallback}, "
               f"rclpy from {Path(rclpy.__file__).parent}")
    except Exception as exc:
        record("FAIL", "ros2 bridge", f"{type(exc).__name__}: {exc}")

    # --------------------------------------------------------------- scene
    stage_utils.create_new_stage()
    app_utils.update_app(steps=2)
    # Go2 policy rate: 200 Hz physics, 50 Hz rendering (as in NVIDIA's Go2 sample).
    SimulationManager.set_backend("torch")
    SimulationManager.set_physics_sim_device("cuda")
    SimulationManager.setup_simulation(dt=0.005, device="cuda")
    RenderingManager.set_dt(0.02)

    GroundPlane("/World/GroundPlane")
    # Walls and a post around the lidar so every scan has returns.
    for i, (pos, scale) in enumerate([((4, 0, 0.5), (0.2, 8, 1)), ((-4, 0, 0.5), (0.2, 8, 1)),
                                      ((0, 4, 0.5), (8, 0.2, 1)), ((0, -4, 0.5), (8, 0.2, 1)),
                                      ((1.5, 1.5, 0.5), (0.1, 0.1, 1))]):
        Cube(f"/World/Target_{i}", sizes=1.0, positions=[pos], scales=[scale])

    assets_root = get_assets_root_path()
    if assets_root:
        record("PASS", "asset server", assets_root)
    else:
        record("FAIL", "asset server", "unreachable; the SICK lidar and Go2 USDs are streamed from NVIDIA's server")

    # ---------------------------------------------------- SICK picoScan150
    sensor = None
    if assets_root:
        try:
            from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor

            variant = {"Product": args.lidar_product, "Profile": args.lidar_profile}
            lidar = Lidar.create("/World/picoScan150", config=LIDAR_CONFIG, variant=variant,
                                 translations=[[0.0, 0.0, 0.5]])
            lidar_path = lidar.paths[0]
            prim = stage_utils.get_current_stage().GetPrimAtPath(lidar_path)
            if not prim.IsValid() or prim.GetTypeName() != "OmniLidar":
                raise RuntimeError(f"expected an OmniLidar prim at {lidar_path}, got "
                                   f"{prim.GetTypeName() if prim.IsValid() else 'nothing'}")
            sensor = LidarSensor(lidar, annotators=["generic-model-output"])
            record("PASS", "picoscan150 created", f"{LIDAR_CONFIG} {args.lidar_product}/{args.lidar_profile} "
                                                  f"at {lidar_path}")
        except Exception as exc:
            sensor = None
            record("FAIL", "picoscan150 created", f"{type(exc).__name__}: {exc}")
    else:
        record("SKIP", "picoscan150 created", "no asset server")

    ros_graphs = False
    if sensor is not None and node is not None:
        try:
            from isaacsim.ros2.nodes import (
                Ros2ClockGraphConfig,
                Ros2RtxLidarGraphConfig,
                create_ros2_clock_graph,
                create_ros2_rtx_lidar_graph,
            )

            create_ros2_rtx_lidar_graph(Ros2RtxLidarGraphConfig(
                graph_path="/Graph/FuelSightCheckLidar", lidar_prim=lidar_path, frame_id=LIDAR_FRAME,
                render_product_prim=str(sensor.render_product.GetPath()),
                publish_laser_scan=True, laser_scan_topic=SCAN_TOPIC,
                publish_point_cloud=True, point_cloud_topic=POINTS_TOPIC))
            create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/FuelSightCheckClock"))
            ros_graphs = True
            record("PASS", "ros2 lidar graph", f"{SCAN_TOPIC}, {POINTS_TOPIC}, /clock (frame {LIDAR_FRAME})")
        except Exception as exc:
            record("FAIL", "ros2 lidar graph", f"{type(exc).__name__}: {exc}")
    elif sensor is not None:
        record("SKIP", "ros2 lidar graph", "ROS 2 bridge not available")

    # ---------------------------------------------------------------- Go2
    go2_path = "/World/Go2"
    runner = None
    policy = {"steps": 0, "error": None, "ready": False}
    if assets_root:
        try:
            app_utils.enable_extension("isaacsim.robot.policy.examples")
            from isaacsim.robot.policy.examples import RobotPolicyRunner, get_go2_spec

            runner = RobotPolicyRunner(get_go2_spec(), prim_path=go2_path, position=[0.0, -2.0, 0.5])
            runner.spawn()
            prim = stage_utils.get_current_stage().GetPrimAtPath(go2_path)
            roots = [p.GetPath() for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
            if roots:
                record("PASS", "go2 asset", f"articulation root {roots[0]}")
            else:
                record("FAIL", "go2 asset", f"{go2_path} has no articulation root")
        except Exception as exc:
            runner = None
            record("FAIL", "go2 asset", f"{type(exc).__name__}: {exc}")
    else:
        record("SKIP", "go2 asset", "no asset server")

    def on_physics_step(dt, context):
        if runner is None or runner.articulation is None or policy["error"]:
            return
        try:
            if policy["ready"]:
                runner.step(dt, [0.0, 0.0, 0.0])
                policy["steps"] += 1
            else:
                runner.restart_from_default_state([0.0, 0.0, 0.0])
                policy["ready"] = True
        except Exception as exc:  # a physics callback must not raise
            policy["error"] = f"{type(exc).__name__}: {exc}"

    callback_id = SimulationManager.register_callback(on_physics_step, SimulationEvent.PHYSICS_POST_STEP)

    # ------------------------------------------------------------ simulate
    app_utils.play()
    points = 0
    for _ in range(args.frames):
        simulation_app.update()
        if node is not None:
            rclpy.spin_once(node, timeout_sec=0.0)
        if sensor is not None and sensor.has_data():
            try:
                from isaacsim.sensors.experimental.rtx import parse_generic_model_output_data
                data, _ = sensor.get_data("generic-model-output")
                if data is not None:
                    points = max(points, int(parse_generic_model_output_data(data).numElements))
            except Exception as exc:
                record("FAIL", "picoscan150 returns", f"reading output: {type(exc).__name__}: {exc}")
                sensor = None

    if sensor is not None:
        if points:
            record("PASS", "picoscan150 returns", f"{points} returns in one frame")
        else:
            record("FAIL", "picoscan150 returns", f"no returns after {args.frames} frames")

    if ros_graphs:
        if scans["n"]:
            record("PASS", "ros2 laser_scan", f"{scans['n']} LaserScan msgs on {SCAN_TOPIC}, "
                                              f"{scans['ranges']} valid ranges")
        else:
            record("FAIL", "ros2 laser_scan", f"nothing received on {SCAN_TOPIC} in-process")

    if runner is not None:
        if policy["error"]:
            record("FAIL", "go2 policy", policy["error"])
        elif policy["steps"] == 0:
            record("FAIL", "go2 policy", "the policy never stepped (physics callback did not run)")
        else:
            detail = f"bundled flat-terrain policy stepped {policy['steps']}x"
            try:
                positions, _ = runner.articulation.get_world_poses()
                z = float(positions.numpy()[0][2])
                detail += f", base z={z:.2f} m"
                status = "PASS" if z > 0.2 else "WARN"
                if status == "WARN":
                    detail += " (fell over?)"
            except Exception:
                status = "PASS"
            record(status, "go2 policy", detail)
    SimulationManager.deregister_callback(callback_id)

    # ------------------------------------------------- training / drone libs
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

    try:
        from isaaclab_assets.robots.arl_robot_1 import ARL_ROBOT_1_CFG
        from isaaclab_contrib.assets import Multirotor, MultirotorCfg  # noqa: F401

        if not isinstance(ARL_ROBOT_1_CFG, MultirotorCfg):
            raise TypeError(f"ARL_ROBOT_1_CFG is {type(ARL_ROBOT_1_CFG).__name__}, not MultirotorCfg")
        n = len(ARL_ROBOT_1_CFG.actuators["thrusters"].thruster_names_expr)
        record("PASS", "multirotor", f"isaaclab_contrib Multirotor + ARL-Robot-1 config ({n} thrusters); "
                                     "run `sim-drone` for the flying test")
    except Exception as exc:
        record("FAIL", "multirotor", f"{type(exc).__name__}: {exc}")

    # ------------------------------------------------- cross-env ROS window
    if args.ros_seconds > 0 and ros_graphs:
        print(f"[sim-check] publishing {SCAN_TOPIC}, {POINTS_TOPIC} and /clock for {args.ros_seconds:.0f}s; "
              "run `pixi run ros-check` in the ROS terminal now", flush=True)
        end = time.time() + args.ros_seconds
        while time.time() < end and simulation_app.is_running():
            simulation_app.update()
        record("PASS", "ros publish window", f"published for {args.ros_seconds:.0f}s (see ros-check for receipt)")

    if node is not None:
        node.destroy_node()
        rclpy.shutdown()
    report_and_exit()


if __name__ == "__main__":
    main()
