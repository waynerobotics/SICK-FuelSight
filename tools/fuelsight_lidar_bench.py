"""picoScan150 Pro-1 bench: SICK's RTX sensor alone on a stand among known targets (`tools/live/lidar.py`).

The sensor is the PICS150-01000 Pro-1 (part 1134610): SICK's `picoScan100` asset, Product
`picoScan150Pro`, housing included. The targets are laid out so that `tools/lidar_check.py` (ROS side) can
compare the output with the data sheet (`fuelsight_lidar.PICS150_PRO1`, `PROFILES`):
  - near-range ladder: posts whose front faces sit 0.05 .. 5 m from the emitter, one per azimuth
    (the RTX drop below ~3.5 m, roadmap issue 1);
  - FOV ring: a 10 m wall arc over the back (azimuth 120 .. 240 deg): returns should stop at +/-138 deg;
  - far panels: 10 % and 90 % albedo walls at 20 .. 80 m around the data sheet's typical ranges.

Frames: the emitter is the asset origin (scan plane 18.8 mm below the housing top; data sheet 19.03 mm),
x = azimuth 0, scan plane level. Topics:
  publishes /clock, /tf_static (bench -> picoscan150)
            /fuelsight/lidar/scan    sensor_msgs/LaserScan   (frame picoscan150)
            /fuelsight/lidar/points  sensor_msgs/PointCloud2 (frame picoscan150)

Top-level imports are stdlib only: lidar_check.py (default env, no Isaac) imports the target layout.
"""

import math

from fuelsight_lidar import PICS150_PRO1, add_lidar_args

TOPIC = "/fuelsight/lidar"
BENCH_FRAME = "bench"
BENCH_PATH = "/World/Bench"
LOG = "[lidar-bench]"
CASE_BELOW_EMITTER_M = 0.0633  # housing bottom (system plug) under the emitter, from the asset's bounding box

# (front-face distance from the emitter [m], azimuth [deg], post radius [m]). Spread over the right side so
# no post shadows another; the closest posts are widest in angle, so they sit away from the FOV edge.
LADDER = (
    (5.0, -125.0, 0.05),
    (4.0, -113.0, 0.05),
    (3.0, -101.0, 0.05),
    (2.0, -89.0, 0.05),
    (1.0, -77.0, 0.025),
    (0.5, -65.0, 0.025),
    (0.25, -50.0, 0.01),
    (0.1, -33.0, 0.01),
    (0.05, -12.0, 0.01),
)
# (distance [m], azimuth [deg], albedo). Panels face the sensor; 10 % / 90 % are the data sheet's remissions,
# around its typical ranges (Profile01: 40 m @ 10 %, 75 m @ 90 %). 10 and 15 m are references. Measured
# 2026-12-24: the visual albedo does not change the RTX returns (remission comes from SimReady non-visual
# materials), and plain surfaces return up to ~15 m but not at 20 m.
PANELS = (
    (10.0, 8.0, 0.9),
    (15.0, 22.0, 0.9),
    (20.0, 36.0, 0.9),
    (20.0, 50.0, 0.1),
    (35.0, 64.0, 0.1),
    (45.0, 78.0, 0.1),
    (70.0, 92.0, 0.9),
    (80.0, 106.0, 0.9),
)
RING_RADIUS_M = 10.0
RING_AZIMUTH_DEG = (120.0, 240.0)  # covers both FOV edges (+/-138) and the blind sector behind
RING_STEP_DEG = 5.0


def panel_width(distance):
    """Panel width [m]: ~2.3 deg wide seen from the sensor (several rays even at 1 deg), at least 1 m."""
    return max(1.0, 0.04 * distance)


def _quat_z(deg):
    half = math.radians(deg) / 2.0
    return [math.cos(half), 0.0, 0.0, math.sin(half)]  # wxyz


def _polar(r, deg, z):
    a = math.radians(deg)
    return [r * math.cos(a), r * math.sin(a), z]


def add_bench_args(parser):
    parser.add_argument("--height", type=float, default=0.5, help="Scan-plane height above the floor [m].")
    add_lidar_args(parser)
    return parser


def build_targets(height):
    """Floor, stand, ladder, ring and panels (visual-only shapes: the RTX lidar needs no colliders)."""
    from isaacsim.core.experimental.materials import PreviewSurfaceMaterial
    from isaacsim.core.experimental.objects import Cube, Cylinder

    # A solid slab, not GroundPlane: the RTX lidar gets no returns from GroundPlane's wireframe grid.
    Cube("/World/Targets/floor", sizes=1.0, translations=[[30.0, 0.0, -0.05]], scales=[[200.0, 200.0, 0.1]],
         colors=[[0.35, 0.4, 0.35]])
    stand_top = height - CASE_BELOW_EMITTER_M
    Cylinder(f"{BENCH_PATH}/stand", radii=0.02, heights=stand_top, axes="Z",
             translations=[[0.0, 0.0, stand_top / 2.0]], colors=[[0.2, 0.2, 0.2]])

    for i, (dist, az, radius) in enumerate(LADDER):
        Cylinder(f"/World/Targets/ladder_{i}", radii=radius, heights=height + 0.3, axes="Z",
                 translations=[_polar(dist + radius, az, (height + 0.3) / 2.0)], colors=[[0.8, 0.5, 0.1]])

    n = round((RING_AZIMUTH_DEG[1] - RING_AZIMUTH_DEG[0]) / RING_STEP_DEG)
    seg = 2.0 * RING_RADIUS_M * math.tan(math.radians(RING_STEP_DEG / 2.0)) + 0.02  # small overlap, no gaps
    for i in range(n):
        az = RING_AZIMUTH_DEG[0] + (i + 0.5) * RING_STEP_DEG
        Cube(f"/World/Targets/ring_{i}", sizes=1.0, translations=[_polar(RING_RADIUS_M, az, 1.0)],
             orientations=[_quat_z(az)], scales=[[0.1, seg, 2.0]], colors=[[0.6, 0.6, 0.65]])

    materials = {}
    for albedo in sorted({p[2] for p in PANELS}):
        name = f"/World/Looks/albedo_{round(albedo * 100):02d}"
        mat = PreviewSurfaceMaterial(name)
        mat.set_input_values("diffuseColor", [[albedo, albedo, albedo]])
        mat.set_input_values("roughness", [[1.0]])
        materials[albedo] = mat
    for i, (dist, az, albedo) in enumerate(PANELS):
        panel = Cube(f"/World/Targets/panel_{i}", sizes=1.0, translations=[_polar(dist, az, height)],
                     orientations=[_quat_z(az)], scales=[[0.1, panel_width(dist), 2.0]],
                     colors=[[albedo, albedo, albedo]])
        panel.apply_visual_materials(materials[albedo])


def asset_report(lidar_path, overrides):
    """Lines comparing the OmniLidar's attributes with the data sheet."""
    import omni.usd

    prim = omni.usd.get_context().get_stage().GetPrimAtPath(lidar_path)
    core = "omni:sensor:Core:"

    def get(name):
        attr = prim.GetAttribute(core + name)
        return attr.Get() if attr.IsValid() else None

    ds = PICS150_PRO1
    rows = [
        ("wavelength [nm]", get("waveLengthNm"), ds["wavelength_nm"]),
        ("divergence h/v [deg]", (get("divergenceHorDeg"), get("divergenceVerDeg")), ds["divergence_deg"]),
        ("returns", get("maxReturns"), ds["echoes"]),
        ("near range [m]", get("nearRangeM"), ds["working_range_m"][0]),
        ("far range [m]", get("farRangeM"), "profile, see PROFILES"),
        ("min reflectance @ range", (get("minReflectance"), get("minReflectionRangeM")), "10 % @ 40 m (Profile01)"),
        ("min dist between echoes [m]", get("minDistBetweenEchosM"), "-"),
        ("range accuracy [m]", get("rangeAccuracyM"), ds["systematic_error_m"]),
        ("rays per scan", get("numberOfEmitters"), "aperture / resolution"),
        ("scan rate [Hz]", get("scanRateBaseHz"), "profile"),
    ]
    lines = [f"{LOG} {prim.GetAttribute('omni:sensor:marketName').Get()} at {lidar_path}"
             f"{' (with --datasheet overrides)' if overrides else ''}"]
    def fmt(v):
        if isinstance(v, tuple):
            return "(" + ", ".join(fmt(x) for x in v) + ")"
        return f"{v:.4g}" if isinstance(v, float) else str(v)

    lines += [f"{LOG}   {name:<28} sim={fmt(sim):<16} datasheet={want}" for name, sim, want in rows]
    return lines


class LidarBenchScene:
    """Builds the bench on a new stage and runs it until close()."""

    def __init__(self, args):
        self.args = args
        self.ros = None
        self.lidar_path = None

    async def build(self):
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from fuelsight_kit import RosNode, enable_ros_async
        from fuelsight_lidar import add_picoscan, lidar_attributes, static_transform
        from isaacsim.core.experimental.objects import DomeLight
        from isaacsim.core.rendering_manager import RenderingManager
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.storage.native import get_assets_root_path

        args = self.args
        rclpy = await enable_ros_async()
        from isaacsim.ros2.nodes import Ros2ClockGraphConfig, create_ros2_clock_graph
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from tf2_msgs.msg import TFMessage

        if get_assets_root_path() is None:
            raise RuntimeError("NVIDIA asset server unreachable; SICK's picoScan150 asset is streamed from it")

        # ---- stage, physics (100 Hz) and rendering (50 Hz), as in the drone scene
        app_utils.stop()
        await stage_utils.create_new_stage_async()
        await app_utils.update_app_async(steps=2)
        SimulationManager.set_backend("torch")
        SimulationManager.set_physics_sim_device("cuda")
        SimulationManager.setup_simulation(dt=0.01, device="cuda")
        RenderingManager.set_dt(0.02)

        DomeLight("/World/DomeLight").set_intensities(1000.0)
        stage_utils.define_prim(BENCH_PATH, "Xform")
        build_targets(args.height)

        # ---- the picoScan150 Pro-1, scan plane level at --height
        mount, mount_q = (0.0, 0.0, args.height), (1.0, 0.0, 0.0, 0.0)
        overrides = lidar_attributes(args)
        self.lidar_path = add_picoscan(
            f"{BENCH_PATH}/picoScan150", product=args.lidar_product, profile=args.lidar_profile,
            translation=mount, orientation_wxyz=mount_q, graph_path="/Graph/BenchLidar",
            scan_topic=f"{TOPIC}/scan", points_topic=f"{TOPIC}/points", full_scan=args.full_scan or None,
            attributes=overrides)
        create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/Clock"))

        self.ros = RosNode(rclpy, "fuelsight_sim_lidar_bench")
        tf_static = self.ros.node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        tf_static.publish(TFMessage(transforms=[static_transform(BENCH_FRAME, mount, mount_q)]))

        app_utils.play()
        for line in asset_report(self.lidar_path, overrides):
            print(line, flush=True)
        print(f"{LOG} running; points on {TOPIC}/points, scan on {TOPIC}/scan"
              f"{'' if args.full_scan else ' (per-frame slices: use --full-scan for lidar-check)'}", flush=True)
        return self

    def close(self):
        """Stop the sim and release the ROS node. The stage is kept."""
        import isaacsim.core.experimental.utils.app as app_utils

        app_utils.stop()
        if self.ros is not None:
            self.ros.close()
            self.ros = None
