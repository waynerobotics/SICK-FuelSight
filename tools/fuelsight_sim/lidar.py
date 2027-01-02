"""SICK picoScan150 (RTX) helpers shared by the FuelSight scenes.

The lidar is SICK's own RTX asset: the picoScan150 family ships as `Product` variants of the
`picoScan100` config, created through the experimental RTX API. No stand-in lidars.

Top-level imports are stdlib only, so scripts can import the constants before Kit starts;
`add_picoscan` needs a running Kit app with isaacsim.ros2.nodes enabled.
"""

import argparse

LIDAR_CONFIG = "picoScan100"  # SICK's asset; the picoScan150 family are its Product variants
LIDAR_FRAME = "picoscan150"
LIDAR_PRODUCTS = ("picoScan150Pro", "picoScan150Prime", "picoScan150Core", "picoScan120")
DEFAULT_PRODUCT = "picoScan150Pro"
DEFAULT_PROFILE = "Profile01_15Hz_0p5deg"

# The sensor we use: SICK PICS150-01000 Pro-1 (part no. 1134610) = the `picoScan150Pro` Product variant.
# Source: SICK data sheet "PICS150-01000 Pro-1", 2026-11-20 (docs/picoScan/README.md; www.sick.com/1134610).
PICS150_PRO1 = {
    "part_no": "1134610",
    "product_variant": "picoScan150Pro",
    "aperture_deg": 276.0,               # -138 deg .. +138 deg
    "working_range_m": (0.05, 120.0),    # 120 m only on reflectors with range extension
    "typical_range_m": {"90%": 75.0, "10%": 40.0},  # 10 klx, "Standard" sensitivity
    "wavelength_nm": 940.0,
    "divergence_deg": 0.27,              # 4.8 mrad, horizontal and vertical
    "echoes": 3,
    "systematic_error_m": 0.020,         # typ.; max 0.030
    "statistical_error_m": 0.002,        # 1 sigma, 0.05 .. 5 m
    "scan_field_flatness_deg": 1.0,
    "weight_kg": 0.220,                  # without system plug
    "size_mm": (60.0, 60.0, 82.0),       # L x W x H
    "transmission_axis_below_top_mm": 19.03,
}
# Dynamic Sensing Profiles: asset Profile variant -> (scan Hz, angular resolution deg,
# typical range at 10 klx for 10 % / 90 % remission [m]), from the data sheet's working-range table.
PROFILES = {
    "Profile01_15Hz_0p5deg": (15, 0.5, 40.0, 75.0),
    "Profile02_15Hz_0p33deg": (15, 0.33, 40.0, 75.0),
    "Profile03_20Hz_0p1deg": (20, 0.1, 27.0, 45.0),
    "Profile04_20Hz_0p25deg": (20, 0.25, 34.0, 65.0),
    "Profile05_25Hz_0p25deg": (25, 0.25, 33.0, 62.0),
    "Profile06_30Hz_0p1deg": (30, 0.1, 25.0, 30.0),
    "Profile07_40Hz_0p25deg": (40, 0.25, 29.0, 55.0),
    "Profile08_50Hz_0p25deg": (50, 0.25, 27.0, 52.0),
    "Profile09_15Hz_0p05deg": (15, 0.05, 25.0, 25.0),
    "Profile10_40Hz_0p125deg": (40, 0.125, 24.0, 30.0),
    "Profile11_15Hz_1p0deg": (15, 1.0, 40.0, 75.0),
}
# Where SICK's RTX asset (modelVersion 1.2.0) differs from the data sheet. Opt-in (--datasheet):
# the default stays SICK's asset as shipped. Asset values: 905 nm, divergence 0, 1 return.
# Beam divergence is left out: with divergenceHorDeg and divergenceVerDeg both set to 0.27 (Isaac Sim 6.2),
# the lidar publishes nothing at all, and the Kit log shows no error. Either one alone works, but that is half a
# beam model (measured 2026-12-24, docs/picoScan/README.md).
_CORE = "omni:sensor:Core:"
DATASHEET_OVERRIDES = {
    f"{_CORE}waveLengthNm": PICS150_PRO1["wavelength_nm"],
    f"{_CORE}maxReturns": PICS150_PRO1["echoes"],
}


def add_lidar_args(parser):
    parser.add_argument("--lidar-product", default=DEFAULT_PRODUCT, choices=LIDAR_PRODUCTS,
                        help=f"SICK asset 'Product' variant (default: {DEFAULT_PRODUCT}).")
    parser.add_argument("--lidar-profile", default=DEFAULT_PROFILE,
                        help="SICK asset 'Profile' variant, e.g. Profile01_15Hz_0p5deg .. Profile11_15Hz_1p0deg "
                             "(Core supports only Profile02/05/11).")
    parser.add_argument("--full-scan", action=argparse.BooleanOptionalAction, default=True,
                        help="Publish one message per full rotation (accumulateOutputs). --no-full-scan publishes "
                             "partial scans, which makes the viewport flash black in the RTX Real-Time modes (#9).")
    parser.add_argument("--datasheet", action="store_true",
                        help="Override the asset's wavelength and number of returns with the "
                             "PICS150-01000 Pro-1 data sheet values (default: SICK's asset as shipped).")
    return parser


def lidar_attributes(args):
    """The OmniLidar attribute overrides that the parsed lidar args ask for (None = none)."""
    return dict(DATASHEET_OVERRIDES) if getattr(args, "datasheet", False) else None


def add_picoscan(prim_path, *, product=DEFAULT_PRODUCT, profile=DEFAULT_PROFILE, translation=(0.0, 0.0, 0.0),
                 orientation_wxyz=(1.0, 0.0, 0.0, 0.0), graph_path="/Graph/Lidar", scan_topic=None,
                 points_topic=None, frame_id=LIDAR_FRAME, full_scan=True, attributes=None):
    """Create the picoScan150 at `prim_path` (pose relative to its parent) and its ROS 2 graph.

    Publishes a LaserScan on `scan_topic` and/or a PointCloud2 on `points_topic`, both in
    `frame_id`. The graph helper makes its own render product. Returns the OmniLidar prim path.
    `full_scan=True` (default) accumulates a full rotation per message, like the real sensor's full-frame
    output. SICK's asset ships with False (partial scans), which makes the viewport flash black in the RTX
    Real-Time modes (#9). None keeps the asset's setting.
    `attributes` sets OmniLidar attributes on top of the asset's (e.g. DATASHEET_OVERRIDES).
    Orientation is wxyz (Isaac Sim experimental API convention).
    """
    from isaacsim.ros2.nodes import Ros2RtxLidarGraphConfig, create_ros2_rtx_lidar_graph
    from isaacsim.sensors.experimental.rtx import Lidar

    lidar = Lidar.create(prim_path, config=LIDAR_CONFIG, variant={"Product": product, "Profile": profile},
                         accumulate_outputs=full_scan, attributes=attributes,
                         translations=[list(translation)], orientations=[list(orientation_wxyz)])
    lidar_path = lidar.paths[0]
    if scan_topic or points_topic:
        create_ros2_rtx_lidar_graph(Ros2RtxLidarGraphConfig(
            graph_path=graph_path, lidar_prim=lidar_path, frame_id=frame_id,
            publish_laser_scan=bool(scan_topic), laser_scan_topic=scan_topic or "/laser_scan",
            publish_point_cloud=bool(points_topic), point_cloud_topic=points_topic or "/point_cloud"))
    return lidar_path


def static_transform(parent_frame, translation, orientation_wxyz, child_frame=LIDAR_FRAME):
    """geometry_msgs/TransformStamped for the lidar mount (ROS quaternion order is xyzw)."""
    from geometry_msgs.msg import TransformStamped

    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = parent_frame, child_frame
    t = tf.transform.translation
    t.x, t.y, t.z = translation
    w, x, y, z = orientation_wxyz
    r = tf.transform.rotation
    r.x, r.y, r.z, r.w = x, y, z, w
    return tf
