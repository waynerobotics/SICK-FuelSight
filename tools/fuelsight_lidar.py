"""SICK picoScan150 (RTX) helpers shared by the FuelSight scenes.

The lidar is SICK's own RTX asset: the picoScan150 family ships as `Product` variants of the
`picoScan100` config, created through the experimental RTX API. No stand-in lidars.

Top-level imports are stdlib only, so scripts can import the constants before Kit starts;
`add_picoscan` needs a running Kit app with isaacsim.ros2.nodes enabled.
"""

LIDAR_CONFIG = "picoScan100"  # SICK's asset; the picoScan150 family are its Product variants
LIDAR_FRAME = "picoscan150"
LIDAR_PRODUCTS = ("picoScan150Pro", "picoScan150Prime", "picoScan150Core", "picoScan120")
DEFAULT_PRODUCT = "picoScan150Pro"
DEFAULT_PROFILE = "Profile01_15Hz_0p5deg"


def add_lidar_args(parser):
    parser.add_argument("--lidar-product", default=DEFAULT_PRODUCT, choices=LIDAR_PRODUCTS,
                        help=f"SICK asset 'Product' variant (default: {DEFAULT_PRODUCT}).")
    parser.add_argument("--lidar-profile", default=DEFAULT_PROFILE,
                        help="SICK asset 'Profile' variant, e.g. Profile01_15Hz_0p5deg .. Profile11_15Hz_1p0deg "
                             "(Core supports only Profile02/05/11).")
    parser.add_argument("--full-scan", action="store_true",
                        help="Publish one message per full rotation (accumulateOutputs) instead of the slice "
                             "swept in each render frame.")
    return parser


def add_picoscan(prim_path, *, product=DEFAULT_PRODUCT, profile=DEFAULT_PROFILE, translation=(0.0, 0.0, 0.0),
                 orientation_wxyz=(1.0, 0.0, 0.0, 0.0), graph_path="/Graph/Lidar", scan_topic=None,
                 points_topic=None, frame_id=LIDAR_FRAME, full_scan=None):
    """Create the picoScan150 at `prim_path` (pose relative to its parent) and its ROS 2 graph.

    Publishes a LaserScan on `scan_topic` and/or a PointCloud2 on `points_topic`, both in
    `frame_id`. The graph helper makes its own render product. Returns the OmniLidar prim path.
    By default each message holds the slice of the rotation swept in one render frame;
    `full_scan=True` accumulates a full rotation per message (None keeps the asset's setting).
    Orientation is wxyz (Isaac Sim experimental API convention).
    """
    from isaacsim.ros2.nodes import Ros2RtxLidarGraphConfig, create_ros2_rtx_lidar_graph
    from isaacsim.sensors.experimental.rtx import Lidar

    lidar = Lidar.create(prim_path, config=LIDAR_CONFIG, variant={"Product": product, "Profile": profile},
                         accumulate_outputs=full_scan,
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
