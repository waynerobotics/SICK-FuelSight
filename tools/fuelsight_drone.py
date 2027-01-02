"""Drone + SICK picoScan150 scene shared by `tools/live/drone.py` (sim-live), plus the X650 numbers.

Kinematic drone: the body is a plain Xform that glides toward the ROS setpoint (clamped speed
and yaw rate), carrying SICK's RTX picoScan150. There is no flight dynamics here; that is the
Isaac Lab Multirotor in `sim_drone.py`, which owns the app and so stays standalone. This scene
exists to develop the lidar side (mounting, point clouds, mapping) without restarting Isaac.

Same topics and frames as `sim-drone`, so ROS-side code works with either:
  publishes  /clock, /tf (drone/odom -> drone/base_link), /tf_static (drone/base_link -> picoscan150)
             /fuelsight/drone/odom    nav_msgs/Odometry
             /fuelsight/drone/scan    sensor_msgs/LaserScan   (frame picoscan150)
             /fuelsight/drone/points  sensor_msgs/PointCloud2 (frame picoscan150)
  subscribes /fuelsight/drone/setpoint geometry_msgs/PoseStamped (drone/odom frame; position + yaw)
             /fuelsight/drone/yaw_rate std_msgs/Float32 (rad/s; spins the yaw setpoint, 0 stops)

Top-level imports are stdlib only (sim_drone.py imports the constants before Kit starts).
"""

import math

from fuelsight_lidar import add_lidar_args

# Holybro X650 numbers (and its mount). Estimates are fine until they're measured: mark each one
# `# estimate: <source>`. TODO(x650): replace with values from the airframe (weighed), the X650 kit
# spec sheet and a thrust-stand test, then build an X650 USD.
X650_SPEC = {
    "mass_kg": None,               # TODO(x650): all-up mass incl. battery, Pixhawk, picoScan150, mount
    "arm_length_m": None,          # TODO(x650): motor-to-centre distance
    "max_thrust_per_motor_n": None,  # TODO(x650): from the motor/prop thrust table
    "torque_to_thrust_ratio": None,  # TODO(x650): prop yaw-torque coefficient
    "lidar_mount_xyz_m": None,     # TODO(x650): picoScan150 position in base_link (used once set)
}
# Stand-in mount until X650_SPEC["lidar_mount_xyz_m"] is measured: 12 cm under the body centre.
DEFAULT_LIDAR_MOUNT = (0.0, 0.0, -0.12)
_C45 = math.sqrt(0.5)
# Lidar mount orientations in base_link, wxyz.
MOUNTS = {
    # +90 deg about body y: boresight (+x) points down, scan plane = body y-z (push-broom).
    "vertical": (_C45, 0.0, _C45, 0.0),
    # Scan plane level with the body: sees walls and posts at flight height while hovering.
    "horizontal": (1.0, 0.0, 0.0, 0.0),
}

BASE_FRAME = "drone/base_link"
ODOM_FRAME = "drone/odom"
DRONE_PATH = "/World/Drone"  # this Xform is drone/base_link
TOPIC = "/fuelsight/drone"
LOG = "[drone]"


def lidar_mount():
    return X650_SPEC["lidar_mount_xyz_m"] or DEFAULT_LIDAR_MOUNT


def yaw_from_quat_xyzw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def add_drone_args(parser):
    parser.add_argument("--altitude", type=float, default=2.0, help="Start (and hover) height [m].")
    parser.add_argument("--max-speed", type=float, default=1.0, help="Speed toward the setpoint [m/s].")
    parser.add_argument("--max-yaw-rate", type=float, default=1.0, help="Yaw rate toward the setpoint [rad/s].")
    parser.add_argument("--spin-rate", type=float, default=0.0,
                        help="Initial yaw-spin rate [rad/s] (also settable on /fuelsight/drone/yaw_rate).")
    parser.add_argument("--mount", default="vertical", choices=sorted(MOUNTS),
                        help="Lidar scan plane: vertical (push-broom, default) or horizontal.")
    parser.add_argument("--odom-rate", type=float, default=50.0, help="Odometry/TF publish rate [Hz].")
    add_lidar_args(parser)
    return parser


def build_targets():
    """Something to scan: a floor, the posts from sim-drone, and two walls."""
    from isaacsim.core.experimental.objects import Cube, Cylinder

    # A solid slab, not GroundPlane: the RTX lidar gets no returns from GroundPlane's wireframe grid.
    Cube("/World/Targets/floor", sizes=1.0, translations=[[0.0, 0.0, -0.05]], scales=[[60.0, 60.0, 0.1]],
         colors=[[0.35, 0.4, 0.35]])
    for i in range(6):
        Cylinder(f"/World/Targets/post_{i}", radii=0.15, heights=4.0, axes="Z",
                 translations=[[4.0 + 1.5 * i, (-1) ** i * 1.5, 2.0]], colors=[[0.6, 0.4, 0.2]])
    Cube("/World/Targets/wall", sizes=1.0, translations=[[14.0, 0.0, 2.0]], scales=[[0.2, 10.0, 4.0]],
         colors=[[0.7, 0.7, 0.7]])
    Cube("/World/Targets/side_wall", sizes=1.0, translations=[[8.0, 5.0, 1.0]], scales=[[12.0, 0.2, 2.0]],
         colors=[[0.7, 0.7, 0.7]])


def build_body(stage_utils):
    """Visual-only stand-in body (no rigid body: the drone is kinematic). Returns its XformPrim."""
    from isaacsim.core.experimental.objects import Cube, Cylinder
    from isaacsim.core.experimental.prims import XformPrim

    stage_utils.define_prim(DRONE_PATH, "Xform")
    Cube(f"{DRONE_PATH}/body", sizes=1.0, translations=[[0.0, 0.0, 0.0]], scales=[[0.25, 0.25, 0.08]],
         colors=[[0.15, 0.15, 0.15]])
    arm = 0.32  # stand-in visual only, not an X650 number
    for i, a in enumerate((45.0, 135.0, 225.0, 315.0)):
        x, y = arm * math.cos(math.radians(a)), arm * math.sin(math.radians(a))
        Cylinder(f"{DRONE_PATH}/rotor_{i}", radii=0.12, heights=0.01, axes="Z",
                 translations=[[x, y, 0.03]], colors=[[0.9, 0.3, 0.1] if i < 2 else [0.2, 0.2, 0.2]])
    return XformPrim(DRONE_PATH, reset_xform_op_properties=True)


class DroneScene:
    """Builds the drone scene on a new stage and flies it toward /fuelsight/drone/setpoint until close()."""

    def __init__(self, args):
        self.args = args
        self.ros = None
        self.body = None
        self.lidar_path = None
        self._callback_ids = []
        self._pos = [0.0, 0.0, args.altitude]
        self._yaw = 0.0
        self._target = [0.0, 0.0, args.altitude]
        self._target_yaw = 0.0
        self._spin = args.spin_rate
        self._steps = 0
        self._failed = False

    async def build(self):
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from fuelsight_kit import RosNode, enable_ros_async
        from fuelsight_lidar import add_picoscan, lidar_attributes, static_transform
        from isaacsim.core.experimental.objects import DomeLight
        from isaacsim.core.rendering_manager import RenderingManager
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
        from isaacsim.storage.native import get_assets_root_path

        args = self.args
        # ---- ROS 2 bridge and its in-process rclpy
        rclpy = await enable_ros_async()  # isaacsim.ros2.core + .nodes, bundled Jazzy rclpy
        from geometry_msgs.msg import PoseStamped
        from isaacsim.ros2.nodes import Ros2ClockGraphConfig, create_ros2_clock_graph
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Float32
        from tf2_msgs.msg import TFMessage

        if get_assets_root_path() is None:
            raise RuntimeError("NVIDIA asset server unreachable; SICK's picoScan150 asset is streamed from it")

        # ---- stage, physics (100 Hz) and rendering (50 Hz), same backend/device as the Go2 scene
        app_utils.stop()
        await stage_utils.create_new_stage_async()
        await app_utils.update_app_async(steps=2)
        SimulationManager.set_backend("torch")
        SimulationManager.set_physics_sim_device("cuda")
        SimulationManager.setup_simulation(dt=0.01, device="cuda")
        RenderingManager.set_dt(0.02)

        DomeLight("/World/DomeLight").set_intensities(1000.0)
        build_targets()
        # The lidar is created while the body is unrotated: Lidar.create's orientation is world-frame.
        self.body = build_body(stage_utils)
        self.body.set_world_poses(positions=[self._pos], orientations=[[1.0, 0.0, 0.0, 0.0]])

        # ---- picoScan150 on base_link
        mount, mount_q = lidar_mount(), MOUNTS[args.mount]
        self.lidar_path = add_picoscan(
            f"{DRONE_PATH}/picoScan150", product=args.lidar_product, profile=args.lidar_profile,
            translation=mount, orientation_wxyz=mount_q, graph_path="/Graph/DroneLidar",
            scan_topic=f"{TOPIC}/scan", points_topic=f"{TOPIC}/points", full_scan=args.full_scan,
            attributes=lidar_attributes(args))
        create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/Clock"))

        # ---- ROS node: setpoints in, odom + TF out (spun on every app update)
        self.ros = RosNode(rclpy, "fuelsight_sim_drone")
        node = self.ros.node
        self._odom_pub = node.create_publisher(Odometry, f"{TOPIC}/odom", 10)
        self._tf_pub = node.create_publisher(TFMessage, "/tf", 10)
        self._tf_static_pub = node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(PoseStamped, f"{TOPIC}/setpoint", self._on_setpoint, 10)
        node.create_subscription(Float32, f"{TOPIC}/yaw_rate", self._on_yaw_rate, 10)
        self._tf_static_pub.publish(TFMessage(transforms=[static_transform(BASE_FRAME, mount, mount_q)]))
        self._msgs = {"Odometry": Odometry, "TFMessage": TFMessage}

        # ---- motion on every physics step
        self._odom_every = max(1, round(1.0 / (args.odom_rate * 0.01)))
        self._callback_ids = [
            SimulationManager.register_callback(self._on_physics_step, SimulationEvent.PHYSICS_POST_STEP),
        ]
        app_utils.play()
        missing = [k for k, v in X650_SPEC.items() if v is None]
        print(f"{LOG} kinematic stand-in body; X650 values still TODO: {', '.join(missing)}", flush=True)
        print(f"{LOG} running at {args.altitude:.1f} m; {args.lidar_product}/{args.lidar_profile} "
              f"({args.mount}) at {self.lidar_path}; points on {TOPIC}/points, setpoints on {TOPIC}/setpoint",
              flush=True)
        return self

    # ---- ROS callbacks
    def _on_setpoint(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self._target = [p.x, p.y, p.z]
        if (q.x, q.y, q.z, q.w) != (0.0, 0.0, 0.0, 0.0):
            self._target_yaw = yaw_from_quat_xyzw((q.x, q.y, q.z, q.w))
        self.ros.node.get_logger().info(f"setpoint ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) yaw {self._target_yaw:.2f}")

    def _on_yaw_rate(self, msg):
        self._spin = float(msg.data)

    # ---- physics step: glide toward the setpoint, then publish
    def _on_physics_step(self, dt, context):
        import carb

        if self.body is None or self._failed:
            return
        try:
            a = self.args
            if self._spin:
                self._target_yaw = math.remainder(self._target_yaw + self._spin * dt, math.tau)
            d = [t - p for t, p in zip(self._target, self._pos)]
            dist = math.sqrt(sum(c * c for c in d))
            step = min(dist, a.max_speed * dt)
            vel = [c / dist * step / dt for c in d] if dist > 1e-9 else [0.0, 0.0, 0.0]
            self._pos = [p + v * dt for p, v in zip(self._pos, vel)]
            dyaw = math.remainder(self._target_yaw - self._yaw, math.tau)
            yaw_step = max(-a.max_yaw_rate * dt, min(a.max_yaw_rate * dt, dyaw))
            self._yaw = math.remainder(self._yaw + yaw_step, math.tau)
            half = 0.5 * self._yaw
            self.body.set_world_poses(positions=[self._pos], orientations=[[math.cos(half), 0.0, 0.0, math.sin(half)]])
            self._steps += 1
            if self._steps % self._odom_every == 0:
                self._publish_state(vel, yaw_step / dt)
        except Exception as exc:  # a physics callback must not raise
            self._failed = True
            carb.log_error(f"drone: motion update failed, stopping it: {exc}")

    def _publish_state(self, vel_w, yaw_rate):
        from geometry_msgs.msg import TransformStamped
        from isaacsim.core.simulation_manager import SimulationManager

        t = SimulationManager.get_simulation_time()
        sec = int(t)
        half = 0.5 * self._yaw
        quat_xyzw = (0.0, 0.0, math.sin(half), math.cos(half))  # ROS order
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        vel_b = (c * vel_w[0] + s * vel_w[1], -s * vel_w[0] + c * vel_w[1], vel_w[2])

        odom = self._msgs["Odometry"]()
        odom.header.stamp.sec, odom.header.stamp.nanosec = sec, int((t - sec) * 1e9)
        odom.header.frame_id, odom.child_frame_id = ODOM_FRAME, BASE_FRAME
        pp, po = odom.pose.pose.position, odom.pose.pose.orientation
        pp.x, pp.y, pp.z = self._pos
        po.x, po.y, po.z, po.w = quat_xyzw
        tl, ta = odom.twist.twist.linear, odom.twist.twist.angular
        tl.x, tl.y, tl.z = vel_b
        ta.z = yaw_rate
        self._odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = BASE_FRAME
        tr, r = tf.transform.translation, tf.transform.rotation
        tr.x, tr.y, tr.z = self._pos
        r.x, r.y, r.z, r.w = quat_xyzw
        self._tf_pub.publish(self._msgs["TFMessage"](transforms=[tf]))

    def close(self):
        """Stop the sim and release callbacks and the ROS node. The stage is kept."""
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.simulation_manager import SimulationManager

        app_utils.stop()
        for uid in self._callback_ids:
            SimulationManager.deregister_callback(uid)
        self._callback_ids = []
        if self.ros is not None:
            self.ros.close()
            self.ros = None
        self.body = None
