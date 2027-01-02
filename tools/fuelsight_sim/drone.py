"""Drone + SICK picoScan150 scene for `tools/live/drone.py` (sim-live), plus what `sim_drone.py` shares with it.

Kinematic drone: the body is a plain Xform that glides toward the ROS setpoint (clamped speed
and yaw rate), carrying SICK's RTX picoScan150 on the front, vertical and along track (see MOUNTS). There is no flight dynamics here; that is the
Isaac Lab Multirotor in `sim_drone.py`, which owns the app and so stays standalone. This scene
exists to develop the lidar side (mounting, point clouds, mapping) without restarting Isaac.

Same topics and frames as `sim-drone`, so ROS-side code works with either:
  publishes  /clock, /tf (drone/odom -> drone/base_link), /tf_static (drone/base_link -> picoscan150)
             /fuelsight/drone/odom    nav_msgs/Odometry
             /fuelsight/drone/scan    sensor_msgs/LaserScan   (frame picoscan150)
             /fuelsight/drone/points  sensor_msgs/PointCloud2 (frame picoscan150)
  subscribes /fuelsight/drone/setpoint geometry_msgs/PoseStamped (drone/odom frame; position + yaw)
             /fuelsight/drone/yaw_rate std_msgs/Float32 (rad/s; spins the yaw setpoint, 0 stops)

Shared with sim_drone.py: X650_SPEC, the lidar mount, the frame names and `odometry_messages()`.
Top-level imports are stdlib only (sim_drone.py imports the constants before Kit starts).
"""

import math

from .lidar import add_lidar_args
from .scene import Scene, assets_root, new_stage

# Holybro X650 numbers (and its mount). Estimates are fine until they're measured: mark each one
# `# estimate: <source>`. TODO(x650): replace with values from the airframe (weighed), the X650 kit
# spec sheet and a thrust-stand test, then build an X650 USD.
X650_SPEC = {
    "mass_kg": None,               # TODO(x650): all-up mass incl. battery, Pixhawk, picoScan150, mount
    "arm_length_m": None,          # TODO(x650): motor-to-centre distance
    "max_thrust_per_motor_n": None,  # TODO(x650): from the motor/prop thrust table
    "torque_to_thrust_ratio": None,  # TODO(x650): prop yaw-torque coefficient
    # picoScan150 emitter in drone/base_link. Also in fuelsight_drone's URDF (a unit test keeps them equal).
    # estimate: on a bracket 10 cm past the front of the payload rails (they end at x = 0.155 m), hanging just
    # below them. Far enough forward that the plates and rails stay in the sensor's 84 deg blind wedge.
    "lidar_mount_xyz_m": (0.25, 0.0, -0.04),
}
_C45 = math.sqrt(0.5)
# Lidar mount orientations in base_link, wxyz. The sensor's scan plane is its x-y plane; x is the boresight.
MOUNTS = {
    # +90 deg about body x: boresight forward, scan plane = body x-z (vertical, along track). The 84 deg
    # blind wedge behind the sensor faces the body, so the drone doesn't scan itself. Yawing in place sweeps
    # the plane around the vertical axis (360 deg of 3D); flying adds slices along the way.
    "vertical": (_C45, _C45, 0.0, 0.0),
    # Scan plane level with the body: sees walls and posts at flight height while hovering.
    "horizontal": (1.0, 0.0, 0.0, 0.0),
}

BASE_FRAME = "drone/base_link"
ODOM_FRAME = "drone/odom"
DRONE_PATH = "/World/Drone"  # this Xform is drone/base_link
PHYSICS_DT = 0.01  # 100 Hz
TOPIC = "/fuelsight/drone"
LOG = "[drone]"


def lidar_mount():
    """picoScan150 emitter position in drone/base_link [m]."""
    return X650_SPEC["lidar_mount_xyz_m"]


def yaw_from_quat_xyzw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def stamp(sim_time):
    """Simulation time [s] as a ROS (sec, nanosec) pair."""
    sec, nanosec = divmod(round(sim_time * 1_000_000_000), 1_000_000_000)
    return int(sec), int(nanosec)


def odometry_messages(sim_time, position, quat_xyzw, lin_vel_body, ang_vel_body):
    """nav_msgs/Odometry and the matching /tf message (drone/odom -> drone/base_link).

    Quaternions are xyzw, as in ROS and Isaac Lab 3.0. Velocities are in the body frame (REP 105).
    Needs the ROS 2 bridge's rclpy (enable_ros first).
    """
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage

    odom = Odometry()
    odom.header.stamp.sec, odom.header.stamp.nanosec = stamp(sim_time)
    odom.header.frame_id, odom.child_frame_id = ODOM_FRAME, BASE_FRAME
    pp, po = odom.pose.pose.position, odom.pose.pose.orientation
    pp.x, pp.y, pp.z = position
    po.x, po.y, po.z, po.w = quat_xyzw
    tl, ta = odom.twist.twist.linear, odom.twist.twist.angular
    tl.x, tl.y, tl.z = lin_vel_body
    ta.x, ta.y, ta.z = ang_vel_body

    tf = TransformStamped()
    tf.header = odom.header
    tf.child_frame_id = BASE_FRAME
    tr, r = tf.transform.translation, tf.transform.rotation
    tr.x, tr.y, tr.z = position
    r.x, r.y, r.z, r.w = quat_xyzw
    return odom, TFMessage(transforms=[tf])


def add_drone_args(parser):
    parser.add_argument("--altitude", type=float, default=2.0, help="Start (and hover) height [m].")
    parser.add_argument("--max-speed", type=float, default=1.0, help="Speed toward the setpoint [m/s].")
    parser.add_argument("--max-yaw-rate", type=float, default=1.0, help="Yaw rate toward the setpoint [rad/s].")
    parser.add_argument("--spin-rate", type=float, default=0.0,
                        help="Initial yaw-spin rate [rad/s] (also settable on /fuelsight/drone/yaw_rate).")
    parser.add_argument("--mount", default="vertical", choices=sorted(MOUNTS),
                        help="Lidar scan plane: vertical (along track, default) or horizontal.")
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


class DroneScene(Scene):
    """Builds the drone scene on a new stage and flies it toward /fuelsight/drone/setpoint until close()."""

    def __init__(self, args):
        super().__init__(args)
        self.body = None
        self.lidar_path = None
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
        from isaacsim.core.experimental.objects import DomeLight
        from isaacsim.core.simulation_manager import SimulationEvent

        from .kit import RosNode, enable_ros_async
        from .lidar import add_picoscan, lidar_attributes, static_transform

        args = self.args
        # ---- ROS 2 bridge and its in-process rclpy
        rclpy = await enable_ros_async()  # isaacsim.ros2.core + .nodes, bundled Jazzy rclpy
        from geometry_msgs.msg import PoseStamped
        from isaacsim.ros2.nodes import Ros2ClockGraphConfig, create_ros2_clock_graph
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Float32
        from tf2_msgs.msg import TFMessage

        assets_root("SICK's picoScan150 asset")
        # ---- stage, physics (100 Hz) and rendering (50 Hz)
        await new_stage(PHYSICS_DT)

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

        # ---- motion on every physics step
        self._odom_every = max(1, round(1.0 / (args.odom_rate * PHYSICS_DT)))
        self.register_physics((self._on_physics_step, SimulationEvent.PHYSICS_POST_STEP))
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
        from isaacsim.core.simulation_manager import SimulationManager

        half = 0.5 * self._yaw
        quat_xyzw = (0.0, 0.0, math.sin(half), math.cos(half))  # ROS order
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        vel_b = (c * vel_w[0] + s * vel_w[1], -s * vel_w[0] + c * vel_w[1], vel_w[2])
        odom, tf = odometry_messages(SimulationManager.get_simulation_time(), self._pos, quat_xyzw, vel_b,
                                     (0.0, 0.0, yaw_rate))
        self._odom_pub.publish(odom)
        self._tf_pub.publish(tf)

    def close(self):
        super().close()
        self.body = None
