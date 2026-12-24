"""Unitree Go2 scene shared by `sim-go2` (standalone app) and `tools/live/go2.py` (sim-live).

Isaac Lab's go2.usd deployed through RobotPolicyRunner with NVIDIA's bundled flat-terrain
policy (200 Hz physics, matching its training), driven by /fuelsight/go2/cmd_vel. Import only
after Kit has started. `Go2Scene.build()` is async so it can run inside an already-running app; a
standalone script drives it with SimulationApp.run_coroutine.
"""

import time

GO2_PATH = "/World/Go2"
LOG = "[go2]"
TOPIC = "/fuelsight/go2"
SPAWN_XYZ = (0.0, 0.0, 0.5)
# TF: world -> dog/odom (the spawn pose) -> dog/base_link. Isaac's odometry is relative to the start
# pose, so dog/odom sits where the Go2 spawned.
WORLD_FRAME = "world"
ODOM_FRAME = "dog/odom"
BASE_FRAME = "dog/base_link"
ODOM_GRAPH = "/Graph/Go2Odometry"


def add_go2_args(parser):
    parser.add_argument("--payload-mass", type=float, default=0.0,
                        help="Extra trunk mass [kg] for mount + drone + lidar (0 = none). TODO: measure.")
    parser.add_argument("--payload-size", type=float, nargs=3, default=(0.30, 0.20, 0.08),
                        metavar=("X", "Y", "Z"), help="Payload box size [m], sitting on top of the trunk.")
    parser.add_argument("--max-lin", type=float, default=1.0, help="Clamp on |linear.x|, |linear.y| [m/s].")
    parser.add_argument("--max-yaw", type=float, default=1.0, help="Clamp on |angular.z| [rad/s].")
    parser.add_argument("--cmd-timeout", type=float, default=0.5, help="Stop if no cmd_vel for this long [s].")
    return parser


def clamp(v, lim):
    return max(-lim, min(lim, v))


def set_odometry_frames(graph_path):
    """Rename the frames that create_ros2_odometry_graph hard-codes (world, odom, <trunk prim name>)
    and put dog/odom at the spawn pose (the helper publishes world -> odom as identity)."""
    import omni.graph.core as og

    values = {
        "PublisherOdometry.inputs:odomFrameId": ODOM_FRAME,
        "PublisherOdometry.inputs:chassisFrameId": BASE_FRAME,
        "TFWorld2Odom.inputs:parentFrameId": WORLD_FRAME,
        "TFWorld2Odom.inputs:childFrameId": ODOM_FRAME,
        "TFWorld2Odom.inputs:translation": SPAWN_XYZ,
        "TFOdom2Robot.inputs:parentFrameId": ODOM_FRAME,
        "TFOdom2Robot.inputs:childFrameId": BASE_FRAME,
    }
    for attr, value in values.items():
        og.Controller.attribute(f"{graph_path}/{attr}").set(value)


def apply_ground_material(stage):
    """Friction 1.0 on the grid environment's ground, as in NVIDIA's Go2 sample."""
    from pxr import UsdPhysics, UsdShade

    material = UsdShade.Material.Define(stage, "/World/ground/Looks/PhysicsMaterial")
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr().Set(1.0)
    physics_material.CreateDynamicFrictionAttr().Set(1.0)
    physics_material.CreateRestitutionAttr().Set(0.0)
    ground = stage.GetPrimAtPath("/World/ground/GroundPlane/CollisionPlane")
    if ground.IsValid():
        UsdShade.MaterialBindingAPI.Apply(ground).Bind(material)


def find_paths(stage):
    from pxr import Usd, UsdPhysics

    root = stage.GetPrimAtPath(GO2_PATH)
    art = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    bodies = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not art or not bodies:
        raise RuntimeError(f"{GO2_PATH}: no articulation root or rigid bodies")
    trunk = next((p for p in bodies if p.GetName() in ("base", "trunk")), bodies[0])
    return str(art[0].GetPath()), str(trunk.GetPath())


def add_payload(stage, trunk_path, mass, size):
    """A collision box with the given mass on top of the trunk (part of the trunk's rigid body)."""
    from pxr import Gf, UsdGeom, UsdPhysics

    path = f"{trunk_path}/fuelsight_payload"
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xform = UsdGeom.Xformable(cube)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.06 + size[2] / 2))  # trunk top is ~6 cm above its origin
    xform.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([(0.9, 0.5, 0.1)])
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(float(mass))
    return path


class Go2Scene:
    """Builds the Go2 scene on a new stage and runs the policy from cmd_vel until close()."""

    def __init__(self, args):
        self.args = args
        self.runner = None
        self.ros = None
        self._callback_ids = []
        self._cmd = {"v": [0.0, 0.0, 0.0], "t": 0.0}
        self._state = {"ready": False, "failed": False}

    async def build(self):
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        from fuelsight_kit import RosNode, enable_ros_async
        from isaacsim.core.rendering_manager import RenderingManager
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
        from isaacsim.storage.native import get_assets_root_path

        args = self.args
        # ---- ROS 2 bridge and its in-process rclpy
        rclpy = await enable_ros_async()  # isaacsim.ros2.core + .nodes, bundled Jazzy rclpy
        if not app_utils.enable_extension("isaacsim.robot.policy.examples"):
            raise RuntimeError("could not enable isaacsim.robot.policy.examples")
        from geometry_msgs.msg import Twist
        from isaacsim.robot.policy.examples import RobotPolicyRunner, get_go2_spec
        from isaacsim.ros2.nodes import (
            Ros2ClockGraphConfig,
            Ros2JointStatesGraphConfig,
            Ros2OdometryGraphConfig,
            create_ros2_clock_graph,
            create_ros2_joint_states_graph,
            create_ros2_odometry_graph,
        )

        # ---- stage, physics (200 Hz, as trained) and rendering (50 Hz)
        app_utils.stop()
        await stage_utils.create_new_stage_async()
        await app_utils.update_app_async(steps=2)
        SimulationManager.set_backend("torch")
        SimulationManager.set_physics_sim_device("cuda")
        SimulationManager.setup_simulation(dt=0.005, device="cuda")
        RenderingManager.set_dt(0.02)

        assets_root = get_assets_root_path()
        if assets_root is None:
            raise RuntimeError("NVIDIA asset server unreachable; go2.usd and the policy are streamed from it")
        stage_utils.add_reference_to_stage(
            usd_path=assets_root + "/Isaac/Environments/Grid/default_environment.usd", path="/World/ground")
        stage = stage_utils.get_current_stage()
        apply_ground_material(stage)

        self.runner = RobotPolicyRunner(get_go2_spec(), prim_path=GO2_PATH, position=list(SPAWN_XYZ))
        self.runner.spawn()
        articulation_root, trunk = find_paths(stage)
        if args.payload_mass > 0:
            path = add_payload(stage, trunk, args.payload_mass, args.payload_size)
            print(f"{LOG} payload {args.payload_mass:.2f} kg at {path}", flush=True)

        create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/Clock"))
        # Per-link TF is off: Isaac names link frames after the USD prims and can't prefix them with
        # dog/. It comes back through robot_state_publisher (frame_prefix dog/) once there is a URDF.
        create_ros2_odometry_graph(Ros2OdometryGraphConfig(
            graph_path=ODOM_GRAPH, articulation_root=articulation_root, chassis_prim=trunk,
            odometry_topic=f"{TOPIC}/odom", tf_topic="/tf", publish_robot_tf=False))
        set_odometry_frames(ODOM_GRAPH)
        create_ros2_joint_states_graph(Ros2JointStatesGraphConfig(
            graph_path="/Graph/Go2JointStates", articulation_root=articulation_root,
            publish_topic=f"{TOPIC}/joint_states", publish_joint_states=True, subscribe_joint_states=False))

        # ---- cmd_vel (spun on every app update)
        self.ros = RosNode(rclpy, "fuelsight_sim_go2")
        self.ros.node.create_subscription(Twist, f"{TOPIC}/cmd_vel", self._on_cmd_vel, 10)

        # ---- policy on every physics step
        self._callback_ids = [
            SimulationManager.register_callback(self._on_physics_step, SimulationEvent.PHYSICS_POST_STEP),
            SimulationManager.register_callback(self._on_stop, SimulationEvent.SIMULATION_STOPPED),
        ]
        app_utils.play()
        print(f"{LOG} running; drive with {TOPIC}/cmd_vel (teleop_twist_keyboard --ros-args -r "
              f"cmd_vel:={TOPIC}/cmd_vel)", flush=True)
        return self

    def _on_cmd_vel(self, msg):
        a = self.args
        self._cmd["v"] = [clamp(msg.linear.x, a.max_lin), clamp(msg.linear.y, a.max_lin),
                          clamp(msg.angular.z, a.max_yaw)]
        self._cmd["t"] = time.monotonic()

    def _on_physics_step(self, dt, context):
        import carb

        runner, state = self.runner, self._state
        if runner is None or runner.articulation is None or state["failed"]:
            return
        if not runner.articulation.is_physics_tensor_entity_valid():
            state["ready"] = False
        fresh = time.monotonic() - self._cmd["t"] < self.args.cmd_timeout
        command = self._cmd["v"] if fresh else [0.0, 0.0, 0.0]
        try:
            if state["ready"]:
                runner.step(dt, command)
            else:
                runner.restart_from_default_state(command)
                state["ready"] = True
        except Exception as exc:  # a physics callback must not raise
            state["failed"] = True
            carb.log_error(f"go2: policy failed, stopping it: {exc}")

    def _on_stop(self, *_):
        self._state["ready"] = False

    def close(self):
        """Stop the sim and release callbacks, ROS node and policy runner. The stage is kept."""
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.simulation_manager import SimulationManager

        app_utils.stop()
        for uid in self._callback_ids:
            SimulationManager.deregister_callback(uid)
        self._callback_ids = []
        if self.ros is not None:
            self.ros.close()
            self.ros = None
        if self.runner is not None:
            self.runner.close()
            self.runner = None
