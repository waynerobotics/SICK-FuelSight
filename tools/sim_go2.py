"""Unitree Go2 on NVIDIA's bundled flat-terrain policy, driven by /cmd_vel (`pixi run -e sim sim-go2`).

Isaac Sim 6.2 standalone: Isaac Lab's go2.usd deployed through RobotPolicyRunner with the
bundled Go2 policy (200 Hz physics, matching its training), as in NVIDIA's Go2 sample.

ROS 2 (Isaac Sim's bundled Jazzy, Fast DDS; same ROS_DOMAIN_ID as the ROS terminal):
  subscribes /cmd_vel                       geometry_msgs/Twist (linear.x, linear.y, angular.z)
  publishes  /clock                         rosgraph_msgs/Clock
             /fuelsight/go2/odom            nav_msgs/Odometry (odom -> base)
             /tf                            world -> odom -> base -> links
             /fuelsight/go2/joint_states    sensor_msgs/JointState

--payload-mass adds the drone mount + X650 + picoScan150 as a box on the trunk. The bundled
policy was trained without it, so expect worse gait as the mass grows; retrain with
`go2-train` for real payload work.

TODO: attach/detach the drone with a fixed joint between the trunk and the drone body.

Example (in the ROS terminal):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""

import argparse
import os
import time

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--headless", action="store_true", help="Run without the Isaac Sim window.")
parser.add_argument("--payload-mass", type=float, default=0.0,
                    help="Extra trunk mass [kg] for mount + drone + lidar (0 = none). TODO: measure.")
parser.add_argument("--payload-size", type=float, nargs=3, default=(0.30, 0.20, 0.08), metavar=("X", "Y", "Z"),
                    help="Payload box size [m], sitting on top of the trunk.")
parser.add_argument("--max-lin", type=float, default=1.0, help="Clamp on |linear.x|, |linear.y| [m/s].")
parser.add_argument("--max-yaw", type=float, default=1.0, help="Clamp on |angular.z| [rad/s].")
parser.add_argument("--cmd-timeout", type=float, default=0.5, help="Stop if no /cmd_vel for this long [s].")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402  (starts Kit)

simulation_app = SimulationApp({
    "headless": args.headless,
    # Pin the ROS 2 bridge to its bundled Jazzy build (see FUELSIGHT_KIT_ROS in pixi.toml).
    "extra_args": os.environ.get("FUELSIGHT_KIT_ROS", "--/exts/isaacsim.ros2.bridge/ros_distro=jazzy").split(),
})

import carb  # noqa: E402
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

GO2_PATH = "/World/Go2"


def clamp(v, lim):
    return max(-lim, min(lim, v))


def apply_ground_material(stage):
    """Friction 1.0 on the grid environment's ground, as in NVIDIA's Go2 sample."""
    material = UsdShade.Material.Define(stage, "/World/ground/Looks/PhysicsMaterial")
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr().Set(1.0)
    physics_material.CreateDynamicFrictionAttr().Set(1.0)
    physics_material.CreateRestitutionAttr().Set(0.0)
    ground = stage.GetPrimAtPath("/World/ground/GroundPlane/CollisionPlane")
    if ground.IsValid():
        UsdShade.MaterialBindingAPI.Apply(ground).Bind(material)


def find_paths(stage):
    root = stage.GetPrimAtPath(GO2_PATH)
    art = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    bodies = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not art or not bodies:
        raise RuntimeError(f"{GO2_PATH}: no articulation root or rigid bodies")
    trunk = next((p for p in bodies if p.GetName() in ("base", "trunk")), bodies[0])
    return str(art[0].GetPath()), str(trunk.GetPath())


def add_payload(stage, trunk_path, mass, size):
    """A collision box with the given mass on top of the trunk (part of the trunk's rigid body)."""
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


def main():
    # ---- ROS 2 bridge and its in-process rclpy
    carb.settings.get_settings().set_string("/exts/isaacsim.ros2.bridge/ros_distro", "jazzy")
    app_utils.enable_extension("isaacsim.ros2.bridge")
    app_utils.enable_extension("isaacsim.robot.policy.examples")
    app_utils.update_app(steps=5)
    import rclpy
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
    stage_utils.create_new_stage()
    app_utils.update_app(steps=2)
    SimulationManager.set_backend("torch")
    SimulationManager.set_physics_sim_device("cuda")
    SimulationManager.setup_simulation(dt=0.005, device="cuda")
    RenderingManager.set_dt(0.02)

    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("NVIDIA asset server unreachable; go2.usd and the policy are streamed from it")
    stage_utils.add_reference_to_stage(usd_path=assets_root + "/Isaac/Environments/Grid/default_environment.usd",
                                       path="/World/ground")
    stage = stage_utils.get_current_stage()
    apply_ground_material(stage)

    runner = RobotPolicyRunner(get_go2_spec(), prim_path=GO2_PATH, position=[0.0, 0.0, 0.5])
    runner.spawn()
    articulation_root, trunk = find_paths(stage)
    if args.payload_mass > 0:
        path = add_payload(stage, trunk, args.payload_mass, args.payload_size)
        print(f"[sim-go2] payload {args.payload_mass:.2f} kg at {path}", flush=True)

    create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/Clock"))
    create_ros2_odometry_graph(Ros2OdometryGraphConfig(
        graph_path="/Graph/Go2Odometry", articulation_root=articulation_root, chassis_prim=trunk,
        odometry_topic="/fuelsight/go2/odom", tf_topic="/tf", publish_robot_tf=True))
    create_ros2_joint_states_graph(Ros2JointStatesGraphConfig(
        graph_path="/Graph/Go2JointStates", articulation_root=articulation_root,
        publish_topic="/fuelsight/go2/joint_states", publish_joint_states=True, subscribe_joint_states=False))

    # ---- /cmd_vel
    rclpy.init()
    node = rclpy.create_node("fuelsight_sim_go2")
    cmd = {"v": [0.0, 0.0, 0.0], "t": 0.0}

    def on_cmd_vel(msg):
        cmd["v"] = [clamp(msg.linear.x, args.max_lin), clamp(msg.linear.y, args.max_lin),
                    clamp(msg.angular.z, args.max_yaw)]
        cmd["t"] = time.monotonic()

    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 10)

    # ---- policy on every physics step
    state = {"ready": False, "failed": False}

    def on_physics_step(dt, context):
        if runner.articulation is None or state["failed"]:
            return
        if not runner.articulation.is_physics_tensor_entity_valid():
            state["ready"] = False
        command = cmd["v"] if time.monotonic() - cmd["t"] < args.cmd_timeout else [0.0, 0.0, 0.0]
        try:
            if state["ready"]:
                runner.step(dt, command)
            else:
                runner.restart_from_default_state(command)
                state["ready"] = True
        except Exception as exc:  # a physics callback must not raise
            state["failed"] = True
            carb.log_error(f"sim-go2: policy failed, stopping it: {exc}")

    def on_stop(*_):
        state["ready"] = False

    SimulationManager.register_callback(on_physics_step, SimulationEvent.PHYSICS_POST_STEP)
    SimulationManager.register_callback(on_stop, SimulationEvent.SIMULATION_STOPPED)

    app_utils.play()
    print("[sim-go2] running; drive with /cmd_vel (e.g. teleop_twist_keyboard in the ROS terminal)", flush=True)
    while simulation_app.is_running():
        simulation_app.update()
        rclpy.spin_once(node, timeout_sec=0.0)

    node.destroy_node()
    rclpy.shutdown()
    runner.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
