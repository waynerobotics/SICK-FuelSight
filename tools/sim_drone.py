"""X650-like drone with a front, vertical SICK picoScan150, for `pixi run -e sim sim-drone`.

Isaac Lab 3.0 Multirotor (isaaclab_contrib) flown by the Lee position controller on thrust
targets. The picoScan150Pro sits on the front with its scan plane vertical and along the direction of
flight (MOUNTS["vertical"] in fuelsight_sim/drone.py), so yawing in place sweeps the scan plane
through the scene in 3D, and flying adds slices along the way.

ROS 2 (Isaac Sim's bundled Jazzy, Fast DDS; same ROS_DOMAIN_ID as the ROS terminal):
  publishes  /clock                          rosgraph_msgs/Clock (sim time)
             /fuelsight/drone/odom           nav_msgs/Odometry   drone/odom -> drone/base_link
             /tf, /tf_static                 drone/odom -> drone/base_link -> picoscan150
             /fuelsight/drone/scan           sensor_msgs/LaserScan   (frame picoscan150)
             /fuelsight/drone/points         sensor_msgs/PointCloud2 (frame picoscan150)
  subscribes /fuelsight/drone/setpoint       geometry_msgs/PoseStamped (drone/odom frame; position + yaw)
             /fuelsight/drone/yaw_rate       std_msgs/Float32 (rad/s; spins the yaw setpoint, 0 stops)

The setpoint topic is the seam for PX4 later: a PX4/MAVROS bridge can publish the same
setpoints (or replace this controller) without touching the sensor side.

Body: NVIDIA's ARL-Robot-1 quadrotor USD stands in for the X650 until an X650 model exists.
X650_SPEC collects the X650's numbers; unmeasured ones are None or marked as estimates.

Example (in the ROS terminal):
  ros2 topic pub --once /fuelsight/drone/setpoint geometry_msgs/msg/PoseStamped \
      "{header: {frame_id: drone/odom}, pose: {position: {x: 3.0, y: 0.0, z: 2.0}}}"
  ros2 topic pub --once /fuelsight/drone/yaw_rate std_msgs/msg/Float32 "{data: 0.5}"
"""

import argparse
import math
import os

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

# X650 numbers, the lidar mount, frame names and the odometry messages are shared with the live scene.
from fuelsight_sim.drone import (BASE_FRAME, MOUNTS, TOPIC, X650_SPEC, lidar_mount,  # noqa: E402
                                 odometry_messages, yaw_from_quat_xyzw)
from fuelsight_sim.lidar import add_lidar_args  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 conflict_handler="resolve")
parser.add_argument("--physics", default="isaacsim_physx", choices=["isaacsim_physx"],
                    help="Physics backend (the RTX lidar and ROS bridge need Kit + PhysX).")
parser.add_argument("--altitude", type=float, default=2.0, help="Initial hover setpoint height [m].")
parser.add_argument("--spin-rate", type=float, default=0.0,
                    help="Initial yaw-spin rate [rad/s] (also settable on /fuelsight/drone/yaw_rate).")
add_lidar_args(parser)
parser.add_argument("--odom-rate", type=float, default=50.0, help="Odometry/TF publish rate [Hz].")
parser.add_argument("--max_steps", type=int, default=-1, help="Stop after this many physics steps; -1 runs forever.")
add_launcher_args(parser)
parser.set_defaults(visualizer=["kit"], kit_args=os.environ.get("FUELSIGHT_KIT_ROS", ""))
args_cli = parser.parse_args()
args_cli.require_kit = True     # RTX lidar + ROS 2 bridge are Kit extensions
args_cli.enable_cameras = True  # RTX sensors render headless

PHYSICS_DT = 0.01  # 100 Hz


def find_body_prim(stage, root_path, exclude):
    """The robot's main rigid body (prefers a name containing 'base'), for mounting the lidar."""
    from pxr import Usd, UsdPhysics

    bodies = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root_path))
              if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() not in exclude]
    if not bodies:
        raise RuntimeError(f"no rigid body under {root_path}")
    named = [p for p in bodies if "base" in p.GetName().lower()]
    return str((named or bodies)[0].GetPath())


def build_world(sim_utils):
    """Light, ground and something to scan: a row of posts ("trees") ahead of the drone."""
    light_cfg = sim_utils.DomeLightCfg(intensity=1000.0, color=(0.75, 0.75, 0.75))
    light_cfg.func("/World/DomeLight", light_cfg)
    ground_cfg = sim_utils.GroundPlaneCfg()
    ground_cfg.func("/World/defaultGroundPlane", ground_cfg)
    for i in range(6):
        post_cfg = sim_utils.CylinderCfg(radius=0.15, height=4.0)
        post_cfg.func(f"/World/post_{i}", post_cfg, translation=(4.0 + 1.5 * i, (-1) ** i * 1.5, 2.0))


def spawn_robot(sim_cfg):
    """NVIDIA's ARL-Robot-1 quadrotor (the X650 stand-in). Returns (robot, its config, body prim path)."""
    import isaacsim.core.experimental.utils.stage as stage_utils

    from isaaclab.utils import instantiate, replace
    from isaaclab_assets.robots.arl_robot_1 import ARL_ROBOT_1_CFG

    robot_cfg = replace(ARL_ROBOT_1_CFG, prim_path="/World/Robot")
    robot_cfg.actuators["thrusters"].dt = sim_cfg.dt
    robot = instantiate(robot_cfg)
    thruster_names = set(robot_cfg.actuators["thrusters"].thruster_names_expr)
    body_path = find_body_prim(stage_utils.get_current_stage(), "/World/Robot", thruster_names)
    return robot, robot_cfg, body_path


def mount_lidar(body_path):
    """The picoScan150 on the body (vertical mount) plus /clock. Returns the mount (xyz, wxyz)."""
    from isaacsim.ros2.nodes import Ros2ClockGraphConfig, create_ros2_clock_graph

    from fuelsight_sim.lidar import add_picoscan, lidar_attributes

    mount, mount_q_wxyz = lidar_mount(), MOUNTS["vertical"]
    add_picoscan(f"{body_path}/picoScan150", product=args_cli.lidar_product, profile=args_cli.lidar_profile,
                 translation=mount, orientation_wxyz=mount_q_wxyz, graph_path="/Graph/DroneLidar",
                 scan_topic=f"{TOPIC}/scan", points_topic=f"{TOPIC}/points", full_scan=args_cli.full_scan,
                 attributes=lidar_attributes(args_cli))
    create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/Clock"))
    return mount, mount_q_wxyz


def make_controller(robot, robot_cfg, sim):
    """Lee position controller with the ARL-Robot-1 gains (from Isaac Lab's arl_robot_1 example).

    Returns (controller, allocation pseudo-inverse) to turn its wrench into per-motor thrust.
    """
    import torch

    from isaaclab_contrib.controllers.lee_position_control import LeePosController
    from isaaclab_contrib.controllers.lee_position_control_cfg import LeePosControllerCfg

    controller = LeePosController(LeePosControllerCfg(
        K_pos_range=((2.5, 2.5, 1.5), (3.5, 3.5, 2.0)),
        K_vel_range=((2.5, 2.5, 1.5), (3.5, 3.5, 2.0)),
        K_rot_range=((1.6, 1.6, 0.25), (1.85, 1.85, 0.4)),
        K_angvel_range=((0.4, 0.4, 0.075), (0.5, 0.5, 0.09)),
        max_inclination_angle_rad=math.radians(60.0),
        max_yaw_rate=math.radians(60.0),
    ), robot, num_envs=1, device=str(sim.device))
    alloc_pinv = torch.linalg.pinv(torch.tensor(robot_cfg.allocation_matrix, device=sim.device, dtype=torch.float32))
    return controller, alloc_pinv


class DroneRosLink:
    """The ROS side of sim-drone: setpoints and yaw rate in, odometry and TF out."""

    def __init__(self, rclpy, command, mount, mount_q_wxyz):
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Float32
        from tf2_msgs.msg import TFMessage

        from fuelsight_sim.lidar import static_transform

        self.rclpy = rclpy
        self.command = command  # [x, y, z, yaw] in the world (= odom) frame, written by on_setpoint
        self.yaw_rate = args_cli.spin_rate
        rclpy.init()
        self.node = rclpy.create_node("fuelsight_sim_drone")
        self.odom_pub = self.node.create_publisher(Odometry, f"{TOPIC}/odom", 10)
        self.tf_pub = self.node.create_publisher(TFMessage, "/tf", 10)
        tf_static_pub = self.node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(PoseStamped, f"{TOPIC}/setpoint", self.on_setpoint, 10)
        self.node.create_subscription(Float32, f"{TOPIC}/yaw_rate", self.on_yaw_rate, 10)
        tf_static_pub.publish(TFMessage(transforms=[static_transform(BASE_FRAME, mount, mount_q_wxyz)]))

    def on_setpoint(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.command[0, 0], self.command[0, 1], self.command[0, 2] = p.x, p.y, p.z
        if (q.x, q.y, q.z, q.w) != (0.0, 0.0, 0.0, 0.0):
            self.command[0, 3] = yaw_from_quat_xyzw((q.x, q.y, q.z, q.w))
        self.node.get_logger().info(f"setpoint ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) yaw {float(self.command[0, 3]):.2f}")

    def on_yaw_rate(self, msg):
        self.yaw_rate = float(msg.data)

    def publish_state(self, sim_time, robot):
        # Isaac Lab 3.0 quaternions are xyzw, as in ROS.
        odom, tf = odometry_messages(sim_time, robot.data.root_pos_w.torch[0].tolist(),
                                     robot.data.root_quat_w.torch[0].tolist(),
                                     robot.data.root_lin_vel_b.torch[0].tolist(),
                                     robot.data.root_ang_vel_b.torch[0].tolist())
        self.odom_pub.publish(odom)
        self.tf_pub.publish(tf)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def fly(sim, robot, controller, alloc_pinv, command, ros):
    """Step physics: controller -> thrust, spin the ROS node, publish odometry at --odom-rate."""
    import torch

    dt = PHYSICS_DT
    odom_every = max(1, round(1.0 / (args_cli.odom_rate * dt)))
    step = 0
    while sim.is_running() and (args_cli.max_steps < 0 or step < args_cli.max_steps):
        ros.rclpy.spin_once(ros.node, timeout_sec=0.0)
        if ros.yaw_rate:
            command[0, 3] = math.remainder(float(command[0, 3]) + ros.yaw_rate * dt, math.tau)
        wrench = controller.compute(command)
        thrust = torch.matmul(wrench, alloc_pinv.T).clamp(min=0.0)
        robot.set_thrust_target(thrust)
        robot.write_data_to_sim()
        sim.step()
        step += 1
        robot.update(dt)
        if step % odom_every == 0:
            ros.publish_state(step * dt, robot)


def main():
    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli) as physics_cfg:
        import torch

        import isaaclab.sim as sim_utils
        from fuelsight_sim.kit import enable_ros

        rclpy = enable_ros()  # isaacsim.ros2.core + .nodes, bundled Jazzy rclpy

        sim_cfg = sim_utils.SimulationCfg(dt=PHYSICS_DT, device=args_cli.device, physics=physics_cfg,
                                          use_newton_actuators=False)
        sim = sim_utils.SimulationContext(sim_cfg)
        sim.set_setting("/isaaclab/render/rtx_sensors", True)  # pump Kit (RTX + OmniGraph) every step
        build_world(sim_utils)
        robot, robot_cfg, body_path = spawn_robot(sim_cfg)
        mount, mount_q_wxyz = mount_lidar(body_path)
        sim.reset()

        controller, alloc_pinv = make_controller(robot, robot_cfg, sim)
        command = torch.zeros((1, 4), device=sim.device)  # [x, y, z, yaw] in the world (= odom) frame
        command[0, 2] = args_cli.altitude
        ros = DroneRosLink(rclpy, command, mount, mount_q_wxyz)

        missing = [k for k, v in X650_SPEC.items() if v is None]
        print(f"[sim-drone] ARL-Robot-1 stand-in body; X650 values still TODO: {', '.join(missing)}", flush=True)
        print(f"[sim-drone] hovering at {args_cli.altitude:.1f} m; lidar {args_cli.lidar_product}/"
              f"{args_cli.lidar_profile} on {body_path}", flush=True)
        try:
            fly(sim, robot, controller, alloc_pinv, command, ros)
        finally:
            ros.close()


if __name__ == "__main__":
    main()
