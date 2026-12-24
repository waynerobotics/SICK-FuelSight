"""X650-like drone with a vertical SICK picoScan150 (push-broom), for `pixi run -e sim sim-drone`.

Isaac Lab 3.0 Multirotor (isaaclab_contrib) flown by the Lee position controller on thrust
targets. The picoScan150Pro is mounted with its scan plane vertical and across the direction of
flight, so flying forward (or yawing in place) sweeps the scan plane through the scene.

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
X650_SPEC below collects the numbers that must come from the real airframe; none are invented.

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

# X650 numbers (all TODO(x650)), the lidar mount and frame names are shared with the live scene.
from fuelsight_drone import BASE_FRAME, MOUNTS, ODOM_FRAME, X650_SPEC, lidar_mount, yaw_from_quat_xyzw  # noqa: E402
from fuelsight_lidar import add_lidar_args  # noqa: E402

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


def find_body_prim(stage, root_path, exclude):
    """The robot's main rigid body (prefers a name containing 'base'), for mounting the lidar."""
    from pxr import Usd, UsdPhysics

    bodies = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root_path))
              if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() not in exclude]
    if not bodies:
        raise RuntimeError(f"no rigid body under {root_path}")
    named = [p for p in bodies if "base" in p.GetName().lower()]
    return str((named or bodies)[0].GetPath())


def main():
    with launch_simulation(cfg=PhysicsCfg(), launcher_args=args_cli) as physics_cfg:
        import isaacsim.core.experimental.utils.stage as stage_utils
        import torch

        import isaaclab.sim as sim_utils
        from isaaclab.utils import instantiate, replace
        from isaaclab_assets.robots.arl_robot_1 import ARL_ROBOT_1_CFG
        from isaaclab_contrib.controllers.lee_position_control import LeePosController
        from isaaclab_contrib.controllers.lee_position_control_cfg import LeePosControllerCfg

        # ---- ROS 2 bridge (bundled Jazzy) and its in-process rclpy
        from fuelsight_kit import enable_ros

        rclpy = enable_ros()  # isaacsim.ros2.core + .nodes, bundled Jazzy rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Float32
        from tf2_msgs.msg import TFMessage
        from fuelsight_lidar import add_picoscan, lidar_attributes, static_transform
        from isaacsim.ros2.nodes import Ros2ClockGraphConfig, create_ros2_clock_graph

        # ---- simulation and scene
        sim_cfg = sim_utils.SimulationCfg(dt=0.01, device=args_cli.device, physics=physics_cfg,
                                          use_newton_actuators=False)
        sim = sim_utils.SimulationContext(sim_cfg)
        sim.set_setting("/isaaclab/render/rtx_sensors", True)  # pump Kit (RTX + OmniGraph) every step
        light_cfg = sim_utils.DomeLightCfg(intensity=1000.0, color=(0.75, 0.75, 0.75))
        light_cfg.func("/World/DomeLight", light_cfg)
        ground_cfg = sim_utils.GroundPlaneCfg()
        ground_cfg.func("/World/defaultGroundPlane", ground_cfg)
        # Something to scan: a row of posts ("trees") ahead of the drone.
        for i in range(6):
            post_cfg = sim_utils.CylinderCfg(radius=0.15, height=4.0)
            post_cfg.func(f"/World/post_{i}", post_cfg, translation=(4.0 + 1.5 * i, (-1) ** i * 1.5, 2.0))

        robot_cfg = replace(ARL_ROBOT_1_CFG, prim_path="/World/Robot")
        robot_cfg.actuators["thrusters"].dt = sim_cfg.dt
        robot = instantiate(robot_cfg)
        thruster_names = set(robot_cfg.actuators["thrusters"].thruster_names_expr)
        body_path = find_body_prim(stage_utils.get_current_stage(), "/World/Robot", thruster_names)

        # ---- picoScan150 mounted vertically: sensor +x (boresight) points down, scan plane = body y-z.
        mount, mount_q_wxyz = lidar_mount(), MOUNTS["vertical"]
        add_picoscan(f"{body_path}/picoScan150", product=args_cli.lidar_product, profile=args_cli.lidar_profile,
                     translation=mount, orientation_wxyz=mount_q_wxyz, graph_path="/Graph/DroneLidar",
                     scan_topic="/fuelsight/drone/scan", points_topic="/fuelsight/drone/points",
                     full_scan=args_cli.full_scan or None,
                     attributes=lidar_attributes(args_cli))
        create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/Graph/Clock"))

        sim.reset()

        # ---- controller (ARL-Robot-1 gains, from Isaac Lab's arl_robot_1 example)
        controller = LeePosController(LeePosControllerCfg(
            K_pos_range=((2.5, 2.5, 1.5), (3.5, 3.5, 2.0)),
            K_vel_range=((2.5, 2.5, 1.5), (3.5, 3.5, 2.0)),
            K_rot_range=((1.6, 1.6, 0.25), (1.85, 1.85, 0.4)),
            K_angvel_range=((0.4, 0.4, 0.075), (0.5, 0.5, 0.09)),
            max_inclination_angle_rad=math.radians(60.0),
            max_yaw_rate=math.radians(60.0),
        ), robot, num_envs=1, device=str(sim.device))
        alloc_pinv = torch.linalg.pinv(torch.tensor(robot_cfg.allocation_matrix, device=sim.device,
                                                    dtype=torch.float32))
        command = torch.zeros((1, 4), device=sim.device)  # [x, y, z, yaw] in the world (= odom) frame
        command[0, 2] = args_cli.altitude
        yaw_rate = [args_cli.spin_rate]

        # ---- ROS node
        rclpy.init()
        node = rclpy.create_node("fuelsight_sim_drone")
        odom_pub = node.create_publisher(Odometry, "/fuelsight/drone/odom", 10)
        tf_pub = node.create_publisher(TFMessage, "/tf", 10)
        tf_static_pub = node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        def on_setpoint(msg):
            p, q = msg.pose.position, msg.pose.orientation
            command[0, 0], command[0, 1], command[0, 2] = p.x, p.y, p.z
            if (q.x, q.y, q.z, q.w) != (0.0, 0.0, 0.0, 0.0):
                command[0, 3] = yaw_from_quat_xyzw((q.x, q.y, q.z, q.w))
            node.get_logger().info(f"setpoint ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) yaw {float(command[0, 3]):.2f}")

        def on_yaw_rate(msg):
            yaw_rate[0] = float(msg.data)

        node.create_subscription(PoseStamped, "/fuelsight/drone/setpoint", on_setpoint, 10)
        node.create_subscription(Float32, "/fuelsight/drone/yaw_rate", on_yaw_rate, 10)

        tf_static_pub.publish(TFMessage(transforms=[static_transform(BASE_FRAME, mount, mount_q_wxyz)]))

        def publish_state(sim_time):
            # Isaac Lab 3.0 quaternions are xyzw, as in ROS.
            pos = robot.data.root_pos_w.torch[0].tolist()
            quat = robot.data.root_quat_w.torch[0].tolist()
            lin_b = robot.data.root_lin_vel_b.torch[0].tolist()
            ang_b = robot.data.root_ang_vel_b.torch[0].tolist()
            sec = int(sim_time)
            nanosec = int((sim_time - sec) * 1e9)
            odom = Odometry()
            odom.header.stamp.sec, odom.header.stamp.nanosec = sec, nanosec
            odom.header.frame_id, odom.child_frame_id = ODOM_FRAME, BASE_FRAME
            pp, po = odom.pose.pose.position, odom.pose.pose.orientation
            pp.x, pp.y, pp.z = pos
            po.x, po.y, po.z, po.w = quat
            tl, ta = odom.twist.twist.linear, odom.twist.twist.angular
            tl.x, tl.y, tl.z = lin_b
            ta.x, ta.y, ta.z = ang_b
            odom_pub.publish(odom)
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = BASE_FRAME
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = pos
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = quat
            tf_pub.publish(TFMessage(transforms=[tf]))

        missing = [k for k, v in X650_SPEC.items() if v is None]
        print(f"[sim-drone] ARL-Robot-1 stand-in body; X650 values still TODO: {', '.join(missing)}", flush=True)
        print(f"[sim-drone] hovering at {args_cli.altitude:.1f} m; lidar {args_cli.lidar_product}/"
              f"{args_cli.lidar_profile} on {body_path}", flush=True)

        dt = sim_cfg.dt
        odom_every = max(1, round(1.0 / (args_cli.odom_rate * dt)))
        step = 0
        while sim.is_running() and (args_cli.max_steps < 0 or step < args_cli.max_steps):
            rclpy.spin_once(node, timeout_sec=0.0)
            if yaw_rate[0]:
                command[0, 3] = math.remainder(float(command[0, 3]) + yaw_rate[0] * dt, math.tau)
            wrench = controller.compute(command)
            thrust = torch.matmul(wrench, alloc_pinv.T).clamp(min=0.0)
            robot.set_thrust_target(thrust)
            robot.write_data_to_sim()
            sim.step()
            step += 1
            robot.update(dt)
            if step % odom_every == 0:
                publish_state(step * dt)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
