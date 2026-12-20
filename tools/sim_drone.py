"""X650-like drone with a vertical SICK picoScan150 (push-broom), for `pixi run -e sim sim-drone`.

Isaac Lab 3.0 Multirotor (isaaclab_contrib) flown by the Lee position controller on thrust
targets. The picoScan150Pro is mounted with its scan plane vertical and across the direction of
flight, so flying forward (or yawing in place) sweeps the scan plane through the scene.

ROS 2 (Isaac Sim's bundled Jazzy, Fast DDS; same ROS_DOMAIN_ID as the ROS terminal):
  publishes  /clock                          rosgraph_msgs/Clock (sim time)
             /fuelsight/drone/odom           nav_msgs/Odometry   odom -> base_link
             /tf, /tf_static                 odom -> base_link -> picoscan150
             /fuelsight/drone/scan           sensor_msgs/LaserScan   (frame picoscan150)
             /fuelsight/drone/points         sensor_msgs/PointCloud2 (frame picoscan150)
  subscribes /fuelsight/drone/setpoint       geometry_msgs/PoseStamped (odom frame; position + yaw)
             /fuelsight/drone/yaw_rate       std_msgs/Float32 (rad/s; spins the yaw setpoint, 0 stops)

The setpoint topic is the seam for PX4 later: a PX4/MAVROS bridge can publish the same
setpoints (or replace this controller) without touching the sensor side.

Body: NVIDIA's ARL-Robot-1 quadrotor USD stands in for the X650 until an X650 model exists.
X650_SPEC below collects the numbers that must come from the real airframe; none are invented.

Example (in the ROS terminal):
  ros2 topic pub --once /fuelsight/drone/setpoint geometry_msgs/msg/PoseStamped \
      "{header: {frame_id: odom}, pose: {position: {x: 3.0, y: 0.0, z: 2.0}}}"
  ros2 topic pub --once /fuelsight/drone/yaw_rate std_msgs/msg/Float32 "{data: 0.5}"
"""

import argparse
import math
import os

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg

# Numbers that must come from the Holybro X650 (and its mount) before this model is trusted.
# They are not used yet: the ARL-Robot-1 stand-in brings its own. TODO(x650): fill in from the
# airframe (weighed), the X650 kit spec sheet and a thrust-stand test, then build an X650 USD.
X650_SPEC = {
    "mass_kg": None,               # TODO(x650): all-up mass incl. battery, Pixhawk, picoScan150, mount
    "arm_length_m": None,          # TODO(x650): motor-to-centre distance
    "max_thrust_per_motor_n": None,  # TODO(x650): from the motor/prop thrust table
    "torque_to_thrust_ratio": None,  # TODO(x650): prop yaw-torque coefficient
    "lidar_mount_xyz_m": None,     # TODO(x650): picoScan150 position in base_link (used below once set)
}
# Stand-in mount until X650_SPEC["lidar_mount_xyz_m"] is measured: 12 cm under the body centre.
DEFAULT_LIDAR_MOUNT = (0.0, 0.0, -0.12)

LIDAR_CONFIG = "picoScan100"  # SICK's asset; the picoScan150 family are its Product variants
LIDAR_FRAME = "picoscan150"
BASE_FRAME = "base_link"
ODOM_FRAME = "odom"

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 conflict_handler="resolve")
parser.add_argument("--physics", default="isaacsim_physx", choices=["isaacsim_physx"],
                    help="Physics backend (the RTX lidar and ROS bridge need Kit + PhysX).")
parser.add_argument("--altitude", type=float, default=2.0, help="Initial hover setpoint height [m].")
parser.add_argument("--spin-rate", type=float, default=0.0,
                    help="Initial yaw-spin rate [rad/s] (also settable on /fuelsight/drone/yaw_rate).")
parser.add_argument("--lidar-product", default="picoScan150Pro", help="SICK asset 'Product' variant.")
parser.add_argument("--lidar-profile", default="Profile01_15Hz_0p5deg", help="SICK asset 'Profile' variant.")
parser.add_argument("--odom-rate", type=float, default=50.0, help="Odometry/TF publish rate [Hz].")
parser.add_argument("--max_steps", type=int, default=-1, help="Stop after this many physics steps; -1 runs forever.")
add_launcher_args(parser)
parser.set_defaults(visualizer=["kit"], kit_args=os.environ.get("FUELSIGHT_KIT_ROS", ""))
args_cli = parser.parse_args()
args_cli.require_kit = True     # RTX lidar + ROS 2 bridge are Kit extensions
args_cli.enable_cameras = True  # RTX sensors render headless


def yaw_from_quat_xyzw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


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
        import carb
        import isaacsim.core.experimental.utils.app as app_utils
        import isaacsim.core.experimental.utils.stage as stage_utils
        import torch

        import isaaclab.sim as sim_utils
        from isaaclab.utils import instantiate, replace
        from isaaclab_assets.robots.arl_robot_1 import ARL_ROBOT_1_CFG
        from isaaclab_contrib.controllers.lee_position_control import LeePosController
        from isaaclab_contrib.controllers.lee_position_control_cfg import LeePosControllerCfg

        # ---- ROS 2 bridge (bundled Jazzy) and its in-process rclpy
        carb.settings.get_settings().set_string("/exts/isaacsim.ros2.bridge/ros_distro", "jazzy")
        app_utils.enable_extension("isaacsim.ros2.bridge")
        app_utils.update_app(steps=5)
        import rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Float32
        from tf2_msgs.msg import TFMessage
        from isaacsim.ros2.nodes import (
            Ros2ClockGraphConfig,
            Ros2RtxLidarGraphConfig,
            create_ros2_clock_graph,
            create_ros2_rtx_lidar_graph,
        )
        from isaacsim.sensors.experimental.rtx import Lidar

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
        mount = X650_SPEC["lidar_mount_xyz_m"] or DEFAULT_LIDAR_MOUNT
        c45 = math.sqrt(0.5)
        mount_q_wxyz = (c45, 0.0, c45, 0.0)  # +90 deg about body y
        lidar = Lidar.create(f"{body_path}/picoScan150", config=LIDAR_CONFIG,
                             variant={"Product": args_cli.lidar_product, "Profile": args_cli.lidar_profile},
                             translations=[list(mount)], orientations=[list(mount_q_wxyz)])
        create_ros2_rtx_lidar_graph(Ros2RtxLidarGraphConfig(
            graph_path="/Graph/DroneLidar", lidar_prim=lidar.paths[0], frame_id=LIDAR_FRAME,
            publish_laser_scan=True, laser_scan_topic="/fuelsight/drone/scan",
            publish_point_cloud=True, point_cloud_topic="/fuelsight/drone/points"))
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

        static = TransformStamped()
        static.header.frame_id, static.child_frame_id = BASE_FRAME, LIDAR_FRAME
        static.transform.translation.x, static.transform.translation.y, static.transform.translation.z = mount
        w, x, y, z = mount_q_wxyz
        static.transform.rotation.x, static.transform.rotation.y = x, y
        static.transform.rotation.z, static.transform.rotation.w = z, w
        tf_static_pub.publish(TFMessage(transforms=[static]))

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
