"""Unitree Go2 on NVIDIA's bundled flat-terrain policy, driven by cmd_vel (`pixi run -e sim sim-go2`).

Isaac Sim 6.2 standalone: Isaac Lab's go2.usd deployed through RobotPolicyRunner with the
bundled Go2 policy (200 Hz physics, matching its training), as in NVIDIA's Go2 sample.

ROS 2 (Isaac Sim's bundled Jazzy, Fast DDS; same ROS_DOMAIN_ID as the ROS terminal):
  subscribes /fuelsight/go2/cmd_vel         geometry_msgs/Twist (linear.x, linear.y, angular.z)
  publishes  /clock                         rosgraph_msgs/Clock
             /fuelsight/go2/odom            nav_msgs/Odometry (dog/odom -> dog/base_link)
             /tf                            world -> dog/odom -> dog/base_link (per-link TF: fuelsight_dog)
             /fuelsight/go2/joint_states    sensor_msgs/JointState

--payload-mass adds the drone mount + X650 + picoScan150 as a box on the trunk. The bundled
policy was trained without it, so expect worse gait as the mass grows; retrain with
`go2-train` for real payload work.

TODO: attach/detach the drone with a fixed joint between the trunk and the drone body.

The scene lives in fuelsight_sim/go2.py; `pixi run -e sim sim-live tools/live/go2.py` runs the
same scene inside an already-open (streamed) Isaac Sim instead of starting a new one.

Example (in the ROS terminal):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/fuelsight/go2/cmd_vel
"""

import argparse

from fuelsight_sim.go2 import add_go2_args

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--headless", action="store_true", help="Run without the Isaac Sim window.")
add_go2_args(parser)
args = parser.parse_args()

from fuelsight_sim.kit import kit_ros_args  # noqa: E402
from isaacsim import SimulationApp  # noqa: E402  (starts Kit)

simulation_app = SimulationApp({
    "headless": args.headless,
    # Pin the ROS 2 bridge to its bundled Jazzy build (see FUELSIGHT_KIT_ROS in pixi.toml).
    "extra_args": kit_ros_args(),
})

from fuelsight_sim.go2 import Go2Scene  # noqa: E402


def main():
    scene = Go2Scene(args)
    simulation_app.run_coroutine(scene.build())
    try:
        while simulation_app.is_running():
            simulation_app.update()  # also spins the cmd_vel node (Kit update event)
    finally:
        scene.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
