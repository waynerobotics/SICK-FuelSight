"""The drone and Go2 scenes build, publish what ROS expects, and clean up after themselves."""

import argparse

import numpy as np
import pytest
from helpers import cloud_xyz, collect, quat_wxyz_to_xyzw, step


@pytest.fixture
def scene_holder():
    """Closes whatever scene the test built, even when an assertion fails."""
    holder = {}
    yield holder
    if holder.get("scene") is not None:
        holder["scene"].close()


def test_drone_scene_tf_and_points(sim_app, ros, scene_holder):
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage

    from fuelsight_sim import drone
    from fuelsight_sim.lidar import LIDAR_FRAME

    args = drone.add_drone_args(argparse.ArgumentParser()).parse_args(["--altitude", "6"])  # above the cutoff
    scene = scene_holder["scene"] = drone.DroneScene(args)
    sim_app.run_coroutine(scene.build())

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    static = collect(sim_app, ros, TFMessage, "/tf_static", count=1, max_updates=100, qos=latched)
    assert static, "no /tf_static from the drone scene"
    mounts = [t for m in static for t in m.transforms if t.child_frame_id == LIDAR_FRAME]
    assert len(mounts) == 1, f"expected one {drone.BASE_FRAME} -> {LIDAR_FRAME} transform, got {len(mounts)}"
    mount = mounts[0]
    assert mount.header.frame_id == drone.BASE_FRAME
    t, r = mount.transform.translation, mount.transform.rotation
    assert (t.x, t.y, t.z) == pytest.approx(drone.lidar_mount())
    assert (r.x, r.y, r.z, r.w) == pytest.approx(quat_wxyz_to_xyzw(drone.MOUNTS[args.mount]))

    clouds = collect(sim_app, ros, PointCloud2, f"{drone.TOPIC}/points", count=3, max_updates=600)
    assert clouds, "no drone points at 6 m"
    points = np.concatenate([cloud_xyz(m) for m in clouds])
    assert len(points) > 50
    assert {m.header.frame_id for m in clouds} == {LIDAR_FRAME}


def test_drone_odometry_follows_the_setpoint(sim_app, ros, scene_holder):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry

    from fuelsight_sim import drone

    args = drone.add_drone_args(argparse.ArgumentParser()).parse_args(["--altitude", "6", "--max-speed", "2"])
    scene = scene_holder["scene"] = drone.DroneScene(args)
    sim_app.run_coroutine(scene.build())

    setpoint_pub = ros.node.create_publisher(PoseStamped, f"{drone.TOPIC}/setpoint", 10)
    setpoint = PoseStamped()
    setpoint.header.frame_id = drone.ODOM_FRAME
    setpoint.pose.position.x, setpoint.pose.position.z = 1.0, 6.0
    step(sim_app, 10)  # let discovery happen
    setpoint_pub.publish(setpoint)
    odom = collect(sim_app, ros, Odometry, f"{drone.TOPIC}/odom", count=200, max_updates=600, qos=10)
    assert odom, "no odometry"
    assert (odom[-1].header.frame_id, odom[-1].child_frame_id) == (drone.ODOM_FRAME, drone.BASE_FRAME)
    assert odom[-1].pose.pose.position.x > 0.2, "the drone didn't move toward the setpoint"


def test_go2_scene_stands(sim_app, scene_holder):
    from fuelsight_sim import go2

    args = go2.add_go2_args(argparse.ArgumentParser()).parse_args([])
    scene = scene_holder["scene"] = go2.Go2Scene(args)
    sim_app.run_coroutine(scene.build())
    step(sim_app, 300)
    assert scene._state["ready"] and not scene._state["failed"], "the policy didn't run"
    positions, _ = scene.runner.articulation.get_world_poses()
    z = float(positions.numpy()[0][2])
    assert z > 0.2, f"base at z={z:.2f} m: the Go2 fell over"


def test_scene_close_releases_callbacks(sim_app):
    from fuelsight_sim import drone

    args = drone.add_drone_args(argparse.ArgumentParser()).parse_args(["--altitude", "6"])
    scene = drone.DroneScene(args)
    sim_app.run_coroutine(scene.build())
    assert scene._callback_ids and scene.ros is not None
    scene.close()
    assert scene._callback_ids == [] and scene.ros is None
    scene.close()  # closing twice is harmless (sim-live's stop.py after a failed build)


def sensor_to_body(points, mount_xyz, mount_q_wxyz):
    """(N, 3) points in picoscan150 -> drone/base_link."""
    import numpy as np

    w, x, y, z = mount_q_wxyz
    rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return points @ rot.T + np.asarray(mount_xyz)


@pytest.mark.parametrize("altitude, floor_expected", [(2.0, False), (6.0, True)])
def test_front_mount_scans_along_track_and_not_itself(sim_app, ros, scene_holder, altitude, floor_expected):
    """#19: along-track plane, boresight forward.

    At the default 2 m start height the scene publishes (roadmap open issue 4), from the end wall 14 m ahead.
    The floor gives no returns there: the rays that reach it beyond the near-range cutoff (issue 1) meet it at
    less than ~35 deg from horizontal, and the RTX model returns nothing (measured 2027-01-02). At 6 m the floor
    ahead is in range at steeper angles.
    """
    from sensor_msgs.msg import PointCloud2

    from fuelsight_sim import drone

    args = drone.add_drone_args(argparse.ArgumentParser()).parse_args(["--altitude", str(altitude)])
    scene = scene_holder["scene"] = drone.DroneScene(args)
    sim_app.run_coroutine(scene.build())
    clouds = collect(sim_app, ros, PointCloud2, f"{drone.TOPIC}/points", count=3, max_updates=600)
    assert clouds, f"no drone points at {altitude} m"
    body = sensor_to_body(np.concatenate([cloud_xyz(m) for m in clouds]), drone.lidar_mount(),
                          drone.MOUNTS[args.mount])
    body = body[np.linalg.norm(body - np.asarray(drone.lidar_mount()), axis=1) > 1e-6]
    floor = body[np.abs(body[:, 2] + altitude) < 0.2]
    if floor_expected:
        assert np.any(floor[:, 0] > 1.0), (f"no floor returns ahead of the drone; {len(body)} points with z from "
                                           f"{body[:, 2].min():.2f} to {body[:, 2].max():.2f} m")
    rng = np.linalg.norm(body - np.asarray(drone.lidar_mount()), axis=1)
    off_plane = np.abs(body[:, 1]) > 0.02 + 0.01 * rng  # the scan plane is body x-z: y ~ 0 (1 % of range)
    assert not np.any(off_plane), f"{int(off_plane.sum())} points off the along-track plane: is the mount rotated?"
    inside = (np.abs(body[:, 0]) < 0.3) & (np.abs(body[:, 1]) < 0.3) & (np.abs(body[:, 2]) < 0.15)
    assert not np.any(inside), f"{int(inside.sum())} returns from the drone's own body"
