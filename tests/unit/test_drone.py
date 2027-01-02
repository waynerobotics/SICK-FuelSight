"""X650 drone helpers: yaw, ROS time stamps and the odometry/TF messages both drone scenes publish."""

import math

import pytest
from fuelsight_sim.drone import BASE_FRAME, ODOM_FRAME, odometry_messages, stamp, yaw_from_quat_xyzw


@pytest.mark.parametrize("yaw", [0.0, 0.5, -1.2, math.pi - 1e-6, -math.pi + 1e-6])
def test_yaw_from_quat_round_trip(yaw):
    q_xyzw = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    assert yaw_from_quat_xyzw(q_xyzw) == pytest.approx(yaw, abs=1e-9)


def test_yaw_ignores_roll_and_pitch_order():
    # Catches a wxyz/xyzw mix-up: the same numbers read as wxyz would give a different yaw.
    yaw = 0.7
    q_xyzw = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    assert yaw_from_quat_xyzw(q_xyzw) != pytest.approx(yaw_from_quat_xyzw((q_xyzw[3], 0.0, 0.0, q_xyzw[2])))


@pytest.mark.parametrize("t, expected", [(0.0, (0, 0)), (1.5, (1, 500_000_000)), (12.01, (12, 10_000_000)),
                                         (2.9999999999, (3, 0))])
def test_stamp(t, expected):
    sec, nanosec = stamp(t)
    assert 0 <= nanosec < 1_000_000_000
    assert sec + nanosec * 1e-9 == pytest.approx(t, abs=1e-9)
    assert (sec, nanosec) == expected


def test_odometry_messages_frames_and_values():
    pytest.importorskip("nav_msgs.msg", reason="needs ROS 2 messages (default env)")
    odom, tf = odometry_messages(1.25, (1.0, 2.0, 3.0), (0.0, 0.0, 0.6, 0.8), (0.1, 0.2, 0.3), (0.0, 0.0, 0.4))
    assert (odom.header.frame_id, odom.child_frame_id) == (ODOM_FRAME, BASE_FRAME)
    assert (odom.header.stamp.sec, odom.header.stamp.nanosec) == (1, 250_000_000)
    q = odom.pose.pose.orientation
    assert (q.x, q.y, q.z, q.w) == pytest.approx((0.0, 0.0, 0.6, 0.8))
    assert odom.twist.twist.angular.z == pytest.approx(0.4)
    (t,) = tf.transforms
    assert (t.header.frame_id, t.child_frame_id) == (ODOM_FRAME, BASE_FRAME)
    assert (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z) == (1.0, 2.0, 3.0)
    assert t.transform.rotation.w == pytest.approx(0.8)
