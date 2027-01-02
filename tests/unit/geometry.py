"""Small rotation helpers for the mount tests (quaternions in wxyz, the Isaac Sim experimental API order)."""

import math


def rotate(q_wxyz, v):
    """Rotate vector v by the unit quaternion q."""
    w, x, y, z = q_wxyz
    # v' = v + 2 r x (r x v + w v), with r = (x, y, z)
    c = (y * v[2] - z * v[1] + w * v[0], z * v[0] - x * v[2] + w * v[1], x * v[1] - y * v[0] + w * v[2])
    return (v[0] + 2 * (y * c[2] - z * c[1]), v[1] + 2 * (z * c[0] - x * c[2]), v[2] + 2 * (x * c[1] - y * c[0]))


def conjugate(q_wxyz):
    w, x, y, z = q_wxyz
    return (w, -x, -y, -z)


def body_to_sensor(point, mount_xyz, mount_q_wxyz):
    """A point in drone/base_link, expressed in the picoscan150 frame."""
    d = tuple(p - t for p, t in zip(point, mount_xyz))
    return rotate(conjugate(mount_q_wxyz), d)


def quat_from_rpy(roll, pitch, yaw):
    """URDF rpy (fixed axes x, y, z) -> wxyz."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)
