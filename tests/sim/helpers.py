"""Helpers for the Isaac Sim tests: stepping the app, collecting ROS messages, reading PointCloud2."""

import numpy as np

# PointCloud2 field datatypes (sensor_msgs/PointField) -> numpy
_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def step_until(app, done, max_updates):
    """Run app updates until done() is true. Returns done()'s final value."""
    for _ in range(max_updates):
        if done():
            return True
        app.update()
    return bool(done())


def step(app, updates):
    for _ in range(updates):
        app.update()


def collect(app, ros, msg_type, topic, count, max_updates, qos=None):
    """Subscribe on `ros` and step the app until `count` messages arrived (or max_updates). Returns them."""
    from rclpy.qos import qos_profile_sensor_data

    received = []
    ros.node.create_subscription(msg_type, topic, received.append, qos or qos_profile_sensor_data)
    step_until(app, lambda: len(received) >= count, max_updates)
    return received


def cloud_xyz(msg):
    """(N, 3) float array of a PointCloud2's x, y, z (no sensor_msgs_py needed)."""
    fields = {f.name: f for f in msg.fields}
    dtype = np.dtype({"names": ["x", "y", "z"],
                      "formats": [np.dtype(_DTYPES[fields[n].datatype]).newbyteorder(">" if msg.is_bigendian else "<")
                                  for n in ("x", "y", "z")],
                      "offsets": [fields[n].offset for n in ("x", "y", "z")],
                      "itemsize": msg.point_step})
    n = msg.width * msg.height
    raw = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
    return np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(np.float64)


def quat_wxyz_to_xyzw(q):
    w, x, y, z = q
    return (x, y, z, w)
