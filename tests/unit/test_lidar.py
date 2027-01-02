"""picoScan150 data sheet numbers, lidar options and the mount orientations."""

import argparse
import math

import pytest
from fuelsight_sim.drone import MOUNTS, lidar_mount
from fuelsight_sim.lidar import (DATASHEET_OVERRIDES, DEFAULT_PRODUCT, DEFAULT_PROFILE, LIDAR_FRAME, LIDAR_PRODUCTS,
                                 PICS150_PRO1, PROFILES, add_lidar_args, lidar_attributes)


def rotate(q_wxyz, v):
    """Rotate vector v by unit quaternion q (wxyz, the Isaac Sim experimental API order)."""
    w, x, y, z = q_wxyz
    # v' = v + 2 * r x (r x v + w v), r = (x, y, z)
    rx, ry, rz = x, y, z
    cx, cy, cz = ry * v[2] - rz * v[1] + w * v[0], rz * v[0] - rx * v[2] + w * v[1], rx * v[1] - ry * v[0] + w * v[2]
    return (v[0] + 2 * (ry * cz - rz * cy), v[1] + 2 * (rz * cx - rx * cz), v[2] + 2 * (rx * cy - ry * cx))


def test_frame_and_variants():
    assert LIDAR_FRAME == "picoscan150"  # CLAUDE.md: the same frame id in Isaac Sim, Gazebo and the real sensor
    assert DEFAULT_PRODUCT in LIDAR_PRODUCTS
    assert PICS150_PRO1["product_variant"] == DEFAULT_PRODUCT
    assert DEFAULT_PROFILE in PROFILES


@pytest.mark.parametrize("profile", sorted(PROFILES))
def test_profiles_are_consistent(profile):
    hz, res, range10, range90 = PROFILES[profile]
    assert profile.startswith("Profile") and f"_{hz}Hz_" in profile
    assert 0.0 < res <= 1.0
    assert 0.0 < range10 <= range90 <= PICS150_PRO1["typical_range_m"]["90%"]


def test_datasheet_overrides_are_opt_in():
    parser = add_lidar_args(argparse.ArgumentParser())
    assert lidar_attributes(parser.parse_args([])) is None
    assert lidar_attributes(parser.parse_args(["--datasheet"])) == DATASHEET_OVERRIDES
    assert lidar_attributes(parser.parse_args(["--datasheet"])) is not DATASHEET_OVERRIDES  # a copy
    assert parser.parse_args([]).full_scan is True  # #9: partial scans make the viewport flash


@pytest.mark.parametrize("name", sorted(MOUNTS))
def test_mount_quaternions_are_unit(name):
    assert math.fsum(c * c for c in MOUNTS[name]) == pytest.approx(1.0)


def test_mount_scan_planes():
    # The scan plane is the sensor's x-y plane; its normal is the sensor's z axis.
    normal_vertical = rotate(MOUNTS["vertical"], (0.0, 0.0, 1.0))
    normal_horizontal = rotate(MOUNTS["horizontal"], (0.0, 0.0, 1.0))
    assert normal_vertical[2] == pytest.approx(0.0, abs=1e-9)  # vertical plane: horizontal normal
    assert normal_horizontal == pytest.approx((0.0, 0.0, 1.0))  # level plane


def test_lidar_mount_is_a_position():
    assert len(lidar_mount()) == 3
