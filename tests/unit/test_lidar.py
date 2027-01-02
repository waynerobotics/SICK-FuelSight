"""picoScan150 data sheet numbers, lidar options and the mount orientations."""

import argparse
import math

import pytest
from geometry import rotate
from fuelsight_sim.drone import MOUNTS, lidar_mount
from fuelsight_sim.lidar import (DATASHEET_OVERRIDES, DEFAULT_PRODUCT, DEFAULT_PROFILE, LIDAR_FRAME, LIDAR_PRODUCTS,
                                 PICS150_PRO1, PROFILES, add_lidar_args, lidar_attributes)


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
    assert rotate(MOUNTS["horizontal"], (0.0, 0.0, 1.0)) == pytest.approx((0.0, 0.0, 1.0))  # level plane
    # Front mount (#19): boresight forward, scan plane = body x-z (vertical, along track).
    assert rotate(MOUNTS["vertical"], (1.0, 0.0, 0.0)) == pytest.approx((1.0, 0.0, 0.0))
    normal = rotate(MOUNTS["vertical"], (0.0, 0.0, 1.0))
    assert abs(normal[1]) == pytest.approx(1.0)  # normal along body y: the plane contains x and z


def test_lidar_mount_is_a_position():
    assert len(lidar_mount()) == 3
