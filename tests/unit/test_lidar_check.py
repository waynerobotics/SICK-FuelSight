"""lidar-check's analysis on synthetic bench scans (no ROS, no Isaac Sim)."""

import math

import numpy as np
import pytest
from fuelsight_sim.lidar import LIDAR_FRAME
from fuelsight_sim.lidar_bench import LADDER, PANELS, RING_AZIMUTH_DEG, RING_RADIUS_M, RING_STEP_DEG
from lidar_check import LaserScanInfo, analyse

PROFILE = "Profile01_15Hz_0p5deg"  # 15 Hz, 0.5 deg
RES = 0.5
HALF_FOV = 138.0


def polar(r, az_deg):
    a = math.radians(az_deg)
    return [r * math.cos(a), r * math.sin(a), 0.0]


def synthetic_scan(seen_ladder):
    """One scan of an ideal bench: the ring, every panel, and the ladder posts at the distances in `seen_ladder`."""
    pts = []
    face = RING_RADIUS_M - 0.05
    for az in np.arange(-HALF_FOV, HALF_FOV + 1e-9, RES):  # every ray that lands on the ring (120 .. 138 deg)
        rel = (az - RING_AZIMUTH_DEG[0]) % 360.0
        if rel < RING_AZIMUTH_DEG[1] - RING_AZIMUTH_DEG[0]:
            center = RING_AZIMUTH_DEG[0] + (math.floor(rel / RING_STEP_DEG) + 0.5) * RING_STEP_DEG
            pts.append(polar(face / math.cos(math.radians((az - center + 180.0) % 360.0 - 180.0)), az))
    for dist, az, _radius in LADDER:
        if dist in seen_ladder:
            pts.append(polar(dist + 0.002, az))
    for dist, az, _albedo in PANELS:
        pts.append(polar(dist, az))
    return np.array(pts)


def run(seen_ladder, n=20, frames=None):
    points = [synthetic_scan(seen_ladder) for _ in range(n)]
    stamps = np.arange(n) / 15.0
    scan = LaserScanInfo(round(2 * HALF_FOV / RES), math.radians(-HALF_FOV), math.radians(HALF_FOV), math.radians(RES))
    results = analyse(points, stamps, frames or [LIDAR_FRAME] * n, scan, PROFILE, wanted_scans=n)
    return {check: status for status, check, _ in results}


def test_ideal_sensor_passes_everything():
    status = run(seen_ladder={d for d, _, _ in LADDER})
    failed = [check for check, s in status.items() if s == "FAIL"]
    assert failed == []
    for check in ("field of view", "blind sector", "angular step", "scan rate", "frame id", "systematic error"):
        assert status[check] == "PASS", check


def test_near_range_cutoff_is_reported():
    # What Isaac Sim 6.2 does today (roadmap issue 1): nothing closer than ~3.5 m.
    status = run(seen_ladder={4.0, 5.0})
    assert status["near range 4 m"] == "PASS"
    assert status["near range 5 m"] == "PASS"
    for dist in (0.05, 0.1, 0.25, 0.5, 1.0, 2.0, 3.0):
        assert status[f"near range {dist:g} m"] == "FAIL", dist


def test_wrong_frame_fails():
    assert run(seen_ladder=set(), frames=["base_link"] * 20)["frame id"] == "FAIL"


def test_no_valid_points():
    results = analyse([np.zeros((5, 3))], np.array([0.0]), [LIDAR_FRAME], None, PROFILE, wanted_scans=1)
    assert ("FAIL", "returns", "every point is invalid") in results


@pytest.mark.parametrize("dist, albedo", [(d, a) for d, _, a in PANELS])
def test_panels_beyond_typical_range_are_info(dist, albedo):
    status = run(seen_ladder=set())[f"panel {dist:g} m {albedo:.0%}"]
    typical = 40.0 if albedo < 0.5 else 75.0
    assert status == ("PASS" if dist <= typical else "INFO")
