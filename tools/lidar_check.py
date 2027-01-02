"""Compare the picoScan150 Pro-1 bench output with the data sheet (`pixi run lidar-check [--profile P]`).

Run the bench first (full scans, the default) in the open Isaac Sim (other terminal, same ROS_DOMAIN_ID):
  pixi run -e sim sim-live tools/live/lidar.py [--lidar-profile P] [--datasheet]
then this in the default env. It collects --scans PointCloud2 messages from /fuelsight/lidar/points (and one
LaserScan) and checks rate, FOV, angular step, the near-range ladder, range error and far panels against
fuelsight_sim.lidar.PICS150_PRO1 / PROFILES, using the target layout in fuelsight_sim.lidar_bench.

Status: PASS / FAIL against the data sheet; INFO = measured, no data-sheet limit to compare with;
NOTE = not modelled by the RTX asset (see docs/picoScan/README.md).
The checks are plain functions of the point arrays (`analyse()`), so tests/unit can run them on
synthetic scans without ROS or Isaac Sim.

Exit code: 0 when nothing FAILed, 1 otherwise, 2 when no data arrived.
"""

import argparse
import math
import sys
import time
from dataclasses import dataclass

import numpy as np
from fuelsight_sim.lidar import LIDAR_FRAME, PICS150_PRO1, PROFILES
from fuelsight_sim.lidar_bench import (LADDER, PANELS, RING_AZIMUTH_DEG, RING_RADIUS_M, RING_STEP_DEG, TOPIC,
                                       panel_width)

LOG = "[lidar-check]"


@dataclass
class Expected:
    """What the data sheet says for one Dynamic Sensing Profile."""

    hz: float
    res: float          # angular step [deg]
    range10: float      # typical range at 10 % remission [m]
    range90: float      # typical range at 90 % remission [m]
    half_fov: float     # [deg]

    @classmethod
    def for_profile(cls, profile):
        hz, res, range10, range90 = PROFILES[profile]
        return cls(hz, res, range10, range90, PICS150_PRO1["aperture_deg"] / 2.0)


@dataclass
class LaserScanInfo:
    """The LaserScan fields the checks use (so tests needn't build a ROS message)."""

    n_ranges: int
    angle_min: float    # [rad]
    angle_max: float    # [rad]
    angle_increment: float  # [rad]


def ang_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- ROS input

def collect(n_scans, timeout):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2

    rclpy.init()
    node = rclpy.create_node("fuelsight_lidar_check")
    clouds, scans = [], []
    node.create_subscription(PointCloud2, f"{TOPIC}/points", clouds.append, qos_profile_sensor_data)
    node.create_subscription(LaserScan, f"{TOPIC}/scan", scans.append, qos_profile_sensor_data)
    end = time.monotonic() + timeout
    while (len(clouds) < n_scans or not scans) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return clouds[:n_scans], scans


def xyz(msg):
    from sensor_msgs_py import point_cloud2

    pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
    return np.asarray(pts, dtype=np.float64).reshape(-1, 3)


# ---------------------------------------------------------------- checks (each returns [(status, check, detail)])

def check_messages(n, wanted, frames, stamps, exp):
    out = [("PASS" if n >= wanted else "FAIL", "scans", f"{n}/{wanted} PointCloud2 messages"),
           ("PASS" if set(frames) == {LIDAR_FRAME} else "FAIL", "frame id", ", ".join(sorted(set(frames))))]
    if len(stamps) > 2:
        rate = 1.0 / float(np.median(np.diff(stamps)))
        out.append(("PASS" if abs(rate - exp.hz) <= 0.05 * exp.hz else "FAIL", "scan rate",
                    f"{rate:.2f} Hz sim time (data sheet {exp.hz:g} Hz)"))
    return out


def split_valid(points):
    """Per scan: (azimuth [deg], range [m]) of the valid points, and how many were at (0, 0, 0)."""
    az, rng, zero = [], [], 0
    for p in points:
        r = np.linalg.norm(p, axis=1)
        valid = r > 1e-6
        zero += int(np.count_nonzero(~valid))
        az.append(np.degrees(np.arctan2(p[valid, 1], p[valid, 0])))
        rng.append(r[valid])
    return az, rng, zero


def check_fov(az, exp):
    """Field of view, blind sector, angular step, full-scan coverage (the ring covers both FOV edges)."""
    all_az = np.concatenate(az)
    res, half_fov = exp.res, exp.half_fov
    counts = [a.size for a in az]
    out = [("INFO", "points per scan", f"median {int(np.median(counts))}, min {min(counts)}, max {max(counts)}")]
    lo, hi = float(all_az.min()), float(all_az.max())
    edge_ok = abs(-lo - half_fov) <= 1.5 * res + 0.01 and abs(hi - half_fov) <= 1.5 * res + 0.01
    out.append(("PASS" if edge_ok else "FAIL", "field of view",
                f"returns from {lo:.2f} to {hi:.2f} deg (data sheet +/-{half_fov:g}, step {res})"))
    blind = int(np.count_nonzero(np.abs(all_az) > half_fov + res))
    out.append(("PASS" if blind == 0 else "FAIL", "blind sector", f"{blind} returns beyond +/-{half_fov:g} deg"))
    steps = np.diff(np.unique(np.round(all_az, 2)))
    near = steps[(steps > 0.5 * res) & (steps < 1.5 * res)]  # neighbouring rays, not gaps between targets
    step = float(np.median(near)) if near.size else float("nan")
    out.append(("PASS" if abs(step - res) <= 0.1 * res else "FAIL", "angular step",
                f"{step:.3f} deg between neighbouring rays (data sheet {res})"))
    span = [float(a.max() - a.min()) if a.size else 0.0 for a in az]
    if np.median(span) < 200.0:
        out.append(("WARN", "full scan", f"median azimuth span per message {np.median(span):.0f} deg: run the bench "
                    "without --no-full-scan, or the per-target rates below are per slice"))
    return out


def check_laserscan(scan, exp):
    if scan is None:
        return [("FAIL", "LaserScan", f"nothing on {TOPIC}/scan")]
    bins = round(2.0 * exp.half_fov / exp.res)
    a_min, a_max, inc = (math.degrees(v) for v in (scan.angle_min, scan.angle_max, scan.angle_increment))
    ok = abs(a_min + exp.half_fov) <= exp.res and abs(a_max - exp.half_fov) <= exp.res
    ok = ok and abs(inc - exp.res) <= 0.1 * exp.res
    return [("PASS" if scan.n_ranges == bins else "FAIL", "LaserScan bins", f"{scan.n_ranges} (expected {bins})"),
            ("PASS" if ok else "FAIL", "LaserScan angles", f"angle_min {a_min:.2f}, angle_max {a_max:.2f}, "
             f"increment {inc:.4f} deg (expected +/-{exp.half_fov:g}, {exp.res})")]


def hits(az, rng, center_az, half_width, r_lo, r_hi):
    """Per scan: the ranges of points inside the azimuth window and range gate."""
    out = []
    for a, r in zip(az, rng):
        m = (np.abs(ang_diff(a, center_az)) <= half_width) & (r >= r_lo) & (r <= r_hi)
        out.append(r[m])
    return out


def check_ladder(az, rng, exp, min_detect):
    """Near-range posts (the data sheet's working range starts at 0.05 m)."""
    near_min = PICS150_PRO1["working_range_m"][0]
    out, closest = [], None
    for dist, center, radius in LADDER:
        half = math.degrees(math.atan2(radius, dist + radius)) + 0.5 * exp.res
        per_scan = hits(az, rng, center, half, dist - 0.1, dist + radius + 0.1)
        rate = sum(1 for h in per_scan if h.size) / len(az)
        found = np.concatenate(per_scan)
        err = f", range error {1000 * (float(np.min(found)) - dist):+.0f} mm" if found.size else ""
        detected = rate >= min_detect
        if detected and (closest is None or dist < closest):
            closest = dist
        out.append(("PASS" if detected else "FAIL", f"near range {dist:g} m",
                    f"seen in {rate:.0%} of scans at {center:g} deg{err} (data sheet from {near_min:g} m)"))
    out.append(("INFO", "closest detected post", f"{closest:g} m" if closest is not None else "none"))
    return out


def check_ring(az, rng, exp):
    """Range error on the 10 m ring (flat segments facing the sensor)."""
    face = RING_RADIUS_M - 0.05
    errs, per_ray = [], {}
    for a, r in zip(az, rng):
        rel = (a - RING_AZIMUTH_DEG[0]) % 360.0
        m = (rel < RING_AZIMUTH_DEG[1] - RING_AZIMUTH_DEG[0]) & (np.abs(r - face) < 1.0)
        if not np.any(m):
            continue
        seg_center = RING_AZIMUTH_DEG[0] + (np.floor(rel[m] / RING_STEP_DEG) + 0.5) * RING_STEP_DEG
        expected = face / np.cos(np.radians(ang_diff(a[m], seg_center)))
        errs.append(r[m] - expected)
        for key, val in zip(np.round(a[m], 2), r[m]):
            per_ray.setdefault(float(key), []).append(float(val))
    if not errs:
        return [("FAIL", "ring", "no returns from the 10 m ring")]
    e = np.concatenate(errs)
    sys_lim = PICS150_PRO1["systematic_error_m"]
    out = [("PASS" if abs(float(e.mean())) <= sys_lim else "FAIL", "systematic error",
            f"mean {1000 * e.mean():+.1f} mm on the 10 m ring, {e.size} returns "
            f"(data sheet +/-{1000 * sys_lim:g} mm typ.)")]
    stds = [np.std(v) for v in per_ray.values() if len(v) >= 3]
    if stds:
        out.append(("INFO", "statistical error", f"per-ray std {1000 * float(np.median(stds)):.1f} mm at 10 m "
                    f"(data sheet <= {1000 * PICS150_PRO1['statistical_error_m']:g} mm, specified 0.05 .. 5 m only)"))
    expected_rays = 2 * (round((exp.half_fov - RING_AZIMUTH_DEG[0]) / exp.res) + 1)  # 120 .. 138 deg, both sides
    seen = np.mean([x.size for x in errs])
    out.append(("INFO", "ring detection", f"{seen:.0f} of ~{expected_rays} rays return per scan at 10 m "
                f"({seen / expected_rays:.0%})"))
    return out


def check_panels(az, rng, exp, min_detect):
    """Far panels against the data sheet's typical range (a typical range is no hard cut-off: beyond it is INFO)."""
    out = []
    for dist, center, albedo in PANELS:
        half = math.degrees(math.atan2(panel_width(dist) / 2.0, dist)) + 0.5 * exp.res
        per_scan = hits(az, rng, center, half, dist - 0.5, dist + 0.5)
        rate = sum(1 for h in per_scan if h.size) / len(az)
        typical = exp.range10 if albedo < 0.5 else exp.range90
        should = dist <= typical
        status = ("PASS" if rate >= min_detect else "FAIL") if should else "INFO"
        out.append((status, f"panel {dist:g} m {albedo:.0%}", f"seen in {rate:.0%} of scans "
                    f"(data sheet: {'detected' if should else 'beyond'} typical {typical:g} m)"))
    return out


NOTES = [
    ("NOTE", "remission", "the panels' visual albedo doesn't change RTX returns; remission comes from "
     "SimReady non-visual materials (not set up on the bench)"),
    ("NOTE", "not observable here", "wavelength, beam divergence, echo count: see the sim-live attribute "
     "report (--datasheet sets wavelength and returns; divergence can't be set, see README)"),
]


def analyse(points, stamps, frames, scan, profile, wanted_scans, min_detect=0.5):
    """All checks on the collected scans. points: one (N, 3) array per PointCloud2 message, in the sensor frame.

    Returns [(status, check, detail)]. Pure: no ROS, no printing.
    """
    exp = Expected.for_profile(profile)
    results = check_messages(len(points), wanted_scans, frames, stamps, exp)
    az, rng, zero = split_valid(points)
    results.append(("INFO" if zero == 0 else "WARN", "zero-range points", f"{zero} points at (0, 0, 0) in "
                    f"{len(points)} scans" + (" (invalid returns that were not dropped; ignored below)" if zero else "")))
    if sum(a.size for a in az) == 0:
        return results + [("FAIL", "returns", "every point is invalid")]
    results += check_fov(az, exp)
    results += check_laserscan(scan, exp)
    results += check_ladder(az, rng, exp, min_detect)
    results += check_ring(az, rng, exp)
    results += check_panels(az, rng, exp, min_detect)
    return results + NOTES


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--profile", default="Profile01_15Hz_0p5deg", choices=sorted(PROFILES),
                        help="The --lidar-profile the bench runs with (sets the expected values).")
    parser.add_argument("--scans", type=int, default=30, help="Full scans to collect.")
    parser.add_argument("--timeout", type=float, default=60.0, help="Seconds to wait for them (wall time).")
    parser.add_argument("--min-detect", type=float, default=0.5,
                        help="Fraction of scans a target must appear in to count as detected.")
    args = parser.parse_args()

    exp = Expected.for_profile(args.profile)
    print(f"{LOG} SICK PICS150-01000 Pro-1 ({PICS150_PRO1['part_no']}), {args.profile}: {exp.hz} Hz, {exp.res} deg, "
          f"typical range {exp.range10:g} m @ 10 % / {exp.range90:g} m @ 90 %", flush=True)

    clouds, scans = collect(args.scans, args.timeout)
    if not clouds:
        print(f"{LOG} FAIL data: no PointCloud2 on {TOPIC}/points within {args.timeout:g} s; is the bench running "
              "(sim-live tools/live/lidar.py) with the same ROS_DOMAIN_ID?", flush=True)
        return 2
    frames = [m.header.frame_id for m in clouds] + [m.header.frame_id for m in scans]
    stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in clouds])
    scan = None
    if scans:
        s = scans[-1]
        scan = LaserScanInfo(len(s.ranges), s.angle_min, s.angle_max, s.angle_increment)

    results = analyse([xyz(m) for m in clouds], stamps, frames, scan, args.profile, args.scans, args.min_detect)
    for status, check, detail in results:
        print(f"{LOG} {status:<4} {check}: {detail}", flush=True)
    statuses = [r[0] for r in results]
    print(f"{LOG} {statuses.count('FAIL')} FAIL, {statuses.count('PASS')} PASS", flush=True)
    return 1 if "FAIL" in statuses else 0


if __name__ == "__main__":
    sys.exit(main())
