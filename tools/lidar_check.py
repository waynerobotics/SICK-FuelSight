"""Compare the picoScan150 Pro-1 bench output with the data sheet (`pixi run lidar-check [--profile P]`).

Run the bench first, with full scans, in the open Isaac Sim (other terminal, same ROS_DOMAIN_ID):
  pixi run -e sim sim-live tools/live/lidar.py --full-scan [--lidar-profile P] [--datasheet]
then this in the default env. It collects --scans PointCloud2 messages from /fuelsight/lidar/points (and one
LaserScan) and checks rate, FOV, angular step, the near-range ladder, range error and far panels against
fuelsight_lidar.PICS150_PRO1 / PROFILES, using the target layout in fuelsight_lidar_bench.

Status: PASS / FAIL against the data sheet; INFO = measured, no data-sheet limit to compare with;
NOTE = not modelled by the RTX asset (see docs/picoScan/README.md).
Exit code: 0 when nothing FAILed, 1 otherwise, 2 when no data arrived.
"""

import argparse
import math
import sys
import time

import numpy as np
from fuelsight_lidar import LIDAR_FRAME, PICS150_PRO1, PROFILES
from fuelsight_lidar_bench import (LADDER, PANELS, RING_AZIMUTH_DEG, RING_RADIUS_M, RING_STEP_DEG, TOPIC,
                                   panel_width)

RESULTS = []


def record(status, check, detail=""):
    RESULTS.append(status)
    print(f"[lidar-check] {status:<4} {check}: {detail}", flush=True)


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


def ang_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--profile", default="Profile01_15Hz_0p5deg", choices=sorted(PROFILES),
                        help="The --lidar-profile the bench runs with (sets the expected values).")
    parser.add_argument("--scans", type=int, default=30, help="Full scans to collect.")
    parser.add_argument("--timeout", type=float, default=60.0, help="Seconds to wait for them (wall time).")
    parser.add_argument("--min-detect", type=float, default=0.5,
                        help="Fraction of scans a target must appear in to count as detected.")
    args = parser.parse_args()

    hz, res, range10, range90 = PROFILES[args.profile]
    half_fov = PICS150_PRO1["aperture_deg"] / 2.0
    print(f"[lidar-check] SICK PICS150-01000 Pro-1 ({PICS150_PRO1['part_no']}), {args.profile}: {hz} Hz, {res} deg, "
          f"typical range {range10:g} m @ 10 % / {range90:g} m @ 90 %", flush=True)

    clouds, scans = collect(args.scans, args.timeout)
    if not clouds:
        record("FAIL", "data", f"no PointCloud2 on {TOPIC}/points within {args.timeout:g} s; is the bench running "
                               "(sim-live tools/live/lidar.py --full-scan) with the same ROS_DOMAIN_ID?")
        return 2
    n = len(clouds)
    record("PASS" if n >= args.scans else "FAIL", "scans", f"{n}/{args.scans} PointCloud2 messages")

    frames = {m.header.frame_id for m in clouds} | {m.header.frame_id for m in scans}
    record("PASS" if frames == {LIDAR_FRAME} else "FAIL", "frame id", ", ".join(sorted(frames)))

    stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in clouds])
    if n > 2:
        rate = 1.0 / float(np.median(np.diff(stamps)))
        record("PASS" if abs(rate - hz) <= 0.05 * hz else "FAIL", "scan rate", f"{rate:.2f} Hz sim time "
               f"(data sheet {hz} Hz)")

    pts = [xyz(m) for m in clouds]
    ranges = [np.linalg.norm(p, axis=1) for p in pts]
    zero = sum(int(np.count_nonzero(r < 1e-6)) for r in ranges)
    record("INFO" if zero == 0 else "WARN", "zero-range points", f"{zero} points at (0, 0, 0) in {n} scans"
           + (" (invalid returns that were not dropped; ignored below)" if zero else ""))
    valid = [(p[r > 1e-6], r[r > 1e-6]) for p, r in zip(pts, ranges)]
    az = [np.degrees(np.arctan2(p[:, 1], p[:, 0])) for p, _ in valid]
    rng = [r for _, r in valid]
    all_az = np.concatenate(az)
    if all_az.size == 0:
        record("FAIL", "returns", "every point is invalid")
        return 1
    counts = [a.size for a in az]
    record("INFO", "points per scan", f"median {int(np.median(counts))}, min {min(counts)}, max {max(counts)}")

    # ---- FOV and angular step (the ring covers both FOV edges and the blind sector behind)
    lo, hi = float(all_az.min()), float(all_az.max())
    edge_ok = abs(-lo - half_fov) <= 1.5 * res + 0.01 and abs(hi - half_fov) <= 1.5 * res + 0.01
    record("PASS" if edge_ok else "FAIL", "field of view", f"returns from {lo:.2f} to {hi:.2f} deg "
           f"(data sheet +/-{half_fov:g}, step {res})")
    blind = int(np.count_nonzero(np.abs(all_az) > half_fov + res))
    record("PASS" if blind == 0 else "FAIL", "blind sector", f"{blind} returns beyond +/-{half_fov:g} deg")
    uniq = np.unique(np.round(all_az, 2))
    steps = np.diff(uniq)
    near = steps[(steps > 0.5 * res) & (steps < 1.5 * res)]  # neighbouring rays, not gaps between targets
    step = float(np.median(near)) if near.size else float("nan")
    record("PASS" if abs(step - res) <= 0.1 * res else "FAIL", "angular step",
           f"{step:.3f} deg between neighbouring rays (data sheet {res})")
    span = [float(a.max() - a.min()) if a.size else 0.0 for a in az]
    if np.median(span) < 200.0:
        record("WARN", "full scan", f"median azimuth span per message {np.median(span):.0f} deg: run the bench "
               "with --full-scan, or the per-target rates below are per slice")

    # ---- LaserScan metadata
    if scans:
        s = scans[-1]
        bins = round(PICS150_PRO1["aperture_deg"] / res)
        a_min, a_max, inc = (math.degrees(v) for v in (s.angle_min, s.angle_max, s.angle_increment))
        record("PASS" if len(s.ranges) == bins else "FAIL", "LaserScan bins", f"{len(s.ranges)} (expected {bins})")
        ok = abs(a_min + half_fov) <= res and abs(a_max - half_fov) <= res and abs(inc - res) <= 0.1 * res
        record("PASS" if ok else "FAIL", "LaserScan angles", f"angle_min {a_min:.2f}, angle_max {a_max:.2f}, "
               f"increment {inc:.4f} deg (expected +/-{half_fov:g}, {res})")
    else:
        record("FAIL", "LaserScan", f"nothing on {TOPIC}/scan")

    # ---- near-range ladder (data sheet working range starts at 0.05 m)
    def hits(center_az, half_width, r_lo, r_hi):
        """Per scan: the ranges of points inside the azimuth window and range gate."""
        out = []
        for a, r in zip(az, rng):
            m = (np.abs(ang_diff(a, center_az)) <= half_width) & (r >= r_lo) & (r <= r_hi)
            out.append(r[m])
        return out

    near_min = PICS150_PRO1["working_range_m"][0]
    closest = None
    for dist, center, radius in LADDER:
        half = math.degrees(math.atan2(radius, dist + radius)) + 0.5 * res
        per_scan = hits(center, half, dist - 0.1, dist + radius + 0.1)
        rate = sum(1 for h in per_scan if h.size) / n
        found = np.concatenate(per_scan)
        err = f", range error {1000 * (float(np.min(found)) - dist):+.0f} mm" if found.size else ""
        detected = rate >= args.min_detect
        if detected and (closest is None or dist < closest):
            closest = dist
        record("PASS" if detected else "FAIL", f"near range {dist:g} m",
               f"seen in {rate:.0%} of scans at {center:g} deg{err} (data sheet from {near_min:g} m)")
    record("INFO", "closest detected post", f"{closest:g} m" if closest is not None else "none")

    # ---- range error on the 10 m ring (flat segments facing the sensor)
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
    if errs:
        e = np.concatenate(errs)
        sys_lim = PICS150_PRO1["systematic_error_m"]
        record("PASS" if abs(float(e.mean())) <= sys_lim else "FAIL", "systematic error",
               f"mean {1000 * e.mean():+.1f} mm on the 10 m ring, {e.size} returns (data sheet +/-{1000 * sys_lim:g} mm typ.)")
        stds = [np.std(v) for v in per_ray.values() if len(v) >= 3]
        if stds:
            record("INFO", "statistical error", f"per-ray std {1000 * float(np.median(stds)):.1f} mm at 10 m "
                   f"(data sheet <= {1000 * PICS150_PRO1['statistical_error_m']:g} mm, specified 0.05 .. 5 m only)")
        expected_rays = 2 * (round((half_fov - RING_AZIMUTH_DEG[0]) / res) + 1)  # 120 .. 138 deg, both sides
        seen = np.mean([x.size for x in errs])
        record("INFO", "ring detection", f"{seen:.0f} of ~{expected_rays} rays return per scan at 10 m "
               f"({seen / expected_rays:.0%})")
    else:
        record("FAIL", "ring", "no returns from the 10 m ring")

    # ---- far panels against the data sheet's typical range
    for dist, center, albedo in PANELS:
        half = math.degrees(math.atan2(panel_width(dist) / 2.0, dist)) + 0.5 * res
        per_scan = hits(center, half, dist - 0.5, dist + 0.5)
        rate = sum(1 for h in per_scan if h.size) / n
        typical = range10 if albedo < 0.5 else range90
        should = dist <= typical
        detected = rate >= args.min_detect
        status = ("PASS" if detected else "FAIL") if should else "INFO"  # a typical range is no hard cut-off
        record(status, f"panel {dist:g} m {albedo:.0%}", f"seen in {rate:.0%} of scans "
               f"(data sheet: {'detected' if should else 'beyond'} typical {typical:g} m)")

    record("NOTE", "remission", "the panels' visual albedo doesn't change RTX returns; remission comes from "
           "SimReady non-visual materials (not set up on the bench)")
    record("NOTE", "not observable here", "wavelength, beam divergence, echo count: see the sim-live attribute "
           "report (--datasheet sets wavelength and returns; divergence can't be set, see README)")
    fails = RESULTS.count("FAIL")
    print(f"[lidar-check] {fails} FAIL, {RESULTS.count('PASS')} PASS", flush=True)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
