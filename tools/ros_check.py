"""ROS-side self-test (run with `pixi run ros-check`).

Checks the ROS 2 Jazzy environment, then waits for the topics that
`pixi run -e sim sim-check --ros-seconds 60` publishes from Isaac Sim, proving that
the sim (Fast DDS, Isaac's bundled Jazzy) and this environment (CycloneDDS) can talk:
same machine on Linux, or Isaac Sim on Windows to this environment in WSL2.

Exit code: 0 when nothing FAILed, 1 otherwise.
"""

import argparse
import os
import sys
import time

RESULTS = []


def record(status, check, detail=""):
    RESULTS.append((status, check, detail))
    print(f"[ros-check] {status:<4} {check}: {detail}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", type=float, default=60.0, help="Seconds to wait for Isaac Sim topics.")
    parser.add_argument("--no-sim", action="store_true", help="Only check this environment; don't wait for Isaac.")
    args = parser.parse_args()

    distro = os.environ.get("ROS_DISTRO")
    record("PASS" if distro == "jazzy" else "FAIL", "ros distro", f"ROS_DISTRO={distro}")
    record("PASS", "dds", f"RMW={os.environ.get('RMW_IMPLEMENTATION')}, "
                          f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0 (unset)')} (must match the sim)")

    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    for pkg in ("mavros", "sick_scan_xd", "nav2_bringup", "slam_toolbox", "unitree_go"):
        try:
            get_package_prefix(pkg)
            record("PASS", f"package {pkg}", "found")
        except PackageNotFoundError:
            hint = "run `pixi run build`" if pkg == "unitree_go" else "missing from the environment"
            record("WARN" if pkg == "unitree_go" else "FAIL", f"package {pkg}", hint)

    if not args.no_sim:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan, PointCloud2

        rclpy.init()
        node = rclpy.create_node("fuelsight_ros_check")
        seen = {"/clock": 0, "/fuelsight/check/scan": 0, "/fuelsight/check/points": 0}
        last_clock = [None]

        def counter(topic):
            def cb(msg):
                seen[topic] += 1
                if topic == "/clock":
                    last_clock[0] = msg.clock.sec + msg.clock.nanosec * 1e-9
            return cb

        node.create_subscription(Clock, "/clock", counter("/clock"), qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/fuelsight/check/scan", counter("/fuelsight/check/scan"),
                                 qos_profile_sensor_data)
        node.create_subscription(PointCloud2, "/fuelsight/check/points", counter("/fuelsight/check/points"),
                                 qos_profile_sensor_data)
        print(f"[ros-check] waiting up to {args.timeout:.0f}s for Isaac Sim "
              "(`pixi run -e sim sim-check --ros-seconds 60`) ...", flush=True)
        end = time.time() + args.timeout
        while time.time() < end and not all(seen.values()):
            rclpy.spin_once(node, timeout_sec=0.2)
        # Collect a little longer to report rates meaningfully.
        settle = time.time() + 2.0
        while time.time() < settle:
            rclpy.spin_once(node, timeout_sec=0.1)
        for topic, n in seen.items():
            if n:
                extra = f", sim time {last_clock[0]:.2f}s" if topic == "/clock" and last_clock[0] is not None else ""
                record("PASS", f"from sim {topic}", f"{n} msgs{extra}")
            else:
                record("FAIL", f"from sim {topic}", "nothing received (domain ID, firewall, WSL2 networking?)")
        node.destroy_node()
        rclpy.shutdown()

    failed = [c for s, c, _ in RESULTS if s == "FAIL"]
    print("\n" + ("FAILED: " + ", ".join(failed) if failed else "All checks passed."))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
