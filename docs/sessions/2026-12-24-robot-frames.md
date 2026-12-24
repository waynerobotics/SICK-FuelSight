# Session 2026-12-24: per-robot frames and topics (#5)

Branch `refactor/5-robot-frames`, issue #5. The person narrowed the scope: names only now; each robot is verified on
its own before anything is connected through ROS. Skeleton ROS packages follow in #6.

## Checked before changing
- The drone published `odom → base_link`, with `odom` = the world origin.
- The Go2 used Isaac's `create_ros2_odometry_graph`, which hard-codes `world → odom → <trunk prim name>` (`base`).
  - Isaac's `IsaacComputeOdometry` is relative to the start pose (its test `test_odometry_position_relative_to_start`),
    and the helper publishes `world → odom` as identity. So `world → base` put the dog 0.27 m below the ground
    (it spawns at z = 0.5 and settles at ~0.23).
  - Per-link TF frames are USD prim names; `ROS2PublishTransformTree` has no prefix input.
- `/cmd_vel` was global.

## Changed
- Drone: `ODOM_FRAME`/`BASE_FRAME` in `fuelsight_drone.py` → `drone/odom`/`drone/base_link` (`sim_drone.py` imports
  them). The lidar frame stays `picoscan150`; the sim still publishes `drone/base_link → picoscan150`.
- Go2 (`fuelsight_go2.py`):
  - `set_odometry_frames` sets the helper graph's frame ids to `world → dog/odom → dog/base_link` after it is built, and
    puts `dog/odom` at the spawn pose (`SPAWN_XYZ`).
  - Per-link TF is off (`publish_robot_tf=False`); joint states still publish. It comes back through
    `robot_state_publisher` with `frame_prefix: dog/` once there is a Go2 URDF.
  - Command topic: `/fuelsight/go2/cmd_vel`.
- Docs: `README.md`, `docs/architecture.md` (new "Frames and topics per robot" section, owner of
  `base_link → picoscan150`), `docs/roadmap.md` (next steps reordered: verify each robot alone, URDFs, vertical lidar
  on the drone, ground-truth TF flag).

## Verified (lab PC, live in the running `isaac-stream`)
- `sim-live tools/live/go2.py`:
  - `/tf` holds only `world → dog/odom` and `dog/odom → dog/base_link`;
  - `/fuelsight/go2/odom` has frame `dog/odom`, child `dog/base_link`;
  - `tf2_echo world dog/base_link` gives z = 0.230 (standing);
  - `/fuelsight/go2/cmd_vel` has one subscriber and `/cmd_vel` no longer exists. 4 s at 0.6 m/s moved the dog 1.1 m.
- `sim-live tools/live/drone.py --mount horizontal --full-scan`:
  - `tf2_echo drone/odom picoscan150` gives z = 1.88;
  - `/tf_static` is `drone/base_link → picoscan150`;
  - a setpoint (2, 1, 2.5) was reached;
  - points are in frame `picoscan150`.

## Not verified
- Standalone `sim-go2` (same module as the live scene, not started).
- Standalone `sim-drone`: still broken at startup (roadmap issue 2).

## Next
- #6: skeleton ROS packages.
- URDFs: the X650 (needed) and the Go2.
