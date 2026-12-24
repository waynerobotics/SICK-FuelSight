# Session 2026-12-24: skeleton ROS packages (#6)

Branch `feat/6-ros-skeleton`, stacked on `refactor/5-robot-frames` (#5): the configs use its frame names. The scope is
skeletons only. Mapping quality, the vertical mount and drone integration stay on the roadmap.

## Added (`src/`, all `ament_cmake`, launch/config only)
- **`fuelsight_picoscan`:**
  - `config/picoscan150.launch` is a copy of `sick_scan_xd` 3.9.0's `sick_picoscan.launch` (Apache-2.0, attributed in
    its header). A copy is needed because `sick_picoscan.launch.py` reads `sys.argv`, and each cloud preset sets
    `frameid=world` inside its parameter string.
  - Changes in the copy: all frames `picoscan150`; only `cloud_unstructured_fullframe`, on `/fuelsight/drone/points`;
    the full-frame LaserScan on `/fuelsight/drone/scan`; `tf_publish_rate` 0.
  - `launch/picoscan.launch.py` runs `sick_generic_caller` with `hostname`, `udp_receiver_ip` and
    `performanceprofilenumber` overrides.
  - `urdf/picoscan150.urdf.xacro`: a macro with the frame at the emitter, the housing box (top 18.8 mm above the
    emitter) and 0.22 kg (data sheet).
- **`fuelsight_mapping`:** `octomap_server` (`config/octomap.yaml`: `drone/odom`, 0.10 m, max range 25 m) on
  `/fuelsight/drone/points`.
- **`fuelsight_bringup`:** `bringup.launch.py` with `mode:=sim|real`, `rviz`, `mapping`, `hostname`,
  `udp_receiver_ip`, and `rviz/fuelsight.rviz` (fixed frame `drone/odom`: TF, points, octomap cells).
- Docs: package READMEs, `README.md` step 7, `CLAUDE.md` (Commands, Layout), `docs/architecture.md` (ROS packages
  table, lidar seam row), roadmap.
- `package.xml` license is `TODO: License declaration`: the repo has no LICENSE yet.

## Verified (lab PC)
- `pixi run build`: 6 packages. The stderr is only CMake's unused-variable warnings from the shared build flags.
- `xacro test_picoscan150.urdf.xacro | check_urdf` parses: `base_link → picoscan150`.
- Live drone scene running (`--mount horizontal --full-scan`, #5 frames), then
  `ros2 launch fuelsight_bringup bringup.launch.py mode:=sim rviz:=false`:
  - `octomap_server` has `use_sim_time` true and `frame_id` `drone/odom`;
  - `/fuelsight/drone/points` has 1 publisher and 1 subscriber;
  - `/octomap_point_cloud_centers` holds 128 occupied cells.
- `mode:=real hostname:=127.0.0.1` without a sensor: the driver loaded the config (`publish_frame_id picoscan150`,
  `custom_pointclouds cloud_unstructured_fullframe`, `tf_publish_rate 0`) and tried 127.0.0.1:2111, so the override
  works. It then failed to connect, as expected.

## Not verified
- rviz2 itself: there is no display on the lab PC session. The config was not opened.
- The real sensor.

## Next
- URDFs: the X650 (needed; it will use the `picoscan150` macro) and the Go2.
