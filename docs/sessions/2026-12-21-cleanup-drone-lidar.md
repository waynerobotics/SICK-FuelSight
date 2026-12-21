# Session 2026-12-21: repo cleanup, shared docs, live drone + picoScan150

Plan: [../plans/2026-12-21-drone-lidar-scene.md](../plans/2026-12-21-drone-lidar-scene.md). In the as-built
version, the `LidarSensor` / render-product step was dropped: the ROS graph helper creates its own render product.

## Git
- Amended `0cb09f6` → `e550bee` without the 9 `NvStreamer-*.etli` files (~100 MB) and `frames_*.gv/pdf`. They're now
  in `.gitignore`. The files are still on disk; delete them with `rm NvStreamer-*.etli frames_*`.
- Tagged the old main (Isaac Sim 5.1) as `isaac-5.1`. Fast-forwarded `main` to the 6.2 work and deleted the local
  `sim/isaac-6.2` branch.
- **The push is still to do from a machine with the GitHub key.** The lab PC has no key or agent. Run
  `git push origin main isaac-5.1 && git push origin --delete sim/isaac-6.2`.

## Code
- `tools/fuelsight_lidar.py`: picoScan150 constants, `add_lidar_args`, `add_picoscan`, `static_transform`.
- `tools/fuelsight_drone.py`: `X650_SPEC` (still all TODO), mounts (`vertical` push-broom / `horizontal`), and
  `DroneScene`, a kinematic drone that glides to `/fuelsight/drone/setpoint`.
- `tools/live/drone.py`: the sim-live wrapper.
- `tools/sim_drone.py`: now uses the shared constants and `add_picoscan`; gains `--full-scan`.
- `tools/sim_live.py`: the preamble calls `importlib.invalidate_caches()`. Kit's stat cache otherwise made
  `importlib.reload` reuse stale bytecode. This hit any module edited after the app had settled, Go2 included.

## Verified (isaac-stream + sim-live; ROS side in the default env over CycloneDDS)
- `sim-live tools/live/drone.py --mount horizontal --full-scan`: PointCloud2 on `/fuelsight/drone/points`, frame
  `picoscan150`, one message per rotation. Returns from the posts and walls at 4.1–14.5 m. LaserScan has 552 bins;
  odom and `odom → base_link` TF arrive; `/tf_static` is `base_link → picoscan150` at (0, 0, −0.12).
- Setpoint `(6, 0, 2.5)`: the drone flew there and odom followed. The vertical scan at x=6 sees the side wall at ~5 m.
- At 6 m altitude (vertical mount) the floor returns densely (5.9–10 m).
- drone → go2 → stop re-runs replace the scene cleanly. The Go2 walked 0.58 m on `/cmd_vel`.
- A bad argument (`--full-scan` before the reload fix) left the running scene untouched.

## Found
- **RTX lidar drops hits closer than ~3.5 m.** At 2 m hover, the vertical push-broom therefore doesn't see the floor.
  This is open issue 1 in the roadmap.
- `GroundPlane` (wireframe) is invisible to the RTX lidar, so the scene uses a solid slab.
- Without `--full-scan`, each message is a per-render-frame slice of the rotation.
- Standalone `sim-drone` was already broken at HEAD (`No module named isaacsim.core.experimental`). This is open
  issue 2.
- Sim ran at 0.36× real time because another account was loading all 32 cores.
- The Python Server prints its token to stdout.
