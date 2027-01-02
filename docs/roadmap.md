# Roadmap

Change this only when a roadmap update is asked for, or when a confirmed change that differs from it is ready to
commit (see `CLAUDE.md`). Newest decisions win; older history is in git and the merged PRs.

## Open issues (fix before relying on the lidar for landing)
1. **RTX picoScan150 drops returns closer than ~3.5 m.** Measured 2026-12-21 with a probe box under the drone (lidar
   pointing down): detected at 4.0 m, not at 3.0 m or 1.5 m. The box still blocks the floor behind it, so the hit
   happens and then gets discarded. The OmniLidar has `nearRangeM` 0.05, `minDistBetweenEchosM` 0.4,
   `minReflectance` 0.1 @ `minReflectionRangeM` 40. Isaac's changelog says near-hit handling depends on
   `minDistBetweenEchos`. The real sensor measures from 0.05 m, so the sim is wrong for anything close (landing, the
   dog). 2026-12-24, on the picoScan150 Pro-1 bench (#3, `sim-live tools/live/lidar.py` +
   `pixi run lidar-check`): posts at 0.05–3 m are never seen. 4 m is seen in 17–100 % of scans and 5 m in
   30–100 %. Profile01 and Profile09 give the same result, with and without `--datasheet`. Next: on the bench,
   override `minDistBetweenEchosM` / `nearRangeM` through `add_picoscan(attributes=...)`, compare with
   `SICK_picoScan150.json` in `extsDeprecated/isaacsim.sensors.rtx`, then ask NVIDIA/SICK.
2. **Standalone `sim-drone` fails at startup:** `ModuleNotFoundError: isaacsim.core.experimental`. Isaac Lab's
   `launch_simulation` app doesn't load those extensions. This predates 2026-12-21 (the committed version fails the
   same way). Fix by enabling the extensions after launch, or by switching the imports to what Isaac Lab loads.
3. **Motion BVH is off, so moving-lidar point clouds are suspect.** Kit logs "Multi-tick is enabled but motion BVH is not
   active. This is not supported" and "This will result in an incorrect point cloud without motion effects". Starting
   `isaac-stream` with `--/renderer/raytracingMotion/enabled=true`, `enableHydraEngineMasking=true` and
   `enabledForHydraEngines=0` still logs both (2026-12-25). Next: try `enabled=true` alone, then re-run `lidar-check`
   (it may bear on issue 1). Found in #9.
4. **The default drone scene publishes no lidar messages at its 2 m start height.** The vertical mount looks at a floor
   that is inside the near-range cutoff (issue 1), and empty scans aren't published. From 4 m up it publishes at 15 Hz.
   Until issue 1 is fixed, use `--altitude 6` or a higher setpoint.

## Process (from 2026-12-24)
Work goes issue → `<type>/<issue>-<slug>` branch → PR into `main` (see `CONTRIBUTING.md`). The open issues and next steps
below should each become a GitHub issue; once they exist, put the issue number next to each item here.

Follow-up issues found while adding CI:
- shellcheck warnings SC2155 in `scripts/sim_activate.sh` (lint runs at `--severity=error` until fixed).
- `ruff format` would reformat 15 files; decide on formatting, then add `ruff format --check` to `tools/lint.sh`.
- Optional: `.github/CODEOWNERS` with the maintainer's handle; the Claude GitHub app for `@claude` on issues/PRs.

Follow-up issues found in the code review (#13, 2026-12-29):
- **`/fuelsight/drone/yaw_rate` is a bare `Float32`.** Use a message with a meaning and a frame, e.g. `TwistStamped`.
- **No licence:** all five `package.xml` files say `TODO: License declaration`, and there is no `LICENSE` file.
- **`performanceprofilenumber` may be ignored by the lidar driver:** `sick_scan_xd` warns that it expects an integer and
  got a string. Harmless at the default `-1`; check it on the real sensor.

Follow-up issues found on the picoScan150 bench (#3, 2026-12-24; details in `docs/picoScan/README.md`):
- **Effective range:** plain surfaces return up to ~15 m, not the data sheet's 40 m @ 10 %. Remission comes from
  SimReady non-visual materials (`omni:simready:nonvisual:*`), and visual albedo has no effect. Give the bench targets
  non-visual materials and re-measure the 10 % / 90 % panels.
- **LaserScan angles are wrong:** Isaac's ROS LaserScan helper treats the solid-state picoScan as 359.5° FOV
  (`angle_min` −179.75°, step 0.651° for 552 bins). Use PointCloud2, or publish LaserScan from our own node.
- **Beam divergence:** with `divergenceHorDeg` and `divergenceVerDeg` both 0.27 the lidar publishes nothing, and the
  log shows no error. Either one alone works. Report to NVIDIA.
- The sensor's 220 g (data sheet, without system plug) counts toward the X650 all-up mass. It isn't the mass itself.

## Next steps (in order)
Verify each robot on its own (Go2, drone, lidar) before connecting them through ROS. The picoScan150 is the drone's
only lidar (there is no 3D lidar), so 3D comes from the drone's motion and yaw rotation sweeping the 2D scan plane.

1. **picoScan150 on the front of the X650 (#19):** mounted vertically, with the scan plane along track (body x-z). The
   boresight points forward and the 84° blind wedge faces the body, so the drone doesn't see its own frame or props.
   3D comes from 360° yaw rotations plus motion. The position is an estimate until it's measured: the front of the
   payload rails, hanging below them. The same pose goes in `X650_SPEC` and in the X650 URDF (with the
   `fuelsight_picoscan` macro), and a test keeps them equal. Then re-check open issue 4 with the new mount.
2. **URDFs (#11):** the Go2 (`fuelsight_dog`) and the X650's geometry (`fuelsight_drone`) are done. The X650 still needs
   its mass and inertia. Both launch files publish `/robot_description`: separate the topics before running them
   together.
   - **Gazebo, for working without the GPU (#15):** a flying X650 (PX4) with a generic 2D lidar on the same front mount,
     topics and frames as Isaac Sim, whose slices add up to a 3D cloud. Start from PX4's `x500` model and settings and
     adjust them to the X650. Isaac Sim stays the reference for the lidar (`CLAUDE.md`).
3. Fix or explain the lidar near-range cutoff (issue 1).
4. Multirotor dynamics in the live path: check whether the Isaac Lab Multirotor can run inside the open app; fix
   standalone `sim-drone` (issue 2).
5. **Dock scene:** Go2 + drone on one stage, fixed joint between trunk and drone body, toggled from ROS
   (`tools/live/dock.py`). Needs `build()` split into setup + `spawn(stage)`, and `world → drone/odom` to connect
   the two TF trees.
6. **picoScan150 on the Go2** (mast mount) using `fuelsight_sim.lidar.add_picoscan`.
7. **ROS side:** mapping quality and ladder-fuel metrics in `fuelsight_mapping`. The skeleton from #6 runs octomap on
   `/fuelsight/drone/points` in `drone/odom`. Also `mode:=real`: the PX4/MAVROS pose and the X650 URDF, then a first
   run on the sensor (`fuelsight_picoscan` is untested).
8. **Ground-truth TF flag:** a scene flag that turns off the sim's `odom → base_link` TF (odom topics stay), for when
   real localization publishes it.

## TODO(x650): measurements needed
Estimates are fine in Isaac Sim and Gazebo until these are measured. Mark each one `estimate:` with its source.

In `X650_SPEC`, `tools/fuelsight_sim/drone.py`:
- all-up mass (battery, Pixhawk, picoScan150, mount)
- arm length (motor to centre)
- max thrust per motor (thrust table / stand test)
- prop torque-to-thrust ratio
- picoScan150 mount position in `drone/base_link` (front, vertical along-track mount decided; position estimated in #19)

## Done
- 2027-01-02: `tools/fuelsight_sim/` package with a shared scene base and one reload order for sim-live; unit tests in
  CI (`test-unit`, including every launch file) and Isaac Sim tests (`sim-test`) with a strict-xfail near-range test
  for open issue 1 (#18).
- 2027-01-01: private-data check in lint and CI, opt-in pre-commit hook. `isaac-stream` prints `***` instead of the
  sim-live token, makes a new token on every start, keeps Kit's logs private, and advertises the Tailscale address (or
  the only IPv4 address) when `FUELSIGHT_STREAM_IP` isn't set (#17).
- 2026-12-29: launch files in one readable layout, written ROS conventions, generic lidars allowed in Gazebo (#13).
- 2026-12-27: simplified X650 URDF from Holybro's drawing and CAD, with a Foxglove display launch (`fuelsight_drone`, #11).
- 2026-12-27: Go2 URDF and meshes from Unitree, per-link TF under `dog/`, Foxglove launch (`fuelsight_dog`, #11).
- 2026-12-25: full lidar scans are the default (`--no-full-scan` opts out), which stops the viewport flashing black in the
  RTX Real-Time modes (#9).
- 2026-12-24:
  - Per-robot frames `drone/*`, `dog/*` and the Go2 command topic `/fuelsight/go2/cmd_vel` (#5).
  - Skeleton ROS packages `fuelsight_picoscan`, `fuelsight_mapping`, `fuelsight_bringup` (#6).
  - picoScan150 Pro-1 bench scene + `lidar-check` against the data sheet, with opt-in `--datasheet` overrides (#3).
  - CI (lint, ROS build), issue forms, PR template, issue → branch → PR workflow for people and Claude.
- 2026-12-21:
  - Repo cleanup: `main` = Isaac 6.2, `isaac-5.1` tag, stream logs ignored.
  - Shared docs.
  - Live drone + picoScan150 scene with PointCloud2 verified in ROS.
  - sim-live stale-reload fix.
- 2026-12-20: ROS bridge fix, WebRTC streaming, sim-live, live Go2.
