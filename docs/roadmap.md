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
3. **Sim speed on the shared lab PC:** 0.36× real time on 2026-12-21. Even an empty stage only reached 24 fps, while
   another account's jobs held the load average at ~31 on 32 cores. Check `uptime` before judging performance.
4. **The Python Server prints its auth token to stdout at startup.** Don't save `isaac-stream` output where other
   accounts can read it. Delete `~/.local/state/fuelsight/isaac_live_token` to rotate the token (it's recreated on the
   next start).
5. **Motion BVH is off, so moving-lidar point clouds are suspect.** Kit logs "Multi-tick is enabled but motion BVH is not
   active. This is not supported" and "This will result in an incorrect point cloud without motion effects". Starting
   `isaac-stream` with `--/renderer/raytracingMotion/enabled=true`, `enableHydraEngineMasking=true` and
   `enabledForHydraEngines=0` still logs both (2026-12-25). Next: try `enabled=true` alone, then re-run `lidar-check`
   (it may bear on issue 1). Found in #9.
6. **The default drone scene publishes no lidar messages at its 2 m start height.** The vertical mount looks at a floor
   that is inside the near-range cutoff (issue 1), and empty scans aren't published. From 4 m up it publishes at 15 Hz.
   Until issue 1 is fixed, use `--altitude 6` or a higher setpoint.

## Process (from 2026-12-24)
Work goes issue → `<type>/<issue>-<slug>` branch → PR into `main` (see `CONTRIBUTING.md`). The open issues and next steps
below should each become a GitHub issue; once they exist, put the issue number next to each item here.

To do once (maintainer): apply the repository settings at the end of `CONTRIBUTING.md` (squash-only, ruleset on
`main` requiring `lint` + `ros-build`). The workflow PR (#1) is merged.

Follow-up issues found while adding CI:
- shellcheck warnings SC2155 in `scripts/sim_activate.sh` (lint runs at `--severity=error` until fixed).
- `ruff format` would reformat 15 files; decide on formatting, then add `ruff format --check` to `tools/lint.sh`.
- Optional: `.github/CODEOWNERS` with the maintainer's handle; the Claude GitHub app for `@claude` on issues/PRs.

Follow-up issues found in the code review (#13, 2026-12-29):
- **No tests.** `pixi run test` has nothing to run. Start with plain functions: `yaw_from_quat_xyzw`, `clamp` and
  `load_go2_urdf`. A CI step that runs `ros2 launch <pkg> <file> --show-args` would catch broken launch files.
- **`tools/` repeats itself.** The three `tools/live/` scene scripts share the same "close the old scene, build the new
  one" code. The three scene classes share the same stage and physics setup. `sim_drone.py` and `fuelsight_drone.py`
  both build the odometry and TF messages.
- **Two functions are too long to follow:** `main()` in `tools/lidar_check.py` and in `tools/sim_drone.py`. Split them by
  check and by step.
- **`tools/` mixes commands and shared modules** in one folder. Move the `fuelsight_*.py` modules into a subfolder.
- **Package and sim module names:** `fuelsight_dog` differs from `tools/fuelsight_go2.py` on purpose, so Python can't mix
  them up, but `fuelsight_drone` is both a package and a module in `tools/`. Moving the sim modules into their own Python
  package (e.g. `tools/fuelsight_sim/`) removes the clash for every robot. Do it with the `tools/` split above.
- **`/fuelsight/drone/yaw_rate` is a bare `Float32`.** Use a message with a meaning and a frame, e.g. `TwistStamped`.
- **No licence:** all five `package.xml` files say `TODO: License declaration`, and there is no `LICENSE` file.
- **`performanceprofilenumber` may be ignored by the lidar driver:** `sick_scan_xd` warns that it expects an integer and
  got a string. Harmless at the default `-1`; check it on the real sensor.
- **The lab PC's driver is now 595.112.13** (apt upgrade, 2026-12-28); the docs still say 595.112.07. Run `sim-check`
  on it, then update the docs.

Follow-up issues found on the picoScan150 bench (#3, 2026-12-24; details in `docs/picoScan/README.md`):
- **Effective range:** plain surfaces return up to ~15 m, not the data sheet's 40 m @ 10 %. Remission comes from
  SimReady non-visual materials (`omni:simready:nonvisual:*`), and visual albedo has no effect. Give the bench targets
  non-visual materials and re-measure the 10 % / 90 % panels.
- **LaserScan angles are wrong:** Isaac's ROS LaserScan helper treats the solid-state picoScan as 359.5° FOV
  (`angle_min` −179.75°, step 0.651° for 552 bins). Use PointCloud2, or publish LaserScan from our own node.
- **Beam divergence:** with `divergenceHorDeg` and `divergenceVerDeg` both 0.27 the lidar publishes nothing, and the
  log shows no error. Either one alone works. Report to NVIDIA.
- **Import order in `tools/live/drone.py`:** it imports `fuelsight_drone` before reloading `fuelsight_lidar`. If
  `fuelsight_drone` gains a top-level import of a name newly added to `fuelsight_lidar`, the first run in an Isaac
  that already loaded the old `fuelsight_lidar` raises ImportError. `tools/live/lidar.py` reloads in the safe order;
  apply the same order to `drone.py` and `go2.py`.
- The sensor's 220 g (data sheet, without system plug) counts toward the X650 all-up mass. It isn't the mass itself:
  that stays `TODO(x650)`.

## Next steps (in order)
Verify each robot on its own (Go2, drone, lidar) before connecting them through ROS. The picoScan150 is the drone's
only lidar (there is no 3D lidar), so 3D comes from sweeping the 2D scan plane with the drone's motion.

1. **Frames and packages (2026-12-24):** per-robot frame names (#5), then skeleton ROS packages (#6).
2. **URDFs:** the Go2 (`fuelsight_dog`) and the X650's geometry (`fuelsight_drone`) are done. The X650 still needs its
   mass and inertia, and the picoScan150 mount, so that it can own `drone/base_link → picoscan150`. Both launch files
   publish `/robot_description`: separate the topics before running them together.
   - **Gazebo, for working without the GPU:** a flying X650 (PX4) with a vertical generic 2D lidar, on the same topics and
     frames as Isaac Sim, whose slices add up to a 3D cloud. Start from PX4's `x500` model and settings and adjust them to
     the X650. Values that aren't measured yet are estimated for now. Isaac Sim stays the reference for the lidar
     (`CLAUDE.md`).
3. Fix or explain the lidar near-range cutoff (issue 1).
4. **Lidar on the drone:** mount the picoScan150 vertically and integrate it with the X650 (mount position from the
   airframe, `TODO(x650)`).
5. Multirotor dynamics in the live path: check whether the Isaac Lab Multirotor can run inside the open app; fix
   standalone `sim-drone` (issue 2).
6. **Dock scene:** Go2 + drone on one stage, fixed joint between trunk and drone body, toggled from ROS
   (`tools/live/dock.py`). Needs `build()` split into setup + `spawn(stage)`, and `world → drone/odom` to connect
   the two TF trees.
7. **picoScan150 on the Go2** (mast mount) using `fuelsight_lidar.add_picoscan`.
8. **ROS side:** mapping quality and ladder-fuel metrics in `fuelsight_mapping`. The skeleton from #6 runs octomap on
   `/fuelsight/drone/points` in `drone/odom`. Also `mode:=real`: the PX4/MAVROS pose and the X650 URDF, then a first
   run on the sensor (`fuelsight_picoscan` is untested).
9. **Ground-truth TF flag:** a scene flag that turns off the sim's `odom → base_link` TF (odom topics stay), for when
   real localization publishes it.

## TODO(x650): measurements needed (never invent these for Isaac Sim)
The Gazebo model may use estimates until these are measured.

In `X650_SPEC`, `tools/fuelsight_drone.py`:
- all-up mass (battery, Pixhawk, picoScan150, mount)
- arm length (motor to centre)
- max thrust per motor (thrust table / stand test)
- prop torque-to-thrust ratio
- picoScan150 mount position in `drone/base_link`

## Done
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
