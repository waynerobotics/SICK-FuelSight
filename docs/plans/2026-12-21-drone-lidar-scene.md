# Plan: repo cleanup, shared Claude docs, live drone + picoScan150 scene

> Implemented. Module names have changed since: `tools/fuelsight_<x>.py` is now `tools/fuelsight_sim/<x>.py` (#18).

## Context
- `sim/isaac-6.2` (Isaac Sim 6.2 + Isaac Lab 3.0) is now the way forward. Today `main` still holds the Isaac Sim 5.1
  setup, which crashes on the lab PC. `main` is a direct ancestor of `sim/isaac-6.2`, so main can be fast-forwarded.
- The tip commit `0cb09f6` (already pushed to `origin/sim/isaac-6.2`) contains about 100 MB of runtime junk:
  9 `NvStreamer-*.etli` files (WebRTC streamer logs) and `frames_*.gv` / `frames_*.pdf` (tf2 `view_frames` output).
  New `.etli` files keep landing in the repo root.
- Context between Claude sessions lives only in `docs/sessions/2026-12-20-*.md` (untracked) and one memory file.
  You want a committed docs folder that every session reads.
- The goal: a drone carrying the picoScan150Pro in the live (no-restart) workflow, with a PointCloud2 visible in ROS.
- Your decisions: amend the tip commit; fast-forward main and tag the old main `isaac-5.1`; delete the sim branch;
  kinematic drone first.

---

## Part 1: Git cleanup (in order; none of it needs a force-push)
1. On `sim/isaac-6.2`, add these lines to `.gitignore`: `NvStreamer-*.etli`, `frames_*.gv`, `frames_*.pdf`.
2. `git rm --cached` all tracked `*.etli` and `frames_*` files, then `git commit --amend --no-edit`. This rewrites
   only `0cb09f6`, which stays a descendant of `main`.
3. `git tag -a isaac-5.1 main -m "Isaac Sim 5.1 setup (do not run on the RTX 5080 lab PC)"`, then `git push origin isaac-5.1`.
4. `git checkout main && git merge --ff-only sim/isaac-6.2 && git push origin main`. This is a fast-forward for
   origin/main, so no force-push is needed.
5. `git push origin --delete sim/isaac-6.2 && git branch -D sim/isaac-6.2`. `-D` is needed because the local branch
   still points at the old `0cb09f6`, which was amended. Afterwards check that no ref reaches the old commit:
   `git log --all -- '*.etli'` prints nothing.
6. The `.etli` files stay on disk, ignored. Tell you they can be deleted (`rm NvStreamer-*.etli`); don't delete them myself.

## Part 2: Shared Claude docs (one commit on main)
```
docs/
  README.md          index + "start of session: read this, architecture.md, the latest sessions/ note"
  architecture.md    the hierarchy from Part 3 below (diagram, scene lifecycle, how to add a robot/sensor)
  roadmap.md         ordered next steps + open TODO(x650) measurements (moved out of session notes)
  sessions/          one dated note per session (existing 2026-12-20 note + this session's)
  plans/             approved plans (this one: drone-lidar-scene.md)
```
- `CLAUDE.md`: add a "Shared context" rule. At session start read `docs/README.md`. At session end add
  `docs/sessions/YYYY-MM-DD-<topic>.md` and update `roadmap.md`. Also change "the `main` branch" (5.1) to
  "the `isaac-5.1` tag" in the driver rule.
- `README.md`: same fix at line 43, plus a line pointing to `docs/`.
- Memory: change the session memory into a pointer to `docs/README.md`, so the docs folder is the single source.

## Part 3: The hierarchy, and how drone + dog + lidar development fits it (goes into docs/architecture.md)
```
Laptop: WebRTC client ──49100/tcp, 47998/udp──┐
Lab PC
 Terminal A  pixi -e sim isaac-stream (all day)
   isaac_stream.sh → kit_launch.py (charset fix) → Kit app isaacsim.exp.full.streaming
     └─ --exec live_server.py → Python Server ext, 127.0.0.1:8226, token in ~/.local/state/fuelsight/
          Kit main loop ── persistent namespace "fuelsight" (holds FUELSIGHT_SCENE)
            ├─ Scene object (Go2Scene / DroneScene / later DockScene)
            │    build(): new stage → SimulationManager → assets → OmniGraph ROS graphs → RosNode → callbacks → play
            │    runs on callbacks: PHYSICS_POST_STEP (control), app update (rclpy spin)
            │    close(): stop, deregister, destroy node
            └─ ROS 2 bridge (bundled Jazzy, Fast DDS): /clock, lidar, odom graphs (C++) + RosNode (rclpy)
 Terminal B  pixi -e sim sim-live tools/live/<x>.py [args]   (~2 s per scene change)
   sim_live.py → JSON {code, argv, token} → exec'd in the Kit loop → reload fuelsight_<x>.py → close old scene → build new
 Terminal C  pixi shell (ROS Jazzy, CycloneDDS): src/ nodes, rviz2, teleop ── DDS, same ROS_DOMAIN_ID ──┘
```
- **Layering rule:** one module per thing, two thin entry points.
  - `fuelsight_<robot>.py` holds `add_<robot>_args`, `class <Robot>Scene` with `async build()` / `close()`.
  - `tools/live/<robot>.py` is the sim-live wrapper (parse first, close the previous scene, build).
  - `tools/sim_<robot>.py` is the standalone wrapper (`SimulationApp.run_coroutine`).
  - Sensors are helpers that a scene mounts on a prim. They're not scenes.
- **Lidar:** `fuelsight_lidar.add_picoscan(parent_prim, mount_xyz, mount_q_wxyz, scan_topic, points_topic)` creates
  the RTX `picoScan100`/`picoScan150Pro` and its ROS graph (with a render product, as `sim_check.py:240` does). The
  drone, the Go2 mast, and later sim-check all use it.
- **Dog + drone:** a later `DockScene` creates the stage once and calls `Go2Scene.spawn(stage)` and
  `DroneScene.spawn(stage)`. That needs `build()` split into "stage/physics setup" and "spawn" (a small refactor,
  done when the dock work starts).
- **Isaac Lab:** `launch_simulation` owns the app, so the Isaac Lab paths (`sim-drone` Multirotor, go2-train/play)
  stay standalone. Live scenes use `isaacsim.core.experimental.*` + `SimulationManager` only.
- **Sim ↔ real seam:** the ROS code in `src/` sees the same message types and frame ids (`picoscan150`, `base_link`,
  `odom`) as on hardware, where `sick_scan_xd` publishes them. Only topic names are remapped. Drone motion enters
  through `/fuelsight/drone/setpoint`, and PX4/MAVROS can later drive the same topic.

## Part 4: Live drone + picoScan150 scene, through to a point cloud
**New `tools/fuelsight_lidar.py`:**
- `LIDAR_CONFIG`, `LIDAR_FRAME`, `LIDAR_PRODUCTS`, `add_lidar_args(parser)` (`--lidar-product`, `--lidar-profile`).
- `add_picoscan(...)` → `Lidar.create(..., variant={"Product","Profile"})`, then a `LidarSensor` / render product,
  then `create_ros2_rtx_lidar_graph(Ros2RtxLidarGraphConfig(..., render_product_prim=..., publish_point_cloud=True))`.
  It returns the lidar path and the static TF (base_link→picoscan150).
- Reuse the code in `sim_check.py:207-250` and `sim_drone.py:144-153`.

**New `tools/fuelsight_drone.py`, `DroneScene` (shaped like `Go2Scene` in `tools/fuelsight_go2.py`):**
- Move `X650_SPEC` (still all `TODO(x650)`), `DEFAULT_LIDAR_MOUNT`, the frame constants and `yaw_from_quat_xyzw`
  here from `sim_drone.py`. `sim_drone.py` imports them, so there's one copy.
- Args: `--altitude 2.0`, `--max-speed 1.0` m/s, `--spin-rate 0`, `--mount vertical|horizontal` (vertical =
  current push-broom; horizontal = scan plane level, which is the easiest first check), `--odom-rate 50`, plus the
  lidar args.
- `build()`:
  1. `enable_ros_async()`.
  2. New stage.
  3. `SimulationManager.setup_simulation(dt=0.01)`.
  4. Dome light, ground plane, scan targets: the 6 posts from `sim_drone.py` plus a wall box so a hovering
     horizontal scan always gets returns.
  5. Drone body: Xform `/World/Drone/base_link` with a simple box + 4-arm visual. No rigid body, because it's
     kinematic.
  6. `add_picoscan` under `base_link`.
  7. `/clock` graph.
  8. `RosNode("fuelsight_sim_drone")`: subscribe to `/fuelsight/drone/setpoint` and `/fuelsight/drone/yaw_rate`;
     publish `/fuelsight/drone/odom`, `/tf` and the latched `/tf_static`. Port `publish_state` from `sim_drone.py`.
  9. `PHYSICS_POST_STEP` callback: move the pose toward the setpoint, clamped to `max_speed*dt`, with yaw from the
     setpoint plus the spin rate. Write it with `XformPrim(...).set_world_poses` (wxyz) and publish odom at
     `odom_rate`. The ROS messages are xyzw, so convert explicitly.
  10. `app_utils.play()`.
- `close()` works like `Go2Scene.close`.
- Topics stay the same as `sim-drone`, so ROS-side code doesn't care which drone is running.

**New `tools/live/drone.py`:** a copy of `tools/live/go2.py` pointed at `fuelsight_drone` (it also reloads
`fuelsight_lidar`).

**Small updates:**
- `sim_drone.py` uses `fuelsight_lidar.add_picoscan`. This also adds the render product it's currently missing.
- `CLAUDE.md` Commands: add `sim-live tools/live/drone.py`.
- `docs/roadmap.md` next steps:
  1. Live Isaac Lab check (Multirotor dynamics in the live scene).
  2. Dock scene + fixed joint.
  3. X650 numbers.
  4. picoScan on the Go2.

## Verification
1. **Git:**
   - `git log --all -- '*.etli' 'frames_*'` is empty.
   - `git status` is clean apart from ignored files.
   - `git ls-remote origin` shows `main` at the new tip, the `isaac-5.1` tag, and no `sim/isaac-6.2`.
2. **Regression:** `pixi run -e sim sim-check` still passes 17/17. `sim-live tools/live/go2.py` still drives with `/cmd_vel`.
3. **Drone scene** (terminal A `isaac-stream`, terminal B `sim-live tools/live/drone.py --mount horizontal`).
   In terminal C:
   - `ros2 topic hz /fuelsight/drone/points` gives about 15 Hz (Profile01_15Hz).
   - `ros2 topic echo --once /fuelsight/drone/points --no-arr` shows `frame_id: picoscan150` and width > 0.
   - `ros2 topic hz /fuelsight/drone/odom` gives about 50 Hz.
   - `ros2 run tf2_ros tf2_echo odom picoscan150` resolves.
   - `rviz2` with fixed frame `odom`, PointCloud2 on `/fuelsight/drone/points`: the walls and posts show up.
4. **Motion:** publish the setpoint `{x: 3, y: 0, z: 2}`. The drone glides there in the stream, odom follows, and the
   cloud sweeps the posts. Re-run with `--mount vertical` and `yaw_rate 0.5`: the push-broom sweeps the ground and posts.
5. **Live loop:** re-running `drone.py`, then `go2.py`, then `stop.py` replaces the scene each time with no errors in
   the Kit log.
