# Architecture: Isaac Sim, sim-live, scenes and ROS

## The processes
```
Laptop ── WebRTC client ──── 49100/tcp signalling, 47998/udp video ───────────────┐
                                                                                   │
Lab PC (Ubuntu 24.04, RTX 5080)                                                    │
                                                                                   │
 Terminal A  pixi run -e sim isaac-stream                 (start once, keep open)  │
   tools/isaac_stream.sh   output piped through tools/redact_token.py (token → ***)│
   └─ tools/kit_launch.py      imports charset_normalizer first (Kit fast-importer bug)
      └─ Kit app isaacsim.exp.full.streaming  (headless, WebRTC) ◄─────────────────┘
         ├─ --exec tools/live_server.py
         │    enables NVIDIA's Python Server ext on 127.0.0.1:8226, token from
         │    ~/.local/state/fuelsight/isaac_live_token (0600)
         ├─ Kit main loop
         │    persistent Python namespace "fuelsight"   ← holds FUELSIGHT_SCENE
         │    └─ the current Scene object (Go2Scene | DroneScene | LidarBenchScene | later DockScene)
         └─ ROS 2 bridge: Isaac's bundled Jazzy libs, Fast DDS
              ├─ OmniGraph graphs (C++): /clock, RTX lidar → LaserScan/PointCloud2, Go2 odom/joints
              └─ RosNode (rclpy, own context, spun on every app update): subscriptions + Python publishers

 Terminal B  pixi run -e sim sim-live tools/live/<x>.py [args]      (one per scene change, ~2 s)
   tools/sim_live.py  → JSON {code, argv, token} over TCP → runs in Kit's loop
                       (top-level await allowed; argv injected; stdout/traceback returned)

 Terminal C  pixi shell   (default env: ROS 2 Jazzy, CycloneDDS)
   src/ packages, rviz2, teleop, ros2 topic …   ◄── DDS, same ROS_DOMAIN_ID ──► Terminal A's bridge
```
The `sim` and `default` pixi envs share no libraries. They only talk over DDS. The sim env never sources ROS.

## What a sim-live call does
1. `sim_live.py` prepends a one-line preamble. It puts `tools/` on `sys.path` and calls `importlib.invalidate_caches()`.
   The second part matters: Kit caches `os.stat` for imports (`omni.ext._impl.stat_cache`) and refreshes that cache
   only when an extension starts. Without the call, `importlib.reload` sees the old mtime and size and silently
   reuses stale bytecode.
2. The live script (`tools/live/<x>.py`) reloads its shared modules, dependencies first. It parses `argv` before
   touching anything, so a typo leaves the running scene alone.
3. It closes the previous scene (`FUELSIGHT_SCENE.close()`), then `await scene.build()`, then stores the new one in
   `FUELSIGHT_SCENE`.
4. `build()` returns quickly. From then on the scene lives on callbacks: `SimulationManager` `PHYSICS_POST_STEP` for
   control, and the app-update event for spinning rclpy. Live scripts never block the loop: no `time.sleep`, no
   `while True`.

## Scene lifecycle (the contract every scene follows)
| Step | Go2Scene (`fuelsight_sim/go2.py`) | DroneScene (`fuelsight_sim/drone.py`) | LidarBenchScene (`fuelsight_sim/lidar_bench.py`) |
| --- | --- | --- | --- |
| ROS | `await enable_ros_async()` | same | same |
| Stage | `await new_stage(0.005)`: 200 Hz physics, 50 Hz render | `await new_stage(0.01)`: 100 Hz physics | as drone |
| World | NVIDIA grid environment | floor slab, 6 posts, 2 walls (visual-only shapes) | near-range ladder, 10 m ring, far panels |
| Robot | `RobotPolicyRunner` Go2 + flat-terrain policy | kinematic Xform `/World/Drone` (= `drone/base_link`) | static stand `/World/Bench` (= `bench`) |
| Sensors | – | picoScan150 via `fuelsight_sim.lidar.add_picoscan` | same, scan plane level at `--height` |
| ROS graphs | clock, odom + TF (`world → dog/odom → dog/base_link`), joint states | clock, lidar (scan + points) | clock, lidar on `/fuelsight/lidar/*` |
| RosNode | sub `/fuelsight/go2/cmd_vel` | sub setpoint/yaw_rate; pub odom, `/tf`, `/tf_static` | pub `/tf_static` (`bench → picoscan150`) |
| Step callback | policy step | glide toward setpoint (speed/yaw-rate clamped) | – (static) |
| `close()` | `Scene.close()` (stop, deregister, close node), then the runner | `Scene.close()` | `Scene.close()` |

## Layering rule: one module per thing, thin entry points
- `tools/fuelsight_sim/<robot>.py` holds `add_<robot>_args(parser)` and `class <Robot>Scene(Scene)` with
  `async build()` (starting with `await new_stage(dt)`) and, if it owns more than callbacks and a RosNode, a `close()`
  that calls `super().close()`. Top-level imports are stdlib only, so standalone scripts can import constants before
  Kit starts.
- `tools/live/<robot>.py` is the sim-live wrapper (≈20 lines; copy `tools/live/drone.py`).
- `tools/sim_<robot>.py` is the standalone wrapper. It's for things that must own the app (Isaac Lab).
- A sensor is a helper that a scene mounts on a prim, not a scene. The picoScan150 is
  `fuelsight_sim.lidar.add_picoscan(prim_path, translation, orientation_wxyz, scan_topic, points_topic, full_scan)`.
  It creates SICK's RTX `picoScan100` asset (Product variant, e.g. `picoScan150Pro`) and its ROS graph. The graph
  helper makes its own render product. `attributes=` sets OmniLidar attributes on top of the asset's
  (`--datasheet` → `DATASHEET_OVERRIDES`). The data sheet numbers are `PICS150_PRO1` / `PROFILES`, and how the sim
  compares is in [picoScan/README.md](picoScan/README.md).
- **Adding a robot:** new `fuelsight_sim/<robot>.py` + `tools/live/<robot>.py`, and add the module to `MODULES` in
  `fuelsight_sim/__init__.py`, after the modules it imports from. `reload_all()` reloads in that order, so a module
  never binds a stale module's names.
- **Adding a lidar to a robot:** call `add_picoscan` under the robot's body prim and publish the static TF with
  `fuelsight_sim.lidar.static_transform`.

## Dog + drone + lidar together (next)
A `DockScene` creates the stage once, then spawns the Go2 and the drone into it. That needs each scene's `build()`
split into stage/physics setup and `spawn(stage)`. The attach/detach is a fixed joint between the Go2 trunk and the
drone body, toggled from ROS. The kinematic drone has no rigid body yet. The dock scene needs either a kinematic
rigid body or the real Multirotor (see roadmap).

## Isaac Lab vs the live path
Isaac Lab's `launch_simulation` owns the app, so the Isaac Lab paths stay standalone: `sim-drone` (Multirotor + Lee
controller) and `go2-train` / `go2-play`. Live scenes use only `isaacsim.core.experimental.*`,
`isaacsim.core.simulation_manager` and `isaacsim.ros2.nodes`.

## Frames and topics per robot
Every robot's frames carry its prefix, so the dog and the drone can later share one TF tree:

| Robot | TF (published by the sim) | Command |
| --- | --- | --- |
| Drone | `drone/odom → drone/base_link` (`/tf`), `drone/base_link → picoscan150` (`/tf_static`) | `/fuelsight/drone/setpoint` |
| Go2 | `world → dog/odom → dog/base_link` (`/tf`) | `/fuelsight/go2/cmd_vel` |
| Bench | `bench → picoscan150` (`/tf_static`) | – |

- The lidar frame stays `picoscan150`: there is one sensor.
- **Owner of `base_link → picoscan150`:** the sim scene publishes it, from `MOUNTS` and
  `X650_SPEC["lidar_mount_xyz_m"]` in `fuelsight_sim/drone.py`. `fuelsight_drone`'s URDF has the same pose (the
  `picoscan150` xacro macro; `tests/unit/test_x650_mount.py` keeps the two equal), but only its `display.launch.py` runs
  `robot_state_publisher`, so in a sim run the sim's `/tf_static` is the only source. Once a sim launch runs the X650
  URDF, `robot_state_publisher` owns it for both sim and real, and the sim stops publishing it.
- **Go2:** Isaac's `create_ros2_odometry_graph` hard-codes `odom`, `world` and the trunk prim's name.
  `fuelsight_sim.go2.set_odometry_frames` renames them after the graph is built. It also puts `dog/odom` at the spawn pose,
  because Isaac's odometry is relative to the start pose and the helper publishes `world → odom` as identity.
- **Per-link Go2 TF comes from ROS, not the sim:** Isaac names link frames after the USD prims and has no prefix option.
  `fuelsight_dog` runs `robot_state_publisher` on Unitree's URDF and `/fuelsight/go2/joint_states`. Its launch file puts
  `dog/` in the link names themselves (not `frame_prefix`), so Foxglove and rviz need no TF-prefix setting, and adds
  `dog/base_link` as the root, at Unitree's `base`.
- The sim always publishes ground-truth odom TF. A flag to turn it off is a roadmap item, needed once real
  localization runs.

## Sim ↔ real seam
ROS code in `src/` should depend only on topics, message types and frames that exist on the hardware too:

| | Sim | Real |
| --- | --- | --- |
| Lidar | `/fuelsight/drone/{scan,points}`, frame `picoscan150` | `fuelsight_picoscan` (`sick_scan_xd`, same topics and frame; untested) |
| Lidar on the bench | `/fuelsight/lidar/{scan,points}`, frame `picoscan150` | the same sensor on a stand |
| Drone pose | `/fuelsight/drone/odom`, `drone/odom → drone/base_link` | PX4 via MAVROS |
| Drone command | `/fuelsight/drone/setpoint` (PoseStamped, `drone/odom` frame) | a MAVROS bridge publishes/consumes the same |
| Go2 | `/fuelsight/go2/cmd_vel`, `/fuelsight/go2/odom`, `dog/odom → dog/base_link` | Unitree ROS 2 (CycloneDDS) |

## ROS packages (`src/`, skeletons from #6)
| Package | Holds | Sim / real |
| --- | --- | --- |
| `fuelsight_picoscan` | `sick_scan_xd` config copy + launch; xacro macro `picoscan150` | real only (the sim publishes the same topics) |
| `fuelsight_mapping` | `octomap_server` on `/fuelsight/drone/points`, fixed frame `drone/odom`; ladder-fuel code later | both |
| `fuelsight_dog` | Unitree's Go2 URDF and meshes (BSD-3-Clause); the preview's standing pose (`config/`); `display.launch.py`: `/robot_description`, per-link TF under `dog/`, Foxglove bridge (on by default) | both (only tested in sim) |
| `fuelsight_drone` | Simplified X650 URDF (xacro) with the picoScan150 front mount (estimate; no mass yet); `display.launch.py` for Foxglove | display only |
| `fuelsight_bringup` | `bringup.launch.py mode:=sim\|real`, rviz config; no nodes, never starts Isaac | both |

- Scene code stays in `tools/`. Only standard messages cross between sim and ROS.
- The sim code is one Python package, `fuelsight_sim`, and no ROS package is called that, so a sourced workspace can't
  shadow it.
- Later: localization and navigation in `fuelsight_drone` and `fuelsight_dog`.

## Quaternions
Isaac Lab 3.0 and ROS use **xyzw**. Isaac Sim's experimental APIs (`XformPrim`, `Lidar.create`) use **wxyz**. Convert
at the boundary, explicitly. Note that `Lidar.create`'s orientation is world-frame, so create a sensor while its parent
is unrotated.

## Lidar behaviour in sim (measured 2026-12-21)
- **Full scans are the default** (`accumulateOutputs`, #9): one message per full rotation (15 Hz sim time), like the
  real sensor's full-frame output. `--no-full-scan` publishes partial scans, as SICK's asset ships. Those make the
  viewport flash black (about 2 of every 10 frames) in RTX Real-Time 2.0 and Minimal.
- **Don't use RTX Interactive (Path Tracing) with a running scene:** sim time all but stops, so the lidar and
  odometry stop too. Use Real-Time 2.0.
- **Motion BVH is off:** Kit warns that multi-tick without it is unsupported and that the point cloud is incorrect.
  See the roadmap.
- **GroundPlane:** `isaacsim.core.experimental.objects.GroundPlane` (wireframe template) gives no lidar returns. Use a
  solid `Cube` slab as the floor.
- **Near range:** returns closer than ~3.5 m are dropped, even though `nearRangeM` is 0.05. See the roadmap.
- **Measured on the bench (2026-12-24):** nothing at 3 m or closer; plain surfaces return up to ~15 m (data sheet:
  40 m @ 10 %); detection is random from scan to scan; the LaserScan angles are wrong (the PointCloud2 is right).
  Details: [picoScan/README.md](picoScan/README.md).
