# Session 2026-12-20: Isaac Sim ROS 2 fix, WebRTC streaming, sim-live

Branch `sim/isaac-6.2`. The work is in commit `0cb09f6`. The ROS bridge fix in `scripts/sim_activate.sh` is either in
that commit or in the commit before it.

## What got done

### 1. ROS 2 bridge fix (`sim-check` "ros2 bridge" FAIL)
- **Symptom:** `isaacsim.ros2.core is enabled but rclpy is not importable ... looked in jazzy/rclpy`.
- **Cause:** with `ROS_DISTRO` unset, Isaac loads its bundled Jazzy libraries by full path. Those libraries then need
  other libraries, such as `libament_index_cpp.so`, which Linux only finds through `LD_LIBRARY_PATH`. The bridge's
  self-check failed, so the extension disabled itself.
- **Fix:** `scripts/sim_activate.sh` appends `isaacsim/exts/isaacsim.ros2.core/jazzy/lib` to the end of
  `LD_LIBRARY_PATH`. `ROS_DISTRO` stays unset and no `/opt/ros` paths are added.
- **Result:** `sim-check` passes 17/17, including the lidar ROS graph and LaserScan.
- **Watch:** that folder ships its own `libssl` and `libcrypto`. It's appended last, so the env's copies take
  priority. If a sim-env tool ever has OpenSSL trouble, look here first.

### 2. WebRTC streaming lab PC → laptop
- Start it with `FUELSIGHT_STREAM_IP=100.79.121.48 pixi run -e sim isaac-stream` (the lab PC's Tailscale IP).
- It needs 49100/tcp and 47998/udp to be reachable. SSH port forwarding won't work, because the video is UDP.
- Confirmed working from the laptop.

### 3. sim-live: keep Isaac open, re-run scenes in about 2 s
- `isaac-stream` now also starts NVIDIA's Python Server extension. It listens on 127.0.0.1:8226 only and needs a
  token stored in `~/.local/state/fuelsight/isaac_live_token` (mode 0600, created automatically).
- `pixi run -e sim sim-live tools/live/<script>.py [args]` runs that script inside the open app. You can also use
  `--code "..."` or `--status`. All calls share one namespace.
- The Go2 scene is shared code in `tools/fuelsight_go2.py`:
  - `tools/live/go2.py` builds it live and replaces the previous scene (`FUELSIGHT_SCENE`).
  - `tools/live/stop.py` clears the stage.
  - Standalone `sim-go2` still works.
- **Root-cause fix in `tools/kit_launch.py`:** Kit's fast importer pairs the pure-Python `charset_normalizer/md.py`
  with the compiled `cd.so` from the `omni.services.pip_archive` bundle. That breaks 41 extensions, including
  `isaacsim.core.experimental.prims`, `RobotPolicyRunner` and the RTX lidar. `kit_launch.py` imports the env's own
  `charset_normalizer` before Kit boots.
  - Both `isaac-sim` and `isaac-stream` start through it.
  - Disabling the fast importer instead crashes the app.
  - The earlier `charset-normalizer` version pin was **reverted**, because it was not the fix.
- **Verified:**
  - 0 import failures.
  - `/cmd_vel` moves the Go2 (odom x went from 0 to 2.6 m).
  - Odom publishes at 50 Hz.
  - Re-running replaces the scene cleanly. A bad argument doesn't touch the running scene.
  - `sim-check` passes 17/17.
- `CLAUDE.md` has been updated with the rules and commands.

## Dev workflow (three SSH terminals on the lab PC)
| Terminal | Command | Lifetime |
| --- | --- | --- |
| A: sim | `FUELSIGHT_STREAM_IP=100.79.121.48 pixi run -e sim isaac-stream` | All day |
| B: scene | `pixi run -e sim sim-live tools/live/go2.py [--payload-mass 2.0]` | Per sim-side change (~2 s) |
| C: ROS | `pixi shell`, then `colcon build` and `ros2 launch ...` | Restart nodes freely |

**ROS-side edits:** rebuild and relaunch in terminal C. The sim is untouched.

**Scene edits:** re-run `sim-live`. Only modules that the live script reloads with `importlib.reload` pick up
changes, so add any new module to those reload lines.

**Live scripts:** never block Kit's main loop. Wait with `await update_app_async()`; never use `time.sleep` or a
`while True` loop.

**Restart Isaac only for:**
- Changes to `pixi.toml`, the env, `sim_activate.sh`, `kit_launch.py`, `live_server.py`, or Kit settings and launch
  arguments.
- Crashes.
- GPU memory creeping up after many re-runs.

## Next steps
1. **Live drone scene.** Split `tools/sim_drone.py` (Isaac Lab Multirotor, ARL-Robot-1 config) into a shared module
   plus `tools/live/drone.py`, the same way as the Go2. First check whether Isaac Lab's `SimulationContext` and
   scene setup can run inside an already-running Kit app. If not, the drone stays standalone or needs a
   lighter-weight live path.
2. **Combined dock scene.** Put the Go2 and the drone on one stage, with an attach/detach fixed joint between the Go2
   trunk and the drone body. Expose it as `tools/live/dock.py`, toggling the joint from ROS or `--code`. This is the
   base for developing the landing mechanism.
3. **X650 airframe numbers.** Measure mass, inertia, arm length, motor/prop thrust and torque constants, and rotor
   positions. Until then they stay `TODO(x650)` in `tools/sim_drone.py`, so drone flight behaviour is a placeholder.
   Don't invent values.
4. **Housekeeping.**
   - Add `NvStreamer-*.etli` and `frames_*.gv` / `frames_*.pdf` to `.gitignore`. Isaac writes these into the repo
     root at runtime.
   - Optionally convert the `sim-check` lidar part into a live lidar scene.
