# CLAUDE.md

Guidance for working in this repo (SICK FuelSight: Unitree Go2 X + Holybro X650 + SICK picoScan150).

## Target stack

| Layer | Version | Where |
| --- | --- | --- |
| ROS 2 | Jazzy (RoboStack), Python 3.12, CycloneDDS | pixi env `default` |
| Isaac Sim | 6.2.0.0 (pip wheels), Python 3.12 | pixi env `sim` |
| Isaac Lab | 3.0.0 (`isaaclab[isaacsim,rsl-rl]`, bundles `isaaclab_contrib`) | pixi env `sim` |
| torch | 2.11.0 + CUDA 12.8 (torchvision 0.26.0, torchaudio 2.11.0) | pixi env `sim` |
| Lidar | SICK picoScan150Pro (real: `sick_scan_xd`; sim: SICK's RTX `picoScan100` asset, `Product` variant) | both |
| Lab PC | Ubuntu 24.04, RTX 5080 16 GB, driver 595.112.07 | hardware test machine |

## Shared context

- At the start of a session read `docs/README.md` (it points to `docs/architecture.md`, `docs/roadmap.md` and the newest
  `docs/sessions/` note). At the end, add `docs/sessions/YYYY-MM-DD-<topic>.md`, update `docs/roadmap.md`, and commit them
  with the code.

## Rules

- **pixi environments stay separate.** The `sim` env never sources ROS (`/opt/ros`, `install/setup.bash`).
  `scripts/sim_activate.sh` unsets `ROS_DISTRO` so Isaac's bridge auto-configures its bundled Jazzy libs, and
  `FUELSIGHT_KIT_ROS` pins the bridge distro to jazzy. Don't add `ROS_DISTRO` or ROS paths to the sim env.
- ROS and sim run in **separate terminals** with the **same `ROS_DOMAIN_ID`**. Sim uses Fast DDS and ROS
  uses CycloneDDS; they talk over DDS.
- **Lidar in sim = SICK's RTX picoScan150 model only.** Use the experimental RTX API
  (`isaacsim.sensors.experimental.rtx.Lidar.create(config="picoScan100", variant={"Product": ..., "Profile": ...})`)
  with the frame id `picoscan150`. No ray-cast or generic stand-in lidars.
- **Never change the lab PC's NVIDIA driver**, and never run the Isaac Sim 5.1 setup (the `isaac-5.1` tag) on it.
- NVIDIA's EULA is accepted by a person (`pixi run -e sim isaac-configure`). Never auto-accept it.
- Don't invent X650 airframe numbers. They stay `TODO(x650)` in `tools/sim_drone.py` until measured.
- Quaternions: Isaac Lab 3.0 uses **xyzw**, while Isaac Sim's experimental APIs use **wxyz**. Isaac Lab data
  properties return `ProxyArray`; use `.torch`.
- Full Kit apps (`isaac-sim`, `isaac-stream`) start through `tools/kit_launch.py`, not the bare `isaacsim` CLI. It
  works around a Kit fast-importer bug that otherwise breaks `isaacsim.core.experimental.prims`, the RTX lidar and
  ~40 other extensions. Don't disable the fast importer instead: that crashes the app.
- The sim-live Python Server listens on 127.0.0.1 only and needs the token in `~/.local/state/fuelsight/` (the lab PC
  is multi-user). Keep it that way; never pass the token on a command line.
- Avoid deprecated 6.2 APIs (`isaacsim.core.api` World/objects, `isaacsim.sensors.rtx` commands). Use
  `isaacsim.core.experimental.*`, `isaacsim.core.simulation_manager`, `isaacsim.ros2.nodes` graph helpers.

## Commands

```bash
pixi run build                         # ROS workspace (src/ + Unitree msgs)
pixi run ros-check [--no-sim]          # ROS-side self-test / receive sim topics
pixi run -e sim sim-check [--ros-seconds 60]
pixi run -e sim sim-drone | sim-go2 | isaac-sim | isaac-stream
pixi run -e sim sim-live tools/live/go2.py [args] # run a scene inside the open isaac-stream (no restart)
pixi run -e sim sim-live tools/live/drone.py [--mount horizontal] [--full-scan] # kinematic drone + picoScan150
pixi run -e sim go2-train | go2-play   # isaaclab train/play, rsl_rl, Isaac-Velocity-Rough-UnitreeGo2
pixi lock                              # after editing pixi.toml; commit pixi.lock with it
```

## Layout

- `tools/`: sim and check scripts (`sim_check.py`, `sim_drone.py`, `sim_go2.py`, `ros_check.py`, `isaac_stream.sh`).
- `tools/fuelsight_lidar.py`: the picoScan150 helper (`add_picoscan`) every scene uses to mount the lidar.
- `tools/live/`: scripts for `sim-live`. They run inside the open Isaac Sim (top-level `await`, injected `argv`), so they
  never own the app loop; keep the scene handle in `FUELSIGHT_SCENE` so the next script can close it. Scene logic
  that both a standalone script and a live script use goes in a shared module (e.g. `fuelsight_go2.py`).
- `docs/`: shared context (architecture, roadmap, session notes, plans).
- `scripts/`: pixi activation scripts.
- `src/`: this repo's ROS packages. `external/` holds vcs-imported deps (`deps.repos`); `third_party/` holds fetched sources. Both are git-ignored.
