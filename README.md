# SICK-FuelSight
A repo for the 2026-2027 SICK 10K Challenge, containing code for a Aerial-Terresterial Fuel Ladder Mapping Platform

## Platforms

| Robot | Role | Interface to ROS 2 |
| --- | --- | --- |
| Unitree Go2 X | Ground (terrestrial) mapping | Native CycloneDDS topics (`unitree_go`, `unitree_api` messages) |
| Holybro X650 (PX4) | Aerial mapping | MAVROS (MAVLink) |
| SICK picoScan150 | LiDAR | `sick_scan_xd` (real), Isaac Sim RTX lidar (sim) |

## Environment

The workspace is managed with [pixi](https://pixi.sh). One lockfile pins three isolated environments:

| Environment | Contents | Runs on |
| --- | --- | --- |
| `default` | ROS 2 **Jazzy** (RoboStack, Python 3.12): MAVROS, `sick_scan_xd`, Nav2, SLAM Toolbox, PCL, OctoMap, Gazebo Harmonic | Linux x86_64/aarch64, or WSL2 |
| `px4` | **PX4 v1.14.3** SITL build toolchain (Python 3.10) | Linux x86_64, or WSL2 |
| `sim` | **Isaac Sim 5.1.0**, **Isaac Lab 2.3.2**, **Pegasus v5.1.0**, torch 2.7.0 + CUDA 12.8 (Python 3.11) | Linux x86_64 or native Windows, NVIDIA RTX GPU |

The environments share no libraries. Isaac Sim's ROS 2 bridge uses its own bundled Jazzy
libraries (Fast DDS) and reaches `default` (CycloneDDS) over DDS on the same `ROS_DOMAIN_ID`.
PX4 reaches Pegasus over MAVLink/TCP 4560 and MAVROS over MAVLink/UDP 14540.

### Why these versions

- **Isaac Sim 5.1.0**: the release Pegasus v5.1.0 supports, so the X650 can fly in Isaac against real PX4 SITL.
- **Isaac Lab 2.3.2**: the Isaac Lab line built on Isaac Sim 5.1. It has the Go2 locomotion tasks.
- **PX4 v1.14.3**: the version Pegasus v5.1.0 was developed and tested with. The real X650 can run newer firmware over MAVROS.
- **ROS 2 Jazzy**: LTS; its CycloneDDS 0.10.x is the version the Go2 runs. The Isaac Sim 5.1 wheels (Linux and Windows) bundle a Python 3.11 Jazzy `rclpy` for the bridge.

## Test machine requirements

From NVIDIA's Isaac Sim 5.1 requirements: NVIDIA RTX GPU with RT cores (RTX 4080 / 16 GB VRAM minimum),
driver **580.65.06+** (Linux) or **580.88+** (Windows), **32 GB RAM** minimum (64 GB recommended), 50 GB+ free SSD.
Ubuntu 22.04/24.04 or Windows 10/11. The `sim` install downloads roughly 20 GB.

## Test on Linux

Run these in order; each step depends on the one before.

```bash
# 1. ROS side (also fine on a laptop without a GPU)
pixi run build                                # clones Unitree msgs into external/, colcon build
pixi run ros-check --no-sim                   # Jazzy, MAVROS, sick_scan_xd, Nav2 present

# 2. Isaac Sim
pixi install -e sim
pixi run -e sim isaac-configure               # NVIDIA's EULA prompt; a person must accept it
pixi run -e sim sim-check                     # headless self-test, prints a PASS/FAIL table

# 3. Isaac Sim -> ROS 2 across environments (two terminals)
pixi run -e sim sim-check --ros-seconds 60    # terminal A: keeps publishing for 60 s
pixi run ros-check                            # terminal B: must receive /clock, scan, points

# 4. Drone: Pegasus + PX4 SITL + MAVROS
pixi run -e px4 px4-build                     # clones PX4 v1.14.3 into third_party/, builds SITL
pixi run -e sim sim-drone                     # Pegasus Iris; PX4 is autolaunched
pixi run mavros-sitl                          # second terminal: /mavros/state should show connected

# 5. Go2 locomotion policy
pixi run -e sim go2-train                     # Isaac-Velocity-Rough-Unitree-Go2-v0, headless
pixi run -e sim go2-play                      # plays and exports the policy (ONNX/JIT)
```

What `sim-check` covers: Python and GPU/driver, EULA, Isaac Sim headless startup, the ROS 2
bridge with bundled Jazzy `rclpy`, NVIDIA's asset server, **SICK's picoScan150 RTX lidar**
returning points and publishing `LaserScan` over ROS 2, the Go2 USD loading as an articulation,
CUDA in torch, Isaac Lab / RSL-RL, and Pegasus. Use `--lidar-variant Profile_N` (1–11) to try
the picoScan150 scan profiles.

## Test on Windows

Isaac Sim can't run inside WSL2 (WSL2 has no RTX ray tracing for the RTX lidar or renderer), so
Windows needs a split, the one NVIDIA documents for Isaac Sim 5.1:

| Where | What | How |
| --- | --- | --- |
| WSL2 (Ubuntu 22.04/24.04) | `default` (ROS 2 Jazzy, MAVROS) and `px4` | pixi inside WSL2, exactly as on Linux |
| Native Windows | `sim` (Isaac Sim, Isaac Lab, Pegasus) | pixi for Windows in PowerShell, same `pixi.toml` and lockfile |

1. **WSL2 networking.** DDS discovery between Windows and WSL2 needs mirrored networking (Windows 11 22H2+).
   In `%UserProfile%\.wslconfig`:
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
   Then `wsl --shutdown`. If discovery still fails, allow inbound traffic to WSL in the Hyper-V firewall
   (admin PowerShell: `Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow`).
2. **Same domain on both sides.** Set the same `ROS_DOMAIN_ID` in WSL2 and in PowerShell (`$env:ROS_DOMAIN_ID = 0`).
3. **In PowerShell** (install [pixi for Windows](https://pixi.sh)), from the repo checkout on the Windows filesystem:
   ```powershell
   pixi install -e sim
   pixi run -e sim isaac-configure
   pixi run -e sim sim-check --ros-seconds 60
   ```
   **In WSL2**, while that runs: `pixi run ros-check`.
4. **Drone.** PX4 can't run natively on Windows, so it runs in WSL2 and Pegasus waits for it:
   ```powershell
   pixi run -e sim sim-drone            # PowerShell: Pegasus on TCP 4560, no PX4 autolaunch on Windows
   ```
   ```bash
   pixi run -e px4 px4-build            # WSL2, once
   pixi run -e px4 px4-sitl             # WSL2: PX4 connects to Pegasus
   pixi run mavros-sitl                 # WSL2
   ```
   Without mirrored networking, set `PX4_SIM_HOST_ADDR=<Windows IP>` before `px4-sitl`.

NVIDIA lists only Humble for Isaac Sim 5.1 on Windows, but the Windows wheel ships the same bundled
Jazzy libraries as Linux, and this setup uses them. If the bridge fails to load on Windows, fall back
to the bundled Humble build with `$env:FUELSIGHT_SIM_ROS_DISTRO = "humble"` (Humble and Jazzy
interoperate for standard messages such as `LaserScan`, `PointCloud2` and `Clock`).

## Notes and known gaps

- **Pegasus is installed by a task, not by pixi.** Its `setup.py` needs `ISAACSIM_PATH` and edits
  Isaac Sim's `isaacsim.exp.base.kit`, so `pegasus-install` clones it into `third_party/` and installs it in
  editable mode. `sim-drone` runs it automatically; re-run it after `pixi install` changes the `sim` env.
- **picoScan150 model fidelity.** The model is SICK's (`/Isaac/Sensors/SICK/picoScan150`, profiles 1–11).
  NVIDIA's bundled JSON config for it is single-return (`maxReturns: 1`) with idealized rays, so
  multiple echoes from foliage aren't modelled; check what the chosen profile provides before relying on
  partial returns through vegetation.
- **Go2 policy payload.** The rough Go2 task randomizes added trunk mass over −1 to +3 kg. To train for the
  drone, lidar and mount, shift that range, e.g.
  `pixi run -e sim go2-train env.events.add_base_mass.params.mass_distribution_params=[X,Y]` with the measured payload.
- **The drone is a stand-in.** `sim-drone` flies Pegasus's Iris with the `gazebo-classic_iris` airframe. An X650 model
  (mass, inertia, arm length, motor constants) is still to be built.
- **Not yet simulated:** the Go2 carrying the X650 and launching it (a fixed joint that is released at takeoff).
- **Two pins work around upstream packaging:** `packaging==23.0` (the Windows `isaacsim-core` 5.1 wheel pins it;
  Isaac Lab 2.3 needs `<24`), and torch/torchvision/torchaudio all from the CUDA 12.8 index so their CUDA builds match.
- `third_party/`, `external/`, `build/`, `install/` and `log/` are git-ignored. Put this repo's own ROS packages in `src/`.
