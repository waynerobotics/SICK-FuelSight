# SICK-FuelSight
A repo for the 2026-2027 SICK 10K Challenge, containing code for a Aerial-Terresterial Fuel Ladder Mapping Platform

Architecture and roadmap are in [docs/](docs/README.md).

## New here?

This works on any Linux machine with [pixi](https://pixi.sh). You don't need a GPU, a robot or Isaac Sim.

```bash
pixi run build                                  # installs ROS 2 Jazzy and builds the packages (slow the first time)
pixi run ros-check --no-sim                     # checks the ROS environment
pixi shell                                      # a shell with ROS 2 in it
source install/setup.bash
ros2 launch fuelsight_dog display.launch.py     # shows the Go2: open ws://localhost:8765 in Foxglove
```

| Folder | What is in it |
| --- | --- |
| `src/` | ROS 2 packages. Each one has a README. Start with `fuelsight_bringup`. |
| `tools/` | Isaac Sim scenes and check scripts (these need the lab PC's GPU) |
| `docs/` | How it all fits together, and what's next |

Then read [docs/architecture.md](docs/architecture.md) for the big picture, [docs/roadmap.md](docs/roadmap.md) for what's
next, and [CONTRIBUTING.md](CONTRIBUTING.md) before your first change.

## Platforms

| Robot | Role | Interface to ROS 2 |
| --- | --- | --- |
| Unitree Go2 X | Ground (terrestrial) mapping | Native CycloneDDS topics (`unitree_go`, `unitree_api` messages) |
| Holybro X650 (PX4) | Aerial mapping | MAVROS (MAVLink) |
| SICK picoScan150 | LiDAR | `sick_scan_xd` (real), SICK's RTX lidar model in Isaac Sim (sim) |

## Environment

The workspace is managed with [pixi](https://pixi.sh). One lockfile pins two isolated environments:

| Environment | Contents | Runs on |
| --- | --- | --- |
| `default` | ROS 2 **Jazzy** (RoboStack, Python 3.12): MAVROS, `sick_scan_xd`, Nav2, SLAM Toolbox, PCL, OctoMap, Gazebo Harmonic | Linux x86_64/aarch64 |
| `sim` | **Isaac Sim 6.2.0**, **Isaac Lab 3.0.0**, torch 2.11.0 + CUDA 12.8 (Python 3.12) | Linux x86_64, NVIDIA RTX GPU |

The environments share no libraries. Run them in **separate terminals** with the **same
`ROS_DOMAIN_ID`**. Isaac Sim's ROS 2 bridge loads its own bundled Jazzy libraries (Fast DDS) and
reaches `default` (CycloneDDS) over DDS. The `sim` environment never sources ROS: its activation
script clears `ROS_DISTRO` and any sourced `/opt/ros` paths, so the bridge configures its bundled
libraries itself. The distro is pinned to `jazzy` with a Kit setting (`FUELSIGHT_KIT_ROS`).

### Why these versions

- **Isaac Sim 6.2.0 + Isaac Lab 3.0.0**: the lab PC (RTX 5080, driver 595.112.13) crashes on Isaac Sim 5.1,
  and its driver can't be changed. Driver 595 is fine for Isaac Sim 6.x.
- **torch 2.11.0 / CUDA 12.8**: Isaac Lab 3.0's pins. The CUDA 12.8 build covers RTX 50-series.
- **ROS 2 Jazzy**: LTS; its CycloneDDS 0.10.x is the version the Go2 runs. Isaac Sim 6.2 bundles a
  Python 3.12 Jazzy `rclpy` for the bridge.
- **PX4 SITL is dormant.** Pegasus doesn't support Isaac Sim 6, so the `px4` environment was removed on
  this setup. The drone sim takes setpoints on a ROS topic instead, so a PX4 bridge can be added
  later without changing the sensor side. The real X650 still uses MAVROS from `default`.

## Lab PC

Ubuntu 24.04, RTX 5080 16 GB, NVIDIA driver 595.112.13.

- **Don't change the driver.** It's fixed on that machine, and 6.2 runs on it.
- **Never run the Isaac Sim 5.1 setup (the `isaac-5.1` tag) there.** It crashes on this GPU and driver.
- 16 GB of VRAM is enough for one sim at a time. Don't run `sim-check`, `sim-drone` and `sim-go2` together.

NVIDIA's general Isaac Sim 6 requirements: an RTX GPU with RT cores, driver 580+, 32 GB RAM (64 GB
recommended) and 50 GB+ free SSD. The `sim` install downloads roughly 20 GB.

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

# 3. Isaac Sim -> ROS 2 across environments (two terminals, same ROS_DOMAIN_ID)
pixi run -e sim sim-check --ros-seconds 60    # terminal A: keeps publishing for 60 s
pixi run ros-check                            # terminal B: must receive /clock, scan, points

# 4. Remote viewing (lab PC): headless Isaac Sim with WebRTC livestream
pixi run -e sim isaac-stream       # advertises the Tailscale address, or the only IPv4 address
FUELSIGHT_STREAM_IP=<lab PC IP> pixi run -e sim isaac-stream   # any other address clients use
#    then connect with NVIDIA's "Isaac Sim WebRTC Streaming Client" (ports 49100/tcp, 47998/udp)

# 5. Drone: X650-like Multirotor with a vertical picoScan150
pixi run -e sim sim-drone                     # add --headless on the lab PC
#    terminal B: ros2 topic echo /fuelsight/drone/scan --once
#    ros2 topic pub --once /fuelsight/drone/setpoint geometry_msgs/msg/PoseStamped \
#      "{header: {frame_id: drone/odom}, pose: {position: {x: 3.0, y: 0.0, z: 2.0}}}"

# 6. Go2 on NVIDIA's bundled policy
pixi run -e sim sim-go2                       # add --headless on the lab PC
#    terminal B: ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/fuelsight/go2/cmd_vel

# 7. ROS packages against the live drone (ROS terminal, after `pixi run build`)
source install/setup.bash
ros2 launch fuelsight_bringup bringup.launch.py mode:=sim   # octomap + rviz; mode:=real is untested

# 8. Go2 locomotion training
pixi run -e sim go2-train                     # Isaac-Velocity-Rough-UnitreeGo2, headless
pixi run -e sim go2-play                      # plays and exports the policy (ONNX/JIT)
```

What `sim-check` covers: Python and GPU/driver, EULA, a clean ROS environment, headless Isaac Sim
startup, the ROS 2 bridge with bundled Jazzy `rclpy`, NVIDIA's asset server, and **SICK's picoScan150
RTX lidar** returning points and publishing `LaserScan` over ROS 2 (frame `picoscan150`). It also checks
that the Go2 USD loads as an articulation, that NVIDIA's bundled Go2 policy loads and steps, CUDA in torch,
Isaac Lab / RSL-RL, and the `isaaclab_contrib` Multirotor. Options:

- `--lidar-product picoScan150Pro|picoScan150Prime|picoScan150Core|picoScan120`
- `--lidar-profile Profile01_15Hz_0p5deg` … `Profile11_15Hz_1p0deg` (Core has only 02, 05 and 11)

## Sim topics

| Script | Publishes | Subscribes |
| --- | --- | --- |
| `sim-check` | `/clock`, `/fuelsight/check/scan`, `/fuelsight/check/points` | none |
| `sim-drone` | `/clock`, `/fuelsight/drone/{odom,scan,points}`, `/tf`, `/tf_static` (`drone/odom → drone/base_link → picoscan150`) | `/fuelsight/drone/setpoint` (PoseStamped), `/fuelsight/drone/yaw_rate` (Float32) |
| `sim-go2` | `/clock`, `/fuelsight/go2/{odom,joint_states}`, `/tf` (`world → dog/odom → dog/base_link`) | `/fuelsight/go2/cmd_vel` (Twist) |

## Notes and known gaps

- **In Isaac Sim, the lidar is SICK's picoScan150 RTX model only**: the `Product` variants of SICK's `picoScan100` asset,
  created with Isaac Sim's experimental RTX lidar API. The default is picoScan150Pro. Don't substitute
  ray-cast lidars in Isaac Sim. A generic lidar is fine in Gazebo, for developing the pipeline only. NVIDIA's model has idealized rays, so check what the chosen profile models before
  relying on partial returns through vegetation.
- **The drone is an X650 stand-in.** `sim-drone` flies NVIDIA's ARL-Robot-1 quadrotor USD with the Lee position
  controller from `isaaclab_contrib`. The X650's mass, arm length and thrust curve are `TODO(x650)` in
  `tools/fuelsight_sim/drone.py`'s `X650_SPEC` (estimates are fine until they're measured). The lidar mount is an
  estimate there and in `fuelsight_drone`'s URDF: the lidar is mounted on the front with its scan plane vertical and along the flight direction. `yaw_rate` spins it in place, which
  sweeps the plane around the vertical axis into a 3D cloud.
- **Go2 payload.** `sim-go2 --payload-mass <kg>` adds a box on the trunk for the mount, drone and lidar. The
  bundled policy wasn't trained with it, so retrain with `go2-train` after changing the task's base-mass
  randomization to cover the measured payload.
- **Not yet simulated:** the Go2 carrying the X650 and launching it (a fixed joint released at takeoff), and
  PX4 in the loop.
- **Pins that work around upstream packaging:**
  - `urllib3>=2.8` overrides isaacsim-kernel 6.2's `==2.7.0` (Isaac Lab 3.0 needs it).
  - `setuptools<82` is required by torch 2.11.
  - torch, torchvision and torchaudio all come from the CUDA 12.8 index so their builds match.
- Isaac Sim 6.2 has no Windows setup here. Windows (`win-64`) was dropped in the 6.2 setup (the `isaac-5.1` tag still has it).
- `third_party/`, `external/`, `build/`, `install/` and `log/` are git-ignored. Put this repo's own ROS packages in `src/`.
