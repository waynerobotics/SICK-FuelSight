# fuelsight_bringup

Launch, rviz and config only, with no nodes. It never starts Isaac Sim; that runs in its own terminal from the `sim`
pixi env.

```bash
# sim: start the scene first (sim terminal), then in the ROS terminal:
pixi run -e sim sim-live tools/live/drone.py --full-scan
ros2 launch fuelsight_bringup bringup.launch.py mode:=sim [rviz:=true] [mapping:=true]

# real (UNTESTED):
ros2 launch fuelsight_bringup bringup.launch.py mode:=real hostname:=<sensor IP> udp_receiver_ip:=<PC IP>
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `mode` | `sim` | `sim`: no drivers, `use_sim_time` on. `real`: starts the picoScan150 driver (`fuelsight_picoscan`). |
| `rviz` | `true` | rviz2 with `rviz/fuelsight.rviz` (fixed frame `drone/odom`: TF, points, octomap cells). |
| `mapping` | `true` | `fuelsight_mapping` (octomap_server). |
| `hostname`, `udp_receiver_ip` | `192.168.0.1`, `""` | `mode:=real` only: passed to `fuelsight_picoscan`. |

`mode:=real` doesn't launch the drone's pose source (PX4/MAVROS, `drone/odom → drone/base_link`) or the mount TF
(X650 URDF) yet. Until those exist, the map can't be built from the real sensor.
