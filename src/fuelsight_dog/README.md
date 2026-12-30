# fuelsight_dog

Shows the Go2 in Foxglove and rviz: `/robot_description` and per-link TF under `dog/`. The launch file adds the
`dog/` names and the `dog/base_link` root to Unitree's URDF.

```bash
ros2 launch fuelsight_dog display.launch.py                     # model only, standing pose
ros2 launch fuelsight_dog display.launch.py use_sim_time:=true  # with the Go2 sim scene running
```

In Foxglove: open a connection to `ws://localhost:8765` and add a 3D panel. Set the display frame to `world` with the sim,
or `dog/base_link` without it. If the model isn't shown, turn on `/robot_description` under Topics, or add a URDF custom
layer with source Topic `/robot_description`. Leave the frame prefix empty.

The bridge listens on 127.0.0.1 because its clients can publish topics, including `cmd_vel`. From a laptop, forward the
port (`ssh -L 8765:localhost:8765 <lab PC>`). `foxglove_address:=0.0.0.0` opens it to the network.

| Argument | Default | Meaning |
| --- | --- | --- |
| `use_sim_time` | `false` | `true` with the Go2 sim scene (`/clock`). |
| `preview` | opposite of `use_sim_time` | Publish the fixed pose from `config/standing_pose.yaml`. |
| `foxglove` | `true` | Start `foxglove_bridge`. |
| `foxglove_address` | `127.0.0.1` | Address the bridge listens on. |
| `foxglove_port` | `8765` | Port the bridge listens on. |

The standing pose (`preview`) turns off with `use_sim_time:=true`. With a real Go2, pass `preview:=false`, or both would
publish `/fuelsight/go2/joint_states`. `foxglove:=false` leaves the bridge out.

## Unitree files

`urdf/go2_description.urdf` and `dae/` come from <https://github.com/unitreerobotics/unitree_ros>,
`robots/go2_description`, commit `be7cab11443e37044c0b548a1073b0012f411133` (BSD-3-Clause, `LICENSE.unitree`). The only
edit is the mesh paths: `package://go2_description/` became `package://fuelsight_dog/`. Make other changes in the launch
file, so the URDF stays easy to update. Upstream's `meshes/` is identical to `dae/` and was left out.
