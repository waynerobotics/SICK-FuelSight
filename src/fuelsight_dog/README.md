# fuelsight_dog

Shows the Go2 in Foxglove and rviz: `/robot_description` and per-link TF under `dog/`. The launch file adds the
`dog/` names and the `dog/base_link` root to Unitree's URDF.

```bash
source install/setup.bash
ros2 launch fuelsight_dog description.launch.py use_sim_time:=true foxglove:=true  # with the Go2 sim scene running
ros2 launch fuelsight_dog description.launch.py preview:=true foxglove:=true       # model only, standing pose
```

In Foxglove: open a connection to `ws://localhost:8765` and add a 3D panel. Set the display frame to `world` with the sim,
or `dog/base_link` in preview. If the model isn't shown, turn on `/robot_description` under Topics, or add a URDF custom
layer with source Topic `/robot_description`. Leave the frame prefix empty.

The bridge listens on 127.0.0.1 because its clients can publish topics, including `cmd_vel`. From a laptop, forward the
port (`ssh -L 8765:localhost:8765 <lab PC>`). `foxglove_address:=0.0.0.0` opens it to the network.

Don't use `preview:=true` with a sim or robot: both would publish `/fuelsight/go2/joint_states`.

## Unitree files

`urdf/go2_description.urdf` and `dae/` come from <https://github.com/unitreerobotics/unitree_ros>,
`robots/go2_description`, commit `be7cab11443e37044c0b548a1073b0012f411133` (BSD-3-Clause, `LICENSE.unitree`). The only
edit is the mesh paths: `package://go2_description/` became `package://fuelsight_dog/`. Make other changes in the launch
file, so the URDF stays easy to update. Upstream's `meshes/` is identical to `dae/` and was left out.
