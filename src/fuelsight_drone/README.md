# fuelsight_drone

A simplified Holybro X650: `urdf/x650_description.urdf`, made of boxes and cylinders (no mesh files).

```bash
ros2 launch fuelsight_drone display.launch.py   # model only, for checking the URDF
```

In Foxglove, connect to `ws://localhost:8765`, add a 3D panel and set the display frame to `drone/base_link`. The front
propellers are orange. From a laptop, first run `ssh -L 8765:localhost:8765 <lab PC>`. Don't run it next to
`fuelsight_dog`'s launch: both publish `/robot_description`.

| Argument | Default | Meaning |
| --- | --- | --- |
| `foxglove_address` | `127.0.0.1` | Address the bridge listens on. `0.0.0.0` opens it to the network; clients can publish topics. |
| `foxglove_port` | `8765` | Port the bridge listens on. |

Dimensions come from Holybro's X650 docs and STEP file; the URDF marks the source of each one. Not in the URDF until
measured, `TODO(x650)`: mass, centre of mass and inertia, and the picoScan150 mount pose.
