# fuelsight_picoscan

The SICK picoScan150 (PICS150-01000 Pro-1) for FuelSight. The driver is `sick_scan_xd`; this package holds its
config and launch, plus a xacro macro for the sensor. The data sheet numbers and the sim comparison are in
[docs/picoScan/README.md](../../docs/picoScan/README.md).

| File | What |
| --- | --- |
| `config/picoscan150.launch` | Copy of `sick_scan_xd`'s `sick_picoscan.launch` (its header lists the changes). |
| `launch/picoscan.launch.py` | Runs `sick_generic_caller` on that config. |
| `urdf/picoscan150.urdf.xacro` | Macro `picoscan150(parent, *origin)`: frame `picoscan150` at the emitter, housing box, 0.22 kg. |
| `urdf/test_picoscan150.urdf.xacro` | Renders the macro alone: `xacro ... \| check_urdf /dev/stdin`. |

## Same topics and frame as the sim

| | Sim (`tools/live/drone.py --full-scan`) | Real (this package) |
| --- | --- | --- |
| PointCloud2 | `/fuelsight/drone/points`, full scan | `/fuelsight/drone/points` (`cloud_unstructured_fullframe`) |
| LaserScan | `/fuelsight/drone/scan` (angles wrong in sim) | `/fuelsight/drone/scan` (full frame) |
| Frame | `picoscan150` | `picoscan150` (all clouds and the LaserScan) |
| `drone/base_link → picoscan150` | published by the sim scene | from the X650 URDF (not written yet); the driver's TF is off |

## Real sensor: launch arguments (UNTESTED until run on the sensor)

```bash
ros2 launch fuelsight_picoscan picoscan.launch.py hostname:=192.168.0.1 udp_receiver_ip:=<this PC's IP>
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `hostname` | `192.168.0.1` | Sensor IP (SOPAS TCP port 2111). |
| `udp_receiver_ip` | `""` | This PC's IP on the sensor network; the sensor sends scan data there (UDP 2115). |
| `performanceprofilenumber` | `-1` | Performance profile to set at startup; `-1` keeps the sensor's setting. |

Checked without a sensor (2026-12-24): the driver loads the config with frame `picoscan150`, one cloud on
`/fuelsight/drone/points`, `tf_publish_rate` 0, and uses the `hostname` override. With nothing at that address it
logs `Failed to open TCP connection`, as expected.
