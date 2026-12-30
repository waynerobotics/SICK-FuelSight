# fuelsight_mapping

Builds a 3D map from the picoScan150's PointCloud2, using TF. **Skeleton:** for now it is `octomap_server` configured
for the drone (`config/octomap.yaml`). The ladder-fuel metrics come later, in this package.

```bash
ros2 launch fuelsight_mapping mapping.launch.py [points:=/fuelsight/drone/points] [use_sim_time:=true]
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `points` | `/fuelsight/drone/points` | PointCloud2 input topic. |
| `use_sim_time` | `false` | `true` against a simulator (`/clock`). |

- Input: PointCloud2 (`points`, frame `picoscan150`). Fixed frame: `drone/odom` (`map` once localization runs).
- It needs TF `drone/odom → drone/base_link → picoscan150`.
- Output: octomap_server's topics (`/occupied_cells_vis_array`, `/octomap_point_cloud_centers`, `/octomap_binary`, ...).
- It doesn't use LaserScan: in sim, Isaac's LaserScan angles are wrong (docs/picoScan/README.md).
- The picoScan150 is a 2D scanner and the drone's only lidar. The map fills in only where the drone's motion sweeps
  the scan plane.
- Sim limits that show in the map: nothing returns at 3 m or closer, and plain surfaces return only out to ~15 m
  (roadmap issue 1 and the bench follow-ups).
