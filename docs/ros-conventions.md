# ROS 2 conventions

How we write the packages in `src/`. The base is the
[Henki ROS 2 best practices](https://github.com/henki-robotics/henki_ros2_best_practices/blob/main/henki_ros2_best_practices.md);
read it once. This page holds what we do differently and what is specific to this repo. Where they disagree, this page wins.

## Where we differ from Henki

| Topic | Henki | FuelSight |
| --- | --- | --- |
| Launch files | XML preferred | **Python**, in the layout below |

## Launch files

Define everything first, then list it. Someone who opens the file can read the `return` at the bottom to see what gets
launched, and look further up only for the details.

```python
def generate_launch_description():
    # Files
    octomap_config = os.path.join(get_package_share_directory("fuelsight_mapping"), "config", "octomap.yaml")

    # Arguments
    points_arg = DeclareLaunchArgument(
        "points", default_value="/fuelsight/drone/points", description="PointCloud2 input.")

    # Nodes
    octomap_node = Node(
        package="octomap_server",
        executable="octomap_server_node",
        name="octomap_server",
        parameters=[octomap_config],
        remappings=[("cloud_in", LaunchConfiguration("points"))],
    )

    return LaunchDescription([
        points_arg,
        octomap_node,
    ])
```

- **The returned list holds names only.** No `Node(...)`, `DeclareLaunchArgument(...)`, loops or list arithmetic in it.
- **Order:** files, arguments, included launch files, nodes. The returned list has the arguments first.
- **Names:** `<name>_arg`, `<name>_launch` (an included launch file), `<name>_node`.
- **Write each argument and node out**, even if two look alike. Don't generate them in a loop.
- **Parameters** go in `config/*.yaml`. The launch file sets only values that are known at launch: launch arguments,
  `use_sim_time`, the URDF.
- **The docstring** says what the file starts and gives a command to copy.
- `display.launch.py` is only for showing one robot's URDF. Give other launch files a different name.

[mapping.launch.py](../src/fuelsight_mapping/launch/mapping.launch.py) is the smallest complete example.

## Packages

```
src/fuelsight_<thing>/
  README.md        what it does, how to run it, its launch arguments (and topics and parameters, for nodes)
  package.xml      every package the code or a launch file uses
  launch/          *.launch.py
  config/          *.yaml, the default parameters
  urdf/            robot and sensor descriptions
```

Isaac Sim scenes aren't ROS packages. They live in `tools/` (see [architecture.md](architecture.md)).

## Names

| What | Pattern | Example |
| --- | --- | --- |
| Topic | `/fuelsight/<robot>/<name>` | `/fuelsight/drone/points` |
| Frame | `<robot>/<frame>` | `drone/base_link` |
| Lidar frame | always `picoscan150` | |

The Unitree Go2 has two names in the repo. Its topics and sim scripts say `go2` (`/fuelsight/go2/odom`,
`tools/fuelsight_go2.py`), while its frames and ROS package say `dog` (`dog/base_link`, `fuelsight_dog`). The package name
differs from the sim module's on purpose, so that Python can't import one in place of the other. Don't name a package
after a module in `tools/`. `fuelsight_drone` already breaks this rule, so it must not install a Python module.

A simulator publishes the same topics, message types and frames as the hardware, so the code in `src/` doesn't need to
know which one is running. The table is in [architecture.md](architecture.md#sim--real-seam).
