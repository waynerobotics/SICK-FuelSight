"""Shared Kit helpers for the FuelSight sim scripts (import only after Kit has started)."""

import os
import sys

ROS_DISTRO_SETTING = "/exts/isaacsim.ros2.bridge/ros_distro"
# Only the headless-safe ROS extensions. `isaacsim.ros2.bridge` is a meta extension that also
# pulls in isaacsim.ros2.ui / isaacsim.ros2.examples (GUI windows, menus), which may not resolve
# in a headless Python app; when they don't, nothing gets enabled and rclpy is missing.
ROS_EXTENSIONS = ("isaacsim.ros2.core", "isaacsim.ros2.nodes")


def kit_ros_args():
    """Kit args that pin the bridge to its bundled Jazzy build (FUELSIGHT_KIT_ROS in pixi.toml)."""
    return os.environ.get("FUELSIGHT_KIT_ROS", f"--{ROS_DISTRO_SETTING}=jazzy").split()


def enable_ros(distro="jazzy"):
    """Enable Isaac Sim's ROS 2 core + OmniGraph nodes and return the bundled rclpy module.

    Raises RuntimeError naming the extension that failed, so callers can report it.
    """
    import carb
    import isaacsim.core.experimental.utils.app as app_utils

    carb.settings.get_settings().set_string(ROS_DISTRO_SETTING, distro)  # read at ros2.core startup
    for name in ROS_EXTENSIONS:
        if not app_utils.enable_extension(name) or not app_utils.is_extension_enabled(name):
            raise RuntimeError(f"could not enable {name}; search the Kit log for '{name}' "
                               "(dependency resolution or 'ROS2 Bridge startup failed')")
    app_utils.update_app(steps=5)
    # ros2.core adds its extension folder to sys.path and loads `<distro>.rclpy`, which makes
    # `import rclpy` work. Fall back to importing that bundled package directly.
    try:
        import rclpy
    except ImportError:
        core_path = app_utils.get_extension_path("isaacsim.ros2.core")
        distro_rclpy = os.path.join(core_path, distro, "rclpy")
        if os.path.isdir(distro_rclpy) and distro_rclpy not in sys.path:
            sys.path.append(distro_rclpy)
        try:
            import rclpy
        except ImportError as exc:
            raise RuntimeError(f"isaacsim.ros2.core is enabled but rclpy is not importable ({exc}); "
                               f"ROS_DISTRO={os.environ.get('ROS_DISTRO')}, looked in {distro_rclpy}. "
                               "Search the Kit log for 'ROS2 Bridge startup failed'") from exc
    return rclpy
