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


def _enable_ros_extensions(distro):
    """Enable the ROS extensions; return True if any of them was not enabled before."""
    import carb
    import isaacsim.core.experimental.utils.app as app_utils

    newly_enabled = False
    for name in ROS_EXTENSIONS:
        if app_utils.is_extension_enabled(name):
            continue
        newly_enabled = True
        carb.settings.get_settings().set_string(ROS_DISTRO_SETTING, distro)  # read at ros2.core startup
        if not app_utils.enable_extension(name) or not app_utils.is_extension_enabled(name):
            raise RuntimeError(f"could not enable {name}; search the Kit log for '{name}' "
                               "(dependency resolution or 'ROS2 Bridge startup failed')")
    return newly_enabled


def _import_rclpy(distro):
    """Import the bundled rclpy that isaacsim.ros2.core put on sys.path."""
    import isaacsim.core.experimental.utils.app as app_utils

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


def enable_ros(distro="jazzy"):
    """Enable Isaac Sim's ROS 2 core + OmniGraph nodes and return the bundled rclpy module.

    For standalone scripts that own the app loop. Inside a running app (sim-live) use
    `await enable_ros_async()`. Raises RuntimeError naming the extension that failed.
    """
    import isaacsim.core.experimental.utils.app as app_utils

    if _enable_ros_extensions(distro):
        app_utils.update_app(steps=5)
    return _import_rclpy(distro)


async def enable_ros_async(distro="jazzy"):
    """Like enable_ros, for code running inside the Kit event loop (sim-live scripts)."""
    import isaacsim.core.experimental.utils.app as app_utils

    if _enable_ros_extensions(distro):
        await app_utils.update_app_async(steps=5)
    return _import_rclpy(distro)


class RosNode:
    """An rclpy node in its own rclpy context, spun on every Kit app update.

    Its own context keeps it independent of other rclpy users in the same app, so a sim-live
    script can be torn down and re-run without touching them.
    """

    def __init__(self, rclpy, name):
        import carb.eventdispatcher
        import omni.kit.app
        from rclpy.executors import SingleThreadedExecutor

        self._rclpy = rclpy
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node(name, context=self.context)
        self._executor = SingleThreadedExecutor(context=self.context)
        self._executor.add_node(self.node)
        self._update_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=lambda _event: self._executor.spin_once(timeout_sec=0.0),
            observer_name=f"fuelsight.{name}.spin",
        )

    def close(self):
        self._update_sub = None
        if self.context is None:
            return
        self._executor.shutdown(timeout_sec=0.0)
        self.node.destroy_node()
        self._rclpy.shutdown(context=self.context)
        self.context = None
