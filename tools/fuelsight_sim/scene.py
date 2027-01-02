"""What every FuelSight scene shares: a new stage with physics, closing, and replacing the sim-live scene.

A scene is a class with `async build()` and `close()`. `build()` starts from `await new_stage(dt)`, and
`close()` is `Scene.close()` plus whatever the scene owns besides callbacks and its ROS node.

sim-live scripts keep the running scene in the global FUELSIGHT_SCENE (the namespace persists between
scripts), so the next script can close it: `FUELSIGHT_SCENE = await replace_scene(globals(), scene)`.
"""

RENDER_DT = 0.02  # 50 Hz rendering in every scene
NVIDIA_ASSETS_HINT = "NVIDIA asset server unreachable; {what} is streamed from it"


async def new_stage(physics_dt, render_dt=RENDER_DT):
    """Stop the sim and open an empty stage with GPU physics at `physics_dt` [s]."""
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationManager

    app_utils.stop()
    await stage_utils.create_new_stage_async()
    await app_utils.update_app_async(steps=2)
    SimulationManager.set_backend("torch")
    SimulationManager.set_physics_sim_device("cuda")
    SimulationManager.setup_simulation(dt=physics_dt, device="cuda")
    RenderingManager.set_dt(render_dt)


def assets_root(what):
    """NVIDIA's asset server root; raises if it's unreachable. `what` says what the scene streams from it."""
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if root is None:
        raise RuntimeError(NVIDIA_ASSETS_HINT.format(what=what))
    return root


class Scene:
    """Base class: holds physics callbacks and a RosNode, and releases both in close()."""

    def __init__(self, args):
        self.args = args
        self.ros = None
        self._callback_ids = []

    def register_physics(self, *callbacks):
        """Register (function, SimulationEvent) pairs; close() deregisters them."""
        from isaacsim.core.simulation_manager import SimulationManager

        for function, event in callbacks:
            self._callback_ids.append(SimulationManager.register_callback(function, event))

    def close(self):
        """Stop the sim and release callbacks and the ROS node. The stage is kept."""
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.simulation_manager import SimulationManager

        app_utils.stop()
        for uid in self._callback_ids:
            SimulationManager.deregister_callback(uid)
        self._callback_ids = []
        if self.ros is not None:
            self.ros.close()
            self.ros = None


def close_scene(namespace):
    """Close the scene kept in namespace["FUELSIGHT_SCENE"], if any. Returns its class name or None."""
    previous = namespace.pop("FUELSIGHT_SCENE", None)
    if previous is None:
        return None
    previous.close()
    return type(previous).__name__


async def replace_scene(namespace, scene):
    """Close the running sim-live scene, build `scene` and return it (the caller stores it as FUELSIGHT_SCENE).

    If the build fails, the half-built scene is closed and the error re-raised, so no callbacks are left behind.
    """
    closed = close_scene(namespace)
    if closed:
        print(f"[sim-live] closed previous scene {closed}", flush=True)
    try:
        await scene.build()
    except BaseException:
        scene.close()
        raise
    return scene
