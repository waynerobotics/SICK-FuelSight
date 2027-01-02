# Close the current sim-live scene and leave Isaac Sim on an empty stage.
#
#   pixi run -e sim sim-live tools/live/stop.py
import importlib

import fuelsight_sim
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils

importlib.reload(fuelsight_sim).reload_all()
from fuelsight_sim.scene import close_scene  # noqa: E402

_closed = close_scene(globals())
print(f"[sim-live] closed {_closed}" if _closed else "[sim-live] no scene was running")
app_utils.stop()
await stage_utils.create_new_stage_async()  # noqa: F704
await app_utils.update_app_async(steps=2)  # noqa: F704
print("[sim-live] empty stage")
