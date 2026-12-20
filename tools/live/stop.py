# Close the current sim-live scene and leave Isaac Sim on an empty stage.
#
#   pixi run -e sim sim-live tools/live/stop.py
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils

_previous = globals().pop("FUELSIGHT_SCENE", None)
if _previous is not None:
    _previous.close()
    print(f"[sim-live] closed {type(_previous).__name__}")
else:
    print("[sim-live] no scene was running")
app_utils.stop()
await stage_utils.create_new_stage_async()  # noqa: F704
await app_utils.update_app_async(steps=2)  # noqa: F704
print("[sim-live] empty stage")
