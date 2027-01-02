"""SICK's RTX picoScan150 in Isaac Sim: it returns points from a wall, in frame picoscan150.

The near-range test pins down roadmap issue 1 (no returns closer than ~3.5 m). It is expected to fail
(strict xfail): the day the cutoff is fixed it passes, pytest reports XPASS as a failure, and the marker
has to go, together with the roadmap entry.
"""

import math

import numpy as np
import pytest
from helpers import cloud_xyz, collect

TOPIC = "/fuelsight/test/points"
HEIGHT = 1.0  # emitter height [m]; the floor is below the scan plane, so only the wall returns


def build_wall_bench(sim_app, wall_distance):
    """A new stage with the picoScan150 (scan plane level) facing a 2 m x 2 m wall at `wall_distance` m."""

    async def build():
        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.experimental.objects import Cube, DomeLight

        from fuelsight_sim.lidar import add_picoscan
        from fuelsight_sim.scene import assets_root, new_stage

        assets_root("SICK's picoScan150 asset")
        await new_stage(0.01)
        DomeLight("/World/DomeLight").set_intensities(1000.0)
        Cube("/World/Wall", sizes=1.0, translations=[[wall_distance + 0.05, 0.0, HEIGHT]], scales=[[0.1, 2.0, 2.0]],
             colors=[[0.7, 0.7, 0.7]])
        add_picoscan("/World/picoScan150", translation=(0.0, 0.0, HEIGHT), graph_path="/Graph/TestLidar",
                     points_topic=TOPIC)
        app_utils.play()

    sim_app.run_coroutine(build())


def wall_hits(messages, wall_distance):
    """Points (in the sensor frame) within 10 cm of the wall's front face, straight ahead (+/-20 deg)."""
    hits = []
    for msg in messages:
        p = cloud_xyz(msg)
        az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
        rng = np.linalg.norm(p, axis=1)
        hits.append(p[(np.abs(az) < 20.0) & (np.abs(p[:, 0] - wall_distance) < 0.1) & (rng > 1e-6)])
    return np.concatenate(hits) if hits else np.zeros((0, 3))


def test_wall_at_5m_returns_points(sim_app, ros):
    from sensor_msgs.msg import PointCloud2

    from fuelsight_sim.lidar import LIDAR_FRAME

    build_wall_bench(sim_app, 5.0)
    messages = collect(sim_app, ros, PointCloud2, TOPIC, count=3, max_updates=600)
    assert messages, f"no PointCloud2 on {TOPIC} after 600 app updates"
    assert {m.header.frame_id for m in messages} == {LIDAR_FRAME}
    hits = wall_hits(messages, 5.0)
    assert len(hits) > 10, f"only {len(hits)} returns from the 5 m wall"
    # Range error: the data sheet's systematic error is 20 mm typ.; allow for the RTX model and the wall edge.
    assert float(np.median(hits[:, 0])) == pytest.approx(5.0, abs=0.05)
    # The wall is 2 m wide: at 5 m that's +/-11.3 deg. Nothing should come from outside it.
    az = np.degrees(np.arctan2(hits[:, 1], hits[:, 0]))
    assert np.all(np.abs(az) <= math.degrees(math.atan2(1.0, 5.0)) + 1.0)


@pytest.mark.xfail(strict=True, raises=AssertionError,
                   reason="roadmap issue 1: the RTX picoScan150 drops returns closer than ~3.5 m")
def test_wall_at_1m_returns_points(sim_app, ros):
    from sensor_msgs.msg import PointCloud2

    build_wall_bench(sim_app, 1.0)
    # Empty scans aren't published (roadmap issue 4), so "no messages" counts as "not seen".
    messages = collect(sim_app, ros, PointCloud2, TOPIC, count=3, max_updates=600)
    assert len(wall_hits(messages, 1.0)) > 10, "the 1 m wall isn't seen (near-range cutoff)"
