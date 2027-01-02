"""The picoScan150 front mount (#19): it doesn't scan the X650 itself, and sim and URDF agree on it.

The X650 numbers come from fuelsight_drone's URDF (Holybro's drawing and CAD), so these tests follow it when the
geometry is updated.
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from fuelsight_sim.drone import MOUNTS, X650_SPEC, lidar_mount
from fuelsight_sim.lidar import LIDAR_FRAME, PICS150_PRO1
from geometry import body_to_sensor, quat_from_rpy

ROOT = Path(__file__).resolve().parents[2]
XACRO = ROOT / "src" / "fuelsight_drone" / "urdf" / "x650.urdf.xacro"
HALF_FOV = PICS150_PRO1["aperture_deg"] / 2.0  # the scan covers |azimuth| <= 138 deg; the rest is the blind wedge
HOUSING_HALF_WIDTH = PICS150_PRO1["size_mm"][0] / 2000.0


def floats(text):
    return [float(v) for v in text.split()]


def base_link_visuals():
    """(geometry element, origin xyz) for every visual of drone/base_link in the URDF."""
    robot = ET.parse(XACRO).getroot()
    (base,) = [link for link in robot.findall("link") if link.get("name") == "drone/base_link"]
    out = []
    for visual in base.findall("visual"):
        origin = visual.find("origin")
        out.append((visual.find("geometry")[0], floats(origin.get("xyz")) if origin is not None else [0, 0, 0]))
    return out


def in_scan_plane_corners():
    """x-z corners (at y = 0) of the frame parts the scan plane can reach: boxes and rails within a housing width."""
    corners = []
    for shape, (x, y, z) in base_link_visuals():
        if shape.tag == "box":
            sx, sy, sz = floats(shape.get("size"))
            if abs(y) - sy / 2 <= HOUSING_HALF_WIDTH:
                corners += [(x + dx * sx / 2, 0.0, z + dz * sz / 2) for dx in (-1, 1) for dz in (-1, 1)]
        elif shape.tag == "cylinder" and abs(y) <= HOUSING_HALF_WIDTH:
            # Payload rails (horizontal, along x): their ends. Posts and arms sit farther out in y.
            half = float(shape.get("length")) / 2
            corners += [(x - half, 0.0, z), (x + half, 0.0, z)]
    assert corners, "found no frame parts near the scan plane in the URDF"
    return corners


def test_mount_is_set():
    assert lidar_mount() == X650_SPEC["lidar_mount_xyz_m"]
    assert len(lidar_mount()) == 3 and lidar_mount()[0] > 0.0  # on the front


def test_frame_stays_in_the_blind_wedge():
    """Every plate and rail in the vertical scan plane is behind the sensor, inside its 84 deg blind wedge."""
    for corner in in_scan_plane_corners():
        xs, ys, _ = body_to_sensor(corner, lidar_mount(), MOUNTS["vertical"])
        azimuth = math.degrees(math.atan2(ys, xs))
        assert abs(azimuth) > HALF_FOV, f"frame corner {corner} is in the scan at azimuth {azimuth:.1f} deg"


def test_props_stay_out_of_the_scan_plane():
    robot = ET.parse(XACRO).getroot()
    joints = {j.find("child").get("link"): floats(j.find("origin").get("xyz")) for j in robot.findall("joint")
              if j.find("child").get("link").startswith("drone/prop_")}
    assert len(joints) == 4
    for link in robot.findall("link"):
        if link.get("name") in joints:
            radius = float(link.find("visual/geometry/cylinder").get("radius"))
            nearest_y = abs(joints[link.get("name")][1]) - radius
            assert nearest_y > HOUSING_HALF_WIDTH, f"{link.get('name')} reaches y = {nearest_y:.3f} m"


def test_urdf_mount_matches_the_sim():
    """fuelsight_drone's URDF and the sim publish the same drone/base_link -> picoscan150 (needs xacro + build)."""
    xacro = pytest.importorskip("xacro", reason="needs xacro (default env)")
    try:
        urdf = xacro.process_file(str(XACRO)).toxml()
    except Exception as exc:  # $(find fuelsight_picoscan) needs the built workspace
        pytest.skip(f"xacro can't expand the URDF ({exc}); run `pixi run build`")
    robot = ET.fromstring(urdf)
    (joint,) = [j for j in robot.findall("joint") if j.find("child").get("link") == LIDAR_FRAME]
    assert joint.find("parent").get("link") == "drone/base_link"
    origin = joint.find("origin")
    assert floats(origin.get("xyz")) == pytest.approx(lidar_mount())
    q = quat_from_rpy(*floats(origin.get("rpy")))
    expected = MOUNTS["vertical"]
    sign = 1.0 if sum(a * b for a, b in zip(q, expected)) >= 0 else -1.0  # q and -q are the same rotation
    assert [sign * c for c in q] == pytest.approx(expected, abs=1e-6)
