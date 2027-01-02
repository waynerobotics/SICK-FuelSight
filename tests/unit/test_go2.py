"""Go2 helpers: the cmd_vel clamp and the URDF fuelsight_dog publishes."""

import importlib.util
import xml.etree.ElementTree as ET

import pytest
from pathlib import Path
from fuelsight_sim.go2 import BASE_FRAME, add_go2_args, clamp

ROOT = Path(__file__).resolve().parents[2]

GO2_URDF = ROOT / "src" / "fuelsight_dog" / "urdf" / "go2_description.urdf"


@pytest.mark.parametrize("v, lim, expected", [(0.5, 1.0, 0.5), (3.0, 1.0, 1.0), (-3.0, 1.0, -1.0), (0.0, 0.0, 0.0)])
def test_clamp(v, lim, expected):
    assert clamp(v, lim) == expected


def test_go2_args_defaults():
    import argparse

    args = add_go2_args(argparse.ArgumentParser()).parse_args([])
    assert args.payload_mass == 0.0 and args.cmd_timeout > 0


def load_display_launch():
    pytest.importorskip("launch_ros", reason="needs ROS 2 launch (default env)")
    path = ROOT / "src" / "fuelsight_dog" / "launch" / "display.launch.py"
    spec = importlib.util.spec_from_file_location("fuelsight_dog_display", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_go2_urdf_gets_the_dog_prefix():
    robot = ET.fromstring(load_display_launch().load_go2_urdf(GO2_URDF))
    links = {link.get("name") for link in robot.findall("link")}
    assert links and all(name.startswith("dog/") for name in links)
    assert BASE_FRAME in links  # the frame the sim's odometry publishes (dog/base_link)
    for end in robot.findall("joint/parent") + robot.findall("joint/child"):
        assert end.get("link") in links
    children = {j.find("child").get("link") for j in robot.findall("joint")}
    roots = links - children
    assert roots == {BASE_FRAME}  # one tree, rooted where the sim's TF ends
