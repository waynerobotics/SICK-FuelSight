"""The fuelsight_sim package: stdlib-only imports, reload order, and the sim-live scripts."""

import ast
import importlib
import sys
from pathlib import Path

import fuelsight_sim
import pytest

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT / "tools" / "fuelsight_sim"
LIVE_SCRIPTS = sorted((ROOT / "tools" / "live").glob("*.py"))


def test_every_module_is_in_the_reload_order():
    on_disk = {p.stem for p in PACKAGE.glob("*.py")} - {"__init__"}
    assert set(fuelsight_sim.MODULES) == on_disk


def test_reload_order_follows_imports():
    """A module comes after every fuelsight_sim module it imports from at the top level."""
    order = {name: i for i, name in enumerate(fuelsight_sim.MODULES)}
    for name in fuelsight_sim.MODULES:
        tree = ast.parse((PACKAGE / f"{name}.py").read_text())
        for node in tree.body:
            if isinstance(node, ast.ImportFrom) and node.level == 1 and node.module:
                assert order[node.module] < order[name], f"{name} imports {node.module}, which reloads later"


def test_top_level_imports_are_stdlib_only():
    """So the ROS-side checks (no Isaac Sim) and standalone scripts (before Kit starts) can import them."""
    allowed = set(sys.stdlib_module_names)
    for path in PACKAGE.glob("*.py"):
        for node in ast.parse(path.read_text()).body:
            if isinstance(node, ast.Import):
                names = [a.name.split(".")[0] for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0:
                names = [node.module.split(".")[0]]
            else:
                continue
            assert set(names) <= allowed, f"{path.name}: top-level import of {names}"


def test_reload_all_leaves_no_stale_names():
    from fuelsight_sim import drone, lidar

    old_add_lidar_args = lidar.add_lidar_args
    fuelsight_sim.reload_all()
    assert lidar.add_lidar_args is not old_add_lidar_args  # really reloaded
    assert drone.add_lidar_args is lidar.add_lidar_args  # drone bound the new one, not the stale one
    importlib.reload(fuelsight_sim).reload_all()  # what the live scripts do


@pytest.mark.parametrize("path", LIVE_SCRIPTS, ids=lambda p: p.name)
def test_live_scripts_compile_as_kit_runs_them(path):
    # sim-live runs them with top-level await allowed and `argv` injected.
    compile(path.read_text(), str(path), "exec", flags=ast.PyCF_ALLOW_TOP_LEVEL_AWAIT)


@pytest.mark.parametrize("path", [p for p in LIVE_SCRIPTS if p.name != "stop.py"], ids=lambda p: p.name)
def test_live_scripts_store_the_scene(path):
    source = path.read_text()
    assert "reload_all()" in source
    assert "FUELSIGHT_SCENE = await replace_scene(globals()," in source
