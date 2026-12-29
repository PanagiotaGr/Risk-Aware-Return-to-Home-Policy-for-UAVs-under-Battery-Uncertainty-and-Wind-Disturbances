"""Checks on the PX4 x500 simulation that need neither ROS nor PX4."""

import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "src/uav_gazebo/tools"


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_ground_station_heartbeat_is_valid_mavlink():
    frame = load(ROOT / "src/uav_px4/uav_px4/ground_station.py").heartbeat(3)
    # Reference bytes decoded by pymavlink as a GCS heartbeat of system 255.
    assert frame[:6] == bytes([0xFE, 9, 3, 255, 190, 0])
    assert len(frame) == 17


def test_crc_matches_the_mavlink_reference_value():
    assert load(ROOT / "src/uav_px4/uav_px4/ground_station.py").crc_x25(b"123456789") == 0x6F91


@pytest.fixture(scope="module")
def valley():
    pytest.importorskip("PIL")
    sys.path.insert(0, str(TOOLS))
    try:
        yield load(TOOLS / "generate_valley.py")
    finally:
        sys.path.remove(str(TOOLS))


def test_landing_sites_are_flat(valley):
    angles = np.linspace(0, 2 * math.pi, 24)
    for x, y in valley.SITES:
        for radius in (0.0, 3.0, 6.0):
            heights = valley.height(x + radius * np.cos(angles), y + radius * np.sin(angles))
            assert np.abs(heights).max() < 0.02


def test_nothing_solid_stands_on_the_routes(valley):
    config = yaml.safe_load((ROOT / "src/uav_bringup/config/px4_x500.yaml").read_text())
    altitude = config["common"]["mission_manager"]["altitude_m"]
    obstacles = [
        (x, y, valley.TREE_HEIGHTS[kind] * scale) for x, y, kind, scale, _ in valley.scatter_trees()
    ]
    obstacles += [(x, y, 8.0) for x, y, *_ in valley.HOUSES]
    for scenario in config["scenarios"].values():
        flat = scenario["mission_manager"]["waypoints_ne_m"]
        route = [(0.0, 0.0), *zip(flat[1::2], flat[0::2]), (0.0, 0.0)]  # east, north
        for (x0, y0), (x1, y1) in zip(route[:-1], route[1:]):
            for t in np.linspace(0, 1, 60):
                x, y = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
                for ox, oy, top in obstacles:
                    if top > altitude - 2.0:
                        assert math.hypot(x - ox, y - oy) > 4.0


def test_alternate_site_matches_the_painted_pad(valley):
    config = yaml.safe_load((ROOT / "src/uav_bringup/config/px4_x500.yaml").read_text())
    _, north, east = config["scenarios"]["alternate_site"]["planner"]["alternate_sites"].split(":")
    assert (float(east), float(north)) == valley.SITES[1]
