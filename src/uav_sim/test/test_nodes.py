"""Tests for frame conversions and the gust process."""

import math

from geometry_msgs.msg import Quaternion
import numpy as np
import pytest

from uav_sim.mission_manager import (parse_waypoints, rotate_body_to_world, rotate_world_to_body,
                                     yaw_from_quaternion)
from uav_sim.wind_field import GustProcess


def about_z(yaw):
    """Return a rotation about the vertical axis."""
    return Quaternion(w=math.cos(yaw / 2), x=0.0, y=0.0, z=math.sin(yaw / 2))


def test_rotations():
    q = about_z(math.pi / 2)
    assert yaw_from_quaternion(q) == pytest.approx(math.pi / 2)
    assert rotate_body_to_world(q, (1, 0, 0)) == pytest.approx((0, 1, 0))
    tilted = Quaternion(w=0.8, x=0.2, y=-0.4, z=0.4)
    vector = (1.0, -2.0, 0.5)
    assert rotate_world_to_body(tilted, rotate_body_to_world(tilted, vector)) == pytest.approx(
        vector
    )


def test_parse_waypoints():
    assert parse_waypoints([1, 2, 3, 4]) == [(1.0, 2.0), (3.0, 4.0)]
    for bad in ([], [1.0, 2.0, 3.0]):
        with pytest.raises(ValueError):
            parse_waypoints(bad)


def test_gusts_have_the_configured_statistics_and_shift():
    process = GustProcess(
        (3.0, -1.0), 0.8, 2.0, np.random.default_rng(1), shift_time_s=2000.0,
        shifted_mean=(6.0, 0.0),
    )
    samples = np.array([process.step(i * 0.1, 0.1) for i in range(20000)])
    assert samples.mean(axis=0) == pytest.approx((3.0, -1.0), abs=0.15)
    assert samples.std(axis=0) == pytest.approx((0.8, 0.8), rel=0.12)
    shifted = np.array([process.step(2000.0 + i * 0.1, 0.1) for i in range(20000)])
    assert shifted.mean(axis=0) == pytest.approx((6.0, 0.0), abs=0.15)


def test_gusts_are_reproducible():
    runs = [
        [GustProcess((1, 0), 0.5, 5.0, np.random.default_rng(3)).step(0, 0.1) for _ in range(2)]
        for _ in range(2)
    ]
    assert np.array_equal(runs[0], runs[1])
