"""Tests for the lidar noise estimator."""

from lidar_noise_adaptive_planner.noise_adaptive_node import range_noise_std, speed_for_noise
import numpy as np
import pytest


def scene(noise, seed=0):
    """Return a scan of a slanted wall, a gap and a second object."""
    angles = np.linspace(-1.0, 1.0, 360)
    ranges = 12.0 / np.cos(angles - 0.2)
    ranges[120:180] = np.inf
    ranges[220:260] = 6.0
    return ranges + np.random.default_rng(seed).normal(0.0, noise, 360)


@pytest.mark.parametrize('noise', [0.01, 0.05, 0.2])
def test_noise_is_recovered_despite_the_scene(noise):
    assert range_noise_std(scene(noise)) == pytest.approx(noise, rel=0.35)


def test_varied_but_clean_scene_is_not_noise():
    assert range_noise_std(scene(0.0)) < 0.005


def test_curved_objects_are_not_noise():
    ranges = scene(0.01)
    # Two tree crowns (radius 2.2 m, 14 m away) seen at one-degree steps.
    offset = np.radians(np.arange(-8, 9))
    crown = 14.0 * np.cos(offset) - np.sqrt(2.2**2 - (14.0 * np.sin(offset)) ** 2)
    ranges[60:77] = crown
    ranges[300:317] = crown
    assert range_noise_std(ranges) < 0.02


def test_too_few_beams():
    assert range_noise_std([np.inf] * 360) is None
    assert range_noise_std([1.0, 2.0]) is None


def test_speed_mapping():
    assert speed_for_noise(0.0, 0.03, 0.15, 8.0, 4.0) == 8.0
    assert speed_for_noise(0.09, 0.03, 0.15, 8.0, 4.0) == pytest.approx(6.0)
    assert speed_for_noise(1.0, 0.03, 0.15, 8.0, 4.0) == 4.0
    with pytest.raises(ValueError):
        speed_for_noise(0.1, 0.2, 0.1, 8.0, 4.0)
