"""History collection must not alter the original directional replay outcomes."""

import math

import pytest

from scripts.replay_measured_wind import MODES, trial


@pytest.mark.parametrize("mode", MODES)
def test_history_preserves_result(mode):
    wind = [4.0] * 120
    history = []
    result = trial(wind, 1, 14, mode, history=history)
    assert result == trial(wind, 1, 14, mode)
    assert history[0] == (0, 0, 14)
    assert max(row[1] for row in history) == result["outbound_m"]
    assert math.isclose(history[-1][2], result["remaining_wh"])
    assert all(b[0] == a[0] + 1 for a, b in zip(history, history[1:]))
    assert all(b[2] <= a[2] for a, b in zip(history, history[1:]))
