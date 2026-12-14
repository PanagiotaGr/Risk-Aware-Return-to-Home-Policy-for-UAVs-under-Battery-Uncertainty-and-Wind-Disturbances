import numpy as np
import pytest

from risk_rth.planning.return_path import ReturnPathPlanner


def test_return_probability_works_with_numpy_2():
    planner = ReturnPathPlanner()
    points = np.array([[0.0, 0.0], [10.0, 0.0]])
    plan = planner.evaluate("direct", points, 0.3, 0.1, np.zeros(2))
    assert plan.expected_energy_wh == pytest.approx(0.2)
    assert plan.safe_return_probability == pytest.approx(0.5)
