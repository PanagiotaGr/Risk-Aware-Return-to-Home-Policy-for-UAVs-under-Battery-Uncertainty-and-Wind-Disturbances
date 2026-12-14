from itertools import product

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.voxel_lab import lab_map
from risk_rth.planning.voxel_reference import (
    VoxelMap,
    astar,
    compare_routes,
    select_route,
)
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator


def test_unknown_is_not_free_and_no_corner_cutting():
    grid = VoxelMap(frozenset({(0, 0, 0), (1, 1, 0)}))
    assert astar(grid, (0, 0, 0), (1, 1, 0)) is None
    assert astar(grid, (0, 0, 0), (0, 1, 0)) is None


def test_clearance_excludes_unknown_and_boundaries():
    grid = VoxelMap(frozenset(product(range(3), repeat=3)))
    assert grid.with_clearance(1).free == frozenset({(1, 1, 1)})


def test_reference_route_is_connected_and_free():
    grid, start, goal = lab_map()
    path = astar(grid, start, goal)
    assert path is not None
    assert path[0] == start and path[-1] == goal
    assert all(p in grid.free for p in path)
    assert all(sum(abs(a - b) for a, b in zip(p, q)) == 1 for p, q in zip(path, path[1:]))
    assert len(path) - 1 > 10


def test_risk_selection_and_repeatability():
    grid, start, goal = lab_map()
    kwargs = dict(
        battery=BatteryModel(capacity_wh=20, soc_noise_std=0),
        wind=WindModel(std_mps=0.5),
        energy=EnergyModel(),
        vertical_wh_per_m=0.06,
        seed=7,
        samples=128,
    )
    high = compare_routes(grid, start, goal, soc=0.9, **kwargs)
    assert len(high) == 2
    assert select_route(high) is not None
    repeat = compare_routes(grid, start, goal, soc=0.9, **kwargs)
    assert np.array_equal(high[0].risk.required_energy_samples_wh,
                          repeat[0].risk.required_energy_samples_wh)
    low = compare_routes(grid, start, goal, soc=0.01, **kwargs)
    assert select_route(low) is None


def test_reuse_wilson_interval():
    estimator = MonteCarloRiskEstimator(n_samples=32)
    result = estimator.assess_energy_samples(np.ones(32), np.full(32, 2.0))
    assert result.p_safe == 1
    assert 0 < result.ci_low < 1


def test_fixed_route_reassessment_uses_same_energy_samples():
    from risk_rth.planning.voxel_reference import assess_fixed_route

    grid, start, goal = lab_map()
    kwargs = dict(
        soc=0.9,
        battery=BatteryModel(capacity_wh=20, soc_noise_std=0.02),
        wind=WindModel(mean_xy_mps=(1, -2), std_mps=0.5),
        energy=EnergyModel(),
        vertical_wh_per_m=0.06,
        seed=17,
        samples=128,
        extra_reserve_wh=0.3,
    )
    candidates = compare_routes(grid, start, goal, **kwargs)
    for candidate in candidates:
        fixed = assess_fixed_route(grid, candidate.voxels, **kwargs)
        assert np.allclose(candidate.risk.required_energy_samples_wh,
                           fixed.risk.required_energy_samples_wh)
        assert candidate.risk.p_safe == fixed.risk.p_safe
