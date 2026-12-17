from itertools import product

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.planning.dynamic_voxel import replan
from risk_rth.planning.route_tracking import route_valid
from risk_rth.planning.voxel_reference import VoxelMap


def _plan(grid, start, goal, field=None, **kwargs):
    if field is None:
        field = {cell: (0.0, 0.0) for cell in grid.free}
    settings = dict(
        soc=0.9,
        battery=BatteryModel(capacity_wh=20, soc_noise_std=0),
        energy=EnergyModel(),
        wind_std_mps=0,
        samples=128,
    )
    settings.update(kwargs)
    return replan(grid, start, goal, field, **settings)


def test_new_obstacle_invalidates_prior_route_and_replans():
    free = frozenset(product(range(5), range(3), range(2)))
    start, goal = (0, 1, 0), (4, 1, 0)
    initial = _plan(VoxelMap(free), start, goal)
    assert initial.selected is not None
    blocked = initial.selected.voxels[2]
    updated = VoxelMap(free - {blocked})
    current = initial.selected.voxels[1]
    result = _plan(updated, current, goal, previous_route=initial.selected.voxels)
    assert result.status == "route_available"
    assert result.selected.voxels[0] == current
    assert blocked not in result.selected.voxels
    assert route_valid(result.selected.voxels, updated.free)
    assert all(item.name != "previous" for item in result.candidates)


def test_spatial_wind_changes_route_objective():
    free = frozenset(product(range(7), range(2), range(1)))
    start, goal = (0, 0, 0), (6, 0, 0)
    field = {cell: (0.0, -30.0 if cell[1] == 0 else 0.0) for cell in free}
    result = _plan(VoxelMap(free), start, goal, field)
    shortest = next(item for item in result.candidates if item.name == "shortest")
    assert result.selected.name == "spatial_energy"
    assert result.selected.length_m > shortest.length_m
    assert result.selected.mean_energy_wh < shortest.mean_energy_wh


def test_reject_missing_map_or_wind_and_insufficient_battery():
    free = frozenset({(0, 0, 0), (1, 0, 0), (2, 0, 0)})
    grid = VoxelMap(free)
    start, goal = (0, 0, 0), (2, 0, 0)
    no_wind = _plan(grid, start, goal, {start: (0, 0), goal: (0, 0)})
    assert no_wind.status == "no_known_route"
    assert no_wind.selected is None
    low = _plan(grid, start, goal, soc=0.0)
    assert low.status == "energy_infeasible"
    assert low.selected is None


def test_vertical_detour_is_connected():
    free = frozenset({(0, 0, 0), (0, 0, 1), (1, 0, 1), (2, 0, 1), (2, 0, 0)})
    result = _plan(VoxelMap(free), (0, 0, 0), (2, 0, 0))
    assert result.selected is not None
    assert (1, 0, 1) in result.selected.voxels
    assert route_valid(result.selected.voxels, free)
