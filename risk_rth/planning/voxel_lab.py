"""Deterministic synthetic 3D route experiment. Not a SLAM-derived map."""

from itertools import product

from risk_rth.planning.voxel_reference import VoxelMap


def lab_map() -> tuple[VoxelMap, tuple[int, int, int], tuple[int, int, int]]:
    """An obstacle divides the room but can be crossed above or around."""
    room = set(product(range(15), range(11), range(8)))
    wall = set(product(range(6, 9), range(2, 9), range(0, 4)))
    return VoxelMap(frozenset(room - wall), 1.0).with_clearance(1), (2, 5, 2), (12, 5, 2)
