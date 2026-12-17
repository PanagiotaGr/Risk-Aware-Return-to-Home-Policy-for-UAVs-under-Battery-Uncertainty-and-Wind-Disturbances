# Dynamic 3D voxel replanning (research reference)

Call `risk_rth.planning.dynamic_voxel.replan` after a map, wind or battery
snapshot changes. The caller must supply the current voxel, goal and a fresh
wind snapshot in map North/East components. Map voxel centres are ENU.
The planner erodes known free space by the optional clearance and excludes
cells with missing wind coverage. It considers the remaining prior route only
if the route is anchored at the current cell and remains connected and free.

Candidates are shortest distance, spatial nominal-energy Dijkstra and a valid
prior suffix. Directed edge energy uses the endpoint-average wind and explicit
vertical cost. Monte Carlo re-evaluation shares one spatially correlated wind
bias and one battery draw per sample across all candidates. Select the least
mean-energy candidate satisfying the Wilson lower-bound threshold; otherwise
return no route, with an explicit geometry or energy failure state.

This is snapshot replanning, not continuous-time optimal control. There is no
aerodynamic airspeed limit, physical obstacle motion prediction, map freshness
clock, trajectory tracking integration, or automated PX4 command. Wind
coverage is assumed supplied by the caller; no actual SLAM-derived wind map
is claimed. No operational control path or existing test threshold is changed.
A route is only a graph-level candidate, not a flight safety guarantee.

Tests exercise obstacle insertion, longer but lower-model-energy spatial
detours, vertical detours, missing coverage and low battery.

    pytest -q tests/test_dynamic_voxel.py
