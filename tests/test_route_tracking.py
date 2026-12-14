import numpy as np
import pytest

from risk_rth.planning.route_tracking import MapToNed, RouteTracker, center, route_valid


@pytest.mark.parametrize("yaw", [0, np.pi / 2, -0.8])
def test_frame_round_trip(yaw):
    frame = MapToNed(yaw, (3, 5, -2))
    point = np.array([2.0, -1.0, 3.0])
    assert np.allclose(frame.to_map(frame.to_ned(point)), point)
    assert frame.to_ned(point)[2] == -5


def test_wind_rotation_has_no_translation():
    frame = MapToNed(np.pi / 2, (5, 6, 7))
    assert np.allclose(frame.wind_to_map_ne(2, 0), (0, 2))


def test_reject_diagonal_and_unknown():
    assert not route_valid(((0, 0, 0), (1, 1, 0)), {(0, 0, 0), (1, 1, 0)})
    assert not route_valid(((0, 0, 0), (1, 0, 0)), {(0, 0, 0)})


def test_tracker_does_not_reverse_mid_cell():
    route = ((0, 0, 0), (1, 0, 0), (1, 1, 0))
    free = set(route)
    tracker = RouteTracker(1.0, 0.1)
    tracker.load(route, center(route[0], 1), free)
    assert np.allclose(tracker.step((0.5, 0.5, 0.5), free).target, (1.5, 0.5, 0.5))
    assert np.allclose(tracker.step((0.8, 0.5, 0.5), free).target, (1.5, 0.5, 0.5))
    assert np.allclose(tracker.step((1.5, 0.5, 0.5), free).target, (1.5, 1.5, 0.5))
    assert tracker.step((1.5, 1.5, 0.5), free).state == "arrived"


def test_invalidated_route_clears_target():
    route = ((0, 0, 0), (1, 0, 0), (2, 0, 0))
    tracker = RouteTracker(1.0, 0.1)
    tracker.load(route, center(route[0], 1), set(route))
    assert tracker.step(center(route[0], 1), set(route)).state == "tracking"
    result = tracker.step((0.8, 0.5, 0.5), set(route[:2]))
    assert result.state == "invalid_route" and result.target is None


def test_off_route_rejected():
    route = ((0, 0, 0), (1, 0, 0))
    tracker = RouteTracker(1.0, 0.1)
    tracker.load(route, center(route[0], 1), set(route))
    assert tracker.step((0.5, 1.5, 0.5), set(route)).state == "off_route"


def test_bounded_feedback_plant_reaches_goal():
    route = ((0, 0, 1), (1, 0, 1), (1, 1, 1), (1, 1, 2))
    free = set(route)
    tracker = RouteTracker(1.0, 0.04)
    position = center(route[0], 1)
    tracker.load(route, position, free)
    for _ in range(500):
        command = tracker.step(position, free)
        if command.state == "arrived":
            break
        assert command.state == "tracking"
        delta = command.target - position
        position += delta * min(1.0, 0.06 / np.linalg.norm(delta))
    assert command.state == "arrived"
    assert np.linalg.norm(position - center(route[-1], 1)) <= 0.04
