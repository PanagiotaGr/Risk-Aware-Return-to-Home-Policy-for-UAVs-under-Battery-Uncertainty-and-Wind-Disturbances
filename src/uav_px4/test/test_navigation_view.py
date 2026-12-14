from uav_px4.navigation_view import to_enu


def test_research_frame_to_enu():
    assert to_enu(12.0, -3.0, 7.0) == (-3.0, 12.0, 7.0)
