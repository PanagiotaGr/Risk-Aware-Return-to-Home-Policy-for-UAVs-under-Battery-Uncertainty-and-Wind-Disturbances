import math

from px4_msgs.msg import VehicleStatus

from uav_px4.telemetry_adapter import (
    Px4TelemetryAdapter,
    polar_from_ne,
    research_xyz_from_ned,
)


def test_ned_to_research_frame_keeps_horizontal_and_flips_vertical():
    xyz = research_xyz_from_ned(12.0, -3.0, -7.0, (2.0, -1.0, -2.0))
    assert xyz == (10.0, -2.0, 5.0)


def test_north_east_wind_to_polar_is_clockwise_from_north():
    speed, direction = polar_from_ne(0.0, 4.0)
    assert math.isclose(speed, 4.0)
    assert math.isclose(direction, 90.0)

    speed, direction = polar_from_ne(-3.0, 0.0)
    assert math.isclose(speed, 3.0)
    assert math.isclose(direction, 180.0)


def test_vehicle_status_mode_mapping_covers_executor_validation_modes():
    assert (
        Px4TelemetryAdapter.mode_name(VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        == "OFFBOARD"
    )
    assert (
        Px4TelemetryAdapter.mode_name(VehicleStatus.NAVIGATION_STATE_AUTO_RTL)
        == "AUTO_RTL"
    )
    assert (
        Px4TelemetryAdapter.mode_name(VehicleStatus.NAVIGATION_STATE_AUTO_LAND)
        == "AUTO_LAND"
    )
