from px4_msgs.msg import VehicleCommand

from uav_px4.mission_executor import px4_command_for_action


def test_direct_return_maps_to_native_px4_rtl():
    command, description = px4_command_for_action("RETURN_HOME_DIRECT")
    assert command == VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
    assert "RTL" in description


def test_emergency_and_abort_map_to_native_px4_land():
    for action in ("EMERGENCY_LAND", "ABORT_MISSION"):
        command, _ = px4_command_for_action(action)
        assert command == VehicleCommand.VEHICLE_CMD_NAV_LAND


def test_alternate_and_route_actions_are_not_silently_rewritten():
    for action in (
        "LAND_AT_ALTERNATE_SITE",
        "REROUTE_AROUND_HEADWIND",
        "RETURN_HOME_ENERGY_OPTIMAL",
        "HOLD_POSITION",
        "REDUCE_SPEED",
    ):
        assert px4_command_for_action(action) is None
