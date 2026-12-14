"""Pin the ROS topic names to the PX4 v1.17.0 message-version contract."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1] / "src/uav_px4/uav_px4"


@pytest.mark.parametrize(
    ("module", "topic"),
    [
        ("telemetry_adapter", "vehicle_local_position"),
        ("telemetry_adapter", "vehicle_status"),
        ("telemetry_adapter", "battery_status"),
        ("deterministic_scenario", "vehicle_local_position"),
        ("sitl_probe", "vehicle_status"),
        ("evidence_recorder", "vehicle_status"),
    ],
)
def test_version_one_topic(module, topic):
    source = (ROOT / f"{module}.py").read_text()
    assert f"/fmu/out/{topic}_v1" in source
    assert f'"/fmu/out/{topic}"' not in source
    assert f"'/fmu/out/{topic}'" not in source


def test_zero_version_topics_remain_unsuffixed():
    for module, topic in (
        ("telemetry_adapter", "/fmu/out/wind"),
        ("deterministic_scenario", "/fmu/in/offboard_control_mode"),
        ("deterministic_scenario", "/fmu/in/trajectory_setpoint"),
        ("mission_executor", "/fmu/in/vehicle_command"),
    ):
        source = (ROOT / f"{module}.py").read_text()
        assert f'"{topic}"' in source or f"'{topic}'" in source
