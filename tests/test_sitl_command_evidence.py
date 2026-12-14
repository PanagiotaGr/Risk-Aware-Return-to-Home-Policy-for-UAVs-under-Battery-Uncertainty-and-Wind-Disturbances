"""Static command-evidence contract, without ROS installation."""

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src/uav_px4/uav_px4"


def test_recorder_observes_commands_and_acknowledgements():
    source = (PACKAGE / "evidence_recorder.py").read_text()
    ast.parse(source)
    assert "'/fmu/in/vehicle_command', self._command" in source
    assert "'/fmu/out/vehicle_command_ack', self._ack" in source
    assert "'px4_command_ack', msg," in source
    assert "'result', 'result_param1', 'result_param2'" in source
    assert "DurabilityPolicy.VOLATILE" in source


def test_publication_is_not_labelled_execution():
    source = (PACKAGE / "mission_executor.py").read_text()
    ast.parse(source)
    assert 'f"published:{action}:{description}"' in source
    assert 'f"executed:{action}:{description}"' not in source
